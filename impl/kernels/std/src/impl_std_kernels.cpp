// © Joseph Cameron - MIT License

#include <gdk/collisions/exception.h>
#include <gdk/collisions/std_kernels.h>
#include <gdk/collisions/impl_bounds_index.h>
#include <gdk/collisions/impl_collision_profile.h>
#include <gdk/collisions/impl_mover_tree.h>
#include <gdk/collisions/impl_narrow_phase.h>
#include <gdk/collisions/impl_shape.h>
#include <gdk/collisions/impl_static_grid.h>
#include <gdk/collisions/impl_std_queries.h>
#include <gdk/collisions/impl_std_tuning.h>
#include <gdk/collisions/impl_thread_kept.h>

#include <jfc/dispatch.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <tuple>

using namespace gdk::collisions;

namespace {
    [[nodiscard]] bool meets(const body_table &aFirst, const std::uint32_t aFirstRow, const body_table &aSecond,
        const std::uint32_t aSecondRow) {
        return (aFirst.on[aFirstRow] & aSecond.collides_with[aSecondRow]) != 0
            && (aSecond.on[aSecondRow] & aFirst.collides_with[aFirstRow]) != 0;
    }

    [[nodiscard]] bounds swept(const body_table &aTable, const std::uint32_t aRow, const delta_time_type aTime) {
        const auto &standing = aTable.extent[aRow];
        const auto sweep = aTable.velocity[aRow] * aTime;

        return bounds{vector3_type::min(standing.min, standing.min + sweep),
            vector3_type::max(standing.max, standing.max + sweep)};
    }

    [[nodiscard]] shape_kinematics kinematics_of(const body_table &aTable, const std::uint32_t aRow, const bool aMoves) {
        return shape_kinematics{aTable.position[aRow], aMoves ? aTable.velocity[aRow] : vector3_type::zero,
            aTable.rotation[aRow]};
    }

    void decode_parts(const body_table &aTable, const std::uint32_t aRow, std::vector<collider_part> &aOut) {
        aOut.clear();

        const auto first = aTable.first_part[aRow];

        for (std::uint32_t i = 0; i < aTable.part_count[aRow]; ++i) {
            const auto &part = aTable.parts[first + i];

            const impl_mesh_data *pMesh = nullptr;
            const impl_heightfield_data *pHeightfield = nullptr;

            if (part.surface != NO_SURFACE) {
                if (part.kind == shape_kind::mesh)
                    pMesh = static_cast<const impl_mesh_data *>(aTable.surfaces.meshes[part.surface].get());
                else if (part.kind == shape_kind::heightfield)
                    pHeightfield = static_cast<const impl_heightfield_data *>(
                        aTable.surfaces.heightfields[part.surface].get());
            }

            aOut.push_back(decoded(part, pMesh, pHeightfield));
        }
    }

    [[nodiscard]] std::span<const part_record> parts_of(const body_table &aTable, const std::uint32_t aRow) {
        return std::span(aTable.parts).subspan(aTable.first_part[aRow], aTable.part_count[aRow]);
    }

    //! whether any of a body's parts is a mesh or a heightfield
    [[nodiscard]] bool has_surface(const body_table &aTable, const std::uint32_t aRow) {
        const auto parts = parts_of(aTable, aRow);

        return std::any_of(parts.begin(), parts.end(), [](const part_record &aPart) { return aPart.surface != NO_SURFACE; });
    }

    //! whether a query for colliders on aLayers, but none of aIgnore, asks about a body
    [[nodiscard]] bool is_asked_about(const body_table &aTable, const std::uint32_t aRow,
        const collision_layers_type aLayers, const std::span<const collider_id_type> aIgnore) {
        return aTable.live[aRow] && !aTable.trigger[aRow] && (aTable.on[aRow] & aLayers) != 0
            && std::find(aIgnore.begin(), aIgnore.end(), aTable.id[aRow]) == aIgnore.end();
    }

    [[nodiscard]] const body_table &table_of(const scene_tables &aTables, const body_ref &aBody) {
        return aBody.fixed ? aTables.statics : aTables.movers;
    }

    void require_valid_std_policy(const std_kernels_policy &aPolicy) {
        const auto refuse = [](const char *aName, const char *aRule) {
            throw exception(std::string("gdk::collision: std_kernels_policy::").append(aName).append(" must be ")
                .append(aRule));
        };

        if (!std::isfinite(aPolicy.BROAD_PHASE_CELL_SIZE) || !(aPolicy.BROAD_PHASE_CELL_SIZE > 0))
            refuse("BROAD_PHASE_CELL_SIZE", "finite and positive");

        if (aPolicy.BROAD_PHASE_MAX_CELLS_PER_BODY < 1) refuse("BROAD_PHASE_MAX_CELLS_PER_BODY", "at least 1");
        if (aPolicy.PARALLEL_CHUNK_SIZE < 1) refuse("PARALLEL_CHUNK_SIZE", "at least 1");
        if (aPolicy.SWEEP_MAX_STEPS < 1) refuse("SWEEP_MAX_STEPS", "at least 1");

        for (const auto &[value, name] : {std::pair{aPolicy.BARYCENTRIC_EDGE_EPSILON, "BARYCENTRIC_EDGE_EPSILON"},
            std::pair{aPolicy.FACE_CONTACT_COSINE_EPSILON, "FACE_CONTACT_COSINE_EPSILON"},
            std::pair{aPolicy.INTERNAL_EDGE_GHOST_COSINE, "INTERNAL_EDGE_GHOST_COSINE"}})
            if (!std::isfinite(value) || value < 0) refuse(name, "finite and not negative");
    }

    class impl_std_kernels final : public scene_kernels {
    public:
        impl_std_kernels(const std_kernels_policy &aPolicy, task_dispatcher_type aDispatcher)
        : m_Policy(aPolicy)
        , m_Dispatcher(std::move(aDispatcher))
        , m_Statics(aPolicy)
        , m_Movers(aPolicy)
        {}

        virtual void statics_changed(const scene_tables &aTables, std::span<const std::uint32_t> aAdded,
            std::span<const std::uint32_t> aRemoved) override {
            for (const auto row : aRemoved) {
                m_Statics.remove(row);
                m_StaticIndex.remove(row);
            }

            for (const auto row : aAdded) {
                m_Statics.insert(row, aTables.statics.extent[row]);
                m_StaticIndex.place(row, aTables.statics.extent[row], parts_of(aTables.statics, row));
            }
        }

        virtual void movers_changed(const scene_tables &aTables, const delta_time_type aDeltaTime) override {
            GDK_COLLISION_PROFILE_BEGIN(broadphase_rebuild_ns);

            const auto &movers = aTables.movers;
            const auto count = static_cast<std::uint32_t>(movers.size());

            m_Movers.reset(count);

            // A chunk is of whole groups, as rows of one group may not be placed at once.
            constexpr std::size_t CHUNK_SIZE = 32 * impl_mover_tree::GROUP_SIZE;

            const auto place = [&](const std::size_t aFirst, const std::size_t aLast) {
                for (auto row = static_cast<std::uint32_t>(aFirst); row < aLast; ++row)
                    m_Movers.place(row, swept(movers, row, aDeltaTime), movers.extent[row]);
            };

            if (const auto &dispatcher = dispatcher_for(count); dispatcher && count > 0)
                dispatcher((count + CHUNK_SIZE - 1) / CHUNK_SIZE, [&](const std::size_t aChunk) {
                    place(aChunk * CHUNK_SIZE, std::min<std::size_t>((aChunk + 1) * CHUNK_SIZE, count));
                });
            else place(0, count);

            m_Movers.build();

            GDK_COLLISION_PROFILE_END(broadphase_rebuild_ns);
        }

        virtual void gather_pairs(const scene_tables &aTables, const pair_request &aRequest,
            std::vector<candidate_pair> &aOut) override {
            GDK_COLLISION_PROFILE_BEGIN(gather_query_ns);

            const auto &movers = aTables.movers;
            const auto &statics = aTables.statics;

            in_chunks(aRequest.subjects.size(), [&](const std::size_t aBegin, const std::size_t aEnd, scratch &aScratch) {
                aScratch.pairs.clear();

                for (auto k = aBegin; k < aEnd; ++k) {
                    const auto subject = aRequest.subjects[k];
                    const auto query = swept(movers, subject, aRequest.times[k]);
                    const auto reach = m_Statics.reach_of(query);

                    auto &others = aScratch.others;
                    others.clear();
                    aScratch.rows.clear();

                    const auto consider = [&](const body_table &aTable, const std::uint32_t aRow, const bool aFixed) {
                        if (meets(movers, subject, aTable, aRow))
                            others.push_back({{aTable.trigger[aRow], !aFixed, aTable.id[aRow]}, {aRow, aFixed}});
                    };

                    m_StaticIndex.visit_all(bounds_overlapped{m_Statics.cells_of(reach)}, 0, [&](const std::uint32_t aRow) {
                        if (statics.live[aRow] && m_Statics.visits_overlapping(aRow, reach)) consider(statics, aRow, true);
                    });

                    m_Movers.gather(query, subject, aScratch.rows);

                    for (const auto row : aScratch.rows)
                        if (aRequest.kinematic_candidates || movers.motion[row] != body_motion::kinematic)
                            consider(movers, row, false);

                    std::sort(others.begin(), others.end(),
                        [](const candidate &aFirst, const candidate &aSecond) { return aFirst.order < aSecond.order; });

                    for (const auto &other : others) aScratch.pairs.push_back({subject, other.body});
                }
            });

            for (std::size_t chunk = 0; chunk < m_Chunks; ++chunk)
                aOut.insert(aOut.end(), m_Scratch[chunk].pairs.begin(), m_Scratch[chunk].pairs.end());

            GDK_COLLISION_PROFILE_END(gather_query_ns);
        }

        virtual void test_pairs(const scene_tables &aTables, std::span<const pair_test> aTests,
            std::vector<pair_hit> &aOut) override {
            GDK_COLLISION_PROFILE_BEGIN(narrow_phase_ns);

            const auto tuning = tuning_of(m_Policy, aTables.rules);
            const auto &movers = aTables.movers;

            in_chunks(aTests.size(), [&](const std::size_t aBegin, const std::size_t aEnd, scratch &aScratch) {
                aScratch.hits.clear();

                auto decodedSubject = ~std::uint32_t{0};

                for (auto i = aBegin; i < aEnd; ++i) {
                    const auto &test = aTests[i];

                    if (test.subject != decodedSubject) {
                        decode_parts(movers, test.subject, aScratch.subject_parts);
                        decodedSubject = test.subject;
                    }

                    const auto &other = table_of(aTables, test.other);

                    decode_parts(other, test.other.row, aScratch.other_parts);

                    if (const auto hit = narrow_phase_overlap_parts(aScratch.subject_parts,
                        kinematics_of(movers, test.subject, true), aScratch.other_parts,
                        kinematics_of(other, test.other.row, test.other_moves), test.time, tuning))
                        aScratch.hits.push_back({static_cast<std::uint32_t>(i), *hit});
                }
            });

            for (std::size_t chunk = 0; chunk < m_Chunks; ++chunk)
                aOut.insert(aOut.end(), m_Scratch[chunk].hits.begin(), m_Scratch[chunk].hits.end());

            GDK_COLLISION_PROFILE_END(narrow_phase_ns);
        }

        [[nodiscard]] virtual std::optional<ray_answer> cast_ray(const scene_tables &aTables,
            const ray_query &aQuery) const override {
            auto nearest = nearest_static_along_ray(aTables, aQuery);

            if (!aQuery.statics_only)
                for (std::uint32_t row = 0; row < aTables.movers.size(); ++row)
                    strike(aTables.movers, {row, false}, aQuery, aQuery.max_distance, nearest);

            return nearest;
        }

        [[nodiscard]] virtual std::optional<sweep_answer> cast_shape(const scene_tables &aTables,
            const capsule &aShape, const sweep_query &aQuery) const override {
            const auto extents = shape_extents(capsule_shape{aShape.radius, aShape.half_height}, aShape.rotation);
            const auto travel = aQuery.direction * aQuery.max_distance;
            const bounds reach{vector3_type::min(aShape.centre - extents, aShape.centre - extents + travel),
                vector3_type::max(aShape.centre + extents, aShape.centre + extents + travel)};

            const moving_shape shape{collider_part{capsule_shape{aShape.radius, aShape.half_height}},
                shape_kinematics{aShape.centre, aQuery.direction, aShape.rotation}, extents, tuning_of(m_Policy, aTables.rules)};

            auto nearest = nearest_static_in_path(aTables, shape, reach, aQuery);

            if (!aQuery.statics_only)
                for (std::uint32_t row = 0; row < aTables.movers.size(); ++row)
                    if (bounds_overlap(aTables.movers.extent[row], reach))
                        meet(aTables.movers, {row, false}, shape, aQuery, aQuery.max_distance, nearest);

            return nearest;
        }

        [[nodiscard]] virtual bool meets_statics(const scene_tables &aTables, const upright_cylinder &aVolume,
            std::span<const collider_id_type> aIgnore) const override {
            if (aVolume.radius <= 0 || aVolume.height <= 0) return false;

            const bounds reach{{aVolume.base.x - aVolume.radius, aVolume.base.y, aVolume.base.z - aVolume.radius},
                {aVolume.base.x + aVolume.radius, aVolume.base.y + aVolume.height, aVolume.base.z + aVolume.radius}};

            return any_static(aTables, reach, aIgnore,
                [&](const std::vector<collider_part> &aParts, const shape_kinematics &aBody) {
                    return cylinder_meets_parts(aVolume, aParts, aBody);
                });
        }

        [[nodiscard]] virtual bool meets_statics(const scene_tables &aTables, const parallelepiped &aVolume,
            std::span<const collider_id_type> aIgnore) const override {
            const bounds reach{parallelepiped_low(aVolume), parallelepiped_high(aVolume)};

            return any_static(aTables, reach, aIgnore,
                [&](const std::vector<collider_part> &aParts, const shape_kinematics &aBody) {
                    return parallelepiped_meets_parts(aVolume, aParts, aBody);
                });
        }

    private:
        struct candidate final {
            //! colliders before triggers, statics before movers, then by id
            std::tuple<std::uint8_t, bool, collider_id_type> order;
            body_ref body;
        };

        struct scratch final {
            std::vector<std::uint32_t> rows;
            std::vector<candidate> others;
            std::vector<candidate_pair> pairs;
            std::vector<pair_hit> hits;
            std::vector<collider_part> subject_parts;
            std::vector<collider_part> other_parts;
        };

        /// \brief a capsule on its way, as the narrow phase sees it
        struct moving_shape final {
            collider_part part;
            shape_kinematics kinematics;
            vector3_type extents;
            impl_std_tuning tuning;
        };

        /// \brief keep in aNearest where a ray strikes a body, if that is within aDistance and nearer
        static void strike(const body_table &aTable, const body_ref &aBody, const ray_query &aQuery,
            const floating_point_type aDistance, std::optional<ray_answer> &aNearest) {
            thread_local impl_thread_kept<std::vector<collider_part>> keptParts;
            auto &parts = keptParts.get();

            const auto row = aBody.row;
            if (!is_asked_about(aTable, row, aQuery.layers, aQuery.ignore)) return;

            decode_parts(aTable, row, parts);

            const auto hit = ray_against_parts(aQuery.origin, aQuery.direction,
                aNearest ? aNearest->distance : aDistance, parts, kinematics_of(aTable, row, true));

            if (!hit || (aNearest && hit->entry_time >= aNearest->distance)) return;

            aNearest = ray_answer{aBody, hit->entry_time, hit->contact_point, hit->contact_normal};
        }

        /// \brief keep in aNearest where a moving shape meets a body, if that is within aDistance and nearer
        static void meet(const body_table &aTable, const body_ref &aBody, const moving_shape &aShape,
            const sweep_query &aQuery, const floating_point_type aDistance, std::optional<sweep_answer> &aNearest) {
            thread_local impl_thread_kept<std::vector<collider_part>> keptParts;
            auto &parts = keptParts.get();

            const auto row = aBody.row;
            if (!is_asked_about(aTable, row, aQuery.layers, aQuery.ignore)) return;

            decode_parts(aTable, row, parts);

            const auto hit = narrow_phase_overlap_parts(std::span(&aShape.part, 1), aShape.kinematics, parts,
                kinematics_of(aTable, row, false), aNearest ? aNearest->distance : aDistance, aShape.tuning,
                contact_rule::first_touch);

            if (!hit || (aNearest && hit->entry_time >= aNearest->distance)) return;

            aNearest = sweep_answer{aBody, hit->entry_time, hit->contact_point, hit->contact_normal,
                hit->entry_time > 0 ? floating_point_type{0} : hit->penetration};
        }

        /// \brief the first static a ray strikes; of several struck at one distance, the first the grid's walk comes to
        [[nodiscard]] std::optional<ray_answer> nearest_static_along_ray(const scene_tables &aTables,
            const ray_query &aQuery) const {
            // A mesh's own search reaches only as far as it is told to, so hits closer together than its rounding could
            // change with the order bodies are asked in.
            constexpr floating_point_type TIE = 1.5e-5f;

            const auto &statics = aTables.statics;
            const auto scale = largest_component(aQuery.origin) + 1;
            const auto tied_with = [&](const floating_point_type aDistance) {
                return std::min(aDistance + TIE * (aDistance + scale), aQuery.max_distance);
            };

            std::optional<ray_answer> nearest;
            auto tied = false;

            const bounds_path path(aQuery.origin, aQuery.direction, vector3_type::zero, 0);

            if (path.is_finite()) {
                m_StaticIndex.visit_path(path, aQuery.max_distance, [&](const std::uint32_t aRow) {
                    const auto within = nearest ? tied_with(nearest->distance) : aQuery.max_distance;

                    std::optional<ray_answer> hit;
                    strike(statics, {aRow, true}, aQuery, within, hit);
                    if (!hit) return within;

                    tied = nearest && nearest->distance <= tied_with(hit->distance);
                    if (!nearest || hit->distance < nearest->distance) nearest = hit;

                    return tied_with(nearest->distance);
                });

                if (!nearest || (!tied && m_Statics.surely_visits_along_ray(nearest->body.row, aQuery.origin,
                    aQuery.direction, aQuery.max_distance, nearest->distance))) return nearest;

                nearest.reset();
            }

            thread_local impl_thread_kept<impl_row_set> keptSeen;
            auto &seen = keptSeen.get();
            seen.clear();

            m_Statics.visit_along_ray(aQuery.origin, aQuery.direction, aQuery.max_distance, seen,
                [&](const std::uint32_t aRow) {
                    strike(statics, {aRow, true}, aQuery, aQuery.max_distance, nearest);

                    return nearest ? nearest->distance : aQuery.max_distance;
                });

            return nearest;
        }

        /// \brief the first static a moving shape meets; of several met at one distance, the first in the grid's order
        [[nodiscard]] std::optional<sweep_answer> nearest_static_in_path(const scene_tables &aTables,
            const moving_shape &aShape, const bounds &aReach, const sweep_query &aQuery) const {
            // A sweep that runs out of steps reports a meeting where it stopped. With fewer than this it can stop so far
            // from a body that the body's bounds do not tell whether it will.
            constexpr unsigned short int FEWEST_CLOSE_STEPS = 12;

            const auto &statics = aTables.statics;

            std::optional<sweep_answer> nearest;

            const bounds_path path(aShape.kinematics.position, aQuery.direction, aShape.extents,
                TOUCH_SLACK + 2 * aTables.rules.penetration_depth_epsilon);

            if (m_Policy.SWEEP_MAX_STEPS < FEWEST_CLOSE_STEPS || !path.is_finite()) {
                thread_local impl_thread_kept<impl_row_set> keptSeen;
                auto &seen = keptSeen.get();
                seen.clear();

                m_Statics.visit_overlapping(aReach, seen, [&](const std::uint32_t aRow) {
                    meet(statics, {aRow, true}, aShape, aQuery, aQuery.max_distance, nearest);
                    return false;
                });

                return nearest;
            }

            // Worked out once a static is reached, as many sweeps reach none.
            std::optional<impl_static_grid::reach> reach;

            const auto is_visited = [&](const std::uint32_t aRow) {
                if (!reach) reach = m_Statics.reach_of(aReach);

                return m_Statics.visits_overlapping(aRow, *reach);
            };

            auto tied = false;
            auto surfaces = false;

            m_StaticIndex.visit_path(path, aQuery.max_distance, [&](const std::uint32_t aRow) {
                const auto within = nearest ? nearest->distance : aQuery.max_distance;

                if (surfaces || !is_visited(aRow)) return within;

                if (has_surface(statics, aRow) && is_asked_about(statics, aRow, aQuery.layers, aQuery.ignore)) {
                    surfaces = true;
                    return floating_point_type{-1};
                }

                std::optional<sweep_answer> hit;
                meet(statics, {aRow, true}, aShape, aQuery, within, hit);
                if (!hit) return within;

                tied = nearest && hit->distance == nearest->distance;
                nearest = hit;

                return nearest->distance;
            });

            if (!surfaces && !tied) return nearest;

            // What a mesh answers can depend on how far it is asked to look, and so on what was met before it.
            const auto within = surfaces ? aQuery.max_distance : nearest->distance;

            thread_local impl_thread_kept<std::vector<std::uint32_t>> keptRows;
            auto &rows = keptRows.get();
            rows.clear();

            m_StaticIndex.visit_path(path, within, [&](const std::uint32_t aRow) {
                if (is_visited(aRow)) rows.push_back(aRow);

                return within;
            });

            m_Statics.order_as_visited(*reach, rows);

            nearest.reset();
            for (const auto row : rows) meet(statics, {row, true}, aShape, aQuery, aQuery.max_distance, nearest);

            return nearest;
        }

        [[nodiscard]] const task_dispatcher_type &dispatcher_for(const std::size_t aWork) const {
            static const task_dispatcher_type SERIAL{};

            return m_Dispatcher && aWork >= m_Policy.PARALLEL_MIN_WORK ? m_Dispatcher : SERIAL;
        }

        template <typename work_type>
        void in_chunks(const std::size_t aCount, work_type &&aWork) {
            const auto &dispatcher = dispatcher_for(aCount);
            const auto size = m_Policy.PARALLEL_CHUNK_SIZE;

            m_Chunks = dispatcher ? std::max<std::size_t>((aCount + size - 1) / size, 1) : 1;

            if (m_Scratch.size() < m_Chunks) m_Scratch.resize(m_Chunks);

            jfc::dispatch::run(dispatcher, m_Chunks, [&](const std::size_t aChunk) {
                const auto begin = dispatcher ? aChunk * size : 0;
                const auto end = dispatcher ? std::min(begin + size, aCount) : aCount;

                aWork(begin, end, m_Scratch[aChunk]);
            });
        }

        template <typename meets_type>
        [[nodiscard]] bool any_static(const scene_tables &aTables, const bounds &aReach,
            std::span<const collider_id_type> aIgnore, const meets_type &aMeets) const {
            thread_local impl_thread_kept<std::vector<collider_part>> keptParts;
            auto &parts = keptParts.get();
            thread_local impl_thread_kept<impl_row_set> keptSeen;
            auto &seen = keptSeen.get();

            seen.clear();

            const auto &statics = aTables.statics;
            auto found = false;

            m_Statics.visit_overlapping(aReach, seen, [&](const std::uint32_t aRow) {
                if (!statics.live[aRow] || statics.trigger[aRow]) return false;
                if (std::find(aIgnore.begin(), aIgnore.end(), statics.id[aRow]) != aIgnore.end()) return false;

                decode_parts(statics, aRow, parts);

                found = aMeets(parts, kinematics_of(statics, aRow, true));

                return found;
            });

            return found;
        }

        std_kernels_policy m_Policy;
        task_dispatcher_type m_Dispatcher;
        impl_static_grid m_Statics;
        impl_bounds_index m_StaticIndex;
        impl_mover_tree m_Movers;
        std::vector<scratch> m_Scratch;
        std::size_t m_Chunks = 1;
    };
}

scene_kernels_ptr_type gdk::collisions::make_std_kernels(std_kernels_policy aPolicy, task_dispatcher_type aDispatcher) {
    require_valid_std_policy(aPolicy);

    return std::make_shared<impl_std_kernels>(aPolicy, std::move(aDispatcher));
}
