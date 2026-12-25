// © Joseph Cameron - MIT License

#include "scene_fixture.h"

#include <gdk/collisions/impl_box_fit.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

using namespace gdk::collisions;
using namespace gdk::collisions::scene_testing;

namespace {
    class dice final {
    public:
        explicit dice(const std::uint32_t aSeed) : m_Engine(aSeed) {}

        [[nodiscard]] floating_point_type between(const floating_point_type aLow, const floating_point_type aHigh) {
            return aLow + (aHigh - aLow) * static_cast<floating_point_type>(m_Engine() >> 8) / 16777216.0f;
        }

        [[nodiscard]] std::size_t below(const std::size_t aCount) { return m_Engine() % aCount; }

        [[nodiscard]] vector3_type within(const floating_point_type aReach) {
            const auto x = between(-aReach, aReach), y = between(-aReach, aReach), z = between(-aReach, aReach);

            return {x, y, z};
        }

    private:
        std::mt19937 m_Engine;
    };

    struct triangles final {
        std::string name;
        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;

        /// \brief how far from the middle there is something to meet
        vector3_type middle = vector3_type::zero;
        floating_point_type reach = 1;

        void add(const vector3_type &a, const vector3_type &b, const vector3_type &c) {
            for (const auto &corner : {a, b, c}) {
                indices.push_back(static_cast<std::uint32_t>(vertices.size()));
                vertices.push_back(corner);
            }
        }

        /// \brief a rectangle cut in aAcross by aAlong
        void add(const vector3_type &aCorner, const vector3_type &aU, const vector3_type &aV, const int aAcross, const int aAlong) {
            const auto at = [&](const int aI, const int aJ) {
                return aCorner + aU * (static_cast<floating_point_type>(aI) / static_cast<floating_point_type>(aAcross))
                    + aV * (static_cast<floating_point_type>(aJ) / static_cast<floating_point_type>(aAlong));
            };

            for (int i = 0; i < aAcross; ++i)
                for (int j = 0; j < aAlong; ++j) {
                    add(at(i, j), at(i + 1, j), at(i + 1, j + 1));
                    add(at(i, j), at(i + 1, j + 1), at(i, j + 1));
                }
        }

        void add_box(const vector3_type &aLow, const vector3_type &aSize) {
            const vector3_type x{aSize.x, 0, 0}, y{0, aSize.y, 0}, z{0, 0, aSize.z};

            add(aLow, x, z, 1, 1);
            add(aLow + y, z, x, 1, 1);
            add(aLow, y, x, 1, 1);
            add(aLow + z, x, y, 1, 1);
            add(aLow, z, y, 1, 1);
            add(aLow + x, y, z, 1, 1);
        }
    };

    /// \brief rooms with whole floors, walls cut finely on one side, pillars and stairs
    [[nodiscard]] triangles make_building() {
        triangles out;

        out.name = "a building";
        out.reach = 14;

        for (int x = -2; x < 2; ++x)
            for (int z = -2; z < 2; ++z) {
                const vector3_type corner{static_cast<floating_point_type>(x) * 6, -1.5f, static_cast<floating_point_type>(z) * 6};

                out.add(corner, {0, 0, 6}, {6, 0, 0}, 1, 1);
                out.add(corner + vector3_type{0, 3, 0}, {6, 0, 0}, {0, 0, 6}, 2, 2);
                out.add(corner, {4, 0, 0}, {0, 3, 0}, 9, 7);
                out.add(corner, {0, 3, 0}, {0, 0, 4}, 1, 1);
                out.add_box(corner + vector3_type{2, 0, 2}, {0.4f, 3, 0.4f});

                for (int step = 0; step < 6; ++step)
                    out.add_box(corner + vector3_type{3, 0, 2 + 0.3f * static_cast<floating_point_type>(step)},
                        {1, 0.25f * static_cast<floating_point_type>(step + 1), 0.3f});
            }

        return out;
    }

    [[nodiscard]] triangles make_soup(const std::string &aName, const std::size_t aCount, const vector3_type &aMiddle,
        const floating_point_type aReach) {
        dice dice(4);
        triangles out;

        out.name = aName;
        out.middle = aMiddle;
        out.reach = aReach;

        for (std::size_t i = 0; i < aCount; ++i) {
            const auto centre = aMiddle + dice.within(aReach);
            const auto a = dice.within(1), b = dice.within(1), c = dice.within(1);

            out.add(centre + a, centre + b, centre + c);
        }

        return out;
    }

    [[nodiscard]] std::vector<triangles> make_shapes() {
        std::vector<triangles> out{make_building(), make_soup("one triangle", 1, vector3_type::zero, 1),
            make_soup("five triangles", 5, vector3_type::zero, 2), make_soup("triangles anywhere", 600, vector3_type::zero, 8),
            make_soup("triangles far from the origin", 300, {30000, -20000, 50000}, 8)};

        auto &huge = out.emplace_back(make_soup("one huge triangle among small ones", 300, vector3_type::zero, 6));
        huge.add({-5000, -2, -4000}, {0, -2, 7000}, {5000, -2, -4000});

        auto &same = out.emplace_back();
        same.name = "one triangle many times over";
        same.reach = 2;
        for (int i = 0; i < 500; ++i) same.add({-1, 0, -1}, {0, 0.5f, 1}, {1, 0, -1});

        auto &flat = out.emplace_back(make_soup("triangles with no area", 200, vector3_type::zero, 5));
        dice dice(9);
        for (int i = 0; i < 200; ++i) {
            const auto a = dice.within(5), b = dice.within(5);

            if (i % 2) flat.add(a, b, b);
            else flat.add(a, a, a);
        }

        // cutting off the largest each time would go as deep as there are triangles
        auto &nested = out.emplace_back();
        nested.name = "triangles each twice the size of the last";
        nested.reach = 4;
        for (int i = 0; i < 400; ++i) {
            const auto size = std::ldexp(1.0f, i % 40 - 30);

            nested.add({size, 0, 0}, {0, size, 0}, {0, 0, size});
        }

        return out;
    }

    [[nodiscard]] mesh_data_ptr_type build(const triangles &aTriangles, const mesh_tuning aTuning) {
        return make_mesh_data(aTriangles.vertices, aTriangles.indices, 1e-4f, aTuning);
    }

    /// \brief every number of an answer. Two are the same only if none differs at all.
    template <typename hit_type>
    [[nodiscard]] std::vector<floating_point_type> numbers_of(const hit_type &aHit) {
        if (!aHit) return {};

        const auto &normal = aHit->normal, &point = aHit->point;

        return {aHit->distance, normal.x, normal.y, normal.z, point.x, point.y, point.z};
    }
}

TEST_CASE("gdk::make_mesh_data keeps the triangles it is given however it is tuned", "[gdk::collision][mesh]")
{
    for (const auto &shape : make_shapes()) {
        INFO(shape.name);

        const auto pData = build(shape, mesh_tuning::fast_query);

        REQUIRE(pData->triangle_count() == shape.indices.size() / 3);

        std::size_t wrong = 0;

        for (std::size_t i = 0; i < pData->triangle_count(); ++i) {
            const auto [a, b, c] = pData->triangle(i);

            if (a != shape.vertices[i * 3] || b != shape.vertices[i * 3 + 1] || c != shape.vertices[i * 3 + 2]) ++wrong;
        }

        REQUIRE(wrong == 0);
    }

    REQUIRE(make_mesh_data({}, {}, 1e-4f, mesh_tuning::fast_query)->triangle_count() == 0);
}

TEST_CASE("gdk::impl_mesh_data finds the same triangles in the same order however it is tuned", "[gdk::collision][mesh]")
{
    dice dice(3);

    for (const auto &shape : make_shapes()) {
        INFO(shape.name);

        const auto pBuilt = build(shape, mesh_tuning::fast_build), pTuned = build(shape, mesh_tuning::fast_query);

        const auto &built = dynamic_cast<const impl_mesh_data &>(*pBuilt);
        const auto &tuned = dynamic_cast<const impl_mesh_data &>(*pTuned);

        std::vector<std::uint32_t> expected, found;

        built.all(expected);
        tuned.all(found);

        REQUIRE(found == expected);

        std::size_t wrong = 0, some = 0;

        for (int each = 0; each < 300; ++each) {
            const auto centre = shape.middle + dice.within(shape.reach);
            const auto half = dice.within(shape.reach * 0.5f);

            const impl_mesh_data::bounds query{vector3_type::min(centre - half, centre + half),
                vector3_type::max(centre - half, centre + half)};

            // what is there already is left as it is
            expected = found = {7, 3, 5};

            built.query(query, expected);
            tuned.query(query, found);

            if (found != expected) ++wrong;
            if (found.size() > 3) ++some;
        }

        REQUIRE(wrong == 0);
        REQUIRE(some > 0);
    }
}

TEST_CASE("gdk::scene gives the same answers of a mesh however it is tuned", "[gdk::collision][raycast][mesh]")
{
    dice dice(12);

    for (const auto &shape : make_shapes()) {
        INFO(shape.name);

        fixture built, tuned;

        const auto pBuilt = built.scene->make_static_mesh_collider(matrix4x4_type::identity, build(shape, mesh_tuning::fast_build));
        const auto pTuned = tuned.scene->make_static_mesh_collider(matrix4x4_type::identity, build(shape, mesh_tuning::fast_query));

        std::size_t wrongRays = 0, wrongSweeps = 0, met = 0;

        for (int each = 0; each < 800; ++each) {
            const auto triangle = dice.below(shape.indices.size() / 3) * 3;
            const auto &a = shape.vertices[triangle], &b = shape.vertices[triangle + 1];

            // an edge or a corner is as near by one of its triangles as by another
            const auto origin = shape.middle + dice.within(shape.reach);
            const auto aim = each % 3 == 0 ? a - origin : each % 3 == 1 ? (a + b) * 0.5f - origin : dice.within(1);

            if (aim.length() < 1e-3f) continue;

            const auto direction = aim.normal();
            const auto length = shape.reach * (each % 2 ? 4.0f : 0.3f);
            const capsule capsule{origin, dice.between(0.05f, 0.5f), dice.between(0, 1)};

            const auto expectedRay = built.scene->raycast(origin, direction, length);
            const auto expectedSweep = built.scene->sweep(capsule, direction, length);
            const auto ray = tuned.scene->raycast(origin, direction, length);
            const auto sweep = tuned.scene->sweep(capsule, direction, length);

            if (numbers_of(ray) != numbers_of(expectedRay)) ++wrongRays;
            if (numbers_of(sweep) != numbers_of(expectedSweep)
                || (sweep && sweep->penetration != expectedSweep->penetration)) ++wrongSweeps;

            if (sweep) ++met;
        }

        REQUIRE(wrongRays == 0);
        REQUIRE(wrongSweeps == 0);
        REQUIRE(met > 20);
    }
}

TEST_CASE("gdk::scene steps the same over a mesh however it is tuned", "[gdk::collision][mesh]")
{
    for (const auto &shape : make_shapes()) {
        INFO(shape.name);

        const auto run = [&](const mesh_tuning aTuning) {
            dice dice(5);
            fixture f;

            const auto pSurface = f.scene->make_static_mesh_collider(matrix4x4_type::identity, build(shape, aTuning));

            std::vector<collider_ptr_type> bodies;

            for (int i = 0; i < 24; ++i) {
                const auto size = dice.between(0.1f, 0.6f);

                if (i % 3 == 0) {
                    auto pBody = f.scene->make_sphere_collider();
                    pBody->set_radius(size);
                    bodies.push_back(std::move(pBody));
                }
                if (i % 3 == 1) {
                    auto pBody = f.scene->make_obb_collider();
                    pBody->set_half_extents({size, 0.3f, 0.2f});
                    bodies.push_back(std::move(pBody));
                }
                if (i % 3 == 2) {
                    auto pBody = f.scene->make_capsule_collider();
                    pBody->set_radius(size * 0.5f);
                    pBody->set_half_height(size);
                    bodies.push_back(std::move(pBody));
                }

                bodies.back()->set_position(shape.middle + dice.within(shape.reach * 0.8f));
            }

            std::vector<floating_point_type> out;

            for (int step = 0; step < 40; ++step) {
                for (const auto &pBody : bodies) pBody->add_velocity(dice.within(1.5f) - vector3_type{0, 0.3f, 0});

                f.update(1.0f / 60);

                for (const auto &pBody : bodies) {
                    const auto position = pBody->transform().translation(), velocity = pBody->resolved_velocity();

                    out.insert(out.end(), {position.x, position.y, position.z, velocity.x, velocity.y, velocity.z});
                }

                for (const auto &contact : f.scene->contacts())
                    out.insert(out.end(), {contact.normal.x, contact.normal.y, contact.normal.z, contact.point.x,
                        contact.point.y, contact.point.z, contact.penetration});
            }

            return out;
        };

        const auto same = run(mesh_tuning::fast_query) == run(mesh_tuning::fast_build);

        REQUIRE(same);
    }
}

TEST_CASE("gdk::impl_box_fit divides any boxes until few are left together, and in time", "[gdk::collision][mesh]")
{
    dice dice(8);

    for (const std::uint32_t kind : {0u, 1u, 2u, 3u})
        for (const std::uint32_t count : {5u, 16u, 17u, 64u, 65u, 3000u}) {
            INFO("kind " << kind << ", " << count << " boxes");

            const vector3_type low{-100, -100, -100}, high{100, 100, 100};
            const impl_box_grid grid(low, high);

            std::vector<impl_box_fit::item> items;

            for (std::uint32_t i = 0; i < count; ++i) {
                const auto place = kind == 0 ? dice.within(90) : kind == 1 ? vector3_type::zero
                    : vector3_type{1, 1, 1} * (std::ldexp(90.0f, -static_cast<int>(i % 24)) * (kind == 2 ? 1.0f : 0.0f));
                const vector3_type half{1, kind == 3 ? 90.0f : 1.0f, 1};

                items.push_back({impl_cell_box(grid, place - half, place + half), i});
            }

            const auto original = items;
            const auto levels = impl_box_fit::levels_for(count);

            for (const auto spare : {0u, 6u}) {
                impl_box_fit fit(grid, original);

                std::vector<std::uint32_t> seen(count, 0);
                std::size_t outside = 0;

                const auto look = [&](const auto &aSelf, const impl_box_fit::group &aGroup, const std::uint32_t aLevels) -> void {
                    for (std::uint32_t i = 0; i < aGroup.count; ++i) {
                        const auto &box = original[fit.at(aGroup.first + i).index].box;

                        for (std::size_t axis = 0; axis < 3; ++axis)
                            if (box.low(axis) < aGroup.box.low(axis) || box.high(axis) > aGroup.box.high(axis)) ++outside;
                    }

                    if (aGroup.count <= impl_box_fit::FOUR) {
                        for (std::uint32_t i = 0; i < aGroup.count; ++i) ++seen[fit.at(aGroup.first + i).index];
                        return;
                    }

                    REQUIRE(aLevels > 0);

                    std::array<impl_box_fit::group, impl_box_fit::FOUR> groups;
                    const auto found = fit.divide(aGroup, aLevels, groups);

                    REQUIRE(found > 1);

                    for (std::size_t i = 0; i < found; ++i) aSelf(aSelf, groups[i], aLevels - 1);
                };

                look(look, fit.whole(), levels + spare);

                REQUIRE(outside == 0);
                REQUIRE(std::all_of(seen.begin(), seen.end(), [](const std::uint32_t aTimes) { return aTimes == 1; }));
            }
        }
}
