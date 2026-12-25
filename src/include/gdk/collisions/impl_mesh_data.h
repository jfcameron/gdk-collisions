// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_MESH_DATA_H
#define GDK_COLLISIONS_IMPL_MESH_DATA_H

#include <gdk/collisions/types.h>
#include <gdk/collisions/impl_box_quad.h>
#include <gdk/collisions/impl_lanes.h>
#include <gdk/collisions/mesh_data.h>

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <span>

namespace gdk::collisions {
    /// \brief triangle geometry plus a bounding volume hierarchy over it.
    class impl_mesh_data final : public mesh_data {
    public:
        struct bounds final {
            vector3_type min;
            vector3_type max;

            [[nodiscard]] bool overlaps(const bounds &that) const {
                return min.x <= that.max.x && max.x >= that.min.x && min.y <= that.max.y && max.y >= that.min.y
                    && min.z <= that.max.z && max.z >= that.min.z;
            }
        };

        /// \brief the part of the mesh a query is about.
        using region = bounds;

        /// \brief up to four neighbouring triangles, laid out so that one loop over the lanes tests them all.
        /// Lanes past the last triangle repeat it.
        struct block final {
            static constexpr std::size_t LANES = impl_lanes::COUNT;

            /// \brief by corner, then axis
            floating_point_type corner[3][3][LANES];

            /// \brief no triangle's edge is longer than this, summed over the axes
            floating_point_type longest_edge;

            std::uint32_t count;
            std::uint32_t triangle[LANES];

            [[nodiscard]] vector3_type at(const std::size_t aCorner, const std::size_t aLane) const {
                return {corner[aCorner][0][aLane], corner[aCorner][1][aLane], corner[aCorner][2][aLane]};
            }

            /// \brief the box round each triangle
            [[nodiscard]] impl_box_quad<floating_point_type> boxes() const;
        };

        /// \brief build a mesh from vertex positions and triangle indices.
        ///
        /// \param aVertices positions in the mesh's own space.
        /// \param aIndices three per triangle, indexing into aVertices. Its size must be a multiple
        ///        of three and every index must be in range.
        /// \param aCoplanarTolerance how nearly parallel two triangles sharing an edge must be for
        ///        that edge to count as flat, as a dot product of unit normals. \see internal_edges
        ///
        /// \exception exception if the index buffer is malformed.
        [[nodiscard]] static mesh_data_ptr_type make(std::vector<vector3_type> aVertices,
            std::vector<std::uint32_t> aIndices,
            const floating_point_type aCoplanarTolerance = 1e-4f, const mesh_tuning aTuning = mesh_tuning::fast_build);

        virtual ~impl_mesh_data() = default;

        [[nodiscard]] virtual std::size_t triangle_count() const override;

        /// \brief the corners of triangle aTriangle in the mesh's local space
        void triangle(const std::uint32_t aTriangle, vector3_type &aA,
            vector3_type &aB, vector3_type &aC) const;

        [[nodiscard]] virtual mesh_triangle triangle(const std::size_t aTriangle) const override;

        /// \brief bounds of the whole mesh in its local space
        [[nodiscard]] const bounds &root_bounds() const;

        /// \brief which of triangle aTriangle's edges lie flat against a neighbour.
        [[nodiscard]] std::uint8_t internal_edges(const std::uint32_t aTriangle) const;

        /// \brief which of triangle aTriangle's edges a flat surface goes on past. Unlike internal_edges, it tells a neighbour
        /// from a second copy of the same triangle, which a step does not, as games replay on what it does
        [[nodiscard]] std::uint8_t flat_seams(const std::uint32_t aTriangle) const;

        /// \brief no triangle reaches further than this along any axis
        [[nodiscard]] const vector3_type &largest_triangle() const { return m_LargestTriangle; }

        /// \brief append the indices of every triangle whose bounds meet aQuery, in the mesh's own order
        void query(const bounds &aQuery, std::vector<std::uint32_t> &aOut) const;

        /// \brief the same, but of the triangles found in a block only those that aWanted(block, a bit for each) keeps
        template <typename wanted_type>
        void query(const bounds &aQuery, std::vector<std::uint32_t> &aOut, const wanted_type &aWanted) const;

        [[nodiscard]] region region_under(const bounds &aQuery) const { return aQuery; }

        [[nodiscard]] bool is_within(const region &aRegion, const block &aBlock, const std::uint32_t aLane) const {
            const auto a = aBlock.at(0, aLane), b = aBlock.at(1, aLane), c = aBlock.at(2, aLane);

            return bounds{vector3_type::min(a, vector3_type::min(b, c)), vector3_type::max(a, vector3_type::max(b, c))}
                .overlaps(aRegion);
        }

        /// \brief a triangle's place in the mesh's own order
        [[nodiscard]] std::uint32_t rank(const std::uint32_t aTriangle) const {
            return m_Order.empty() ? m_Places[aTriangle] : m_Order[aTriangle];
        }

        /// \brief visit the blocks a ray comes within aMargin of, nearest first. aMargin has to cover rounding.
        /// aVisit(block) returns how far there still is to look
        template <typename visit_type>
        void visit_ray(const region &aRegion, const vector3_type &aOrigin, const vector3_type &aDirection,
            const vector3_type &aMargin, const floating_point_type aMax, visit_type &&aVisit) const;

        /// \brief get every triangle index
        void all(std::vector<std::uint32_t> &aOut) const;

        /// \brief append every triangle reaching within aReach of the half-space below a plane
        void query_below(const vector3_type &aPoint, const vector3_type &aNormal, const floating_point_type aReach,
            std::vector<std::uint32_t> &aOut) const;

    private:
        impl_mesh_data(const std::vector<vector3_type> &aVertices, const std::vector<std::uint32_t> &aIndices,
            const floating_point_type aCoplanarTolerance, const mesh_tuning aTuning);

        static constexpr std::size_t CHILDREN = impl_lanes::COUNT;

        struct alignas(64) node final {
            impl_box_quad<std::uint16_t> boxes;

            /// \brief a node, or a block when LEAF is set, or ABSENT past the last child, whose box is inside out
            std::uint32_t child[CHILDREN];
        };

        static constexpr std::uint32_t LEAF = 1u << 31;
        static constexpr std::uint32_t ABSENT = ~std::uint32_t{0};

        /// \brief the most levels of nodes in a mesh. Fewer than this are enough for any number of triangles.
        static constexpr std::uint32_t LEVELS = 21;

        /// \brief each level leaves at most three children waiting
        static constexpr std::size_t STACK_SIZE = 3 * LEVELS + 1;

        class builder;

        void prefetch([[maybe_unused]] const std::uint32_t aChild) const {
#if defined(__GNUC__) || defined(__clang__)
            if (aChild & LEAF) {
                const auto *const pBlock = reinterpret_cast<const char *>(&m_Blocks[aChild & ~LEAF]);

                __builtin_prefetch(pBlock);
                __builtin_prefetch(pBlock + 64);
                __builtin_prefetch(pBlock + 128);
            }
            else __builtin_prefetch(&m_Nodes[aChild]);
#endif
        }

        /// \brief append the triangles for which aTriangles gives a bit, given a block. aNodes is given a node's boxes,
        /// and may give too many bits
        template <typename nodes_type, typename triangles_type>
        void visit_in_order(const nodes_type &aNodes, const triangles_type &aTriangles,
            std::vector<std::uint32_t> &aOut) const;

        /// \brief calculate which edges are flat and internal
        void flag_internal_edges(std::span<const vector3_type> aVertices, std::span<const std::uint32_t> aIndices,
            const floating_point_type aCoplanarTolerance);

        impl_box_grid m_Grid;
        std::vector<node> m_Nodes;
        std::vector<block> m_Blocks;

        /// \brief where each triangle is kept: its block times four, and its lane
        std::vector<std::uint32_t> m_Places;

        /// \brief each triangle's rank, when that is not the order of m_Places
        std::vector<std::uint32_t> m_Order;

        /// \brief a triangle's internal_edges, then its flat_seams SEAM_SHIFT bits higher
        std::vector<std::uint8_t> m_InternalEdges;

        static constexpr int SEAM_SHIFT = 3;

        bounds m_Bounds;
        vector3_type m_LargestTriangle = vector3_type::zero;
    };

    inline impl_box_quad<floating_point_type> impl_mesh_data::block::boxes() const {
        impl_box_quad<floating_point_type> out;

        for (std::size_t axis = 0; axis < 3; ++axis) {
            const auto a = impl_lanes::load(corner[0][axis]), b = impl_lanes::load(corner[1][axis]),
                c = impl_lanes::load(corner[2][axis]);

            impl_lanes::min(a, impl_lanes::min(b, c)).store(out.side[axis]);
            impl_lanes::max(a, impl_lanes::max(b, c)).store(out.side[axis + 3]);
        }

        return out;
    }

    template <typename wanted_type>
    void impl_mesh_data::query(const bounds &aQuery, std::vector<std::uint32_t> &aOut, const wanted_type &aWanted) const {
        if (!m_Bounds.overlaps(aQuery)) return;

        const auto &low = aQuery.min, &high = aQuery.max;

        const auto cell = [](const std::uint16_t aCell) { return static_cast<floating_point_type>(aCell); };

        const floating_point_type cells[6] = {cell(m_Grid.below(0, low.x)), cell(m_Grid.below(1, low.y)),
            cell(m_Grid.below(2, low.z)), cell(m_Grid.above(0, high.x)), cell(m_Grid.above(1, high.y)),
            cell(m_Grid.above(2, high.z))};
        const floating_point_type exact[6] = {low.x, low.y, low.z, high.x, high.y, high.z};

        visit_in_order([&](const impl_box_quad<std::uint16_t> &aBoxes) { return aBoxes.overlapping(cells); },
            [&](const block &aBlock) {
                const auto met = aBlock.boxes().overlapping(exact);

                return met ? aWanted(aBlock, met) : met;
            }, aOut);
    }

    template <typename nodes_type, typename triangles_type>
    void impl_mesh_data::visit_in_order(const nodes_type &aNodes, const triangles_type &aTriangles,
        std::vector<std::uint32_t> &aOut) const {
        if (m_Nodes.empty()) return;

        const auto first = aOut.size();

        std::uint32_t stack[STACK_SIZE];
        std::size_t depth = 0;

        stack[depth++] = 0;

        // blocks are seldom in the cache, so several are fetched before any is read
        std::uint32_t waiting[8];
        std::size_t count = 0;

        while (depth > 0) {
            const auto next = stack[--depth];

            if (next & LEAF) waiting[count++] = next & ~LEAF;
            else {
                const auto &current = m_Nodes[next];

                // the last first, so that the first is the next to come off the stack
                for (auto met = aNodes(current.boxes); met;) {
                    const auto lane = std::bit_width(met) - 1;
                    const auto child = current.child[lane];

                    met &= ~(1u << lane);

                    if (child == ABSENT) continue;

                    prefetch(child);

                    stack[depth++] = child;
                }
            }

            if (count < std::size(waiting) && depth > 0) continue;

            for (std::size_t i = 0; i < count; ++i) {
                const auto &found = m_Blocks[waiting[i]];

                for (auto met = aTriangles(found) & ((1u << found.count) - 1); met; met &= met - 1)
                    aOut.push_back(found.triangle[std::countr_zero(met)]);
            }

            count = 0;
        }

        if (!m_Order.empty()) std::sort(aOut.begin() + static_cast<std::ptrdiff_t>(first), aOut.end(),
            [&](const std::uint32_t aLeft, const std::uint32_t aRight) { return m_Order[aLeft] < m_Order[aRight]; });
    }

    template <typename visit_type>
    void impl_mesh_data::visit_ray(const region &, const vector3_type &aOrigin, const vector3_type &aDirection,
        const vector3_type &aMargin, const floating_point_type aMax, visit_type &&aVisit) const {
        if (m_Blocks.size() == 1) aVisit(m_Blocks.front());
        if (m_Blocks.size() < 2) return;

        const impl_slab_ray ray(m_Grid, aOrigin, aDirection, aMargin);

        // a child under the distance to it: that is never negative, so as bits it sorts as it does as a number
        const auto waiting = [](const std::uint32_t aChild, const floating_point_type aEntry) {
            return std::uint64_t{std::bit_cast<std::uint32_t>(aEntry)} << 32 | aChild;
        };

        std::uint64_t stack[STACK_SIZE];
        std::size_t depth = 0;

        auto limit = aMax;

        for (std::uint32_t next = 0;;) {
            if (next & LEAF) {
                limit = aVisit(m_Blocks[next & ~LEAF]);
            }
            else {
                const auto &current = m_Nodes[next];

                floating_point_type entry[CHILDREN];

                auto crossed = ray.crossing(current.boxes, limit, entry);
                const auto first = depth;

                for (; crossed; crossed &= crossed - 1) {
                    const auto lane = std::countr_zero(crossed);
                    const auto child = current.child[lane];

                    if (child == ABSENT) break;

                    prefetch(child);

                    const auto added = waiting(child, entry[lane]);

                    auto at = depth++;

                    for (; at > first && stack[at - 1] < added; --at) stack[at] = stack[at - 1];

                    stack[at] = added;
                }
            }

            const auto furthest = waiting(ABSENT, limit);

            do {
                if (depth == 0) return;
            } while (stack[--depth] > furthest);

            next = static_cast<std::uint32_t>(stack[depth]);
        }
    }
}

#endif
