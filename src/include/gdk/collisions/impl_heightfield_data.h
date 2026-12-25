// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_HEIGHTFIELD_DATA_H
#define GDK_COLLISIONS_IMPL_HEIGHTFIELD_DATA_H

#include <gdk/collisions/types.h>
#include <gdk/collisions/heightfield_data.h>
#include <gdk/collisions/impl_box_quad.h>
#include <gdk/collisions/impl_mesh_data.h>

#include <algorithm>
#include <bit>
#include <cstdint>
#include <vector>

namespace gdk::collisions {
    class impl_heightfield_data final : public heightfield_data {
    public:
        using bounds = impl_mesh_data::bounds;
        using block = impl_mesh_data::block;

        /// \brief a rectangle of cells, its last column and row included
        struct region final {
            std::uint32_t first_column = 1;
            std::uint32_t last_column = 0;
            std::uint32_t first_row = 1;
            std::uint32_t last_row = 0;

            [[nodiscard]] bool empty() const { return first_column > last_column || first_row > last_row; }
        };

        /// \brief build terrain from a grid of samples.
        ///
        /// \param aColumns samples along local X; at least 2.
        /// \param aRows samples along local Z; at least 2.
        /// \param aHeights aColumns * aRows samples, row major -- index (row * columns + column).
        /// \param aCellSize spacing between samples on X and Z. Must be positive.
        /// \param aCoplanarTolerance as impl_mesh_data::make. \see impl_mesh_data::internal_edges
        ///
        /// The surface spans (aColumns - 1) * aCellSize.x by (aRows - 1) * aCellSize.y, centred on
        /// the origin, so a collider's position is the middle of its terrain rather than a corner.
        ///
        /// \exception exception if the dimensions or the sample count disagree.
        [[nodiscard]] static heightfield_data_ptr_type make(const std::size_t aColumns,
            const std::size_t aRows, std::vector<floating_point_type> aHeights,
            const vector2_type &aCellSize = {1, 1},
            const floating_point_type aCoplanarTolerance = 1e-4f);

        virtual ~impl_heightfield_data() = default;

        [[nodiscard]] virtual std::size_t columns() const override;
        [[nodiscard]] virtual std::size_t rows() const override;
        [[nodiscard]] virtual floating_point_type height(const std::size_t aColumn,
            const std::size_t aRow) const override;
        [[nodiscard]] virtual vector2_type cell_size() const override;

        /// \brief two per cell, so (columns - 1) * (rows - 1) * 2
        [[nodiscard]] std::size_t triangle_count() const;

        /// \brief the corners of triangle aTriangle, in local space.
        void triangle(const std::uint32_t aTriangle, vector3_type &aA,
            vector3_type &aB, vector3_type &aC) const;

        [[nodiscard]] const bounds &root_bounds() const;

        [[nodiscard]] std::uint8_t internal_edges(const std::uint32_t aTriangle) const;

        /// \brief the same as internal_edges, no triangle being there twice. \see impl_mesh_data::flat_seams
        [[nodiscard]] std::uint8_t flat_seams(const std::uint32_t aTriangle) const { return internal_edges(aTriangle); }

        /// \brief no triangle reaches further than this along any axis
        [[nodiscard]] const vector3_type &largest_triangle() const { return m_LargestTriangle; }

        /// \brief the cells the query's X/Z footprint reaches
        [[nodiscard]] region region_under(const bounds &aQuery) const;

        [[nodiscard]] bool is_within(const region &aRegion, const block &aBlock, const std::uint32_t aLane) const {
            const auto cell = aBlock.triangle[aLane] / 2, perRow = static_cast<std::uint32_t>(m_Columns - 1);
            const auto before = aRegion.first_row * perRow;

            if (cell < before) return false;

            // most rays down reach a single row, which spares them the division
            const auto beyond = cell - before, rows = aRegion.last_row - aRegion.first_row;
            const auto row = rows == 0 && beyond < perRow ? 0 : beyond / perRow, column = beyond - row * perRow;

            return row <= rows && column >= aRegion.first_column && column <= aRegion.last_column;
        }

        /// \brief visit triangles a ray comes within aMargin of, a few at a time and nearest first, and at least all of those
        /// in aRegion. aVisit(block, first triangle) returns how far there still is to look. A block's triangles are numbered
        /// one after the other. \see impl_mesh_data::visit_ray
        template <typename visit_type>
        void visit_ray(const region &aRegion, const vector3_type &aOrigin, const vector3_type &aDirection,
            const vector3_type &aMargin, const floating_point_type aMax, visit_type &&aVisit) const;

        /// \brief triangles are in order by their own numbers. \see impl_mesh_data::rank
        [[nodiscard]] std::uint32_t rank(const std::uint32_t aTriangle) const { return aTriangle; }

        /// \brief append every triangle whose cell the query's X/Z footprint reaches
        void query(const bounds &aQuery, std::vector<std::uint32_t> &aOut) const;

        /// \brief the same, but of the triangles found in a block only those that aWanted(block, a bit for each) keeps
        template <typename wanted_type>
        void query(const bounds &aQuery, std::vector<std::uint32_t> &aOut, const wanted_type &aWanted) const;

        /// \brief every triangle, for a query whose region cannot be bounded. \see impl_mesh_data::all
        void all(std::vector<std::uint32_t> &aOut) const;

        /// \brief append every triangle reaching within aReach of the half-space below a plane
        void query_below(const vector3_type &aPoint, const vector3_type &aNormal, const floating_point_type aReach,
            std::vector<std::uint32_t> &aOut) const;

    private:
        impl_heightfield_data(const std::size_t aColumns, const std::size_t aRows,
            std::vector<floating_point_type> aHeights, const vector2_type &aCellSize,
            const floating_point_type aCoplanarTolerance);

        void flag_internal_edges(const floating_point_type aCoplanarTolerance);

        void measure_heights();

        /// \brief up to four triangles side by side: those of the cell given and of the next in its row, if there is one
        [[nodiscard]] block block_at(const std::uint32_t aColumn, const std::uint32_t aRow) const;

        /// \brief the sample at a grid coordinate, as a local-space point
        [[nodiscard]] vector3_type corner(const std::size_t aColumn, const std::size_t aRow) const;

        std::size_t m_Columns = 0;
        std::size_t m_Rows = 0;
        vector2_type m_CellSize{1, 1};
        vector3_type m_Origin;

        std::vector<floating_point_type> m_Heights;
        std::vector<std::uint8_t> m_InternalEdges;
        bounds m_Bounds;
        vector3_type m_LargestTriangle;

        /// \brief how low and high the ground goes in each quarter of a square of cells, in steps of m_Grid
        struct quarters final {
            std::uint16_t low[impl_lanes::COUNT];
            std::uint16_t high[impl_lanes::COUNT];
        };

        /// \brief quarters covering the field, each PATCH << (the level's number) cells across
        struct level final {
            std::size_t first;
            std::uint32_t columns;
            std::uint32_t rows;
        };

        /// \brief the smallest quarter, in cells across
        static constexpr std::uint32_t PATCH = 2;

        /// \brief cells along X and Z, fine steps along Y
        impl_box_grid m_Grid;
        std::vector<level> m_Levels;
        std::vector<quarters> m_Quarters;
    };

    template <typename wanted_type>
    void impl_heightfield_data::query(const bounds &aQuery, std::vector<std::uint32_t> &aOut, const wanted_type &aWanted) const {
        const auto reached = region_under(aQuery);

        for (auto row = reached.first_row; row <= reached.last_row; ++row)
            for (auto column = reached.first_column; column <= reached.last_column; column += 2) {
                const auto held = block_at(column, row);

                for (auto wanted = aWanted(held, column == reached.last_column ? 3u : 15u); wanted; wanted &= wanted - 1)
                    aOut.push_back(held.triangle[std::countr_zero(wanted)]);
            }
    }

    template <typename visit_type>
    void impl_heightfield_data::visit_ray(const region &aRegion, const vector3_type &aOrigin, const vector3_type &aDirection,
        const vector3_type &aMargin, const floating_point_type aMax, visit_type &&aVisit) const {
        if (aRegion.empty()) return;

        auto limit = aMax;

        const auto visit_patch = [&](const std::uint32_t aColumn, const std::uint32_t aRow) {
            const auto last = std::min(aRegion.last_row, aRow + PATCH - 1);

            for (auto row = std::max(aRegion.first_row, aRow); row <= last; ++row)
                limit = aVisit(block_at(aColumn, row));
        };

        const auto spread = (aRegion.first_column ^ aRegion.last_column) | (aRegion.first_row ^ aRegion.last_row);
        const auto size = static_cast<std::uint32_t>(std::bit_width(spread / PATCH));

        if (size == 0) return visit_patch(aRegion.first_column / PATCH * PATCH, aRegion.first_row / PATCH * PATCH);

        const impl_slab_ray ray(m_Grid, aOrigin, aDirection, aMargin);

        /// \brief a square of cells, PATCH << size across, counted in squares of its own size
        struct square final {
            floating_point_type entry;
            std::uint32_t size;
            std::uint32_t column;
            std::uint32_t row;
        };

        struct boxes final {
            impl_lanes side[6];

            [[nodiscard]] const impl_lanes &lanes(const std::size_t aSide) const { return side[aSide]; }
        };

        // each size leaves at most three squares waiting, and there are fewer sizes than bits in a column
        square stack[3 * 32 + 1];
        std::size_t depth = 0;

        square next{0, size, aRegion.first_column / PATCH >> size, aRegion.first_row / PATCH >> size};

        for (;;) {
            if (next.size == 0) visit_patch(next.column * PATCH, next.row * PATCH);
            else {
                static constexpr floating_point_type EVERY_OTHER[] = {0, 1, 0, 1}, LAST_TWO[] = {0, 0, 1, 1};

                const auto &here = m_Levels[next.size - 1];
                const auto &heights = m_Quarters[here.first + std::size_t{next.row} * here.columns + next.column];

                const auto quarter = next.size - 1, column = next.column * 2, row = next.row * 2;
                const auto across = PATCH << quarter;

                const auto width = impl_lanes::all(static_cast<floating_point_type>(across));
                const auto x = impl_lanes::all(static_cast<floating_point_type>(column * across))
                    + impl_lanes::load(EVERY_OTHER) * width;
                const auto z = impl_lanes::all(static_cast<floating_point_type>(row * across))
                    + impl_lanes::load(LAST_TWO) * width;

                floating_point_type entry[impl_lanes::COUNT];

                auto crossed = ray.crossing(boxes{{x, impl_lanes::load(heights.low), z, x + width,
                    impl_lanes::load(heights.high), z + width}}, limit, entry);

                const auto first = depth;

                for (; crossed; crossed &= crossed - 1) {
                    const auto lane = static_cast<std::uint32_t>(std::countr_zero(crossed));

                    const square added{entry[lane], quarter, column + lane % 2, row + lane / 2};

                    if (std::size_t{added.column} * across + 1 >= m_Columns || std::size_t{added.row} * across + 1 >= m_Rows)
                        continue;

                    auto at = depth++;

                    for (; at > first && stack[at - 1].entry < added.entry; --at) stack[at] = stack[at - 1];

                    stack[at] = added;
                }
            }

            do {
                if (depth == 0) return;
            } while (stack[--depth].entry > limit);

            next = stack[depth];
        }
    }
}

#endif
