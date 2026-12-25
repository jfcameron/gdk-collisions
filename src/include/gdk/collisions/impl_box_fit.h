// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_BOX_FIT_H
#define GDK_COLLISIONS_IMPL_BOX_FIT_H

#include <gdk/collisions/impl_box_quad.h>
#include <gdk/collisions/types.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace gdk::collisions {
    /// \brief a box on an impl_box_grid. The greatest sides are kept negated, so that one minimum grows all six.
    class impl_cell_box final {
    public:
        /// \brief a box that holds nothing
        impl_cell_box() { m_Side.fill(MIDDLE - 1); }

        impl_cell_box(const impl_box_grid &aGrid, const vector3_type &aMin, const vector3_type &aMax);

        void hold(const impl_cell_box &that) {
            for (std::size_t i = 0; i < m_Side.size(); ++i) m_Side[i] = std::min(m_Side[i], that.m_Side[i]);
        }

        [[nodiscard]] std::int32_t low(const std::size_t aAxis) const { return m_Side[aAxis] + MIDDLE; }
        [[nodiscard]] std::int32_t high(const std::size_t aAxis) const { return MIDDLE - 1 - m_Side[aAxis + 3]; }

        /// \brief twice the middle
        [[nodiscard]] std::int32_t centre(const std::size_t aAxis) const { return low(aAxis) + high(aAxis); }

    private:
        static constexpr std::int32_t MIDDLE = 32768;

        /// \brief the last two are unused: eight fill a register
        std::array<std::int16_t, 8> m_Side;
    };

    /// \brief groups boxes so that a path through them comes near as few as it can (the surface area heuristic).
    /// It works in whole numbers, so every platform makes the same groups.
    class impl_box_fit final {
    public:
        struct item final {
            impl_cell_box box;

            /// \brief whatever the box stands for
            std::uint32_t index = 0;
        };

        /// \brief items kept next to each other, and the box round them
        struct group final {
            std::uint32_t first = 0;
            std::uint32_t count = 0;
            impl_cell_box box;

            /// \brief how much of the box a path can meet
            std::uint64_t area = 0;
        };

        /// \brief as many as are kept in a leaf, and as many groups as a node has
        static constexpr std::uint32_t FOUR = 4;

        /// \param aItems in an order that keeps near ones together, which decides where the boxes do not
        impl_box_fit(const impl_box_grid &aGrid, std::vector<item> aItems);

        /// \brief every item
        [[nodiscard]] group whole() const { return group_of(0, static_cast<std::uint32_t>(m_Items.size())); }

        /// \brief divide a group of more than four in up to four, reordering its items
        /// \param aLevels how many times over the largest may be divided until none has more than four, this time included.
        ///        levels_for the group's count is enough.
        /// \return how many groups there are
        std::size_t divide(const group &aGroup, const std::uint32_t aLevels, std::array<group, FOUR> &aOut);

        [[nodiscard]] const item &at(const std::uint32_t aIndex) const { return m_Items[aIndex]; }

        /// \brief how many times over this many items must be divided until no group has more than four
        [[nodiscard]] static std::uint32_t levels_for(const std::uint32_t aCount);

    private:
        /// \brief how many places a split is tried in along each axis
        static constexpr std::size_t BINS = 16;

        [[nodiscard]] group group_of(const std::uint32_t aFirst, const std::uint32_t aCount) const;

        [[nodiscard]] std::uint64_t area_of(const impl_cell_box &aBox) const;

        /// \brief put the items of a group in two parts where those are expected to be cheapest to look through
        /// \return how many are in the first part
        std::uint32_t split(const group &aGroup);

        std::vector<item> m_Items;
        std::vector<item> m_Aside;

        /// \brief how large the face of a cell is across each axis, beside the largest
        std::array<std::uint64_t, 3> m_Face;
    };
}

#endif
