// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_MOVER_TREE_H
#define GDK_COLLISIONS_IMPL_MOVER_TREE_H

#include <gdk/collisions/kernels/tables.h>
#include <gdk/collisions/std_kernels.h>
#include <gdk/collisions/impl_bounds_tree.h>
#include <gdk/collisions/impl_static_grid.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace gdk::collisions {
    /// \brief finds which rows of the movers table a body could meet, placed again every step
    class impl_mover_tree final {
    public:
        explicit impl_mover_tree(const std_kernels_policy &aPolicy);

        /// \brief make room for aRows rows. Every one must be placed before build
        void reset(const std::uint32_t aRows);

        /// \brief place a row by its swept bounds; aStanding is where it starts.
        /// Rows of different groups may be placed on several threads at once
        void place(const std::uint32_t aRow, const bounds &aSwept, const bounds &aStanding);

        /// \brief call once, after the last place() and before any query
        void build();

        /// \brief append, once each, the rows whose reach meets aBounds and whose cells its cells meet, all but aExclude
        void gather(const bounds &aBounds, const std::uint32_t aExclude, std::vector<std::uint32_t> &aOut) const;

        static constexpr std::size_t GROUP_SIZE = bounds_group::SIZE;

    private:
        //! the cells a row's swept bounds cover. Which bodies a step tests, and so what it answers, depends on them
        struct placement final {
            broadphase_cell_key min;
            broadphase_cell_key max;
            bool unbinned = false;
        };

        std::vector<placement> m_Placements;

        //! where each row could get to within the step, whichever way it is turned
        std::vector<bounds_group> m_Reaches;

        impl_bounds_tree m_Tree;
        std::size_t m_TreeRows = 0;
        floating_point_type m_CostWhenBuilt = 0;
        bool m_IsBuilt = false;

        floating_point_type m_CellSize;
        std::size_t m_MaxCellsPerBody;
    };
}

#endif
