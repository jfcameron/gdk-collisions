// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_mover_tree.h>

#include <cmath>

using namespace gdk::collisions;

namespace {
    //! how much more than when it was built a tree may cost to search
    constexpr floating_point_type MOST_COST = 1.5f;

    [[nodiscard]] bool has_nan(const vector3_type &aValue) {
        return std::isnan(aValue.x) || std::isnan(aValue.y) || std::isnan(aValue.z);
    }
}

impl_mover_tree::impl_mover_tree(const std_kernels_policy &aPolicy)
: m_CellSize(aPolicy.BROAD_PHASE_CELL_SIZE)
, m_MaxCellsPerBody(aPolicy.BROAD_PHASE_MAX_CELLS_PER_BODY)
{}

void impl_mover_tree::reset(const std::uint32_t aRows) {
    m_IsBuilt = false;
    m_Placements.resize(aRows);
    m_Reaches.resize((aRows + GROUP_SIZE - 1) / GROUP_SIZE);
}

void impl_mover_tree::place(const std::uint32_t aRow, const bounds &aBounds, const bounds &aStanding) {
    auto &placement = m_Placements[aRow];
    auto reach = aBounds;

    placement.unbinned = true;

    if (bounds_are_finite(aBounds)) {
        const auto ahead = vector3_type::max(aBounds.max - aStanding.max, aStanding.min - aBounds.min);
        const auto grown = ahead.length();

        reach.min = aBounds.min - vector3_type{grown, grown, grown};
        reach.max = aBounds.max + vector3_type{grown, grown, grown};

        placement.min = broadphase_cell_coord(m_CellSize, aBounds.min);
        placement.max = broadphase_cell_coord(m_CellSize, aBounds.max);
        placement.unbinned = broadphase_cell_span(placement.min, placement.max) > m_MaxCellsPerBody;
    }

    // What is not a number meets nothing, and would hide its neighbours in the tree.
    if (has_nan(reach.min) || has_nan(reach.max)) {
        placement.unbinned = false;
        m_Reaches[aRow / GROUP_SIZE].clear(aRow % GROUP_SIZE);
        return;
    }

    m_Reaches[aRow / GROUP_SIZE].set(aRow % GROUP_SIZE, reach);
}

void impl_mover_tree::build() {
    m_IsBuilt = true;

    if (m_TreeRows == m_Placements.size() && m_Tree.fit(m_Reaches) <= m_CostWhenBuilt * MOST_COST) return;

    std::vector<impl_bounds_tree::item> items(m_Placements.size());

    for (std::uint32_t row = 0; row < items.size(); ++row) {
        const auto reach = m_Reaches[row / GROUP_SIZE].at(row % GROUP_SIZE);
        items[row] = {bounds_are_finite(reach) ? reach : bounds{}, row};
    }

    m_Tree.build(items);
    m_CostWhenBuilt = m_Tree.fit(m_Reaches);
    m_TreeRows = items.size();
}

void impl_mover_tree::gather(const bounds &aBounds, const std::uint32_t aExclude,
    std::vector<std::uint32_t> &aOut) const {
    if (!m_IsBuilt || m_Placements.empty()) return;

    const auto meets_reach = [&](const std::uint32_t aRow) {
        return bounds_overlap(m_Reaches[aRow / GROUP_SIZE].at(aRow % GROUP_SIZE), aBounds);
    };

    if (!bounds_are_finite(aBounds)) {
        for (std::uint32_t row = 0; row < m_Placements.size(); ++row)
            if (m_Placements[row].unbinned && row != aExclude && meets_reach(row)) aOut.push_back(row);

        return;
    }

    const placement query{broadphase_cell_coord(m_CellSize, aBounds.min), broadphase_cell_coord(m_CellSize, aBounds.max)};

    m_Tree.visit_all(bounds_overlapped{aBounds}, 0, [&](const std::uint32_t aRow) {
        const auto &placement = m_Placements[aRow];

        if (aRow != aExclude && (placement.unbinned ? meets_reach(aRow) : shares_cells(placement, query)))
            aOut.push_back(aRow);
    });
}
