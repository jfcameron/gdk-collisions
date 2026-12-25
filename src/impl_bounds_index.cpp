// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_bounds_index.h>

#include <algorithm>
#include <limits>
#include <utility>

using namespace gdk::collisions;

namespace {
    //! fewer rows than this are looked through as fast as a tree of them
    constexpr std::uint32_t FEWEST_FOR_TREE = 48;

    //! how many times every row is looked through before a tree is built
    constexpr std::uint32_t LOOKS_BEFORE_TREE = 32;

    //! how much more than when it was built a tree may cost to search
    constexpr floating_point_type MOST_COST = 1.5f;

    //! a coordinate past this could overflow a sum
    constexpr floating_point_type FARTHEST = 1e15f;

    //! what every path meets
    [[nodiscard]] bounds everywhere() {
        constexpr auto FAR = std::numeric_limits<floating_point_type>::infinity();

        return bounds{{-FAR, -FAR, -FAR}, {FAR, FAR, FAR}};
    }

    /// \brief aBounds, with room for rounding and for the slack given to a triangle's edges
    [[nodiscard]] bounds roomy(const bounds &aBounds) {
        constexpr floating_point_type SIZE_SLACK = 4e-5f, LEAST = 1e-6f;

        const auto size = aBounds.max - aBounds.min;
        const auto farthest = std::max(largest_component(aBounds.min), largest_component(aBounds.max));

        if (!is_finite(aBounds.min) || !is_finite(aBounds.max) || farthest > FARTHEST) return everywhere();

        const auto by = LEAST + SIZE_SLACK * (size.x + size.y + size.z) + BOUNDS_ROUNDING * farthest;

        return bounds{aBounds.min - vector3_type{by, by, by}, aBounds.max + vector3_type{by, by, by}};
    }

    //! a part of negative size can be struck, though its body's bounds do not hold it
    [[nodiscard]] bool is_backward(const part_record &aPart) {
        return !(aPart.size.x >= 0 && aPart.size.y >= 0 && aPart.size.z >= 0);
    }
}

void impl_bounds_index::place(const std::uint32_t aRow, const bounds &aBounds, std::span<const part_record> aParts) {
    if (aRow >= m_Rows) {
        m_Rows = aRow + 1;
        m_Groups.resize(aRow / WIDTH + 1);
    }

    m_Groups[aRow / WIDTH].set(aRow % WIDTH,
        std::any_of(aParts.begin(), aParts.end(), is_backward) ? everywhere() : roomy(aBounds));

    changed(aRow);
}

void impl_bounds_index::remove(const std::uint32_t aRow) {
    if (aRow >= m_Rows) return;

    m_Groups[aRow / WIDTH].clear(aRow % WIDTH);

    changed(aRow);
}

void impl_bounds_index::clear() {
    m_Groups.clear();
    m_Rows = 0;
    m_TreeRows = 0;
    m_HasTree.store(false, std::memory_order_relaxed);
    m_Looks.store(0, std::memory_order_relaxed);
}

void impl_bounds_index::look_beside_tree_for(const std::uint32_t aRow) const {
    if (aRow >= m_LooseAt.size()) m_LooseAt.resize(m_Rows, NOT_LOOSE);

    auto &at = m_LooseAt[aRow];

    if (at == NOT_LOOSE) {
        at = static_cast<std::uint32_t>(m_Loose.size());
        m_Loose.push_back(aRow);
        if (at % WIDTH == 0) m_LooseGroups.emplace_back();
    }

    m_LooseGroups[at / WIDTH].set(at % WIDTH, m_Groups[aRow / WIDTH].at(aRow % WIDTH));
}

void impl_bounds_index::changed(const std::uint32_t aRow) {
    if (!m_HasTree.load(std::memory_order_relaxed)) return;

    look_beside_tree_for(aRow);

    if (m_Loose.size() > most_loose()) {
        m_HasTree.store(false, std::memory_order_relaxed);
        m_Looks.store(0, std::memory_order_relaxed);
    }
}

bool impl_bounds_index::build_when_due() const {
    if (m_Rows < FEWEST_FOR_TREE) return false;
    if (m_Looks.fetch_add(1, std::memory_order_relaxed) < LOOKS_BEFORE_TREE) return false;

    // While one query builds, the others go on without a tree.
    const std::unique_lock lock(m_Mutex, std::try_to_lock);
    if (!lock) return false;
    if (m_HasTree.load(std::memory_order_relaxed)) return true;

    const auto still_good = m_TreeRows > 0 && m_Rows - m_TreeRows <= most_loose()
        && m_Tree.fit(m_Groups) <= m_CostWhenBuilt * MOST_COST;

    if (!still_good) {
        std::vector<impl_bounds_tree::item> items(m_Rows);

        for (std::uint32_t row = 0; row < m_Rows; ++row) {
            const auto box = m_Groups[row / WIDTH].at(row % WIDTH);
            items[row] = {is_finite(box.min) ? box : bounds{}, row};
        }

        m_Tree.build(items);
        m_CostWhenBuilt = m_Tree.fit(m_Groups);
        m_TreeRows = m_Rows;
    }

    m_Loose.clear();
    m_LooseGroups.clear();
    m_LooseAt.assign(m_Rows, NOT_LOOSE);

    for (auto row = m_TreeRows; row < m_Rows; ++row) look_beside_tree_for(row);

    m_HasTree.store(true, std::memory_order_release);

    return true;
}
