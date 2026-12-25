// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_bounds_tree.h>

#include <algorithm>

using namespace gdk::collisions;

namespace {
    using item = impl_bounds_tree::item;

    [[nodiscard]] floating_point_type area_of(const bounds &aBounds) {
        const auto size = aBounds.max - aBounds.min;
        return size.x * size.y + size.y * size.z + size.z * size.x;
    }

    /// \brief order aItems so that the first aCount lie to one side of the rest
    void part_after(const std::size_t aCount, std::span<item> aItems) {
        //! twice where a box's middle is, which orders boxes as well as the middle does
        const auto middle_of = [](const item &aItem) { return aItem.box.min + aItem.box.max; };

        auto low = middle_of(aItems[0]), high = low;

        for (const auto &each : aItems) {
            low = vector3_type::min(low, middle_of(each));
            high = vector3_type::max(high, middle_of(each));
        }

        const auto size = high - low;
        const std::size_t axis = size.x >= size.y && size.x >= size.z ? 0 : (size.y >= size.z ? 1 : 2);

        std::nth_element(aItems.begin(), aItems.begin() + static_cast<std::ptrdiff_t>(aCount), aItems.end(),
            [&](const item &aFirst, const item &aSecond) { return middle_of(aFirst)[axis] < middle_of(aSecond)[axis]; });
    }
}

void impl_bounds_tree::build(std::span<item> aItems) {
    m_Nodes.clear();
    m_Nodes.emplace_back();

    struct part final {
        std::span<item> items;
        std::size_t node;
    };

    std::vector<part> parts{{aItems, 0}};

    while (!parts.empty()) {
        const auto whole = parts.back();
        parts.pop_back();

        // A child holds as many rows as fill every lane below it, but for the last few: half empty nodes cost as much
        // to look in as full ones.
        std::size_t full = 1;
        while (full * WIDTH < whole.items.size()) full *= WIDTH;

        std::array<std::span<item>, WIDTH> shares{whole.items};

        // Rows of one node need no order among themselves.
        if (whole.items.size() <= WIDTH)
            for (std::size_t i = 0; i < whole.items.size(); ++i) shares[i] = whole.items.subspan(i, 1);
        else for (std::size_t count = 1; count < WIDTH; count *= 2)
            for (std::size_t i = 0; i < count; ++i) {
                const auto share = shares[i];
                if (share.size() <= full) continue;

                const auto half = ((share.size() + full - 1) / full + 1) / 2 * full;

                part_after(half, share);
                shares[i] = share.first(half);
                shares[count + i] = share.subspan(half);
            }

        for (std::size_t lane = 0; lane < WIDTH; ++lane) {
            const auto share = shares[lane];
            if (share.empty()) continue;

            if (share.size() == 1) m_Nodes[whole.node].children[lane] = share[0].row | ROW;
            else {
                m_Nodes[whole.node].children[lane] = static_cast<std::uint32_t>(m_Nodes.size());
                parts.push_back({share, m_Nodes.size()});
                m_Nodes.emplace_back();
            }
        }
    }
}

floating_point_type impl_bounds_tree::fit(std::span<const bounds_group> aGroups) {
    floating_point_type cost = 0;

    // A node comes before those below it.
    for (auto i = m_Nodes.size(); i-- > 0;) {
        auto &node = m_Nodes[i];

        for (std::size_t lane = 0; lane < WIDTH; ++lane) {
            const auto child = node.children[lane];

            if (child == NOTHING) continue;

            if (child & ROW) node.boxes.set(lane, aGroups[(child & ~ROW) / WIDTH].at((child & ~ROW) % WIDTH));
            else {
                const auto box = m_Nodes[child].boxes.all();
                node.boxes.set(lane, box);

                if (is_finite(box.min)) cost += area_of(box);
            }
        }
    }

    return cost;
}
