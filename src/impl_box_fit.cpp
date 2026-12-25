// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_box_fit.h>

#include <algorithm>
#include <bit>
#include <limits>
#include <utility>

using namespace gdk::collisions;

impl_cell_box::impl_cell_box(const impl_box_grid &aGrid, const vector3_type &aMin, const vector3_type &aMax)
: impl_cell_box() {
    for (std::size_t axis = 0; axis < 3; ++axis) {
        m_Side[axis] = static_cast<std::int16_t>(aGrid.below(axis, aMin[axis]) - MIDDLE);
        m_Side[axis + 3] = static_cast<std::int16_t>(MIDDLE - 1 - aGrid.above(axis, aMax[axis]));
    }
}

impl_box_fit::impl_box_fit(const impl_box_grid &aGrid, std::vector<item> aItems)
: m_Items(std::move(aItems))
, m_Aside(m_Items.size()) {
    // the sides of a cell differ by less than a hundred times, so none is lost beside the largest
    const auto size = aGrid.step / std::max({aGrid.step.x, aGrid.step.y, aGrid.step.z});

    for (std::size_t axis = 0; axis < 3; ++axis)
        m_Face[axis] = static_cast<std::uint64_t>(size[(axis + 1) % 3] * size[(axis + 2) % 3] * 65535.0f);
}

std::uint32_t impl_box_fit::levels_for(const std::uint32_t aCount) {
    return aCount == 0 ? 0 : static_cast<std::uint32_t>(std::bit_width((aCount - 1) / FOUR) + 1) / 2;
}

std::uint64_t impl_box_fit::area_of(const impl_cell_box &aBox) const {
    const auto side = [&](const std::size_t aAxis) {
        return static_cast<std::uint64_t>(aBox.high(aAxis) - aBox.low(aAxis));
    };

    return side(1) * side(2) * m_Face[0] + side(2) * side(0) * m_Face[1] + side(0) * side(1) * m_Face[2];
}

impl_box_fit::group impl_box_fit::group_of(const std::uint32_t aFirst, const std::uint32_t aCount) const {
    group out{aFirst, aCount, {}, 0};

    for (std::uint32_t i = 0; i < aCount; ++i) out.box.hold(m_Items[aFirst + i].box);

    out.area = area_of(out.box);

    return out;
}

std::size_t impl_box_fit::divide(const group &aGroup, const std::uint32_t aLevels, std::array<group, FOUR> &aOut) {
    // with no level to spare, only halving is sure to be done in time
    const auto halving = levels_for(aGroup.count) >= aLevels;

    aOut[0] = aGroup;
    std::size_t count = 1;

    while (count < FOUR) {
        auto next = count;

        for (std::size_t i = 0; i < count; ++i) {
            if (aOut[i].count <= FOUR) continue;

            if (next == count || (halving ? aOut[i].count > aOut[next].count : aOut[i].area > aOut[next].area)) next = i;
        }

        if (next == count) break;

        const auto whole = aOut[next];
        const auto first = halving ? whole.count / 2 : split(whole);

        aOut[next] = group_of(whole.first, first);
        aOut[count++] = group_of(whole.first + first, whole.count - first);
    }

    return count;
}

std::uint32_t impl_box_fit::split(const group &aGroup) {
    const auto from = m_Items.begin() + aGroup.first, to = from + aGroup.count;

    std::array<std::int32_t, 3> low, high;

    for (std::size_t axis = 0; axis < 3; ++axis) low[axis] = high[axis] = from->box.centre(axis);

    for (auto it = from; it != to; ++it)
        for (std::size_t axis = 0; axis < 3; ++axis) {
            low[axis] = std::min(low[axis], it->box.centre(axis));
            high[axis] = std::max(high[axis], it->box.centre(axis));
        }

    constexpr int SHIFT = 14;

    std::array<std::uint64_t, 3> scale;

    for (std::size_t axis = 0; axis < 3; ++axis)
        scale[axis] = (BINS << SHIFT) / static_cast<std::uint64_t>(high[axis] - low[axis] + 1);

    const auto bin_of = [&](const item &aItem, const std::size_t aAxis) {
        const auto along = static_cast<std::uint64_t>(aItem.box.centre(aAxis) - low[aAxis]);

        return static_cast<std::size_t>(along * scale[aAxis] >> SHIFT);
    };

    struct bin final {
        impl_cell_box box;
        std::uint32_t count = 0;
    };

    std::array<std::array<bin, BINS>, 3> bins;

    for (auto it = from; it != to; ++it)
        for (std::size_t axis = 0; axis < 3; ++axis) {
            auto &holder = bins[axis][bin_of(*it, axis)];

            holder.box.hold(it->box);
            ++holder.count;
        }

    // areas in 32 bits leave room to multiply by a count and add
    const auto spare = std::max(0, static_cast<int>(std::bit_width(aGroup.area)) - 32);

    const auto cost_of = [&](const bin &aPart) {
        return (area_of(aPart.box) >> spare) * ((std::uint64_t{aPart.count} + FOUR - 1) / FOUR);
    };

    auto least = std::numeric_limits<std::uint64_t>::max();
    std::size_t bestAxis = 0, lastBin = 0;
    std::uint32_t best = 0;

    for (std::size_t axis = 0; axis < 3; ++axis) {
        std::array<std::uint64_t, BINS> after;

        const auto add = [&](bin &aPart, const std::size_t aBin) {
            aPart.box.hold(bins[axis][aBin].box);
            aPart.count += bins[axis][aBin].count;
        };

        for (auto [i, rest] = std::pair(BINS, bin{}); i-- > 0;) {
            if (bins[axis][i].count == 0) continue;
            if (rest.count > 0) after[i] = cost_of(rest);

            add(rest, i);
        }

        bin before;

        for (std::size_t i = 0; i < BINS; ++i) {
            if (bins[axis][i].count == 0) continue;

            add(before, i);

            if (before.count == aGroup.count) break;

            if (const auto cost = cost_of(before) + after[i]; cost < least) {
                least = cost;
                bestAxis = axis;
                lastBin = i;
                best = before.count;
            }
        }
    }

    // every box has its middle in one place
    if (best == 0) return aGroup.count / 2;

    auto kept = from;
    auto aside = m_Aside.begin();

    for (auto it = from; it != to; ++it) {
        if (bin_of(*it, bestAxis) <= lastBin) *kept++ = *it;
        else *aside++ = *it;
    }

    std::copy(m_Aside.begin(), aside, kept);

    return best;
}
