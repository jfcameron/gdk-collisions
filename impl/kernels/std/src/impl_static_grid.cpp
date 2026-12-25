// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_static_grid.h>
#include <gdk/collisions/impl_thread_kept.h>

#include <jfc/hash.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

using namespace gdk::collisions;

namespace {
    constexpr floating_point_type CELL_LIMIT = 1 << 30;

    void erase_row(std::vector<std::uint32_t> &aRows, const std::uint32_t aRow) {
        if (const auto it = std::find(aRows.begin(), aRows.end(), aRow); it != aRows.end()) {
            *it = aRows.back();
            aRows.pop_back();
        }
    }
}

std::size_t broadphase_cell_hasher::operator()(const broadphase_cell_key &aKey) const noexcept {
    return static_cast<std::size_t>(jfc::hash::values(aKey.x, aKey.y, aKey.z));
}

broadphase_cell_key gdk::collisions::broadphase_cell_coord(const floating_point_type aCellSize,
    const vector3_type &aValue) {
    const auto cell = [aCellSize](const floating_point_type aComponent) {
        const auto at = aComponent / aCellSize;

        if (std::isnan(at)) return 0;

        // rounded down by hand, as std::floor is a call where the processor may not have an instruction for it
        const auto within = std::clamp(at, -CELL_LIMIT, CELL_LIMIT);
        const auto toZero = static_cast<int>(within);

        return toZero - (within < static_cast<floating_point_type>(toZero) ? 1 : 0);
    };

    return broadphase_cell_key{cell(aValue.x), cell(aValue.y), cell(aValue.z)};
}

bool gdk::collisions::bounds_are_finite(const bounds &aBounds) {
    return std::isfinite(aBounds.min.x) && std::isfinite(aBounds.min.y) && std::isfinite(aBounds.min.z)
        && std::isfinite(aBounds.max.x) && std::isfinite(aBounds.max.y) && std::isfinite(aBounds.max.z);
}

bool gdk::collisions::bounds_overlap(const bounds &aFirst, const bounds &aSecond) {
    return aFirst.min.x <= aSecond.max.x && aSecond.min.x <= aFirst.max.x
        && aFirst.min.y <= aSecond.max.y && aSecond.min.y <= aFirst.max.y
        && aFirst.min.z <= aSecond.max.z && aSecond.min.z <= aFirst.max.z;
}

std::uint64_t gdk::collisions::broadphase_cell_span(const broadphase_cell_key &aMin, const broadphase_cell_key &aMax) {
    const auto extent = [](const int aLow, const int aHigh) {
        return aHigh < aLow ? std::uint64_t{0} : static_cast<std::uint64_t>(static_cast<std::int64_t>(aHigh) - aLow + 1);
    };

    constexpr auto MOST = std::numeric_limits<std::uint64_t>::max();

    const auto x = extent(aMin.x, aMax.x), y = extent(aMin.y, aMax.y), z = extent(aMin.z, aMax.z);

    // x * y cannot overflow, being at most 2^62 or so.
    return z != 0 && x * y > MOST / z ? MOST : x * y * z;
}

impl_static_grid::impl_static_grid(const std_kernels_policy &aPolicy)
: m_CellSize(aPolicy.BROAD_PHASE_CELL_SIZE)
, m_MaxCellsPerBody(aPolicy.BROAD_PHASE_MAX_CELLS_PER_BODY)
{}

void impl_static_grid::insert(const std::uint32_t aRow, const bounds &aBounds) {
    if (aRow >= m_Placements.size()) m_Placements.resize(static_cast<std::size_t>(aRow) + 1);

    auto &placement = m_Placements[aRow];

    if (placement.present) remove(aRow);

    placement.extent = aBounds;
    placement.present = true;

    if (bounds_are_finite(aBounds)) {
        placement.min = cell_coord(aBounds.min);
        placement.max = cell_coord(aBounds.max);
        placement.unbinned = broadphase_cell_span(placement.min, placement.max) > m_MaxCellsPerBody;
    }
    else placement.unbinned = true;

    if (placement.unbinned) {
        placement.at = static_cast<std::uint32_t>(m_Unbinned.size());
        m_Unbinned.push_back(aRow);
        return;
    }

    for (int z = placement.min.z; z <= placement.max.z; ++z)
    for (int y = placement.min.y; y <= placement.max.y; ++y)
    for (int x = placement.min.x; x <= placement.max.x; ++x)
        m_Cells[cell_key{x, y, z}].push_back(aRow);
}

void impl_static_grid::remove(const std::uint32_t aRow) {
    if (aRow >= m_Placements.size() || !m_Placements[aRow].present) return;

    auto &placement = m_Placements[aRow];
    placement.present = false;

    if (placement.unbinned) {
        m_Unbinned[placement.at] = m_Unbinned.back();
        m_Placements[m_Unbinned.back()].at = placement.at;
        m_Unbinned.pop_back();
        return;
    }

    for (int z = placement.min.z; z <= placement.max.z; ++z)
    for (int y = placement.min.y; y <= placement.max.y; ++y)
    for (int x = placement.min.x; x <= placement.max.x; ++x)
        if (const auto it = m_Cells.find(cell_key{x, y, z}); it != m_Cells.end()) {
            erase_row(it->second, aRow);

            if (it->second.empty()) m_Cells.erase(it);
        }
}

impl_static_grid::reach impl_static_grid::reach_of(const bounds &aBounds) const {
    if (!bounds_are_finite(aBounds)) return reach{aBounds};

    return reach{aBounds, cell_coord(aBounds.min), cell_coord(aBounds.max), true};
}

bounds impl_static_grid::cells_of(const reach &aReach) const {
    const auto low_side = [this](const int aCell) {
        return aCell <= -CELL_LIMIT ? -std::numeric_limits<floating_point_type>::infinity()
            : static_cast<floating_point_type>(aCell) * m_CellSize;
    };

    const auto high_side = [this](const int aCell) {
        return aCell >= CELL_LIMIT ? std::numeric_limits<floating_point_type>::infinity()
            : static_cast<floating_point_type>(aCell + 1) * m_CellSize;
    };

    const auto &[extent, min, max, finite] = aReach;

    if (!finite) return extent;

    return bounds{{low_side(min.x), low_side(min.y), low_side(min.z)},
        {high_side(max.x), high_side(max.y), high_side(max.z)}};
}

bool impl_static_grid::surely_visits_along_ray(const std::uint32_t aRow, const vector3_type &aOrigin,
    const vector3_type &aDirection, const floating_point_type aMaxDistance, const floating_point_type aDistance) const {
    const auto &placement = m_Placements[aRow];
    if (placement.unbinned) return true;

    const auto tip = aOrigin + aDirection * aMaxDistance;
    const auto within = reach_of(bounds{vector3_type::min(aOrigin, tip), vector3_type::max(aOrigin, tip)});
    if (!within.finite) return false;

    const auto steps = steps_between(within.min, within.max);
    if (steps > m_Cells.size()) return shares_cells(placement, within);

    // Each step of the walk adds an error to where it finds the next cell. Well inside the row's cells, none matters.
    const auto comes_to = [&](const vector3_type &aAt) {
        const auto scale = std::max({std::abs(aOrigin.x), std::abs(aOrigin.y), std::abs(aOrigin.z), std::abs(aAt.x),
            std::abs(aAt.y), std::abs(aAt.z)}) + m_CellSize;
        const auto error = 4 * std::numeric_limits<floating_point_type>::epsilon()
            * static_cast<floating_point_type>(steps + 8) * scale;

        const auto inside = [&](const floating_point_type aSide, const int aMin, const int aMax) {
            return aSide - error > static_cast<floating_point_type>(aMin) * m_CellSize
                && aSide + error < (static_cast<floating_point_type>(aMax) + 1) * m_CellSize;
        };

        return inside(aAt.x, placement.min.x, placement.max.x) && inside(aAt.y, placement.min.y, placement.max.y)
            && inside(aAt.z, placement.min.z, placement.max.z);
    };

    // the edge of a cell is where many floors and walls are, and then the ray is inside on its way there
    return comes_to(aOrigin + aDirection * aDistance) || comes_to(aOrigin + aDirection * (aDistance / 2))
        || comes_to(aOrigin);
}

void impl_static_grid::order_as_visited(const reach &aReach, std::vector<std::uint32_t> &aRows) const {
    const auto binned = std::partition(aRows.begin(), aRows.end(),
        [&](const std::uint32_t aRow) { return m_Placements[aRow].unbinned; });

    std::sort(aRows.begin(), binned, [&](const std::uint32_t aFirst, const std::uint32_t aSecond) {
        return m_Placements[aFirst].at < m_Placements[aSecond].at;
    });

    if (aRows.end() - binned < 2) return;

    if (broadphase_cell_span(aReach.min, aReach.max) > m_Cells.size()) {
        thread_local impl_thread_kept<impl_row_set> keptSeen;
        auto &seen = keptSeen.get();
        seen.clear();

        auto next = binned;

        visit_overlapping(aReach.extent, seen, [&](const std::uint32_t aRow) {
            if (const auto it = std::find(next, aRows.end(), aRow); it != aRows.end()) std::iter_swap(next++, it);

            return next == aRows.end();
        });

        return;
    }

    const auto first_cell_of = [&](const std::uint32_t aRow) {
        const auto &from = m_Placements[aRow].min;

        return cell_key{std::max(from.x, aReach.min.x), std::max(from.y, aReach.min.y), std::max(from.z, aReach.min.z)};
    };

    std::sort(binned, aRows.end(), [&](const std::uint32_t aFirst, const std::uint32_t aSecond) {
        const auto first = first_cell_of(aFirst), second = first_cell_of(aSecond);

        if (first.z != second.z) return first.z < second.z;
        if (first.y != second.y) return first.y < second.y;
        if (first.x != second.x) return first.x < second.x;
        if (aFirst == aSecond) return false;

        const auto &rows = m_Cells.find(first)->second;

        return *std::find_if(rows.begin(), rows.end(),
            [&](const std::uint32_t aRow) { return aRow == aFirst || aRow == aSecond; }) == aFirst;
    });
}
