// © Joseph Cameron - MIT License

#include <gdk/collisions/exception.h>
#include <gdk/collisions/heightfield_data.h>
#include <gdk/collisions/impl_heightfield_data.h>
#include <gdk/collisions/impl_triangle_normal.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

using namespace gdk::collisions;

namespace {
    /// \brief the two triangles of a cell, as offsets from its low corner.
    struct cell_corner final { std::size_t column; std::size_t row; };

    constexpr cell_corner FIRST_TRIANGLE[3] = {{0, 0}, {1, 0}, {1, 1}};
    constexpr cell_corner SECOND_TRIANGLE[3] = {{0, 0}, {1, 1}, {0, 1}};
}

heightfield_data_ptr_type impl_heightfield_data::make(const std::size_t aColumns, const std::size_t aRows,
    std::vector<floating_point_type> aHeights, const vector2_type &aCellSize,
    const floating_point_type aCoplanarTolerance) {
    if (aColumns < 2 || aRows < 2)
        throw exception("gdk::collision: a heightfield needs at least two samples on each axis");

    if (aRows > std::numeric_limits<std::size_t>::max() / aColumns || aHeights.size() != aColumns * aRows)
        throw exception("gdk::collision: heightfield sample count does not match its dimensions");

    if ((aColumns - 1) * (aRows - 1) > std::numeric_limits<std::uint32_t>::max() / 2)
        throw exception("gdk::collision: heightfield has more triangles than a 32 bit index can name");

    for (const auto height : aHeights)
        if (!std::isfinite(height)) throw exception("gdk::collision: heightfield sample is not a finite number");

    if (!(aCellSize.x > 0) || !(aCellSize.y > 0) || !std::isfinite(aCellSize.x) || !std::isfinite(aCellSize.y))
        throw exception("gdk::collision: heightfield cell size must be positive on both axes");

    return heightfield_data_ptr_type(new impl_heightfield_data(aColumns, aRows, std::move(aHeights),
        aCellSize, aCoplanarTolerance));
}

impl_heightfield_data::impl_heightfield_data(const std::size_t aColumns, const std::size_t aRows,
    std::vector<floating_point_type> aHeights, const vector2_type &aCellSize,
    const floating_point_type aCoplanarTolerance)
: m_Columns(aColumns)
, m_Rows(aRows)
, m_CellSize(aCellSize)
, m_Heights(std::move(aHeights))
{
    m_Origin = vector3_type{
        -0.5f * (aColumns - 1) * aCellSize.x, 0, -0.5f * (aRows - 1) * aCellSize.y};

    const auto extremes = std::minmax_element(m_Heights.begin(), m_Heights.end());

    m_Bounds.min = vector3_type{m_Origin.x, *extremes.first, m_Origin.z};
    m_Bounds.max = vector3_type{-m_Origin.x, *extremes.second, -m_Origin.z};

    measure_heights();
    flag_internal_edges(aCoplanarTolerance);
}

std::size_t impl_heightfield_data::columns() const { return m_Columns; }
std::size_t impl_heightfield_data::rows() const { return m_Rows; }

floating_point_type impl_heightfield_data::height(const std::size_t aColumn,
    const std::size_t aRow) const {
    return m_Heights[aRow * m_Columns + aColumn];
}

vector2_type impl_heightfield_data::cell_size() const { return m_CellSize; }

std::size_t impl_heightfield_data::triangle_count() const {
    return (m_Columns - 1) * (m_Rows - 1) * 2;
}

vector3_type impl_heightfield_data::corner(const std::size_t aColumn, const std::size_t aRow) const {
    return vector3_type{
        m_Origin.x + aColumn * m_CellSize.x,
        height(aColumn, aRow),
        m_Origin.z + aRow * m_CellSize.y};
}

void impl_heightfield_data::triangle(const std::uint32_t aTriangle, vector3_type &aA,
    vector3_type &aB, vector3_type &aC) const {
    const auto cell = aTriangle / 2;
    const auto column = cell % (m_Columns - 1);
    const auto row = cell / (m_Columns - 1);

    const auto *pOffsets = (aTriangle & 1) ? SECOND_TRIANGLE : FIRST_TRIANGLE;

    aA = corner(column + pOffsets[0].column, row + pOffsets[0].row);
    aB = corner(column + pOffsets[1].column, row + pOffsets[1].row);
    aC = corner(column + pOffsets[2].column, row + pOffsets[2].row);
}

const impl_heightfield_data::bounds &impl_heightfield_data::root_bounds() const {
    return m_Bounds;
}

std::uint8_t impl_heightfield_data::internal_edges(const std::uint32_t aTriangle) const {
    return m_InternalEdges[aTriangle];
}

void impl_heightfield_data::measure_heights() {
    m_Grid = impl_box_grid(m_Bounds.min, m_Bounds.max);

    m_Grid.step.x = m_CellSize.x;
    m_Grid.step.z = m_CellSize.y;
    m_Grid.scale.x = 1 / m_CellSize.x;
    m_Grid.scale.z = 1 / m_CellSize.y;

    const auto patches = [](const std::size_t aSamples) { return static_cast<std::uint32_t>((aSamples - 2) / PATCH + 1); };

    std::size_t count = 0;

    for (auto columns = patches(m_Columns), rows = patches(m_Rows); columns > 1 || rows > 1;) {
        columns = (columns + 1) / 2;
        rows = (rows + 1) / 2;

        m_Levels.push_back({count, columns, rows});
        count += std::size_t{columns} * rows;
    }

    quarters nowhere;

    std::fill_n(nowhere.low, impl_lanes::COUNT, std::numeric_limits<std::uint16_t>::max());
    std::fill_n(nowhere.high, impl_lanes::COUNT, std::uint16_t{0});

    m_Quarters.assign(count, nowhere);

    const auto keep = [this](const std::size_t aLevel, const std::size_t aColumn, const std::size_t aRow,
        const std::uint16_t aLow, const std::uint16_t aHigh) {
        auto &holder = m_Quarters[m_Levels[aLevel].first + aRow / 2 * m_Levels[aLevel].columns + aColumn / 2];

        holder.low[aRow % 2 * 2 + aColumn % 2] = aLow;
        holder.high[aRow % 2 * 2 + aColumn % 2] = aHigh;
    };

    floating_point_type steepest = 0;

    for (std::size_t row = 0; row < patches(m_Rows); ++row)
        for (std::size_t column = 0; column < patches(m_Columns); ++column) {
            auto low = std::numeric_limits<floating_point_type>::infinity(), high = -low;

            for (auto z = row * PATCH; z <= std::min((row + 1) * PATCH, m_Rows - 1); ++z)
                for (auto x = column * PATCH; x <= std::min((column + 1) * PATCH, m_Columns - 1); ++x) {
                    low = std::min(low, height(x, z));
                    high = std::max(high, height(x, z));
                }

            steepest = std::max(steepest, high - low);

            if (!m_Levels.empty()) keep(0, column, row, m_Grid.below(1, low), m_Grid.above(1, high));
        }

    m_LargestTriangle = {m_CellSize.x, steepest, m_CellSize.y};

    for (std::size_t from = 0; from + 1 < m_Levels.size(); ++from)
        for (std::size_t row = 0; row < m_Levels[from].rows; ++row)
            for (std::size_t column = 0; column < m_Levels[from].columns; ++column) {
                const auto &below = m_Quarters[m_Levels[from].first + row * m_Levels[from].columns + column];

                keep(from + 1, column, row, *std::min_element(std::begin(below.low), std::end(below.low)),
                    *std::max_element(std::begin(below.high), std::end(below.high)));
            }
}

impl_heightfield_data::block impl_heightfield_data::block_at(const std::uint32_t aColumn, const std::uint32_t aRow) const {
    const bool alone = aColumn + 2 == m_Columns;
    const std::size_t next = alone ? 0 : 1;

    const auto *const pNear = &m_Heights[aRow * m_Columns + aColumn], *const pFar = pNear + m_Columns;

    const auto x = [&](const std::size_t aOffset) { return m_Origin.x + (aColumn + aOffset) * m_CellSize.x; };

    const auto x0 = x(0), x1 = x(1), x2 = x(1 + next), xn = x(next);
    const auto z0 = m_Origin.z + aRow * m_CellSize.y, z1 = m_Origin.z + (std::size_t{aRow} + 1) * m_CellSize.y;

    const auto first = static_cast<std::uint32_t>((aRow * (m_Columns - 1) + aColumn) * 2);
    const auto skip = static_cast<std::uint32_t>(next * 2);

    return {
        {
            {{x0, x0, xn, xn}, {pNear[0], pNear[0], pNear[next], pNear[next]}, {z0, z0, z0, z0}},
            {{x1, x1, x2, x2}, {pNear[1], pFar[1], pNear[1 + next], pFar[1 + next]}, {z0, z1, z0, z1}},
            {{x1, x0, x2, xn}, {pFar[1], pFar[0], pFar[1 + next], pFar[next]}, {z1, z1, z1, z1}},
        },
        m_LargestTriangle.x + m_LargestTriangle.y + m_LargestTriangle.z,
        alone ? 2u : 4u,
        {first, first + 1, first + skip, first + skip + 1},
    };
}

void impl_heightfield_data::flag_internal_edges(const floating_point_type aCoplanarTolerance) {
    const auto count = static_cast<std::uint32_t>(triangle_count());
    m_InternalEdges.assign(count, 0);

    const auto normal_of = [this](const std::uint32_t aTriangle) {
        vector3_type a, b, c;
        triangle(aTriangle, a, b, c);
        return impl_triangle_normal(a, b, c);
    };

    const auto cellsPerRow = m_Columns - 1;
    const auto cellRows = m_Rows - 1;

    for (std::uint32_t t = 0; t < count; ++t) {
        const auto cell = t / 2;
        const auto column = cell % cellsPerRow;
        const auto row = cell / cellsPerRow;
        const auto normal = normal_of(t);

        std::int64_t neighbours[3];

        if ((t & 1) == 0) {
            neighbours[0] = row > 0 ? static_cast<std::int64_t>(((row - 1) * cellsPerRow + column) * 2 + 1) : -1;
            neighbours[1] = column + 1 < cellsPerRow
                ? static_cast<std::int64_t>((row * cellsPerRow + column + 1) * 2 + 1) : -1;
            neighbours[2] = static_cast<std::int64_t>(t + 1);
        }
        else {
            neighbours[0] = static_cast<std::int64_t>(t - 1);
            neighbours[1] = row + 1 < cellRows
                ? static_cast<std::int64_t>(((row + 1) * cellsPerRow + column) * 2) : -1;
            neighbours[2] = column > 0
                ? static_cast<std::int64_t>((row * cellsPerRow + column - 1) * 2) : -1;
        }

        for (int e = 0; e < 3; ++e) {
            if (neighbours[e] < 0) continue;

            if (normal.dot_product(normal_of(static_cast<std::uint32_t>(neighbours[e])))
                >= 1.0f - aCoplanarTolerance)
                m_InternalEdges[t] |= static_cast<std::uint8_t>(1u << e);
        }
    }
}

impl_heightfield_data::region impl_heightfield_data::region_under(const bounds &aQuery) const {
    if (aQuery.max.x < m_Bounds.min.x || aQuery.min.x > m_Bounds.max.x
        || aQuery.max.z < m_Bounds.min.z || aQuery.min.z > m_Bounds.max.z) return {};

    const auto to_cell = [](const floating_point_type aCoordinate,
        const floating_point_type aOrigin, const floating_point_type aSize,
        const std::size_t aLimit) {
        const auto index = static_cast<std::int64_t>(std::floor((aCoordinate - aOrigin) / aSize));
        return static_cast<std::uint32_t>(std::min<std::int64_t>(std::max<std::int64_t>(index, 0),
            static_cast<std::int64_t>(aLimit) - 1));
    };

    return {to_cell(aQuery.min.x, m_Origin.x, m_CellSize.x, m_Columns - 1),
        to_cell(aQuery.max.x, m_Origin.x, m_CellSize.x, m_Columns - 1),
        to_cell(aQuery.min.z, m_Origin.z, m_CellSize.y, m_Rows - 1),
        to_cell(aQuery.max.z, m_Origin.z, m_CellSize.y, m_Rows - 1)};
}

void impl_heightfield_data::query(const bounds &aQuery, std::vector<std::uint32_t> &aOut) const {
    const auto cellsPerRow = m_Columns - 1;
    const auto reached = region_under(aQuery);

    if (reached.empty()) return;

    for (std::size_t row = reached.first_row; row <= reached.last_row; ++row)
        for (std::size_t column = reached.first_column; column <= reached.last_column; ++column) {
            const auto cell = static_cast<std::uint32_t>(row * cellsPerRow + column);
            aOut.push_back(cell * 2);
            aOut.push_back(cell * 2 + 1);
        }
}

void impl_heightfield_data::all(std::vector<std::uint32_t> &aOut) const {
    const auto count = static_cast<std::uint32_t>(triangle_count());
    for (std::uint32_t t = 0; t < count; ++t) aOut.push_back(t);
}

void impl_heightfield_data::query_below(const vector3_type &aPoint, const vector3_type &aNormal,
    const floating_point_type aReach, std::vector<std::uint32_t> &aOut) const {
    const auto count = static_cast<std::uint32_t>(triangle_count());

    for (std::uint32_t t = 0; t < count; ++t) {
        vector3_type a, b, c;
        triangle(t, a, b, c);

        if (std::min({(a - aPoint).dot_product(aNormal), (b - aPoint).dot_product(aNormal),
            (c - aPoint).dot_product(aNormal)}) <= aReach) aOut.push_back(t);
    }
}

heightfield_data_ptr_type gdk::collisions::make_heightfield_data(const std::size_t aColumns, const std::size_t aRows,
    std::vector<floating_point_type> aHeights, const vector2_type &aCellSize, const floating_point_type aCoplanarTolerance) {
    return impl_heightfield_data::make(aColumns, aRows, std::move(aHeights), aCellSize, aCoplanarTolerance);
}
