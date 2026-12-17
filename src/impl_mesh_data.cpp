// © Joseph Cameron - MIT License

#include <gdk/collisions/exception.h>
#include <gdk/collisions/mesh_data.h>
#include <gdk/collisions/impl_mesh_data.h>
#include <gdk/collisions/impl_triangle_normal.h>

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>
#include <span>

using namespace gdk::collisions;

namespace {
    constexpr std::uint32_t TRIANGLES_PER_LEAF = 4;

    [[nodiscard]] bool overlaps(const impl_mesh_data::bounds &aA, const impl_mesh_data::bounds &aB) {
        return aA.min.x <= aB.max.x && aA.max.x >= aB.min.x
            && aA.min.y <= aB.max.y && aA.max.y >= aB.min.y
            && aA.min.z <= aB.max.z && aA.max.z >= aB.min.z;
    }
}

mesh_data_ptr_type impl_mesh_data::make(std::vector<vector3_type> aVertices,
    std::vector<std::uint32_t> aIndices, const floating_point_type aCoplanarTolerance) {
    if (aIndices.size() % 3 != 0)
        throw exception("gdk::collision: mesh index count is not a multiple of three");

    if (aIndices.size() / 3 > std::numeric_limits<std::uint32_t>::max())
        throw exception("gdk::collision: mesh has more triangles than a 32 bit index can name");

    for (const auto index : aIndices)
        if (index >= aVertices.size())
            throw exception("gdk::collision: mesh index is out of range of its vertices");

    for (const auto &vertex : aVertices)
        if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) || !std::isfinite(vertex.z))
            throw exception("gdk::collision: mesh vertex is not a finite number");

    return mesh_data_ptr_type(new impl_mesh_data(std::move(aVertices), std::move(aIndices),
        aCoplanarTolerance));
}

impl_mesh_data::impl_mesh_data(std::vector<vector3_type> aVertices,
    std::vector<std::uint32_t> aIndices, const floating_point_type aCoplanarTolerance)
: m_Vertices(std::move(aVertices))
, m_Indices(std::move(aIndices))
{
    const auto count = static_cast<std::uint32_t>(triangle_count());
    if (count == 0) return;

    m_Order.resize(count);
    std::iota(m_Order.begin(), m_Order.end(), 0u);

    std::vector<vector3_type> centroids(count);
    std::vector<bounds> boxes(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        vector3_type a, b, c;
        triangle(i, a, b, c);
        centroids[i] = (a + b + c) / 3.0f;
        boxes[i] = bounds{vector3_type::min(a, vector3_type::min(b, c)), vector3_type::max(a, vector3_type::max(b, c))};
    }

    m_Nodes.reserve(2 * count);
    build(0, count, boxes, centroids);

    flag_internal_edges(aCoplanarTolerance);
}

void impl_mesh_data::flag_internal_edges(const floating_point_type aCoplanarTolerance) {
    const auto count = static_cast<std::uint32_t>(triangle_count());
    m_InternalEdges.assign(count, 0);

    const auto bits = [](const floating_point_type aValue) -> std::uint64_t {
        return std::bit_cast<std::uint32_t>(aValue == 0 ? floating_point_type{0} : aValue);
    };

    std::size_t slots = 16;
    while (slots < m_Vertices.size() * 2) slots <<= 1;

    std::vector<std::uint32_t> table(slots, 0);
    std::vector<std::uint32_t> canonical(m_Vertices.size());

    for (std::uint32_t v = 0; v < m_Vertices.size(); ++v) {
        constexpr std::uint64_t HASH_FINALIZER_MULTIPLIER = 0xFF51AFD7ED558CCDull;
        constexpr std::uint64_t HASH_X_MULTIPLIER = 0x9E3779B97F4A7C15ull;
        constexpr std::uint64_t HASH_Y_MULTIPLIER = 0xC2B2AE3D27D4EB4Full;
        constexpr std::uint64_t HASH_Z_MULTIPLIER = 0x165667B19E3779F9ull;

        const auto &here = m_Vertices[v];
        auto hash = bits(here.x) * HASH_X_MULTIPLIER 
            + bits(here.y) * HASH_Y_MULTIPLIER 
            + bits(here.z) * HASH_Z_MULTIPLIER;
        hash ^= hash >> 33;
        hash *= HASH_FINALIZER_MULTIPLIER;
        hash ^= hash >> 33;

        for (auto at = static_cast<std::size_t>(hash) & (slots - 1);; at = (at + 1) & (slots - 1)) {
            if (table[at] == 0) {
                table[at] = v + 1;
                canonical[v] = v;
                break;
            }

            const auto other = table[at] - 1;
            const auto &there = m_Vertices[other];

            if (there.x == here.x && there.y == here.y && there.z == here.z) {
                canonical[v] = other;
                break;
            }
        }
    }

    struct side final {
        std::uint64_t key;
        std::uint32_t triangle;
        std::uint32_t edge;
    };

    std::vector<side> sides;
    sides.reserve(static_cast<std::size_t>(count) * 3);

    for (std::uint32_t t = 0; t < count; ++t) {
        const auto base = static_cast<std::size_t>(t) * 3;

        for (std::uint32_t e = 0; e < 3; ++e) {
            const auto first = canonical[m_Indices[base + e]];
            const auto second = canonical[m_Indices[base + (e + 1) % 3]];
            sides.push_back({(std::uint64_t{std::min(first, second)} << 32) | std::max(first, second), t, e});
        }
    }

    std::sort(sides.begin(), sides.end(), [](const side &aLeft, const side &aRight) { return aLeft.key < aRight.key; });

    std::vector<vector3_type> normals(count);
    for (std::uint32_t t = 0; t < count; ++t) {
        vector3_type a, b, c;
        triangle(t, a, b, c);
        normals[t] = impl_triangle_normal(a, b, c);
    }

    for (std::size_t first = 0; first < sides.size();) {
        auto last = first + 1;
        while (last < sides.size() && sides[last].key == sides[first].key) ++last;

        if (last - first == 2) {
            const auto &one = sides[first];
            const auto &other = sides[first + 1];

            if (normals[one.triangle].dot_product(normals[other.triangle]) >= 1.0f - aCoplanarTolerance) {
                m_InternalEdges[one.triangle] |= static_cast<std::uint8_t>(1u << one.edge);
                m_InternalEdges[other.triangle] |= static_cast<std::uint8_t>(1u << other.edge);
            }
        }

        first = last;
    }
}

std::uint8_t impl_mesh_data::internal_edges(const std::uint32_t aTriangle) const {
    return m_InternalEdges[aTriangle];
}

std::size_t impl_mesh_data::triangle_count() const {
    return m_Indices.size() / 3;
}

void impl_mesh_data::triangle(const std::uint32_t aTriangle, vector3_type &aA,
    vector3_type &aB, vector3_type &aC) const {
    const auto base = static_cast<std::size_t>(aTriangle) * 3;
    aA = m_Vertices[m_Indices[base + 0]];
    aB = m_Vertices[m_Indices[base + 1]];
    aC = m_Vertices[m_Indices[base + 2]];
}

mesh_triangle impl_mesh_data::triangle(const std::size_t aTriangle) const {
    mesh_triangle out;
    triangle(static_cast<std::uint32_t>(aTriangle), out.a, out.b, out.c);
    return out;
}

impl_mesh_data::bounds impl_mesh_data::bounds_of(const std::uint32_t aTriangle) const {
    vector3_type a, b, c;
    triangle(aTriangle, a, b, c);
    return bounds{
        vector3_type::min(a, vector3_type::min(b, c)),
        vector3_type::max(a, vector3_type::max(b, c))};
}

const impl_mesh_data::bounds &impl_mesh_data::root_bounds() const {
    static const bounds empty{
        vector3_type{std::numeric_limits<floating_point_type>::infinity(),
            std::numeric_limits<floating_point_type>::infinity(),
            std::numeric_limits<floating_point_type>::infinity()},
        vector3_type{-std::numeric_limits<floating_point_type>::infinity(),
            -std::numeric_limits<floating_point_type>::infinity(),
            -std::numeric_limits<floating_point_type>::infinity()}};

    return m_Nodes.empty() ? empty : m_Nodes.front().box;
}

std::uint32_t impl_mesh_data::build(const std::uint32_t aFirst, const std::uint32_t aCount,
    std::span<const bounds> aBoxes, std::span<const vector3_type> aCentroids) {
    const auto self = static_cast<std::uint32_t>(m_Nodes.size());
    m_Nodes.push_back(node{});

    auto box = aBoxes[m_Order[aFirst]];
    for (std::uint32_t i = 1; i < aCount; ++i) {
        const auto &b = aBoxes[m_Order[aFirst + i]];
        box.min = vector3_type::min(box.min, b.min);
        box.max = vector3_type::max(box.max, b.max);
    }
    m_Nodes[self].box = box;

    if (aCount <= TRIANGLES_PER_LEAF) {
        std::sort(m_Order.begin() + aFirst, m_Order.begin() + aFirst + aCount);

        m_Nodes[self].first = aFirst;
        m_Nodes[self].count = aCount;
        return self;
    }

    const auto extent = box.max - box.min;
    const int axis = extent.x > extent.y
        ? (extent.x > extent.z ? 0 : 2)
        : (extent.y > extent.z ? 1 : 2);

    const auto begin = m_Order.begin() + aFirst;
    const auto middle = begin + aCount / 2;

    const auto split = [&](const auto aComponent) {
        std::nth_element(begin, middle, begin + aCount,
            [&](const std::uint32_t aLeft, const std::uint32_t aRight) {
                const auto left = aComponent(aCentroids[aLeft]);
                const auto right = aComponent(aCentroids[aRight]);
                return left != right ? left < right : aLeft < aRight;
            });
    };

    if (axis == 0) split([](const vector3_type &aVector) { return aVector.x; });
    else if (axis == 1) split([](const vector3_type &aVector) { return aVector.y; });
    else split([](const vector3_type &aVector) { return aVector.z; });

    const auto half = aCount / 2;
    build(aFirst, half, aBoxes, aCentroids);
    m_Nodes[self].right = build(aFirst + half, aCount - half, aBoxes, aCentroids);
    return self;
}

void impl_mesh_data::query(const bounds &aQuery, std::vector<std::uint32_t> &aOut) const {
    if (m_Nodes.empty()) return;

    constexpr std::size_t MAX_DEPTH = 64;
    std::uint32_t stack[MAX_DEPTH];
    std::size_t depth = 0;

    stack[depth++] = 0;

    while (depth > 0) {
        const auto index = stack[--depth];

        const auto &current = m_Nodes[index];
        if (!overlaps(current.box, aQuery)) continue;

        if (current.count > 0) {
            for (std::uint32_t i = 0; i < current.count; ++i) {
                const auto triangle = m_Order[current.first + i];

                vector3_type a;
                vector3_type b;
                vector3_type c;
                this->triangle(triangle, a, b, c);

                bounds box;
                box.min = vector3_type::min(a, vector3_type::min(b, c));
                box.max = vector3_type::max(a, vector3_type::max(b, c));

                if (overlaps(box, aQuery)) aOut.push_back(triangle);
            }

            continue;
        }

        stack[depth++] = current.right;
        stack[depth++] = index + 1;
    }
}

void impl_mesh_data::all(std::vector<std::uint32_t> &aOut) const {
    aOut.insert(aOut.end(), m_Order.begin(), m_Order.end());
}

void impl_mesh_data::query_below(const vector3_type &aPoint, const vector3_type &aNormal,
    const floating_point_type aReach, std::vector<std::uint32_t> &aOut) const {
    if (m_Nodes.empty()) return;

    const auto lowest = [&](const bounds &aBox) {
        const vector3_type support{aNormal.x > 0 ? aBox.min.x : aBox.max.x, aNormal.y > 0 ? aBox.min.y : aBox.max.y,
            aNormal.z > 0 ? aBox.min.z : aBox.max.z};

        return (support - aPoint).dot_product(aNormal);
    };

    constexpr std::size_t MAX_DEPTH = 64;
    std::uint32_t stack[MAX_DEPTH];
    std::size_t depth = 0;

    stack[depth++] = 0;

    while (depth > 0) {
        const auto index = stack[--depth];

        const auto &current = m_Nodes[index];
        if (lowest(current.box) > aReach) continue;

        if (current.count > 0) {
            for (std::uint32_t i = 0; i < current.count; ++i) {
                const auto triangle = m_Order[current.first + i];

                if (lowest(bounds_of(triangle)) <= aReach) aOut.push_back(triangle);
            }

            continue;
        }

        stack[depth++] = current.right;
        stack[depth++] = index + 1;
    }
}

mesh_data_ptr_type gdk::collisions::make_mesh_data(std::vector<vector3_type> aVertices,
    std::vector<std::uint32_t> aIndices, const floating_point_type aCoplanarTolerance) {
    return impl_mesh_data::make(std::move(aVertices), std::move(aIndices), aCoplanarTolerance);
}
