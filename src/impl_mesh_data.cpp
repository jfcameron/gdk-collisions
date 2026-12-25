// © Joseph Cameron - MIT License

#include <gdk/collisions/exception.h>
#include <gdk/collisions/mesh_data.h>
#include <gdk/collisions/impl_box_fit.h>
#include <gdk/collisions/impl_mesh_data.h>
#include <gdk/collisions/impl_triangle_normal.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <limits>
#include <utility>
#include <span>

using namespace gdk::collisions;

namespace {
    [[nodiscard]] impl_mesh_data::bounds bounds_around(const vector3_type &aA, const vector3_type &aB,
        const vector3_type &aC) {
        return {vector3_type::min(aA, vector3_type::min(aB, aC)), vector3_type::max(aA, vector3_type::max(aB, aC))};
    }
}

/// \brief halves the triangles by their centroids along the longest axis until four are left. Two halvings make one
/// node of four children, each child's triangles coming before the next child's in the mesh's order.
class impl_mesh_data::builder final {
public:
    builder(impl_mesh_data &aMesh, std::span<const vector3_type> aVertices, std::span<const std::uint32_t> aIndices,
        const mesh_tuning aTuning)
    : m_Mesh(aMesh)
    , m_Vertices(aVertices)
    , m_Indices(aIndices) {
        const auto count = static_cast<std::uint32_t>(aIndices.size() / 3);

        m_Entries.resize(count);
        m_Boxes.resize(count);

        for (std::uint32_t i = 0; i < count; ++i) {
            const auto a = corner(i, 0), b = corner(i, 1), c = corner(i, 2);

            m_Entries[i] = {(a + b + c) / 3.0f, i};
            m_Boxes[i] = bounds_around(a, b, c);
        }

        const auto root = range_of(0, count);

        m_Mesh.m_Bounds = root.box;
        m_Mesh.m_Grid = impl_box_grid(root.box.min, root.box.max);
        m_Mesh.m_Places.resize(count);

        if (aTuning == mesh_tuning::fast_query) {
            m_Mesh.m_Order.resize(count);
            put_in_order(root);

            for (std::uint32_t i = 0; i < count; ++i) m_Mesh.m_Order[m_Entries[i].triangle] = i;

            add_fitted();

            return;
        }

        std::uint32_t halvings = 0;
        while (((count - 1) >> halvings) >= block::LANES) ++halvings;

        const auto leaves = std::size_t{1} << halvings;

        m_Mesh.m_Blocks.reserve(std::min<std::size_t>(leaves, count));
        m_Mesh.m_Nodes.reserve(leaves / 3 + 1);

        // an odd halving is spent at the root, where it costs one node rather than half of them
        add_node(root, halvings % 2 ? 1 : 2);
    }

private:
    struct entry final {
        vector3_type centroid;
        std::uint32_t triangle;
    };

    struct range final {
        std::uint32_t first = 0;
        std::uint32_t count = 0;
        bounds box;
    };

    [[nodiscard]] const vector3_type &corner(const std::uint32_t aTriangle, const std::size_t aCorner) const {
        return m_Vertices[m_Indices[static_cast<std::size_t>(aTriangle) * 3 + aCorner]];
    }

    [[nodiscard]] range range_of(const std::uint32_t aFirst, const std::uint32_t aCount) const {
        auto box = m_Boxes[m_Entries[aFirst].triangle];

        for (std::uint32_t i = 1; i < aCount; ++i) {
            const auto &other = m_Boxes[m_Entries[aFirst + i].triangle];

            box.min = vector3_type::min(box.min, other.min);
            box.max = vector3_type::max(box.max, other.max);
        }

        return {aFirst, aCount, box};
    }

    /// \brief put half the triangles of a range before the other half, along its longest axis
    void halve(const range &aRange) {
        const auto extent = aRange.box.max - aRange.box.min;

        if (extent.x > extent.y && extent.x > extent.z) halve_along<0>(aRange);
        else if (!(extent.x > extent.y) && extent.y > extent.z) halve_along<1>(aRange);
        else halve_along<2>(aRange);
    }

    template <std::size_t axis>
    void halve_along(const range &aRange) {
        const auto begin = m_Entries.begin() + aRange.first;

        std::nth_element(begin, begin + aRange.count / 2, begin + aRange.count,
            [](const entry &aLeft, const entry &aRight) {
                const auto left = aLeft.centroid[axis], right = aRight.centroid[axis];

                return left != right ? left < right : aLeft.triangle < aRight.triangle;
            });
    }

    std::uint32_t add_node(const range &aRange, const int aHalvings) {
        std::array<range, CHILDREN> children;
        std::size_t childCount = 1;

        children[0] = aRange;

        for (int each = 0; each < aHalvings; ++each)
            for (auto at = childCount; at-- > 0;) {
                const auto whole = children[at];

                if (whole.count <= block::LANES) continue;

                halve(whole);

                std::move_backward(children.begin() + at + 1, children.begin() + childCount,
                    children.begin() + childCount + 1);

                const auto half = whole.count / 2;

                children[at] = range_of(whole.first, half);
                children[at + 1] = range_of(whole.first + half, whole.count - half);
                ++childCount;
            }

        const auto self = static_cast<std::uint32_t>(m_Mesh.m_Nodes.size());

        m_Mesh.m_Nodes.emplace_back();

        for (std::size_t lane = 0; lane < CHILDREN; ++lane) {
            const auto absent = lane >= childCount;
            const auto child = absent ? ABSENT
                : children[lane].count <= block::LANES ? add_block(in_order(children[lane])) | LEAF
                : add_node(children[lane], 2);

            const auto &box = children[lane].box;

            set_child(m_Mesh.m_Nodes[self], lane, child, impl_cell_box(m_Mesh.m_Grid, box.min, box.max));
        }

        return self;
    }

    /// \brief put the triangles of a block lowest first
    std::span<const entry> in_order(const range &aRange) {
        const std::span<entry> entries(m_Entries.data() + aRange.first, aRange.count);

        std::sort(entries.begin(), entries.end(),
            [](const entry &aLeft, const entry &aRight) { return aLeft.triangle < aRight.triangle; });

        return entries;
    }

    std::uint32_t add_block(const std::span<const entry> aEntries) {
        const auto self = static_cast<std::uint32_t>(m_Mesh.m_Blocks.size());

        auto &added = m_Mesh.m_Blocks.emplace_back();

        added.count = static_cast<std::uint32_t>(aEntries.size());
        added.longest_edge = 0;

        for (std::size_t lane = 0; lane < block::LANES; ++lane) {
            const auto triangle = aEntries[std::min(lane, aEntries.size() - 1)].triangle;

            if (lane < aEntries.size()) m_Mesh.m_Places[triangle] = self * static_cast<std::uint32_t>(block::LANES)
                + static_cast<std::uint32_t>(lane);

            added.triangle[lane] = triangle;

            for (std::size_t each = 0; each < 3; ++each) {
                const auto &here = corner(triangle, each);
                const auto edge = corner(triangle, (each + 1) % 3) - here;

                for (std::size_t axis = 0; axis < 3; ++axis) added.corner[each][axis][lane] = here[axis];

                added.longest_edge = std::max(added.longest_edge, std::abs(edge.x) + std::abs(edge.y) + std::abs(edge.z));
            }

            m_Mesh.m_LargestTriangle = vector3_type::max(m_Mesh.m_LargestTriangle,
                m_Boxes[triangle].max - m_Boxes[triangle].min);
        }

        return self;
    }

    void add_fitted() {
        const auto count = static_cast<std::uint32_t>(m_Entries.size());

        std::vector<impl_box_fit::item> items(count);

        for (std::uint32_t i = 0; i < count; ++i) {
            const auto &box = m_Boxes[m_Entries[i].triangle];

            items[i] = {impl_cell_box(m_Mesh.m_Grid, box.min, box.max), i};
        }

        // about as many as there turn out to be
        m_Mesh.m_Blocks.reserve(count / 3 + 1);
        m_Mesh.m_Nodes.reserve(count / 6 + 1);

        impl_box_fit fit(m_Mesh.m_Grid, std::move(items));

        add_node(fit, fit.whole(), LEVELS);

        m_Mesh.m_Blocks.shrink_to_fit();
        m_Mesh.m_Nodes.shrink_to_fit();
    }

    /// \brief leave the triangles of a range in the order that add_node and add_block would keep them in
    void put_in_order(const range &aRange) {
        if (aRange.count <= block::LANES) {
            in_order(aRange);
            return;
        }

        halve(aRange);

        const auto half = aRange.count / 2;

        put_in_order(range_of(aRange.first, half));
        put_in_order(range_of(aRange.first + half, aRange.count - half));
    }

    /// \brief add the nodes and blocks of a group of a fit
    std::uint32_t add_node(impl_box_fit &aFit, const impl_box_fit::group &aGroup, const std::uint32_t aLevels) {
        std::array<impl_box_fit::group, CHILDREN> children;
        const auto childCount = aFit.divide(aGroup, aLevels, children);

        const auto self = static_cast<std::uint32_t>(m_Mesh.m_Nodes.size());

        m_Mesh.m_Nodes.emplace_back();

        for (std::size_t lane = 0; lane < CHILDREN; ++lane) {
            const auto absent = lane >= childCount;
            const auto child = absent ? ABSENT
                : children[lane].count <= block::LANES ? add_block(aFit, children[lane]) | LEAF
                : add_node(aFit, children[lane], aLevels - 1);

            set_child(m_Mesh.m_Nodes[self], lane, child, children[lane].box);
        }

        return self;
    }

    std::uint32_t add_block(const impl_box_fit &aFit, const impl_box_fit::group &aGroup) {
        std::array<entry, block::LANES> entries;

        for (std::uint32_t i = 0; i < aGroup.count; ++i) entries[i] = m_Entries[aFit.at(aGroup.first + i).index];

        return add_block({entries.data(), aGroup.count});
    }

    static void set_child(node &aNode, const std::size_t aLane, const std::uint32_t aChild, const impl_cell_box &aBox) {
        aNode.child[aLane] = aChild;

        for (std::size_t axis = 0; axis < 3; ++axis) {
            aNode.boxes.side[axis][aLane] = static_cast<std::uint16_t>(aChild == ABSENT ? 65535 : aBox.low(axis));
            aNode.boxes.side[axis + 3][aLane] = static_cast<std::uint16_t>(aChild == ABSENT ? 0 : aBox.high(axis));
        }
    }

    impl_mesh_data &m_Mesh;
    std::span<const vector3_type> m_Vertices;
    std::span<const std::uint32_t> m_Indices;

    std::vector<entry> m_Entries;
    std::vector<bounds> m_Boxes;
};

mesh_data_ptr_type impl_mesh_data::make(std::vector<vector3_type> aVertices,
    std::vector<std::uint32_t> aIndices, const floating_point_type aCoplanarTolerance,
    const mesh_tuning aTuning) {
    if (aIndices.size() % 3 != 0)
        throw exception("gdk::collision: mesh index count is not a multiple of three");

    if (aIndices.size() / 3 > std::numeric_limits<std::int32_t>::max())
        throw exception("gdk::collision: mesh has more triangles than a 32 bit index can name");

    for (const auto index : aIndices)
        if (index >= aVertices.size())
            throw exception("gdk::collision: mesh index is out of range of its vertices");

    for (const auto &vertex : aVertices)
        if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) || !std::isfinite(vertex.z))
            throw exception("gdk::collision: mesh vertex is not a finite number");

    return mesh_data_ptr_type(new impl_mesh_data(aVertices, aIndices, aCoplanarTolerance, aTuning));
}

impl_mesh_data::impl_mesh_data(const std::vector<vector3_type> &aVertices, const std::vector<std::uint32_t> &aIndices,
    const floating_point_type aCoplanarTolerance, const mesh_tuning aTuning) {
    constexpr auto INFINITE = std::numeric_limits<floating_point_type>::infinity();

    m_Bounds = {{INFINITE, INFINITE, INFINITE}, {-INFINITE, -INFINITE, -INFINITE}};

    if (aIndices.empty()) return;

    builder(*this, aVertices, aIndices, aTuning);

    flag_internal_edges(aVertices, aIndices, aCoplanarTolerance);
}

void impl_mesh_data::flag_internal_edges(std::span<const vector3_type> aVertices,
    std::span<const std::uint32_t> aIndices, const floating_point_type aCoplanarTolerance) {
    const auto count = static_cast<std::uint32_t>(aIndices.size() / 3);
    m_InternalEdges.assign(count, 0);

    const auto bits = [](const floating_point_type aValue) -> std::uint64_t {
        return std::bit_cast<std::uint32_t>(aValue == 0 ? floating_point_type{0} : aValue);
    };

    std::size_t slots = 16;
    while (slots < aVertices.size() * 2) slots <<= 1;

    std::vector<std::uint32_t> table(slots, 0);
    std::vector<std::uint32_t> canonical(aVertices.size());

    for (std::uint32_t v = 0; v < aVertices.size(); ++v) {
        constexpr std::uint64_t HASH_FINALIZER_MULTIPLIER = 0xFF51AFD7ED558CCDull;
        constexpr std::uint64_t HASH_X_MULTIPLIER = 0x9E3779B97F4A7C15ull;
        constexpr std::uint64_t HASH_Y_MULTIPLIER = 0xC2B2AE3D27D4EB4Full;
        constexpr std::uint64_t HASH_Z_MULTIPLIER = 0x165667B19E3779F9ull;

        const auto &here = aVertices[v];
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
            const auto &there = aVertices[other];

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
            const auto first = canonical[aIndices[base + e]];
            const auto second = canonical[aIndices[base + (e + 1) % 3]];
            sides.push_back({(std::uint64_t{std::min(first, second)} << 32) | std::max(first, second), t, e});
        }
    }

    const auto runs_backward = [&](const side &aSide) {
        const auto base = static_cast<std::size_t>(aSide.triangle) * 3;

        return canonical[aIndices[base + aSide.edge]] > canonical[aIndices[base + (aSide.edge + 1) % 3]];
    };

    std::sort(sides.begin(), sides.end(), [](const side &aLeft, const side &aRight) { return aLeft.key < aRight.key; });

    std::vector<vector3_type> normals(count);
    for (std::uint32_t t = 0; t < count; ++t) {
        const auto base = static_cast<std::size_t>(t) * 3;

        normals[t] = impl_triangle_normal(aVertices[aIndices[base]], aVertices[aIndices[base + 1]],
            aVertices[aIndices[base + 2]]);
    }

    for (std::size_t first = 0; first < sides.size();) {
        auto last = first + 1;
        while (last < sides.size() && sides[last].key == sides[first].key) ++last;

        if (last - first == 2) {
            const auto &one = sides[first];
            const auto &other = sides[first + 1];

            if (normals[one.triangle].dot_product(normals[other.triangle]) >= 1.0f - aCoplanarTolerance) {
                // two triangles facing the same way are on either side of the edge only if they run along it opposite ways
                const auto flags = runs_backward(one) != runs_backward(other) ? 1u | 1u << SEAM_SHIFT : 1u;

                m_InternalEdges[one.triangle] |= static_cast<std::uint8_t>(flags << one.edge);
                m_InternalEdges[other.triangle] |= static_cast<std::uint8_t>(flags << other.edge);
            }
        }

        first = last;
    }
}

std::uint8_t impl_mesh_data::internal_edges(const std::uint32_t aTriangle) const {
    return m_InternalEdges[aTriangle] & ((1u << SEAM_SHIFT) - 1);
}

std::uint8_t impl_mesh_data::flat_seams(const std::uint32_t aTriangle) const {
    return static_cast<std::uint8_t>(m_InternalEdges[aTriangle] >> SEAM_SHIFT);
}

std::size_t impl_mesh_data::triangle_count() const {
    return m_Places.size();
}

void impl_mesh_data::triangle(const std::uint32_t aTriangle, vector3_type &aA,
    vector3_type &aB, vector3_type &aC) const {
    const auto rank = m_Places[aTriangle];
    const auto &holder = m_Blocks[rank / block::LANES];
    const auto lane = rank % block::LANES;

    aA = holder.at(0, lane);
    aB = holder.at(1, lane);
    aC = holder.at(2, lane);
}

mesh_triangle impl_mesh_data::triangle(const std::size_t aTriangle) const {
    mesh_triangle out;
    triangle(static_cast<std::uint32_t>(aTriangle), out.a, out.b, out.c);
    return out;
}

const impl_mesh_data::bounds &impl_mesh_data::root_bounds() const {
    return m_Bounds;
}

void impl_mesh_data::query(const bounds &aQuery, std::vector<std::uint32_t> &aOut) const {
    query(aQuery, aOut, [](const block &, const impl_lanes::mask_type aFound) { return aFound; });
}

void impl_mesh_data::all(std::vector<std::uint32_t> &aOut) const {
    if (m_Order.empty()) {
        for (const auto &each : m_Blocks) aOut.insert(aOut.end(), each.triangle, each.triangle + each.count);

        return;
    }

    const auto first = aOut.size();

    aOut.resize(first + m_Order.size());

    for (std::uint32_t triangle = 0; triangle < m_Order.size(); ++triangle) aOut[first + m_Order[triangle]] = triangle;
}

void impl_mesh_data::query_below(const vector3_type &aPoint, const vector3_type &aNormal,
    const floating_point_type aReach, std::vector<std::uint32_t> &aOut) const {
    const std::size_t x = aNormal.x > 0 ? 0 : 3, y = aNormal.y > 0 ? 1 : 4, z = aNormal.z > 0 ? 2 : 5;

    const auto below = [&](const auto &aSupport, const floating_point_type aSlack) {
        unsigned met = 0;

        for (std::size_t lane = 0; lane < block::LANES; ++lane)
            if (!((aSupport(lane) - aPoint).dot_product(aNormal) > aReach + aSlack)) met |= 1u << lane;

        return met;
    };

    // a grown box: the grid rounds by a cell, and turning cells back into places rounds again
    const auto slack = (std::abs(aNormal.x) * m_Grid.step.x + std::abs(aNormal.y) * m_Grid.step.y
        + std::abs(aNormal.z) * m_Grid.step.z);

    visit_in_order([&](const impl_box_quad<std::uint16_t> &aBoxes) {
        return below([&](const std::size_t aLane) {
            return m_Grid.origin + m_Grid.step.element_wise_product({static_cast<floating_point_type>(aBoxes.side[x][aLane]),
                static_cast<floating_point_type>(aBoxes.side[y][aLane]),
                static_cast<floating_point_type>(aBoxes.side[z][aLane])});
        }, slack);
    }, [&](const block &aBlock) {
        const auto boxes = aBlock.boxes();

        return below([&](const std::size_t aLane) {
            return vector3_type{boxes.side[x][aLane], boxes.side[y][aLane], boxes.side[z][aLane]};
        }, 0);
    }, aOut);
}

mesh_data_ptr_type gdk::collisions::make_mesh_data(std::vector<vector3_type> aVertices,
    std::vector<std::uint32_t> aIndices, const floating_point_type aCoplanarTolerance, const mesh_tuning aTuning) {
    return impl_mesh_data::make(std::move(aVertices), std::move(aIndices), aCoplanarTolerance, aTuning);
}
