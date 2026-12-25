// © Joseph Cameron - MIT License

#include "scene_fixture.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <vector>

using namespace gdk::collisions;
using namespace gdk::collisions::scene_testing;

namespace {
    using precise_vector = gdk::math::vector3<double>;

    [[nodiscard]] precise_vector precise(const vector3_type &aVector) { return {aVector.x, aVector.y, aVector.z}; }

    class dice final {
    public:
        explicit dice(const std::uint32_t aSeed) : m_Engine(aSeed) {}

        [[nodiscard]] floating_point_type between(const floating_point_type aLow, const floating_point_type aHigh) {
            return aLow + (aHigh - aLow) * static_cast<floating_point_type>(m_Engine() >> 8) / 16777216.0f;
        }

        [[nodiscard]] std::size_t below(const std::size_t aCount) { return m_Engine() % aCount; }

        [[nodiscard]] vector3_type within(const floating_point_type aReach) {
            return {between(-aReach, aReach), between(-aReach, aReach), between(-aReach, aReach)};
        }

        [[nodiscard]] quaternion_type rotation() {
            return quaternion_type{between(-1, 1), between(-1, 1), between(-1, 1), between(0.1f, 1)}.normalized();
        }

    private:
        std::mt19937 m_Engine;
    };

    /// \brief a surface and every triangle of it, in its own space
    struct surface final {
        std::string name;
        mesh_data_ptr_type mesh;
        heightfield_data_ptr_type field;
        std::vector<mesh_triangle> triangles;
        floating_point_type reach;
    };

    [[nodiscard]] surface as_mesh(std::string aName, const std::vector<vector3_type> &aVertices,
        const std::vector<std::uint32_t> &aIndices, const floating_point_type aReach) {
        surface out;

        out.name = std::move(aName);
        out.mesh = make_mesh_data(aVertices, aIndices);
        out.reach = aReach;

        for (std::size_t i = 0; i < out.mesh->triangle_count(); ++i) out.triangles.push_back(out.mesh->triangle(i));

        return out;
    }

    [[nodiscard]] surface make_soup(dice &aDice, const std::size_t aCount, const floating_point_type aReach,
        const floating_point_type aSmallest, const floating_point_type aLargest) {
        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;

        for (std::size_t i = 0; i < aCount; ++i) {
            const auto size = aSmallest * std::pow(aLargest / aSmallest, aDice.between(0, 1));
            const auto centre = aDice.within(aReach);

            for (int each = 0; each < 3; ++each) {
                indices.push_back(static_cast<std::uint32_t>(vertices.size()));
                vertices.push_back(centre + aDice.within(size));
            }
        }

        return as_mesh(std::to_string(aCount) + " triangles anywhere", vertices, indices, aReach);
    }

    /// \brief flat floors joined by walls, so that many triangles share a plane, an edge or a corner
    [[nodiscard]] surface make_steps(const std::size_t aAcross) {
        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;

        const auto add = [&](const vector3_type &a, const vector3_type &b, const vector3_type &c, const vector3_type &d) {
            const auto first = static_cast<std::uint32_t>(vertices.size());

            for (const auto &corner : {a, b, c, d}) vertices.push_back(corner);
            for (const auto offset : {0u, 1u, 2u, 0u, 2u, 3u}) indices.push_back(first + offset);
        };

        const auto height = [](const std::size_t aX, const std::size_t aZ) {
            return static_cast<floating_point_type>((aX * 7 + aZ * 13) % 5 / 2);
        };

        for (std::size_t z = 0; z < aAcross; ++z)
            for (std::size_t x = 0; x < aAcross; ++x) {
                const auto left = static_cast<floating_point_type>(x), back = static_cast<floating_point_type>(z);
                const auto here = height(x, z), next = height(x + 1, z);

                add({left, here, back}, {left, here, back + 1}, {left + 1, here, back + 1}, {left + 1, here, back});

                if (here != next)
                    add({left + 1, here, back}, {left + 1, here, back + 1}, {left + 1, next, back + 1}, {left + 1, next, back});
            }

        return as_mesh("steps", vertices, indices, static_cast<floating_point_type>(aAcross));
    }

    [[nodiscard]] surface make_field(dice &aDice, const std::size_t aColumns, const std::size_t aRows,
        const vector2_type &aCellSize, const floating_point_type aRoughness) {
        std::vector<floating_point_type> heights(aColumns * aRows);

        for (auto &height : heights) height = aDice.between(0, aRoughness);

        surface out;

        out.name = std::to_string(aColumns) + " by " + std::to_string(aRows) + " field";
        out.reach = std::max(static_cast<floating_point_type>(aColumns) * aCellSize.x,
            static_cast<floating_point_type>(aRows) * aCellSize.y) / 2;

        const auto corner = [&](const std::size_t aColumn, const std::size_t aRow) {
            return vector3_type{(static_cast<floating_point_type>(aColumn) - 0.5f * static_cast<floating_point_type>(aColumns - 1)) * aCellSize.x,
                heights[aRow * aColumns + aColumn],
                (static_cast<floating_point_type>(aRow) - 0.5f * static_cast<floating_point_type>(aRows - 1)) * aCellSize.y};
        };

        for (std::size_t row = 0; row + 1 < aRows; ++row)
            for (std::size_t column = 0; column + 1 < aColumns; ++column) {
                out.triangles.push_back({corner(column, row), corner(column + 1, row), corner(column + 1, row + 1)});
                out.triangles.push_back({corner(column, row), corner(column + 1, row + 1), corner(column, row + 1)});
            }

        out.field = make_heightfield_data(aColumns, aRows, heights, aCellSize);

        return out;
    }

    [[nodiscard]] std::vector<surface> make_surfaces() {
        dice dice(20);
        std::vector<surface> out;

        out.push_back(make_soup(dice, 1, 2, 1, 2));
        out.push_back(make_soup(dice, 5, 3, 1, 2));
        out.push_back(make_soup(dice, 23, 5, 0.5f, 3));
        out.push_back(make_soup(dice, 700, 30, 0.01f, 40));
        out.push_back(make_steps(13));
        out.push_back(make_field(dice, 2, 2, {1, 1}, 1));
        out.push_back(make_field(dice, 3, 8, {0.5f, 2}, 1));
        out.push_back(make_field(dice, 34, 19, {1, 1}, 3));
        out.push_back(make_field(dice, 90, 7, {0.25f, 1.5f}, 0.5f));
        out.push_back(make_field(dice, 20, 20, {1, 1}, 0));

        return out;
    }

    /// \brief how far a line goes to strike a triangle grown by aGrowth of each edge, or shrunk by it
    [[nodiscard]] std::optional<double> strike(const precise_vector &aOrigin, const precise_vector &aDirection,
        const mesh_triangle &aTriangle, const double aGrowth) {
        const auto a = precise(aTriangle.a), edge1 = precise(aTriangle.b) - a, edge2 = precise(aTriangle.c) - a;
        const auto p = aDirection.cross_product(edge2), s = aOrigin - a, q = s.cross_product(edge1);
        const auto determinant = edge1.dot_product(p);

        if (determinant == 0) return std::nullopt;

        const auto u = s.dot_product(p) / determinant, v = aDirection.dot_product(q) / determinant;

        if (u < -aGrowth || v < -aGrowth || u + v > 1 + aGrowth) return std::nullopt;

        return edge2.dot_product(q) / determinant;
    }

    /// \brief how far a ray goes before it must have struck, and how far it can go before it might have
    struct brute_force final {
        double surely = std::numeric_limits<double>::infinity();
        double perhaps = std::numeric_limits<double>::infinity();
    };

    [[nodiscard]] brute_force walk_every_triangle(const surface &aSurface, const vector3_type &aOrigin,
        const vector3_type &aDirection, const double aMargin) {
        const auto origin = precise(aOrigin), direction = precise(aDirection);

        brute_force out;

        for (const auto &triangle : aSurface.triangles) {
            const auto edge1 = precise(triangle.b) - precise(triangle.a), edge2 = precise(triangle.c) - precise(triangle.a);

            // a sliver, or a triangle seen edge on, may be struck or missed as rounding has it
            const bool thin = std::abs(edge1.cross_product(edge2).dot_product(direction))
                < 1e-2 * std::max(edge1.length_squared(), edge2.length_squared());

            if (const auto at = strike(origin, direction, triangle, -1e-4); at && *at >= aMargin && !thin)
                out.surely = std::min(out.surely, *at);

            if (thin) {
                const auto centre = (precise(triangle.a) + precise(triangle.b) + precise(triangle.c)) / 3.0;
                const auto aside = (centre - origin).cross_product(direction).length();

                double around = 0, nearest = std::numeric_limits<double>::infinity(), furthest = -nearest;

                for (const auto &corner : {precise(triangle.a), precise(triangle.b), precise(triangle.c)}) {
                    const auto along = (corner - origin).dot_product(direction);

                    around = std::max(around, (corner - centre).length());
                    nearest = std::min(nearest, along);
                    furthest = std::max(furthest, along);
                }

                if (aside <= around + aMargin && furthest >= -aMargin)
                    out.perhaps = std::min(out.perhaps, std::max(nearest, 0.0));
            }
            else if (const auto at = strike(origin, direction, triangle, 1e-3); at && *at >= -aMargin)
                out.perhaps = std::min(out.perhaps, std::max(*at, 0.0));
        }

        return out;
    }
}

TEST_CASE("gdk::scene a ray strikes a surface where a walk over every triangle says it does", "[gdk::collision][raycast]")
{
    dice dice(7);

    for (const auto &surface : make_surfaces())
        for (const bool turned : {false, true}) {
            INFO(surface.name << (turned ? ", turned" : ""));

            const auto rotation = turned ? dice.rotation() : quaternion_type::identity;
            const auto position = turned ? dice.within(20) : vector3_type::zero;

            matrix4x4_type transform;
            transform.set_translation(position);
            if (turned) transform.set_rotation(rotation);

            fixture f;
            const auto pCollider = surface.mesh
                ? const_collider_ptr_type(f.scene->make_static_mesh_collider(transform, surface.mesh))
                : const_collider_ptr_type(f.scene->make_static_heightfield_collider(transform, surface.field));

            std::size_t struck = 0, wrong = 0;

            for (int each = 0; each < 600; ++each) {
                const auto &aimed = surface.triangles[dice.below(surface.triangles.size())];

                vector3_type origin = dice.within(surface.reach * 1.5f), direction;

                if (each % 4 == 0) direction = dice.within(1);
                if (each % 4 == 1) direction = aimed.a - origin;
                if (each % 4 == 2) direction = (aimed.a + aimed.b) * 0.5f - origin;
                if (each % 4 == 3) {
                    direction = vector3_type::zero;
                    direction[dice.below(3)] = dice.below(2) ? 1.0f : -1.0f;
                    origin = aimed.a - direction * dice.between(0, surface.reach);
                }

                direction = direction.normal();

                const auto distance = surface.reach * (each % 3 ? 4.0f : dice.between(0, 1));
                const auto margin = 2e-4 * surface.reach + 1e-4;

                const auto expected = walk_every_triangle(surface, origin, direction, margin);
                const auto hit = f.scene->raycast(position + rotation * origin, rotation * direction, distance);

                const double found = hit ? hit->distance : std::numeric_limits<double>::infinity();
                const double furthest = std::min<double>(expected.surely, distance);

                if (hit) ++struck;
                if (hit ? found > furthest + margin || found < expected.perhaps - margin : expected.surely < distance - margin) ++wrong;
            }

            REQUIRE(wrong == 0);
            REQUIRE(struck > 100);
        }
}

TEST_CASE("gdk::scene no ray passes between the triangles of a closed surface", "[gdk::collision][raycast]")
{
    const auto tuning = GENERATE(mesh_tuning::fast_build, mesh_tuning::fast_query);
    const auto turned = GENERATE(false, true);

    dice dice(11);

    const auto rotation = turned ? dice.rotation() : quaternion_type::identity;
    const auto position = turned ? dice.within(50) : vector3_type::zero;

    auto transform = matrix4x4_type::identity;
    transform.set_translation(position);
    transform.set_rotation(rotation);

    fixture f;

    // an edge or a corner that faces the ray, which must stop there and not at something further
    const auto passes = [&](const vector3_type &aOrigin, const vector3_type &aTarget) {
        const auto origin = position + rotation * aOrigin, target = position + rotation * aTarget;
        const auto distance = (target - origin).length();
        const auto hit = f.scene->raycast(origin, target - origin, distance * 2);

        return !hit || std::abs(hit->distance - distance) > 1e-4f * distance + 1e-3f;
    };

    std::size_t passed = 0;

    SECTION("a ball")
    {
        constexpr std::uint32_t AROUND = 60, DOWN = 30;

        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;

        // a row of corners at each step down between the poles, and the poles last
        for (std::uint32_t row = 1; row < DOWN; ++row)
            for (std::uint32_t column = 0; column < AROUND; ++column) {
                const auto down = 3.14159265f * row / DOWN, around = 6.2831853f * column / AROUND;

                vertices.push_back({std::sin(down) * std::cos(around), std::cos(down), std::sin(down) * std::sin(around)});
            }

        const auto top = static_cast<std::uint32_t>(vertices.size()), bottom = top + 1;
        vertices.insert(vertices.end(), {{0, 1, 0}, {0, -1, 0}});

        for (std::uint32_t column = 0; column < AROUND; ++column) {
            const auto next = (column + 1) % AROUND, last = top - AROUND;

            indices.insert(indices.end(), {top, next, column, bottom, last + column, last + next});

            for (std::uint32_t row = 0; row < last; row += AROUND)
                indices.insert(indices.end(), {row + column, row + next, row + column + AROUND,
                    row + next, row + next + AROUND, row + column + AROUND});
        }

        const auto pBall = f.scene->make_static_mesh_collider(transform, make_mesh_data(vertices, indices, 1e-4f, tuning));

        for (int each = 0; each < 20000; ++each) {
            const auto first = dice.below(indices.size() / 3) * 3;
            const auto a = vertices[indices[first]], b = vertices[indices[first + 1]];
            const auto target = each % 2 ? a : a + (b - a) * dice.between(0, 1);

            passed += passes(target + (target + dice.within(0.3f)) * (each % 3 ? 100.0f : 10.0f), target);
        }
    }

    SECTION("a heightfield")
    {
        const auto field = make_field(dice, 41, 41, {1, 1}, 0.2f);
        const auto pField = f.scene->make_static_heightfield_collider(transform, field.field);

        for (int each = 0; each < 20000; ++each) {
            const auto &corners = field.triangles[dice.below(field.triangles.size())];
            const auto target = each % 2 ? corners.a : corners.a + (corners.c - corners.a) * dice.between(0, 1);

            if (std::max(std::abs(target.x), std::abs(target.z)) > 19) continue;

            passed += passes(target + vector3_type{dice.between(-0.5f, 0.5f), 1, dice.between(-0.5f, 0.5f)} * 100.0f, target);
        }
    }

    REQUIRE(passed == 0);
}

TEST_CASE("gdk::impl_mesh_data finds every triangle whose box meets a query, and no other", "[gdk::collision][mesh]")
{
    dice dice(3);

    for (const auto &surface : make_surfaces()) {
        if (!surface.mesh) continue;

        INFO(surface.name);

        const auto &mesh = dynamic_cast<const impl_mesh_data &>(*surface.mesh);

        std::vector<std::uint32_t> order;
        mesh.all(order);

        std::size_t wrong = 0;

        for (int each = 0; each < 200; ++each) {
            const auto centre = dice.within(surface.reach);
            const auto half = dice.within(surface.reach * 0.5f);

            const impl_mesh_data::bounds query{vector3_type::min(centre - half, centre + half),
                vector3_type::max(centre - half, centre + half)};

            std::vector<std::uint32_t> expected, found;

            for (const auto triangle : order) {
                const auto &[a, b, c] = surface.triangles[triangle];
                const auto low = vector3_type::min(a, vector3_type::min(b, c)), high = vector3_type::max(a, vector3_type::max(b, c));

                if (low.x <= query.max.x && high.x >= query.min.x && low.y <= query.max.y && high.y >= query.min.y
                    && low.z <= query.max.z && high.z >= query.min.z) expected.push_back(triangle);
            }

            mesh.query(query, found);

            if (found != expected) ++wrong;
        }

        REQUIRE(wrong == 0);
        REQUIRE(order.size() == surface.triangles.size());
    }
}
