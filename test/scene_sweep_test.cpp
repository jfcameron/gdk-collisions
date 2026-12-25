// © Joseph Cameron - MIT License

#include "scene_fixture.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>

using namespace gdk::collisions;
using namespace gdk::collisions::scene_testing;

namespace {
    [[nodiscard]] capsule standing_at(const vector3_type &aCentre) {
        return capsule{aCentre, 0.5f, 0.5f};
    }

    [[nodiscard]] mesh_data_ptr_type make_grid_mesh(const std::uint32_t aCells, const floating_point_type aCellSize) {
        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;

        const auto at = [&](const std::uint32_t aIndex) {
            return (static_cast<floating_point_type>(aIndex) - static_cast<floating_point_type>(aCells) / 2) * aCellSize;
        };

        for (std::uint32_t z = 0; z <= aCells; ++z)
            for (std::uint32_t x = 0; x <= aCells; ++x) vertices.push_back({at(x), 0, at(z)});

        for (std::uint32_t z = 0; z < aCells; ++z)
            for (std::uint32_t x = 0; x < aCells; ++x) {
                const auto a = z * (aCells + 1) + x, b = a + 1, c = a + aCells + 1, d = c + 1;
                indices.insert(indices.end(), {a, c, b, b, c, d});
            }

        return make_mesh_data(std::move(vertices), std::move(indices));
    }

    using precise = gdk::math::vector3<double>;
    using precise_triangle = std::array<precise, 3>;

    [[nodiscard]] precise precisely(const vector3_type &aPoint) { return {aPoint.x, aPoint.y, aPoint.z}; }

    [[nodiscard]] double distance_between(const precise &aA, const precise &aB, const precise &aC, const precise &aD) {
        const auto first = aB - aA, second = aD - aC, between = aA - aC;
        const auto a = first.dot_product(first), b = first.dot_product(second), c = first.dot_product(between),
            e = second.dot_product(second), f = second.dot_product(between), square = a * e - b * b;

        auto s = square > 1e-12 * a * e ? std::clamp((b * f - c * e) / square, 0.0, 1.0) : 0.0;
        const auto t = e > 0 ? std::clamp((b * s + f) / e, 0.0, 1.0) : 0.0;
        s = a > 0 ? std::clamp((b * t - c) / a, 0.0, 1.0) : 0.0;

        return (between + first * s - second * t).length();
    }

    /// \brief how far a segment is from a triangle, 0 when it passes through
    [[nodiscard]] double distance_to(const precise_triangle &aTriangle, const precise &aA, const precise &aB) {
        // not a structured binding, as clang 14 and 15 let no lambda capture one
        const auto &a = aTriangle[0], &b = aTriangle[1], &c = aTriangle[2];
        const auto normal = (b - a).cross_product(c - a);

        const auto over = [&](const precise &aPoint) {
            return (b - a).cross_product(aPoint - a).dot_product(normal) >= 0
                && (c - b).cross_product(aPoint - b).dot_product(normal) >= 0
                && (a - c).cross_product(aPoint - c).dot_product(normal) >= 0;
        };

        const auto heightA = (aA - a).dot_product(normal) / normal.length();
        const auto heightB = (aB - a).dot_product(normal) / normal.length();

        if (heightA * heightB < 0 && over(aA + (aB - aA) * (heightA / (heightA - heightB)))) return 0;

        auto nearest = std::min({distance_between(aA, aB, a, b), distance_between(aA, aB, b, c),
            distance_between(aA, aB, c, a)});

        if (over(aA)) nearest = std::min(nearest, std::abs(heightA));
        if (over(aB)) nearest = std::min(nearest, std::abs(heightB));

        return nearest;
    }

    /// \brief sweep capsules at random through a surface, and hold every answer to the distance to its triangles
    void require_first_touches(const scene &aScene, const std::vector<precise_triangle> &aTriangles,
        const int aSweeps = 500) {
        constexpr double TOLERANCE = 2e-4;

        std::mt19937 random(7);
        const auto between = [&](const floating_point_type aLow, const floating_point_type aHigh) {
            return aLow + (aHigh - aLow) * (static_cast<floating_point_type>(random() >> 8) / 16777216.0f);
        };

        for (int i = 0; i < aSweeps; ++i) {
            const capsule shape{{between(-5, 5), between(-2, 4), between(-5, 5)}, between(0.05f, 0.6f),
                between(0, 1.5f), quaternion_type::from_euler({between(-3, 3), between(-3, 3), between(-3, 3)}).normalized()};
            const auto direction = vector3_type{between(-1, 1), between(-1, 1), between(-1, 1)}.normal();
            constexpr floating_point_type LENGTH = 4;

            const auto hit = aScene.sweep(shape, direction, LENGTH);
            const auto distance = hit ? hit->distance : LENGTH;

            const auto up = precisely(shape.rotation * vector3_type{0, shape.half_height, 0});

            const auto gap_at = [&](const double aDistance) {
                const auto centre = precisely(shape.centre) + precisely(direction) * aDistance;
                auto nearest = std::numeric_limits<double>::infinity();
                for (const auto &triangle : aTriangles)
                    nearest = std::min(nearest, distance_to(triangle, centre - up, centre + up));
                return nearest - shape.radius;
            };

            INFO("sweep " << i << ", " << (hit ? "hit at " : "missed over ") << distance);

            if (hit) REQUIRE(gap_at(distance) < TOLERANCE);
            if (hit && distance == 0) continue;

            for (int k = 0; k <= 16; ++k) REQUIRE(gap_at(distance * k / 16.0) > -TOLERANCE);
        }
    }
}

TEST_CASE("gdk::scene sweep finds the nearest collider a capsule meets", "[gdk::collision]")
{
    fixture f;
    matrix4x4_type identity;
    const auto pWall = f.scene->make_static_aabb_collider(identity, {0.5f, 0.5f, 0.5f});

    SECTION("a capsule swept at a box stops at its face")
    {
        const auto hit = f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->collider == const_collider_ptr_type(pWall));
        REQUIRE(hit->distance == Approx(9.0f).margin(1e-3f));
        REQUIRE(hit->point.x == Approx(-0.5f).margin(1e-3f));
        REQUIRE(hit->penetration == 0);
        require_vector_near(hit->normal, {-1, 0, 0}, 1e-3f);
    }

    SECTION("a capsule that stops short meets nothing")
    {
        REQUIRE_FALSE(f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 8.5f).has_value());
    }

    SECTION("a capsule moving away meets nothing")
    {
        REQUIRE_FALSE(f.scene->sweep(standing_at({-10, 0, 0}), {-1, 0, 0}, 20.0f).has_value());
    }

    SECTION("direction need not be normalised")
    {
        const auto hit = f.scene->sweep(standing_at({-10, 0, 0}), {7, 0, 0}, 20.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->distance == Approx(9.0f).margin(1e-3f));
    }

    SECTION("a degenerate sweep meets nothing rather than misbehaving")
    {
        REQUIRE_FALSE(f.scene->sweep(standing_at({-10, 0, 0}), {0, 0, 0}, 20.0f).has_value());
        REQUIRE_FALSE(f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 0.0f).has_value());
        REQUIRE_FALSE(f.scene->sweep(capsule{{-10, 0, 0}, 0.0f, 0.5f}, {1, 0, 0}, 20.0f).has_value());
        REQUIRE_FALSE(f.scene->sweep(capsule{{-10, 0, 0}, 0.5f, -0.5f}, {1, 0, 0}, 20.0f).has_value());
    }

    SECTION("a capsule told to ignore a collider goes through it to what is beyond")
    {
        const auto pPost = f.scene->make_capsule_collider();
        pPost->set_position({-3, 0, 0});
        pPost->set_radius(0.5f);
        pPost->set_half_height(0.5f);

        const auto first = f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f);

        REQUIRE(first.has_value());
        REQUIRE(first->collider == const_collider_ptr_type(pPost));
        REQUIRE(first->distance == Approx(6.0f).margin(1e-3f));

        const auto through = f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f, pPost.get());

        REQUIRE(through.has_value());
        REQUIRE(through->collider == const_collider_ptr_type(pWall));
        REQUIRE(through->distance == Approx(9.0f).margin(1e-3f));
    }

    SECTION("a capsule meets only colliders on its layers, and goes through the rest")
    {
        constexpr collision_layers_type BODIES = 2, WORLD = DEFAULT_COLLISION_LAYER;

        const auto pPost = f.scene->make_capsule_collider();
        pPost->set_position({-3, 0, 0});
        pPost->set_collision_layers(BODIES, ALL_COLLISION_LAYERS);

        REQUIRE(f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f)->collider
            == const_collider_ptr_type(pPost));

        const auto world = f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f, nullptr, WORLD);

        REQUIRE(world.has_value());
        REQUIRE(world->collider == const_collider_ptr_type(pWall));

        REQUIRE(f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f, nullptr, BODIES)->collider
            == const_collider_ptr_type(pPost));
        REQUIRE_FALSE(f.scene->sweep(standing_at({-1.5f, 0, 0}), {1, 0, 0}, 20.0f, nullptr, BODIES).has_value());

        REQUIRE_FALSE(f.scene->sweep_static(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f, BODIES).has_value());
        REQUIRE(f.scene->sweep_static(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f, WORLD).has_value());
    }

    SECTION("a sweep for the world alone goes through whatever moves")
    {
        const auto pPost = f.scene->make_capsule_collider();
        pPost->set_position({-3, 0, 0});

        const auto hit = f.scene->sweep_static(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->collider == const_collider_ptr_type(pWall));
        REQUIRE(hit->distance == Approx(9.0f).margin(1e-3f));
    }

    SECTION("a moving collider is met where it stands, whatever its velocity")
    {
        const auto pRunner = f.scene->make_capsule_collider();
        pRunner->set_position({-3, 0, 0});
        pRunner->set_radius(0.5f);
        pRunner->set_half_height(0.5f);
        pRunner->set_velocity({-100, 0, 0});

        const auto hit = f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->collider == const_collider_ptr_type(pRunner));
        REQUIRE(hit->distance == Approx(6.0f).margin(1e-3f));
    }

    SECTION("a trigger is never met")
    {
        matrix4x4_type placed;
        placed.set_translation({-3, 0, 0});
        const auto pZone = f.scene->make_static_aabb_trigger(placed, {0.5f, 0.5f, 0.5f});

        const auto hit = f.scene->sweep(standing_at({-10, 0, 0}), {1, 0, 0}, 20.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->collider == const_collider_ptr_type(pWall));
    }
}

TEST_CASE("gdk::scene sweep meets a rounded collider at a point on its surface", "[gdk::collision]")
{
    fixture f;

    SECTION("a sphere")
    {
        const auto pStatic = f.scene->make_static_sphere_collider(placed_at({5, 0, 0}), 2);
        const auto pMover = f.scene->make_sphere_collider();
        pMover->set_radius(2);
        pMover->set_position({-5, 0, 0});

        for (const auto side : {1.0f, -1.0f}) {
            const auto hit = f.scene->sweep(standing_at({0, 0, 0}), {side, 0, 0}, 10);

            REQUIRE(hit);
            REQUIRE(hit->distance == Approx(2.5f).margin(1e-4f));
            require_vector_near(hit->normal, {-side, 0, 0}, 1e-4f);
            require_vector_near(hit->point, {3 * side, 0, 0}, 1e-4f);
        }
    }

    SECTION("a capsule's side and its end")
    {
        const auto pCapsule = f.scene->make_static_capsule_collider(placed_at({5, 1, 0}), 1, 3);

        REQUIRE(f.scene->sweep(standing_at({0, 0, 0}), {1, 0, 0}, 10)->point.x == Approx(4).margin(1e-4f));
        require_vector_near(f.scene->sweep(standing_at({5, 9, 0}), {0, -1, 0}, 10)->point, {5, 5, 0}, 1e-4f);
    }

    SECTION("part of a compound")
    {
        const auto pCompound = f.scene->make_static_compound_collider(placed_at({5, 0, 0}),
            [](compound_collider &aBuild) { aBuild.add_sphere({0, 0, 3}, 1); });

        require_vector_near(f.scene->sweep(standing_at({0, 0, 3}), {1, 0, 0}, 10)->point, {4, 0, 3}, 1e-4f);
    }

    SECTION("begun with their axes crossed")
    {
        const auto pCapsule = f.scene->make_static_capsule_collider(placed_at({5, 1, 0}), 1, 3);

        require_vector_near(f.scene->sweep({{5, 1, 0}, 0.5f, 0}, {1, 0, 0}, 10)->point, {4, 1, 0}, 1e-4f);
        require_vector_near(f.scene->sweep({{5, 1, 0}, 0.5f, 0}, {0, -1, 0}, 10)->point, {5, 5, 0}, 1e-4f);
        require_vector_near(f.scene->sweep({{5, 1, 0}, 0.5f, 0}, {3, 4, 0}, 10)->point, {4, 1 - 4.0f / 3, 0}, 1e-4f);
    }

    SECTION("whichever way it is turned, on both shapes at once")
    {
        std::mt19937 random(3);
        const auto between = [&](const floating_point_type aLow, const floating_point_type aHigh) {
            return aLow + (aHigh - aLow) * (static_cast<floating_point_type>(random() >> 8) / 16777216.0f);
        };
        const auto rotation = [&] {
            return quaternion_type::from_euler({between(-3, 3), between(-3, 3), between(-3, 3)}).normalized();
        };

        auto met = 0, begun = 0;

        for (int i = 0; i < 400; ++i) {
            fixture each;

            const auto radius = between(0.1f, 2), halfHeight = i % 3 ? between(0, 2) : 0.0f;
            const vector3_type at{between(-9, 9), between(-9, 9), between(-9, 9)};
            const auto turned = rotation();

            auto transform = placed_at(at);
            transform.set_rotation(turned);

            const auto pCollider = i % 3
                ? const_collider_ptr_type(each.scene->make_static_capsule_collider(transform, radius, halfHeight))
                : const_collider_ptr_type(each.scene->make_static_sphere_collider(transform, radius));

            const auto away = vector3_type{between(-1, 1), between(-1, 1), between(-1, 1)};
            const capsule body{at + away * between(1, 6), between(0.1f, 1), between(0, 1), rotation()};
            const auto direction = (at - body.centre).normal();

            const auto hit = each.scene->sweep(body, direction, 20);
            REQUIRE(hit);

            const auto distance_from = [&](const vector3_type &aCentre, const quaternion_type &aRotation,
                const floating_point_type aHalfHeight) {
                const auto up = aRotation * vector3_type{0, aHalfHeight, 0};
                const auto point = precisely(hit->point);

                return distance_between(point, point, precisely(aCentre - up), precisely(aCentre + up));
            };

            INFO("sweep " << i);
            ++(hit->distance > 0 ? met : begun);

            REQUIRE(distance_from(at, turned, halfHeight) == Approx(radius).margin(1e-4));

            if (hit->penetration < body.radius)
                REQUIRE(distance_from(body.centre + direction * hit->distance, body.rotation, body.half_height)
                    == Approx(body.radius - hit->penetration).margin(1e-3));
        }

        REQUIRE(met > 100);
        REQUIRE(begun > 20);
    }
}

TEST_CASE("gdk::scene sweep carries a capsule over a floor", "[gdk::collision]")
{
    fixture f;
    matrix4x4_type identity;
    const auto pFloor = f.scene->make_static_mesh_collider(identity, make_quad_mesh(10.0f));

    SECTION("falling, it lands on the floor")
    {
        const auto hit = f.scene->sweep(standing_at({2, 5, 1}), {0, -1, 0}, 10.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->collider == const_collider_ptr_type(pFloor));
        REQUIRE(hit->distance == Approx(4.0f).margin(1e-3f));
        require_vector_near(hit->normal, {0, 1, 0}, 1e-3f);
        require_vector_near(hit->point, {2, 0, 1}, 1e-3f);
        REQUIRE(hit->penetration == 0);
    }

    SECTION("falling from a little above it, it lands without having reached in")
    {
        const auto hit = f.scene->sweep(capsule{{0.3f, 0.9717f, -0.2f}, 0.4f, 0.5f}, {0, -1, 0}, 0.128f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->distance == Approx(0.0717f).margin(1e-4f));
        REQUIRE(hit->penetration == 0);
    }

    SECTION("standing on it, it walks over its seam and lifts off freely, and meets it pressing down")
    {
        const auto standing = standing_at({-3, 1, -3});

        REQUIRE_FALSE(f.scene->sweep(standing, {1, 0, 0}, 6.0f).has_value());
        REQUIRE_FALSE(f.scene->sweep(standing, {1, 0, 1}, 6.0f).has_value());
        REQUIRE_FALSE(f.scene->sweep(standing, {0, 1, 0}, 6.0f).has_value());

        const auto pressed = f.scene->sweep(standing, {1, -1, 0}, 6.0f);

        REQUIRE(pressed.has_value());
        REQUIRE(pressed->distance == Approx(0.0f).margin(1e-4f));
        require_vector_near(pressed->normal, {0, 1, 0}, 1e-3f);
    }

    SECTION("sunk into it, it is met at once and told how deep, even moving out")
    {
        const auto hit = f.scene->sweep(standing_at({0, 0.8f, 0}), {0, 1, 0}, 5.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->distance == Approx(0.0f).margin(1e-4f));
        REQUIRE(hit->penetration == Approx(0.2f).margin(1e-3f));
        require_vector_near(hit->normal, {0, 1, 0}, 1e-3f);
    }

    SECTION("lying on its side, it lands a radius above the floor")
    {
        auto lying = standing_at({0, 5, 0});
        lying.rotation.set_from_euler({0, 0, std::numbers::pi_v<floating_point_type> / 2});

        const auto hit = f.scene->sweep(lying, {0, -1, 0}, 10.0f);

        REQUIRE(hit.has_value());
        REQUIRE(hit->distance == Approx(4.5f).margin(1e-3f));
    }
}

TEST_CASE("gdk::scene sweep lands on a heightfield", "[gdk::collision]")
{
    fixture f;
    matrix4x4_type identity;
    const auto pGround = f.scene->make_static_heightfield_collider(identity, make_flat_terrain(9, 9));

    const auto hit = f.scene->sweep(standing_at({4, 5, 4}), {0, -1, 0}, 10.0f);

    REQUIRE(hit.has_value());
    REQUIRE(hit->collider == const_collider_ptr_type(pGround));
    REQUIRE(hit->distance == Approx(4.0f).margin(1e-3f));
    require_vector_near(hit->normal, {0, 1, 0}, 1e-3f);
}

TEST_CASE("gdk::scene sweep carries a capsule standing on one floor onto the next in one go", "[gdk::collision]")
{
    fixture f;
    const auto pNear = f.scene->make_static_mesh_collider(placed_at({-2, 0, 0}), make_quad_mesh(2.0f));
    const auto pFar = f.scene->make_static_mesh_collider(placed_at({2, 0, 0}), make_quad_mesh(2.0f));

    const auto standing = standing_at({-1, 1, 0});

    REQUIRE(f.scene->sweep(standing, {0, -1, 0}, 1.0f)->collider == const_collider_ptr_type(pNear));
    REQUIRE(f.scene->sweep(standing_at({1, 1, 0}), {0, -1, 0}, 1.0f)->collider == const_collider_ptr_type(pFar));

    REQUIRE_FALSE(f.scene->sweep(standing, {1, 0, 0}, 2.0f).has_value());
    REQUIRE_FALSE(f.scene->sweep(standing, {1, 0, 0.5f}, 2.5f).has_value());
}

TEST_CASE("gdk::scene sweep brushes past a box's edge, and strikes one aimed at", "[gdk::collision]")
{
    fixture f;
    matrix4x4_type identity;
    const auto pBox = f.scene->make_static_aabb_collider(identity, {0.5f, 0.5f, 0.5f});

    SECTION("passing along a face it touches, it meets nothing")
    {
        REQUIRE_FALSE(f.scene->sweep(standing_at({-5, 0, 1}), {1, 0, 0}, 10.0f).has_value());
    }

    SECTION("aimed at a corner, it meets the edge where it should")
    {
        const auto hit = f.scene->sweep(standing_at({-5, 0, -5}), {1, 0, 1}, 10.0f);

        const auto halfRoot = 0.5f / std::numbers::sqrt2_v<floating_point_type>;

        REQUIRE(hit.has_value());
        REQUIRE(hit->collider == const_collider_ptr_type(pBox));
        REQUIRE(hit->distance == Approx((5.0f - 0.5f - halfRoot) * std::numbers::sqrt2_v<floating_point_type>).margin(1e-3f));
        require_vector_near(hit->normal, {-halfRoot * 2, 0, -halfRoot * 2}, 1e-3f);
    }
}

TEST_CASE("gdk::scene sweep carries a capsule held clear of two floors over the seam between them, a step at a time",
    "[gdk::collision]")
{
    fixture f;
    const auto pNear = f.scene->make_static_mesh_collider(placed_at({-2, 0, 0}), make_quad_mesh(2.0f));
    const auto pFar = f.scene->make_static_mesh_collider(placed_at({2, 0, 0}), make_quad_mesh(2.0f));

    auto walker = standing_at({-1, 1.01f, 0});

    REQUIRE(f.scene->sweep(walker, {0, -1, 0}, 1.0f)->collider == const_collider_ptr_type(pNear));

    for (int step = 0; step < 20; ++step) {
        INFO("step " << step << " from x " << walker.centre.x);
        REQUIRE_FALSE(f.scene->sweep(walker, {1, 0, 0}, 0.1f).has_value());
        walker.centre.x += 0.1f;
    }

    REQUIRE(f.scene->sweep(walker, {0, -1, 0}, 1.0f)->collider == const_collider_ptr_type(pFar));
}

TEST_CASE("gdk::scene sweep meets a surface its axis begins across", "[gdk::collision]")
{
    const auto surface = GENERATE(0, 1);
    INFO((surface ? "heightfield" : "mesh"));

    fixture f;
    const auto pSurface = surface
        ? const_collider_ptr_type(f.scene->make_static_heightfield_collider(matrix4x4_type::identity,
            make_heightfield_data(3, 3, std::vector<floating_point_type>(9, 0), {10, 10})))
        : const_collider_ptr_type(f.scene->make_static_mesh_collider(matrix4x4_type::identity, make_quad_mesh(10)));
    const auto pBeyond = f.scene->make_static_plane_collider([] {
        auto transform = matrix4x4_type::identity;
        transform.set_translation({6, 0, 0});
        transform.set_rotation(quaternion_type::from_euler({0, 0, std::numbers::pi_v<floating_point_type> / 2}));
        return transform;
    }());

    const vector3_type direction = GENERATE(vector3_type{1, 0, 0}, vector3_type{0, 1, 0}, vector3_type{0, -1, 0});

    SECTION("standing with most of it above, it comes out above")
    {
        for (const auto x : {-4.0f, -0.01f}) {
            const auto hit = f.scene->sweep(capsule{{x, 0.5f, -2}, 0.25f, 2}, direction, 20);

            REQUIRE(hit);
            REQUIRE(hit->collider == pSurface);
            REQUIRE(hit->distance == 0);
            REQUIRE(hit->penetration == Approx(1.75f).margin(1e-4f));
            require_vector_near(hit->normal, {0, 1, 0}, 1e-4f);
            require_vector_near(hit->point, {x, 0, -2}, 1e-4f);
        }
    }

    SECTION("with most of it below, it comes out below")
    {
        const auto hit = f.scene->sweep(capsule{{-4, -0.5f, 3}, 0.25f, 2}, direction, 20);

        REQUIRE(hit);
        REQUIRE(hit->collider == pSurface);
        REQUIRE(hit->distance == 0);
        REQUIRE(hit->penetration == Approx(1.75f).margin(1e-4f));
        require_vector_near(hit->normal, {0, -1, 0}, 1e-4f);
    }

    SECTION("halfway through, it goes back the way it came")
    {
        const auto hit = f.scene->sweep(capsule{{-4, 0, 3}, 0.25f, 2}, direction, 20);

        REQUIRE(hit);
        REQUIRE(hit->distance == 0);
        REQUIRE(hit->penetration == Approx(2.25f).margin(1e-4f));
        REQUIRE(std::abs(hit->normal.y) == Approx(1).margin(1e-4f));
        REQUIRE(hit->normal.dot_product(direction) <= 0);
    }
}

TEST_CASE("gdk::scene sweep comes out of a wall its axis stands in the plane of", "[gdk::collision]")
{
    fixture f;
    const auto pWall = f.scene->make_static_mesh_collider(matrix4x4_type::identity,
        make_mesh_data({{0, -5, -5}, {0, -5, 5}, {0, 5, 5}, {0, 5, -5}}, {0, 1, 2, 0, 2, 3}));

    const auto hit = f.scene->sweep(standing_at({0, 1, 2}), vector3_type{-1, 0, 3}, 2);

    REQUIRE(hit);
    REQUIRE(hit->distance == 0);
    REQUIRE(hit->penetration == Approx(0.5f).margin(1e-4f));
    require_vector_near(hit->normal, {1, 0, 0}, 1e-4f);
}

TEST_CASE("gdk::scene sweep slides over the seams of a flat surface it rests on", "[gdk::collision]")
{
    const auto surface = GENERATE(0, 1);
    INFO((surface ? "heightfield" : "mesh"));

    fixture f;
    const auto pSurface = surface
        ? const_collider_ptr_type(f.scene->make_static_heightfield_collider(matrix4x4_type::identity,
            make_heightfield_data(21, 21, std::vector<floating_point_type>(441, 0), {0.5f, 0.5f})))
        : const_collider_ptr_type(f.scene->make_static_mesh_collider(matrix4x4_type::identity, make_grid_mesh(20, 0.5f)));

    auto stopped = 0;

    for (int i = 0; i < 64; ++i) {
        const auto angle = static_cast<floating_point_type>(i) * 0.1f;

        for (const auto sunk : {0.0f, 1e-7f, 5e-7f})
            if (f.scene->sweep(standing_at({0.1f, 1 - sunk, 0.2f}), {std::cos(angle), 0, std::sin(angle)}, 3)) ++stopped;
    }

    REQUIRE(stopped == 0);
}

TEST_CASE("gdk::scene sweep does not overstep a slanting touch", "[gdk::collision]")
{
    fixture f;
    const auto pSurface = f.scene->make_static_mesh_collider(matrix4x4_type::identity, make_mesh_data(
        {{14.9484062f, 6.01998091f, 12.1487484f}, {13.9194012f, 5.41550255f, 13.1189308f},
            {14.918623f, 6.27511263f, 13.1481791f}}, {0, 1, 2}));

    const auto hit = f.scene->sweep(capsule{{14.1168871f, 4.38863564f, 14.7945728f}, 0.05f, 1.5f},
        {0.25924924f, 0, -0.965810537f}, 30);

    REQUIRE(hit);
    REQUIRE(hit->distance == Approx(1.958446f).margin(1e-3f));
}

TEST_CASE("gdk::scene sweep takes no direction or depth from a triangle too thin to have one", "[gdk::collision]")
{
    std::mt19937 random(5);
    const auto between = [&](const floating_point_type aLow, const floating_point_type aHigh) {
        return aLow + (aHigh - aLow) * (static_cast<floating_point_type>(random() >> 8) / 16777216.0f);
    };
    const auto direction = [&] {
        return vector3_type{between(-1, 1), between(-1, 1), between(-1, 1)}.normal();
    };

    const auto shape = GENERATE(0, 1, 2, 3, 4);
    constexpr std::array NAMES{"repeated", "repeated the other way", "all the same", "in line", "nearly in line"};
    INFO("corners " << NAMES[static_cast<std::size_t>(shape)]);

    for (int i = 0; i < 200; ++i) {
        const vector3_type on{between(-3, 3), between(-3, 3), between(-3, 3)};
        const auto along = direction();

        const auto a = shape == 2 ? on : on - along * between(0.1f, 3), b = shape == 2 ? on : on + along * between(0.1f, 3);
        const auto c = shape == 0 ? b : shape == 1 ? a : shape == 2 ? on
            : a + (b - a) * between(0, 1) + (shape == 3 ? vector3_type::zero : direction() * 1e-6f);

        const std::vector<vector3_type> sliver{a, b, c};
        const auto turned = quaternion_type::from_euler({between(-3, 3), between(-3, 3), between(-3, 3)}).normalized();
        const auto up = turned * vector3_type{0, 1, 0};

        INFO("round " << i);

        // begun with its axis through the sliver, and through a wall
        {
            const auto wallNormal = vector3_type{up.y, up.z, up.x} * 0.5f + up;
            const auto across = wallNormal.cross_product({up.z, up.x, -up.y}).normal() * 20.0f;
            const auto upward = wallNormal.cross_product(across).normal() * 20.0f;

            auto vertices = sliver;
            vertices.insert(vertices.end(), {on - across - upward, on + across - upward, on + upward});

            fixture alone, both;
            const auto pSliver = alone.scene->make_static_mesh_collider(matrix4x4_type::identity,
                make_mesh_data(sliver, {0, 1, 2}));
            const auto pBoth = both.scene->make_static_mesh_collider(matrix4x4_type::identity,
                make_mesh_data(vertices, {0, 1, 2, 3, 4, 5}));

            const capsule body{on + up * 0.4f, 0.25f, 1, turned};

            const auto hit = alone.scene->sweep(body, along, 1);
            REQUIRE(hit);
            REQUIRE(hit->distance == 0);
            REQUIRE(hit->normal.length() == Approx(1).margin(1e-4f));
            REQUIRE(hit->penetration == Approx(0.25f).margin(1e-4f));

            const auto wallHit = both.scene->sweep(body, along, 1);
            const auto facing = wallNormal.normal();
            REQUIRE(wallHit);
            REQUIRE(wallHit->distance == 0);
            REQUIRE(wallHit->penetration == Approx(0.25f + 0.6f * up.dot_product(facing)).margin(1e-3f));
            require_vector_near(wallHit->normal, facing, 1e-3f);
        }

        // aimed at it from outside
        {
            fixture f;
            const auto pSliver = f.scene->make_static_mesh_collider(matrix4x4_type::identity,
                make_mesh_data(sliver, {0, 1, 2}));

            const auto toward = direction();
            const capsule body{on - toward * 5.0f, 0.25f, 1, turned};
            const auto hit = f.scene->sweep(body, toward, 8);

            REQUIRE(hit);
            REQUIRE(hit->normal.length() == Approx(1).margin(1e-4f));

            const auto centre = body.centre + toward * hit->distance;
            REQUIRE(distance_between(precisely(centre - up), precisely(centre + up), precisely(a), precisely(b))
                == Approx(0.25).margin(1e-4));
        }
    }
}

TEST_CASE("gdk::scene sweep meets a triangle with a corner repeated as the line it is", "[gdk::collision]")
{
    // A build with fused multiply-add gave these triangles a face made of rounding, or a normal of zero.
    struct sample final {
        capsule body;
        vector3_type direction;
        std::vector<vector3_type> corners;
        floating_point_type distance;
    };

    const std::vector<sample> samples{
        {{{1.01840019f, 0.136851847f, 0.989890456f}, 0.3f, 3, {-0.264943838f, 0, 0.483151913f, 0.834487259f}},
            {0.995824277f, 0, 0.0912906453f}, {{-0.435536742f, 0.844985247f, 0.192601562f},
            {-0.435536742f, 0.844985247f, 0.192601562f}, {-0.620180964f, 0.934915364f, 0.091349043f}}, 0},
        {{{-2.04025602f, -2.85866404f, 0.372621059f}, 0.05f, 1.5f,
            {-0.41466549f, 0.482373953f, 0.659583807f, 0.400396079f}}, {-0.186382279f, 0.972822547f, -0.137396902f},
            {{-2.06326699f, -0.121054642f, 0.0545759164f}, {-0.518318117f, -2.6385076f, -0.119523883f},
            {-0.518318117f, -2.6385076f, -0.119523883f}}, 0.0340546f},
        {{{-2.44022799f, 2.18516016f, 1.26155996f}, 0.5f, 0.05f}, {0.767411828f, 0, 0.641154528f},
            {{-2.01946878f, 2.22503042f, 2.36502647f}, {-0.287424356f, 3.56013703f, -0.0557104126f},
            {-0.287424356f, 3.56013703f, -0.0557104126f}}, 0.5477637f}};

    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto &[body, direction, corners, distance] = samples[i];
        INFO("sample " << i);

        fixture f;
        const auto pLine = f.scene->make_static_mesh_collider(matrix4x4_type::identity,
            make_mesh_data(corners, {0, 1, 2}));

        const auto hit = f.scene->sweep(body, direction, 30);

        REQUIRE(hit);
        REQUIRE(hit->distance == Approx(distance).margin(1e-4f));
        REQUIRE(hit->normal.length() == Approx(1).margin(1e-4f));
    }
}

TEST_CASE("gdk::scene sweep finds the first true touch of a rough surface", "[gdk::collision]")
{
    constexpr std::size_t SAMPLES = 9;
    constexpr floating_point_type CELL = 1.25f;

    std::mt19937 random(11);
    std::vector<floating_point_type> heights(SAMPLES * SAMPLES);
    for (auto &height : heights) height = static_cast<floating_point_type>(random() % 4) * 0.5f;

    const auto corner = [&](const std::size_t aColumn, const std::size_t aRow) {
        return vector3_type{(static_cast<floating_point_type>(aColumn) - 4) * CELL, heights[aRow * SAMPLES + aColumn],
            (static_cast<floating_point_type>(aRow) - 4) * CELL};
    };

    std::vector<vector3_type> vertices;
    std::vector<precise_triangle> triangles;

    for (std::size_t row = 0; row + 1 < SAMPLES; ++row)
        for (std::size_t column = 0; column + 1 < SAMPLES; ++column)
            for (const auto &triangle : {std::array{corner(column, row), corner(column + 1, row), corner(column + 1, row + 1)},
                std::array{corner(column, row), corner(column + 1, row + 1), corner(column, row + 1)}}) {
                vertices.insert(vertices.end(), triangle.begin(), triangle.end());
                triangles.push_back({precisely(triangle[0]), precisely(triangle[1]), precisely(triangle[2])});
            }

    fixture f;

    SECTION("a mesh")
    {
        std::vector<std::uint32_t> indices(vertices.size());
        for (std::uint32_t i = 0; i < indices.size(); ++i) indices[i] = i;

        const auto pSurface = f.scene->make_static_mesh_collider(matrix4x4_type::identity,
            make_mesh_data(vertices, indices));

        require_first_touches(*f.scene, triangles);
    }

    SECTION("a heightfield")
    {
        const auto pSurface = f.scene->make_static_heightfield_collider(matrix4x4_type::identity,
            make_heightfield_data(SAMPLES, SAMPLES, heights, {CELL, CELL}));

        require_first_touches(*f.scene, triangles);
    }
}

TEST_CASE("gdk::scene sweep meets a triangle that a mesh holds twice as it does one held once", "[gdk::collision]")
{
    const auto tuning = GENERATE(mesh_tuning::fast_build, mesh_tuning::fast_query);
    const auto radius = GENERATE(0.05f, 0.4f);
    const auto halfHeight = GENERATE(0.0f, 0.5f);

    const std::vector<vector3_type> corners{{-1, 0, -1}, {1, 0.2f, -1}, {0, 0, 1}};

    fixture once, twice;
    const auto pOnce = once.scene->make_static_mesh_collider(matrix4x4_type::identity,
        make_mesh_data(corners, {0, 1, 2}, 1e-4f, tuning));
    const auto pTwice = twice.scene->make_static_mesh_collider(matrix4x4_type::identity,
        make_mesh_data(corners, {0, 1, 2, 1, 2, 0}, 1e-4f, tuning));

    const auto centre = (corners[0] + corners[1] + corners[2]) / 3.0f;

    // level with the edge, from outside it and from above and below
    for (std::size_t edge = 0; edge < 3; ++edge)
        for (const auto along : {0.1f, 0.5f, 0.8f})
            for (const auto up : {-1.0f, -0.1f, 0.0f, 0.1f, 1.0f}) {
                const auto on = corners[edge] + (corners[(edge + 1) % 3] - corners[edge]) * along;
                const auto outward = (on - centre).normal() + vector3_type{0, up, 0};

                const capsule body{on + outward * 3.0f, radius, halfHeight};

                const auto expected = once.scene->sweep(body, outward * -1.0f, 5);
                const auto hit = twice.scene->sweep(body, outward * -1.0f, 5);

                INFO("edge " << edge << ", " << along << " along it, coming from " << up);
                REQUIRE(expected);
                REQUIRE(hit);
                REQUIRE(hit->distance == Approx(expected->distance).margin(1e-4f));
                require_vector_near(hit->normal, expected->normal, 1e-3f);
            }
}

TEST_CASE("gdk::scene sweep misses no triangle of a large surface, however it is placed", "[gdk::collision]")
{
    std::mt19937 random(11);
    const auto between = [&](const floating_point_type aLow, const floating_point_type aHigh) {
        return aLow + (aHigh - aLow) * (static_cast<floating_point_type>(random() >> 8) / 16777216.0f);
    };

    const bool turned = GENERATE(false, true);
    INFO((turned ? "turned" : "upright"));

    const auto rotation = turned ? quaternion_type::from_euler({0.4f, 1.1f, -0.3f}).normalized() : quaternion_type::identity;
    const auto position = turned ? vector3_type{0.7f, -0.4f, 0.2f} : vector3_type::zero;

    matrix4x4_type transform;
    transform.set_translation(position);
    if (turned) transform.set_rotation(rotation);

    std::vector<precise_triangle> triangles;
    const auto add = [&](const vector3_type &a, const vector3_type &b, const vector3_type &c) {
        triangles.push_back({precisely(position + rotation * a), precisely(position + rotation * b), precisely(position + rotation * c)});
    };

    constexpr int SWEEPS = 150;

    fixture f;

    SECTION("a mesh of large and small triangles")
    {
        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;

        while (triangles.size() < 500) {
            const auto size = triangles.size() % 50 == 0 ? 4.0f : between(0.1f, 0.5f);
            const vector3_type centre{between(-6, 6), between(-4, 4), between(-6, 6)};

            const auto corner = [&] { return centre + vector3_type{between(-size, size), between(-size, size), between(-size, size)}; };
            const auto a = corner(), b = corner(), c = corner();

            if ((b - a).cross_product(c - a).length() < 0.2f * size * size) continue;

            for (const auto &each : {a, b, c}) {
                indices.push_back(static_cast<std::uint32_t>(indices.size()));
                vertices.push_back(each);
            }

            add(a, b, c);
        }

        const auto pSurface = f.scene->make_static_mesh_collider(transform, make_mesh_data(vertices, indices));

        require_first_touches(*f.scene, triangles, SWEEPS);
    }

    SECTION("a heightfield")
    {
        constexpr std::size_t COLUMNS = 26, ROWS = 11;
        const vector2_type cell{0.4f, 1};

        std::vector<floating_point_type> heights(COLUMNS * ROWS);
        for (auto &height : heights) height = between(0, 0.8f);

        const auto pData = make_heightfield_data(COLUMNS, ROWS, heights, cell);
        const auto &data = dynamic_cast<const impl_heightfield_data &>(*pData);

        for (std::uint32_t i = 0; i < data.triangle_count(); ++i) {
            vector3_type a, b, c;

            data.triangle(i, a, b, c);
            add(a, b, c);
        }

        const auto pSurface = f.scene->make_static_heightfield_collider(transform, pData);

        require_first_touches(*f.scene, triangles, SWEEPS);
    }
}
