// © Joseph Cameron - MIT License

#include <jfc/catch.hpp>

#include <gdk/collisions/mesh_collider.h>
#include <gdk/collisions/scene.h>
#include <gdk/collisions/sphere_collider.h>
#include <gdk/collisions/std_kernels.h>
#include <gdk/collisions/impl_collider.h>
#include <gdk/collisions/impl_mover_tree.h>
#include <gdk/collisions/impl_static_grid.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <random>
#include <vector>

using namespace gdk::collisions;

namespace {
    constexpr delta_time_type DELTA_TIME = 1.0f / 60.0f;

    struct fixture final {
        scene_ptr_type pScene = make_scene(nullptr, nullptr);
        std::vector<sphere_collider_ptr_type> handles;
        std::vector<impl_collider_ptr_type> bodies;

        void add(const vector3_type &aPosition, const floating_point_type aRadius,
            const vector3_type &aVelocity = vector3_type::zero) {
            auto pSphere = pScene->make_sphere_collider();
            pSphere->set_radius(aRadius);
            pSphere->set_position(aPosition);
            pSphere->set_velocity(aVelocity);

            handles.push_back(pSphere);
            bodies.push_back(std::dynamic_pointer_cast<impl_collider>(pSphere));
        }

        [[nodiscard]] bounds swept(const std::uint32_t aRow) const {
            const auto standing = bodies[aRow]->world_bounds();
            const auto sweep = bodies[aRow]->velocity() * DELTA_TIME;

            return bounds{vector3_type::min(standing.min, standing.min + sweep),
                vector3_type::max(standing.max, standing.max + sweep)};
        }

        [[nodiscard]] std::uint32_t size() const { return static_cast<std::uint32_t>(bodies.size()); }
    };

    [[nodiscard]] fixture make_fixture() { return fixture{}; }

    [[nodiscard]] std::vector<std::uint32_t> met_by(const impl_static_grid &aGrid, const bounds &aQuery,
        const std::uint32_t aExclude) {
        impl_row_set seen;
        std::vector<std::uint32_t> rows;

        aGrid.visit_overlapping(aQuery, seen, [&](const std::uint32_t aRow) {
            if (aRow != aExclude) rows.push_back(aRow);
            return false;
        });

        std::sort(rows.begin(), rows.end());
        return rows;
    }

    [[nodiscard]] std::vector<std::uint32_t> met_by(const impl_mover_tree &aTree, const bounds &aQuery,
        const std::uint32_t aExclude) {
        std::vector<std::uint32_t> rows;

        aTree.gather(aQuery, aExclude, rows);

        std::sort(rows.begin(), rows.end());
        return rows;
    }

    void fill(impl_mover_tree &aTree, const fixture &aFixture) {
        aTree.reset(aFixture.size());

        for (std::uint32_t row = 0; row < aFixture.size(); ++row)
            aTree.place(row, aFixture.swept(row), aFixture.bodies[row]->world_bounds());

        aTree.build();
    }

    [[nodiscard]] std::size_t compare_grids(const fixture &aFixture) {
        const std_kernels_policy policy;

        impl_static_grid staticGrid(policy);
        impl_mover_tree movers(policy);

        for (std::uint32_t row = 0; row < aFixture.size(); ++row) staticGrid.insert(row, aFixture.swept(row));

        fill(movers, aFixture);

        std::size_t total = 0;

        for (std::uint32_t row = 0; row < aFixture.size(); ++row) {
            const auto query = aFixture.swept(row);
            const auto fromStatic = met_by(staticGrid, query, row);
            const auto fromMovers = met_by(movers, query, row);

            REQUIRE(std::includes(fromStatic.begin(), fromStatic.end(), fromMovers.begin(), fromMovers.end()));

            for (std::uint32_t other = 0; other < aFixture.size(); ++other)
                if (other != row && bounds_overlap(query, aFixture.swept(other)))
                    REQUIRE(std::binary_search(fromMovers.begin(), fromMovers.end(), other));

            total += fromMovers.size();
        }

        return total;
    }
}

TEST_CASE("gdk::impl_mover_tree agrees with the static grid on a sparse field",
    "[gdk::collision]") {
    auto fixture = make_fixture();

    for (int x = 0; x < 12; ++x)
        for (int z = 0; z < 12; ++z)
            fixture.add({137.0f + x * 4.0f, 3.0f, -211.0f + z * 4.0f}, 0.5f);

    fixture.add({50.0f, 3.0f, 50.0f}, 0.5f);
    fixture.add({50.4f, 3.0f, 50.0f}, 0.5f);

    REQUIRE(compare_grids(fixture) >= 2);
}

TEST_CASE("gdk::impl_mover_tree agrees with the static grid on a dense field",
    "[gdk::collision]") {
    auto fixture = make_fixture();

    for (int x = 0; x < 10; ++x)
        for (int y = 0; y < 4; ++y)
            for (int z = 0; z < 10; ++z)
                fixture.add({71.0f + x * 0.6f, 5.0f + y * 0.6f, -33.0f + z * 0.6f}, 0.5f);

    REQUIRE(compare_grids(fixture) > 400);
}

TEST_CASE("gdk::impl_mover_tree agrees with the static grid on mixed body sizes",
    "[gdk::collision]") {
    auto fixture = make_fixture();

    for (int i = 0; i < 40; ++i)
        fixture.add({100.0f + i * 1.7f, 4.0f, 55.0f}, 0.25f + i * 0.35f);

    fixture.add({100.0f, 4.0f, 55.0f}, 40.0f);

    REQUIRE(compare_grids(fixture) > 41);
}

TEST_CASE("gdk::impl_mover_tree agrees with the static grid on swept bounds",
    "[gdk::collision]") {
    auto fixture = make_fixture();

    for (int i = 0; i < 60; ++i)
        fixture.add({20.0f + i * 2.0f, 9.0f, -14.0f}, 0.5f, {0.0f, -240.0f, 40.0f});

    fixture.add({21.0f, 5.0f, -13.0f}, 0.5f);

    REQUIRE(compare_grids(fixture) >= 1);
}

TEST_CASE("gdk::impl_mover_tree finds bodies where they are once a scene has spread out", "[gdk::collision]") {
    auto fixture = make_fixture();

    for (int x = 0; x < 20; ++x)
        for (int z = 0; z < 20; ++z)
            fixture.add({80.0f + x * 0.5f, 6.0f, 44.0f + z * 0.5f}, 0.5f);

    const std_kernels_policy policy;
    impl_mover_tree tree(policy);

    fill(tree, fixture);

    for (std::size_t i = 0; i < fixture.handles.size(); ++i)
        fixture.handles[i]->set_position({static_cast<floating_point_type>(i) * 37.0f,
            6.0f, static_cast<floating_point_type>(i) * 23.0f});

    fixture.handles.back()->set_position(fixture.handles.front()->transform().translation());

    fill(tree, fixture);

    for (std::uint32_t row = 0; row < fixture.size(); ++row)
        REQUIRE(met_by(tree, fixture.swept(row), row).size() == (row == 0 || row + 1 == fixture.size() ? 1 : 0));

    REQUIRE(compare_grids(fixture) == 2);
}

TEST_CASE("gdk::impl_mover_tree reports nothing between reset and build",
    "[gdk::collision]") {
    auto fixture = make_fixture();

    for (int i = 0; i < 30; ++i) fixture.add({12.0f + i * 0.4f, 2.0f, 9.0f}, 0.5f);

    const std_kernels_policy policy;
    impl_mover_tree tree(policy);

    fill(tree, fixture);

    REQUIRE(met_by(tree, fixture.swept(0), 0).size() > 0);

    tree.reset(fixture.size());

    REQUIRE(met_by(tree, fixture.swept(0), 0).empty());
}

TEST_CASE("gdk::impl_collider bounds a mesh by its own corners, not round where its collider is", "[gdk::collision]") {
    auto pScene = make_scene(nullptr, nullptr);

    const auto pMesh = make_mesh_data(
        {{64, 4, 64}, {80, 4, 64}, {80, 4, 80}, {64, 4, 80}}, {0, 1, 2, 0, 2, 3});

    const auto pGround = pScene->make_static_mesh_collider(matrix4x4_type::identity, pMesh);
    const auto extent = std::dynamic_pointer_cast<const impl_collider>(pGround)->world_bounds();

    CHECK(extent.min.x == Approx(64));
    CHECK(extent.max.x == Approx(80));
    CHECK(extent.min.z == Approx(64));
    CHECK(extent.max.z == Approx(80));
    CHECK(extent.min.y == Approx(4));

    const std_kernels_policy policy;
    impl_static_grid grid(policy);

    constexpr std::uint32_t GROUND = 1000;

    grid.insert(GROUND, extent);

    auto fixture = make_fixture();
    fixture.add({0, 4.5f, 0}, 0.5f);
    fixture.add({70, 4.5f, 70}, 0.5f);

    CHECK(met_by(grid, fixture.swept(0), 0).empty());
    CHECK(met_by(grid, fixture.swept(1), 1).size() == 1);

    SECTION("and forgets it once removed") {
        grid.remove(GROUND);

        CHECK(met_by(grid, fixture.swept(1), 1).empty());
    }
}

TEST_CASE("gdk::impl_mover_tree answers a moving body to a query its sweep could turn it into",
    "[gdk::collision]") {
    auto fixture = make_fixture();

    fixture.add({0, 4, 0}, 0.5f, {60, 0, 0});
    fixture.add({0.5f, 4, 1.3f}, 0.5f);

    const std_kernels_policy policy;
    impl_mover_tree tree(policy);

    fill(tree, fixture);

    REQUIRE(fixture.swept(0).max.z < fixture.swept(1).min.z);

    const auto met = met_by(tree, fixture.swept(1), 1);

    CHECK(std::find(met.begin(), met.end(), 0u) != met.end());

    fixture.add({0.5f, 4, 4.0f}, 0.5f);

    impl_mover_tree again(policy);

    fill(again, fixture);

    const auto far = met_by(again, fixture.swept(2), 2);

    CHECK(std::find(far.begin(), far.end(), 0u) == far.end());
}

TEST_CASE("gdk::impl_mover_tree finds what reaches a query and shares its cells, whatever the bounds", "[gdk::collision]") {
    constexpr auto FAR = std::numeric_limits<floating_point_type>::infinity();
    constexpr auto UNKNOWN = std::numeric_limits<floating_point_type>::quiet_NaN();

    const std_kernels_policy policy;
    const auto cell = policy.BROAD_PHASE_CELL_SIZE;

    std::mt19937 random(11);
    std::uniform_real_distribution<floating_point_type> share(0, 1);

    const auto somewhere = [&] {
        const vector3_type at{share(random) * 20, share(random) * 20, share(random) * 20};
        const auto size = share(random) < 0.05f ? 60.0f : 2.0f;

        bounds out{at, at + vector3_type{share(random), share(random), share(random)} * size};

        const auto kind = share(random);
        if (kind < 0.05f) std::swap(out.min, out.max);
        else if (kind < 0.10f) out.max.x = FAR;
        else if (kind < 0.13f) out = {{-FAR, -FAR, -FAR}, {FAR, FAR, FAR}};
        else if (kind < 0.20f) out.min.y = UNKNOWN;

        return out;
    };

    const auto is_binned = [&](const bounds &aBounds) {
        return bounds_are_finite(aBounds) && broadphase_cell_span(broadphase_cell_coord(cell, aBounds.min),
            broadphase_cell_coord(cell, aBounds.max)) <= policy.BROAD_PHASE_MAX_CELLS_PER_BODY;
    };

    const auto shares_a_cell = [&](const bounds &aFirst, const bounds &aSecond) {
        const auto low = broadphase_cell_coord(cell, vector3_type::max(aFirst.min, aSecond.min));
        const auto high = broadphase_cell_coord(cell, vector3_type::min(aFirst.max, aSecond.max));

        return low.x <= high.x && low.y <= high.y && low.z <= high.z;
    };

    impl_mover_tree tree(policy);
    std::size_t met = 0;

    for (int round = 0; round < 6; ++round) {
        std::vector<bounds> placed;
        for (int i = 0; i < 300; ++i) placed.push_back(somewhere());

        tree.reset(static_cast<std::uint32_t>(placed.size()));
        for (std::uint32_t row = 0; row < placed.size(); ++row) tree.place(row, placed[row], placed[row]);
        tree.build();

        for (std::uint32_t i = 0; i < 300; ++i) {
            const auto query = i % 2 ? placed[i] : somewhere();

            std::vector<std::uint32_t> expected;

            for (std::uint32_t row = 0; row < placed.size(); ++row)
                if (row != i && bounds_overlap(placed[row], query) && (!is_binned(placed[row])
                    || (bounds_are_finite(query) && shares_a_cell(placed[row], query)))) expected.push_back(row);

            REQUIRE(met_by(tree, query, i) == expected);
            met += expected.size();
        }
    }

    REQUIRE(met > 5000);
}

TEST_CASE("gdk::impl_static_grid holds what shares a cell with a query in cells_of", "[gdk::collision]") {
    std_kernels_policy policy;
    policy.BROAD_PHASE_CELL_SIZE = 1.7f;

    std::mt19937 random(5);
    std::uniform_real_distribution<floating_point_type> share(0, 1);

    std::size_t shared = 0;

    for (const auto scale : {3.0f, 900.0f, 4e9f}) {
        impl_static_grid grid(policy);
        std::vector<bounds> placed;

        const auto somewhere = [&] {
            const vector3_type at{(share(random) - 0.5f) * scale, share(random) * 2, share(random) * 2};
            return bounds{at, at + vector3_type{share(random), share(random), share(random)}};
        };

        for (std::uint32_t row = 0; row < 200; ++row) {
            placed.push_back(somewhere());
            grid.insert(row, placed.back());
        }

        for (int i = 0; i < 200; ++i) {
            const auto reach = grid.reach_of(somewhere());
            const auto cells = grid.cells_of(reach);
            const auto rounding = scale * 1e-5f;

            for (std::uint32_t row = 0; row < placed.size(); ++row) {
                if (!grid.visits_overlapping(row, reach)) continue;

                const vector3_type room{rounding, rounding, rounding};
                REQUIRE(bounds_overlap({placed[row].min - room, placed[row].max + room}, cells));
                ++shared;
            }
        }
    }

    REQUIRE(shared > 1000);
}

TEST_CASE("gdk::broadphase_cell_span counts no more cells than it can", "[gdk::collision]") {
    CHECK(broadphase_cell_span({0, 0, 0}, {1, 2, 3}) == 24);
    CHECK(broadphase_cell_span({1, 0, 0}, {0, 9, 9}) == 0);

    constexpr int FAR = 1 << 30;

    REQUIRE(broadphase_cell_span({-FAR, -FAR, -FAR}, {FAR, FAR, FAR}) == std::numeric_limits<std::uint64_t>::max());
    REQUIRE(broadphase_cell_span({-FAR, -FAR, 0}, {FAR, FAR, 3}) == std::numeric_limits<std::uint64_t>::max());

    SECTION("so that a query can go on for as long as it likes") {
        auto pScene = make_scene(nullptr, nullptr);
        const auto pTarget = pScene->make_static_sphere_collider(matrix4x4_type::identity, 1);

        capsule shape;
        shape.centre = {-5, -5, -5};
        shape.radius = shape.half_height = 0.5f;

        const auto hit = pScene->sweep_static(shape, {1, 1, 1}, 1e18f);

        REQUIRE(hit);
        CHECK(hit->collider == const_collider_ptr_type(pTarget));
    }
}

TEST_CASE("gdk::impl_static_grid tells which rows a ray surely comes to", "[gdk::collision][raycast]") {
    std::mt19937 random(6);
    const auto between = [&](const floating_point_type aLow, const floating_point_type aHigh) {
        return aLow + (aHigh - aLow) * static_cast<floating_point_type>(random() >> 8) / 16777216.0f;
    };

    const std_kernels_policy policy;
    impl_static_grid grid(policy);

    // a floor lying on the edge of its cells, and enough elsewhere that a walk of the cells is worth its while
    grid.insert(0, {{-10, -10, -10}, {10, 0, 10}});
    for (std::uint32_t row = 1; row < 400; ++row) {
        const auto at = 20 + 5 * static_cast<floating_point_type>(row);
        grid.insert(row, {{at, 0, 0}, {at + 1, 1, 1}});
    }

    std::size_t wrong = 0, sure = 0;

    for (int each = 0; each < 500; ++each) {
        const vector3_type origin{between(-9, 9), between(0.01f, 9), between(-9, 9)};
        const vector3_type target{between(-10, 10), 0, between(-10, 10)};

        const auto distance = (target - origin).length();
        const auto direction = (target - origin) * (1 / distance);

        if (!grid.surely_visits_along_ray(0, origin, direction, distance * 2, distance)) continue;

        ++sure;

        impl_row_set seen;
        bool visited = false;

        grid.visit_along_ray(origin, direction, distance * 2, seen, [&](const std::uint32_t aRow) {
            visited = visited || aRow == 0;
            return visited ? distance : std::numeric_limits<floating_point_type>::max();
        });

        if (!visited) ++wrong;
    }

    REQUIRE(wrong == 0);
    REQUIRE(sure > 450);
}
