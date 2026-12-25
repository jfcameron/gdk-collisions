// © Joseph Cameron - MIT License

#include <jfc/catch.hpp>

#include <gdk/collisions/impl_bounds_index.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <vector>

using namespace gdk::collisions;

namespace {
    constexpr auto ENDLESS = std::numeric_limits<floating_point_type>::infinity();

    //! more queries than any index looks through every row for
    constexpr int MANY = 100;

    struct world final {
        std::mt19937 random{7};
        std::vector<std::optional<bounds>> rows;
        impl_bounds_index index;

        [[nodiscard]] floating_point_type between(const floating_point_type aLow, const floating_point_type aHigh) {
            return aLow + (aHigh - aLow) * static_cast<floating_point_type>(random() % 65536) / 65536;
        }

        [[nodiscard]] vector3_type point(const floating_point_type aReach) {
            const auto x = between(-aReach, aReach), y = between(-aReach, aReach), z = between(-aReach, aReach);
            return {x, y, z};
        }

        void place(const std::uint32_t aRow) {
            const auto centre = point(40);
            const vector3_type half{between(0, 3), between(0, 3), between(0, 3)};

            if (aRow >= rows.size()) rows.resize(aRow + 1);

            rows[aRow] = bounds{centre - half, centre + half};
            index.place(aRow, *rows[aRow], {});
        }

        void remove(const std::uint32_t aRow) {
            rows[aRow].reset();
            index.remove(aRow);
        }

        [[nodiscard]] std::vector<std::uint32_t> visited(const vector3_type &aOrigin, const vector3_type &aDirection,
            const vector3_type &aHalf, const floating_point_type aDistance) const {
            std::vector<std::uint32_t> out, unordered;

            const bounds_path path(aOrigin, aDirection, aHalf, 0);

            index.visit_path(path, aDistance, [&](const std::uint32_t aRow) {
                out.push_back(aRow);
                return aDistance;
            });

            index.visit_all(path, aDistance, [&](const std::uint32_t aRow) { unordered.push_back(aRow); });

            std::sort(out.begin(), out.end());
            std::sort(unordered.begin(), unordered.end());
            REQUIRE(unordered == out);

            return out;
        }

        /// \brief ask along a random path, and check that every row met by a step along it was visited, and no row twice
        void check() {
            const auto origin = point(50), direction = point(1).normal();
            const auto half = between(0, 1) < 0.5f ? vector3_type::zero : vector3_type{0.4f, 0.9f, 0.4f};
            const auto distance = between(0, 60);

            const auto found = visited(origin, direction, half, distance);

            REQUIRE(std::adjacent_find(found.begin(), found.end()) == found.end());

            auto missed = 0;

            for (std::uint32_t row = 0; row < rows.size(); ++row) {
                if (!rows[row] || std::binary_search(found.begin(), found.end(), row)) continue;

                for (floating_point_type at = 0; at <= distance; at += 0.5f) {
                    const auto low = origin + direction * at - half, high = origin + direction * at + half;

                    if (low.x <= rows[row]->max.x && high.x >= rows[row]->min.x
                        && low.y <= rows[row]->max.y && high.y >= rows[row]->min.y
                        && low.z <= rows[row]->max.z && high.z >= rows[row]->min.z) ++missed;
                }
            }

            REQUIRE(missed == 0);
        }
    };
}

TEST_CASE("gdk::impl_bounds_index visits every row a path meets, however rows change", "[gdk::collision]") {
    const auto rows = GENERATE(std::uint32_t{1}, std::uint32_t{20}, std::uint32_t{200}, std::uint32_t{600});

    world world;

    for (std::uint32_t row = 0; row < rows; ++row) world.place(row);
    for (int i = 0; i < MANY; ++i) world.check();

    SECTION("a few at a time") {
        for (int i = 0; i < 400; ++i) {
            const auto row = static_cast<std::uint32_t>(world.random() % world.rows.size());

            if (i % 5 == 0) world.remove(row);
            else if (i % 5 == 1) world.place(static_cast<std::uint32_t>(world.rows.size()));
            else world.place(row);

            world.check();
        }
    }

    SECTION("all at once") {
        for (int i = 0; i < 4; ++i) {
            for (std::uint32_t row = 0; row < rows; ++row) world.place(row);
            for (int j = 0; j < MANY; ++j) world.check();
        }
    }

    SECTION("and none once cleared") {
        world.index.clear();

        CHECK(world.visited(vector3_type::zero, {1, 0, 0}, {100, 100, 100}, 100).empty());
    }
}

TEST_CASE("gdk::impl_bounds_index passes most rows by", "[gdk::collision]") {
    world world;

    for (std::uint32_t row = 0; row < 600; ++row) world.place(row);

    for (int i = 0; i < MANY; ++i)
        CHECK(world.visited(world.point(40), {0, 1, 0}, vector3_type::zero, 5).size() < 30);
}

TEST_CASE("gdk::impl_bounds_index does not find a row where it was", "[gdk::collision]") {
    world world;

    for (std::uint32_t row = 0; row < 600; ++row) world.place(row);
    for (int i = 0; i < MANY; ++i) world.check();

    for (std::uint32_t row = 0; row < 50; ++row) {
        const auto centre = (world.rows[row]->min + world.rows[row]->max) * 0.5f;

        const auto found = [&] {
            const auto rows = world.visited(centre, {0, 1, 0}, vector3_type::zero, 1);
            return std::binary_search(rows.begin(), rows.end(), row);
        };

        REQUIRE(found());

        if (row % 2) world.remove(row);
        else world.index.place(row, bounds{{500, 0, 0}, {501, 1, 1}}, {});

        REQUIRE_FALSE(found());
    }
}

TEST_CASE("gdk::impl_bounds_index lets every path meet what its bounds cannot place", "[gdk::collision]") {
    world world;

    for (std::uint32_t row = 0; row < 100; ++row) world.place(row);

    const auto everywhere = [&] {
        return world.visited({500, 500, 500}, {1, 0, 0}, vector3_type::zero, 1) == std::vector<std::uint32_t>{3};
    };

    SECTION("bounds without end") {
        world.index.place(3, bounds{{-ENDLESS, -ENDLESS, -ENDLESS}, {ENDLESS, 0, ENDLESS}}, {});

        for (int i = 0; i < MANY; ++i) REQUIRE(everywhere());
    }

    SECTION("a part measured backwards") {
        const std::vector<part_record> parts{{shape_kind::sphere, {-1, 0, 0}}};
        world.index.place(3, bounds{{1, 1, 1}, {-1, -1, -1}}, parts);

        for (int i = 0; i < MANY; ++i) REQUIRE(everywhere());
    }
}

TEST_CASE("gdk::impl_bounds_index rules nothing out for a path that is not finite", "[gdk::collision]") {
    world world;

    for (std::uint32_t row = 0; row < 100; ++row) world.place(row);

    CHECK(world.visited({ENDLESS, 0, 0}, {1, 0, 0}, vector3_type::zero, 1).size() == 100);
}
