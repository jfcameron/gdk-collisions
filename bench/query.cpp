// © Joseph Cameron - MIT License

#include <gdk/collisions/capsule.h>
#include <gdk/collisions/heightfield_collider.h>
#include <gdk/collisions/heightfield_data.h>
#include <gdk/collisions/mesh_collider.h>
#include <gdk/collisions/mesh_data.h>
#include <gdk/collisions/scene.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <vector>

// Rays and capsule sweeps against one large surface, in microseconds a query.

namespace {
    using namespace gdk::collisions;
    using clock_type = std::chrono::steady_clock;

    constexpr int QUERIES = 2000;
    constexpr int ROUNDS = 7;

    class dice final {
    public:
        [[nodiscard]] floating_point_type between(const floating_point_type aLow, const floating_point_type aHigh) {
            return aLow + (aHigh - aLow) * static_cast<floating_point_type>(m_Engine() >> 8) / 16777216.0f;
        }

        [[nodiscard]] vector3_type direction() {
            for (;;) {
                const vector3_type out{between(-1, 1), between(-1, 1), between(-1, 1)};

                if (const auto length = out.length(); length > 0.1f && length < 1) return out * (1 / length);
            }
        }

    private:
        std::mt19937 m_Engine{5};
    };

    struct query final {
        vector3_type origin;
        vector3_type direction;
    };

    enum class heading { any, level, down };

    [[nodiscard]] std::vector<query> make_queries(const heading aHeading, const floating_point_type aHalfWidth) {
        dice dice;
        std::vector<query> out(QUERIES);

        for (auto &each : out) {
            each.origin = {dice.between(-aHalfWidth, aHalfWidth), dice.between(0, 12), dice.between(-aHalfWidth, aHalfWidth)};
            each.direction = dice.direction();

            if (aHeading == heading::level) each.direction = vector3_type{each.direction.x, 0, each.direction.z}.normal();
            if (aHeading == heading::down) each.direction = {0, -1, 0};
        }

        return out;
    }

    template <typename ask_type>
    void measure(const char *const pName, const std::vector<query> &aQueries, const ask_type &aAsk) {
        auto best = std::numeric_limits<double>::infinity();
        std::size_t hits = 0;

        for (int round = 0; round < ROUNDS; ++round) {
            hits = 0;

            const auto start = clock_type::now();

            for (const auto &each : aQueries)
                if (aAsk(each)) ++hits;

            best = std::min(best, std::chrono::duration<double, std::micro>(clock_type::now() - start).count());
        }

        std::printf("| %s | %.3f | %.0f%% |\n", pName, best / static_cast<double>(aQueries.size()),
            100.0 * static_cast<double>(hits) / static_cast<double>(aQueries.size()));
    }

    void measure_surface(scene &aScene, const floating_point_type aHalfWidth) {
        aScene.update(1.0f / 60);

        const auto any = make_queries(heading::any, aHalfWidth), level = make_queries(heading::level, aHalfWidth),
            down = make_queries(heading::down, aHalfWidth);

        const auto ray = [&](const floating_point_type aLength) {
            return [&aScene, aLength](const query &aQuery) { return aScene.raycast(aQuery.origin, aQuery.direction, aLength).has_value(); };
        };
        const auto sweep = [&](const floating_point_type aLength) {
            return [&aScene, aLength](const query &aQuery) {
                return aScene.sweep(capsule{aQuery.origin, 0.4f, 0.6f}, aQuery.direction, aLength).has_value();
            };
        };

        std::printf("| query | us | hits |\n| --- | --- | --- |\n");

        measure("ray, 5 long", any, ray(5));
        measure("ray, 200 long", any, ray(200));
        measure("ray, 50 down", down, ray(50));
        measure("capsule sweep, 0.5 long", any, sweep(0.5f));
        measure("capsule sweep, 30 long", any, sweep(30));
        measure("capsule sweep, 30 long and level", level, sweep(30));
    }

    [[nodiscard]] floating_point_type height_at(const floating_point_type aX, const floating_point_type aZ) {
        return 6 * std::sin(aX * 0.07f) * std::cos(aZ * 0.05f) + 2 * std::sin(aX * 0.31f + aZ * 0.23f);
    }

    /// \brief a storey of square rooms, each with a doorway, whole floors and ceilings, a pillar and one finely cut wall
    struct building final {
        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;

        building(const std::uint32_t aRoomsAcross, const floating_point_type aHalfWidth) {
            constexpr floating_point_type ROOM = 8, HEIGHT = 12, DOORWAY = 2;

            const vector3_type up{0, HEIGHT, 0};

            for (std::uint32_t z = 0; z < aRoomsAcross; ++z)
                for (std::uint32_t x = 0; x < aRoomsAcross; ++x) {
                    const vector3_type corner{static_cast<floating_point_type>(x) * ROOM - aHalfWidth, 0,
                        static_cast<floating_point_type>(z) * ROOM - aHalfWidth};
                    const vector3_type along{ROOM - DOORWAY, 0, 0}, across{0, 0, ROOM - DOORWAY};

                    add(corner, {0, 0, ROOM}, {ROOM, 0, 0}, 1);
                    add(corner + up, {ROOM, 0, 0}, {0, 0, ROOM}, 1);
                    add(corner, along, up, 1);
                    add(corner, across, up, 12);

                    const auto pillar = corner + vector3_type{ROOM / 2, 0, ROOM / 2};

                    add(pillar, {0.5f, 0, 0}, up, 1);
                    add(pillar, {0, 0, 0.5f}, up, 1);
                    add(pillar + vector3_type{0.5f, 0, 0}, {0, 0, 0.5f}, up, 1);
                    add(pillar + vector3_type{0, 0, 0.5f}, {0.5f, 0, 0}, up, 1);
                }
        }

    private:
        /// \brief a rectangle cut in aCuts each way
        void add(const vector3_type &aCorner, const vector3_type &aU, const vector3_type &aV, const std::uint32_t aCuts) {
            const auto first = static_cast<std::uint32_t>(vertices.size());
            const auto step = 1 / static_cast<floating_point_type>(aCuts);

            for (std::uint32_t v = 0; v <= aCuts; ++v)
                for (std::uint32_t u = 0; u <= aCuts; ++u)
                    vertices.push_back(aCorner + aU * (static_cast<floating_point_type>(u) * step)
                        + aV * (static_cast<floating_point_type>(v) * step));

            for (std::uint32_t v = 0; v < aCuts; ++v)
                for (std::uint32_t u = 0; u < aCuts; ++u) {
                    const auto a = first + v * (aCuts + 1) + u, b = a + 1, c = a + aCuts + 1, d = c + 1;

                    indices.insert(indices.end(), {a, b, d, a, d, c});
                }
        }
    };

    [[nodiscard]] double milliseconds_since(const clock_type::time_point aStart) {
        return std::chrono::duration<double, std::milli>(clock_type::now() - aStart).count();
    }
}

int main() {
    for (const std::uint32_t across : {50u, 316u}) {
        const auto halfWidth = static_cast<floating_point_type>(across) / 2;
        const auto at = [&](const std::uint32_t aIndex) { return static_cast<floating_point_type>(aIndex) - halfWidth; };

        std::vector<vector3_type> vertices;
        std::vector<std::uint32_t> indices;
        std::vector<floating_point_type> heights;

        for (std::uint32_t z = 0; z <= across; ++z)
            for (std::uint32_t x = 0; x <= across; ++x) {
                heights.push_back(height_at(at(x), at(z)));
                vertices.push_back({at(x), heights.back(), at(z)});
            }

        for (std::uint32_t z = 0; z < across; ++z)
            for (std::uint32_t x = 0; x < across; ++x) {
                const auto a = z * (across + 1) + x, b = a + 1, c = a + across + 1, d = c + 1;

                indices.insert(indices.end(), {a, c, b, b, c, d});
            }

        {
            const auto start = clock_type::now();
            const auto pData = make_mesh_data(vertices, indices);

            std::printf("\n## mesh of %u triangles, built in %.2f ms\n\n", across * across * 2, milliseconds_since(start));

            const auto pScene = make_scene(nullptr, nullptr);
            const auto pSurface = pScene->make_static_mesh_collider(matrix4x4_type::identity, pData);

            measure_surface(*pScene, halfWidth);
        }
        {
            const auto start = clock_type::now();
            const auto pData = make_heightfield_data(across + 1, across + 1, heights);

            std::printf("\n## heightfield of %u triangles, built in %.2f ms\n\n", across * across * 2, milliseconds_since(start));

            const auto pScene = make_scene(nullptr, nullptr);
            const auto pSurface = pScene->make_static_heightfield_collider(matrix4x4_type::identity, pData);

            measure_surface(*pScene, halfWidth);
        }
    }

    constexpr std::uint32_t ROOMS_ACROSS = 14;
    constexpr floating_point_type HALF_WIDTH = 56;

    const building building(ROOMS_ACROSS, HALF_WIDTH);

    for (const auto tuning : {mesh_tuning::fast_build, mesh_tuning::fast_query}) {
        const auto start = clock_type::now();
        const auto pData = make_mesh_data(building.vertices, building.indices, 1e-4f, tuning);

        std::printf("\n## building of %zu triangles, tuned for a %s, built in %.2f ms\n\n", building.indices.size() / 3,
            tuning == mesh_tuning::fast_build ? "fast build" : "fast query", milliseconds_since(start));

        const auto pScene = make_scene(nullptr, nullptr);
        const auto pSurface = pScene->make_static_mesh_collider(matrix4x4_type::identity, pData);

        measure_surface(*pScene, HALF_WIDTH);
    }
}
