// © Joseph Cameron - MIT License

#include "scene_fixture.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <thread>
#include <vector>

using namespace gdk::collisions;
using namespace gdk::collisions::scene_testing;

namespace {
    constexpr delta_time_type DELTA_TIME = 1.0f / 60.0f;

    /// \brief a scene of many bodies, and for each of them a scene that holds it alone. That one is made anew after every
    /// change, so it has nothing old to answer from
    struct world final {
        struct mover final {
            enum class kind { sphere, box, capsule, compound } shape;
            vector3_type size, position;
            quaternion_type rotation = quaternion_type::identity;
            collision_layers_type layers = DEFAULT_COLLISION_LAYER;

            collider_ptr_type here, alone;
            scene_ptr_type own;

            [[nodiscard]] collider_ptr_type make(scene &aScene) const {
                switch (shape) {
                    case kind::sphere: return aScene.make_sphere_collider();
                    case kind::box: return aScene.make_obb_collider();
                    case kind::capsule: return aScene.make_capsule_collider();
                    case kind::compound: return aScene.make_compound_collider();
                }

                return nullptr;
            }

            void give_size(collider &aBody) const {
                switch (shape) {
                    case kind::sphere: dynamic_cast<sphere_collider &>(aBody).set_radius(size.x); return;
                    case kind::box: dynamic_cast<obb_collider &>(aBody).set_half_extents(size); return;
                    case kind::capsule:
                        dynamic_cast<capsule_collider &>(aBody).set_radius(size.x);
                        dynamic_cast<capsule_collider &>(aBody).set_half_height(size.y);
                        return;
                    case kind::compound:
                        dynamic_cast<compound_collider &>(aBody).clear_parts();
                        dynamic_cast<compound_collider &>(aBody).add_sphere({size.x, 0, 0}, size.y);
                        dynamic_cast<compound_collider &>(aBody).add_box({0, size.z, 0}, size);
                        return;
                }
            }

            void isolate() {
                own = make_scene(nullptr, nullptr);
                alone = make(*own);
                give_size(*alone);
                alone->set_position(position);
                alone->set_rotation(rotation);
                alone->set_collision_layers(layers, ALL_COLLISION_LAYERS);
            }
        };

        struct fixed final {
            scene_ptr_type own = make_scene(nullptr, nullptr);
            std::shared_ptr<const collider> here, alone;
        };

        std::mt19937 random;
        vector3_type middle;
        bool snapped;

        scene_ptr_type pScene = make_scene(nullptr, nullptr);
        std::vector<mover> movers;
        std::vector<fixed> statics;
        int hits = 0;

        //! where whatever changed last is
        vector3_type changed;

        world(const std::uint32_t aSeed, const vector3_type &aMiddle, const bool aSnapped)
        : random(aSeed), middle(aMiddle), snapped(aSnapped), changed(aMiddle) {}

        [[nodiscard]] std::size_t below(const std::size_t aCount) { return random() % aCount; }

        [[nodiscard]] floating_point_type between(const floating_point_type aLow, const floating_point_type aHigh) {
            const auto at = aLow + (aHigh - aLow) * static_cast<floating_point_type>(random() % 65536) / 65536;

            return snapped ? std::round(at * 2) / 2 : at;
        }

        [[nodiscard]] vector3_type offset(const floating_point_type aReach) {
            const auto x = between(-aReach, aReach), y = between(-aReach, aReach), z = between(-aReach, aReach);
            return {x, y, z};
        }

        [[nodiscard]] vector3_type size() {
            if (below(40) == 0) return {12, 9, 10};

            const auto x = between(0.5f, 2), y = between(0.5f, 2), z = between(0.5f, 2);
            return {x, y, z};
        }

        [[nodiscard]] quaternion_type turn() {
            if (snapped) return quaternion_type::identity;

            quaternion_type out;
            out.x = between(-1, 1);
            out.y = between(-1, 1);
            out.z = between(-1, 1);
            return out.normalized();
        }

        void make_mover() {
            mover made;
            made.shape = static_cast<mover::kind>(below(4));
            made.size = size();
            made.position = changed = middle + offset(20);
            made.here = made.make(*pScene);
            made.give_size(*made.here);
            made.here->set_position(made.position);
            made.isolate();
            movers.push_back(std::move(made));
        }

        void make_static() {
            const auto kind = below(30);
            const auto half = size();

            changed = kind == 0 ? middle - vector3_type{0, 25, 0} : middle + offset(20);

            auto transform = placed_at(changed);
            if (kind != 0) transform.set_rotation(turn());

            const auto make = [&](scene &aScene) -> std::shared_ptr<const collider> {
                if (kind == 0) return aScene.make_static_plane_collider(transform);
                if (kind < 10) return aScene.make_static_sphere_collider(transform, half.x);
                if (kind < 20) return aScene.make_static_obb_collider(transform, half);
                return aScene.make_static_capsule_collider(transform, half.x, half.y);
            };

            fixed made;
            made.here = make(*pScene);
            made.alone = make(*made.own);
            statics.push_back(std::move(made));
        }

        void change() {
            const auto what = below(12);

            if (what == 0) make_mover();
            else if (what == 1) make_static();
            else if (what == 2 && !statics.empty())
                statics.erase(statics.begin() + static_cast<std::ptrdiff_t>(below(statics.size())));
            else if (!movers.empty()) {
                const auto which = below(movers.size());
                auto &body = movers[which];

                changed = body.position;

                if (what == 3) {
                    movers.erase(movers.begin() + static_cast<std::ptrdiff_t>(which));
                    return;
                }

                if (what < 6) {
                    body.size = size();
                    body.give_size(*body.here);
                }
                else if (what < 8) {
                    body.rotation = turn();
                    body.here->set_rotation(body.rotation);
                }
                else if (what == 8) {
                    body.layers = collision_layers_type{1} << below(3);
                    body.here->set_collision_layers(body.layers, ALL_COLLISION_LAYERS);
                }
                else move(body);

                body.isolate();
            }
        }

        void move(mover &aBody) {
            aBody.position = middle + offset(20);
            aBody.here->set_position(aBody.position);
            aBody.isolate();

            if (below(2)) changed = aBody.position;
        }

        void update() {
            for (const auto &each : movers) if (below(2)) each.here->set_velocity(offset(8));

            pScene->update(DELTA_TIME);

            for (auto &each : movers) {
                each.position = each.here->transform().translation();
                each.rotation = each.here->rotation();
                each.isolate();
            }
        }

        /// \brief ask the scene, and each body's own scene, and require the nearest of those answers
        /// \param aAsk (scene, the collider to ignore) -> the hit, if any
        template <typename ask_type>
        void check(const bool aStaticOnly, const mover *const pIgnore, const ask_type &aAsk) {
            const auto hit = aAsk(*pScene, pIgnore ? pIgnore->here.get() : nullptr);

            std::optional<floating_point_type> nearest, answering;

            const auto consider = [&](const auto &aBody) {
                const auto alone = aAsk(*aBody.own, nullptr);
                if (!alone) return;

                nearest = std::min(nearest.value_or(alone->distance), alone->distance);
                if (hit && hit->collider == aBody.here) answering = alone->distance;
            };

            for (const auto &each : statics) consider(each);
            if (!aStaticOnly) for (const auto &each : movers) if (&each != pIgnore) consider(each);

            REQUIRE(hit.has_value() == nearest.has_value());
            if (!hit) return;

            ++hits;

            REQUIRE(answering);
            REQUIRE(hit->distance == Approx(*nearest).margin(1e-5f));
            REQUIRE(*answering == Approx(*nearest).margin(1e-5f));
        }

        void ask() {
            const auto near_change = below(2) == 0;
            const auto origin = near_change ? changed + offset(8) : middle + offset(25);
            const auto direction = near_change ? changed + offset(2) - origin : offset(1);
            const auto distance = std::max(0.5f, between(0, 1) < 0.5f ? between(0, 4) : between(0, 80));
            const auto layers = below(4) == 0 ? collision_layers_type{1} << below(3) : ALL_COLLISION_LAYERS;
            const auto still = below(4) == 0;
            const auto *const pIgnore = !movers.empty() && below(4) == 0 ? &movers[below(movers.size())] : nullptr;

            if (below(2)) check(still, pIgnore, [&](const scene &aScene, const collider *const pSkip) {
                return still ? aScene.raycast_static(origin, direction, distance, layers)
                    : aScene.raycast(origin, direction, distance, pSkip, layers);
            });
            else {
                capsule shape;
                shape.centre = origin;
                shape.rotation = turn();
                shape.radius = 0.5f;
                shape.half_height = below(2) ? 0.5f : 0.0f;

                check(still, pIgnore, [&](const scene &aScene, const collider *const pSkip) {
                    return still ? aScene.sweep_static(shape, direction, distance, layers)
                        : aScene.sweep(shape, direction, distance, pSkip, layers);
                });
            }
        }
    };
}

TEST_CASE("gdk::scene queries see each way a collider can change", "[gdk::collision][raycast]") {
    fixture f;

    //! straight down, three to the side of a collider at the origin
    const auto met = [&] { return f.scene->raycast({3, 20, 0}, {0, -1, 0}, 40).has_value(); };
    const quaternion_type on_its_side(vector3_type{0, 0, 1.5f});

    const auto check = [&](const auto &aChange) {
        REQUIRE_FALSE(met());
        aChange();
        REQUIRE(met());
    };

    SECTION("a sphere's radius") {
        const auto pBody = f.scene->make_sphere_collider();
        check([&] { pBody->set_radius(4); });
    }

    SECTION("a box's size") {
        const auto pBody = f.scene->make_aabb_collider();
        check([&] { pBody->set_half_extents({4, 1, 1}); });
    }

    SECTION("an oriented box's size, and its rotation") {
        const auto pBody = f.scene->make_obb_collider();
        check([&] { pBody->set_half_extents({4, 1, 1}); });

        pBody->set_half_extents({1, 4, 1});
        check([&] { pBody->set_rotation(on_its_side); });
    }

    SECTION("a capsule's radius, and its height") {
        const auto pBody = f.scene->make_capsule_collider();
        check([&] { pBody->set_radius(4); });

        pBody->set_radius(1);
        pBody->set_rotation(on_its_side);
        check([&] { pBody->set_half_height(4); });
    }

    SECTION("a compound's parts") {
        const auto pBody = f.scene->make_compound_collider();
        check([&] { pBody->add_sphere({3, 0, 0}, 1); });

        pBody->clear_parts();
        check([&] { pBody->add_box({3, 0, 0}, {1, 1, 1}); });

        pBody->clear_parts();
        check([&] { pBody->add_capsule({3, 0, 0}, quaternion_type::identity, 1, 1); });
    }

    SECTION("a mesh") {
        const auto pBody = f.scene->make_mesh_collider();
        pBody->set_mesh(make_quad_mesh(1));
        check([&] { pBody->set_mesh(make_quad_mesh(4)); });
    }

    SECTION("a heightfield") {
        const auto pBody = f.scene->make_heightfield_collider();
        pBody->set_heightfield(make_flat_terrain(3, 3));
        check([&] { pBody->set_heightfield(make_flat_terrain(9, 9)); });
    }

    SECTION("where it is") {
        const auto pBody = f.scene->make_sphere_collider();
        check([&] { pBody->set_position({3, 0, 0}); });
    }

    SECTION("where an update took it") {
        const auto pBody = f.scene->make_sphere_collider();
        pBody->set_velocity({3, 0, 0});
        check([&] { f.update(1); });
    }
}

TEST_CASE("gdk::scene sweeps meet a mover at their very side", "[gdk::collision][sweep]") {
    fixture f;
    const auto pBody = f.scene->make_sphere_collider();
    pBody->set_radius(1);

    capsule shape;
    shape.radius = shape.half_height = 0.5f;

    shape.centre = {1.49f, 20, 0};
    CHECK(f.scene->sweep(shape, {0, -1, 0}, 40));

    shape.centre = {1.51f, 20, 0};
    CHECK_FALSE(f.scene->sweep(shape, {0, -1, 0}, 40));
}

TEST_CASE("gdk::scene queries see every collider as it is when they are asked", "[gdk::collision][raycast]") {
    const auto bodies = GENERATE(std::size_t{4}, std::size_t{150});
    const auto far = GENERATE(0.0f, 5000.0f);
    const auto snapped = GENERATE(false, true);

    world world(static_cast<std::uint32_t>(bodies + (snapped ? 1 : 0)), {far, 0, -far}, snapped);

    for (std::size_t i = 0; i < bodies; ++i) {
        world.make_mover();
        world.make_static();
    }

    SECTION("when nothing changes") {
        for (int i = 0; i < 200; ++i) world.ask();
    }

    SECTION("when something changes before each") {
        for (int i = 0; i < 300; ++i) {
            world.change();
            for (int j = 0; j < 4; ++j) world.ask();
        }
    }

    SECTION("when every mover moves, by itself or in an update") {
        for (int i = 0; i < 6; ++i) {
            if (i % 2) for (auto &each : world.movers) world.move(each);
            else world.update();

            for (int j = 0; j < 40; ++j) world.ask();
        }
    }

    CHECK(world.hits > 10);
}

TEST_CASE("gdk::scene queries answer several threads at once, while colliders are dropped", "[gdk::collision][parallel]") {
    constexpr int MOVERS = 400, ASKERS = 4, ASKED = 60;

    fixture f;
    std::vector<sphere_collider_ptr_type> movers;
    std::vector<const_sphere_collider_ptr_type> statics;

    const auto line = [](const int aIndex) { return vector3_type{static_cast<floating_point_type>(aIndex) * 3, 0, 0}; };

    for (int i = 0; i < MOVERS; ++i) {
        movers.push_back(f.scene->make_sphere_collider());
        statics.push_back(f.scene->make_static_sphere_collider(placed_at(line(i) + vector3_type{0, 0, 20}), 1.0f));
    }

    for (int frame = 0; frame < 6; ++frame) {
        const auto height = static_cast<floating_point_type>(frame);

        for (int i = 0; i < MOVERS; ++i) movers[static_cast<std::size_t>(i)]->set_position(line(i) + vector3_type{0, height, 0});

        // Out of the way of every query below, so that when each dies changes no answer.
        std::vector<collider_ptr_type> doomed;

        for (int i = 0; i < 50; ++i) {
            doomed.push_back(f.scene->make_sphere_collider());
            doomed.back()->set_position(line(i) + vector3_type{0, 0, -500});
        }

        std::atomic<int> wrong{0};
        std::vector<std::thread> threads;

        for (int asker = 0; asker < ASKERS; ++asker) threads.emplace_back([&, asker] {
            for (int i = 0; i < ASKED; ++i) {
                const auto which = static_cast<std::size_t>((asker * 97 + i * 31) % MOVERS);
                const auto above = line(static_cast<int>(which)) + vector3_type{0, 30, 0};

                const auto mover = f.scene->raycast(above, {0, -1, 0}, 100);
                const auto fixed = f.scene->raycast_static(above + vector3_type{0, 0, 20}, {0, -1, 0}, 100);

                capsule shape;
                shape.centre = above;
                shape.radius = shape.half_height = 0.5f;
                const auto swept = f.scene->sweep(shape, {0, -1, 0}, 100);

                if (!mover || mover->collider != movers[which] || !fixed || fixed->collider != statics[which]
                    || !swept || swept->collider != movers[which]) ++wrong;
            }
        });

        threads.emplace_back([&doomed] { while (!doomed.empty()) doomed.pop_back(); });

        for (auto &each : threads) each.join();

        CHECK(wrong == 0);

        if (frame % 2) f.update(DELTA_TIME);
    }
}

TEST_CASE("gdk::scene queries keep nothing alive after they answer", "[gdk::collision][raycast]") {
    fixture f;

    auto pMesh = make_quad_mesh(5);
    const std::weak_ptr<const mesh_data> watched = pMesh;

    auto pBody = f.scene->make_mesh_collider();
    pBody->set_mesh(pMesh);
    pMesh.reset();

    REQUIRE(f.scene->raycast({0, 5, 0}, {0, -1, 0}, 10));

    pBody.reset();

    CHECK(watched.expired());
    CHECK_FALSE(f.scene->raycast({0, 5, 0}, {0, -1, 0}, 10));
}
