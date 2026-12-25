// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_direction.h>
#include <gdk/collisions/impl_std_queries.h>
#include <gdk/collisions/impl_shape_geometry.h>
#include <gdk/collisions/impl_thread_kept.h>
#include <gdk/collisions/impl_triangle_normal.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>
#include <variant>
#include <vector>

using namespace gdk::collisions;
using namespace gdk::collisions::geometry;

namespace {

    constexpr floating_point_type TRIANGLE_EDGE_SLACK = 1e-5f;

    struct ray_hit final {
        floating_point_type distance;
        vector3_type normal;
    };

    [[nodiscard]] std::optional<overlap> overlap_of(const ray_hit &aHit, const vector3_type &aOrigin,
        const vector3_type &aDirection, const floating_point_type aMaxDistance) {
        overlap out;

        out.entry_time = aHit.distance;
        out.exit_time = aMaxDistance;
        out.contact_normal = aHit.normal;
        out.contact_point = aOrigin + aDirection * aHit.distance;

        return out;
    }

    [[nodiscard]] std::optional<ray_hit> ray_box(const vector3_type &aOrigin, const vector3_type &aDirection,
        const floating_point_type aMax, const vector3_type &aMin, const vector3_type &aMaxCorner) {
        const bool inside = aOrigin.x >= aMin.x && aOrigin.x <= aMaxCorner.x && aOrigin.y >= aMin.y && aOrigin.y <= aMaxCorner.y
            && aOrigin.z >= aMin.z && aOrigin.z <= aMaxCorner.z;

        if (inside) {
            std::size_t axis = 0;
            floating_point_type depth = std::numeric_limits<floating_point_type>::infinity(), sign = -1.0f;

            for (std::size_t i = 0; i < 3; ++i) {
                if (aOrigin[i] - aMin[i] < depth) { depth = aOrigin[i] - aMin[i]; axis = i; sign = -1.0f; }
                if (aMaxCorner[i] - aOrigin[i] < depth) { depth = aMaxCorner[i] - aOrigin[i]; axis = i; sign = 1.0f; }
            }

            vector3_type normal = vector3_type::zero;

            normal[axis] = sign;

            return ray_hit{0, normal};
        }

        floating_point_type near = 0, far = aMax;
        int axis = -1;
        floating_point_type sign = 0;

        for (int i = 0; i < 3; ++i) {
            const auto o = aOrigin[static_cast<std::size_t>(i)], d = aDirection[static_cast<std::size_t>(i)];
            const auto low = aMin[static_cast<std::size_t>(i)], high = aMaxCorner[static_cast<std::size_t>(i)];

            if (std::abs(d) < 1e-12f) {
                if (o < low || o > high) return std::nullopt;

                continue;
            }

            auto t0 = (low - o) / d, t1 = (high - o) / d;
            floating_point_type entering = -1.0f;

            if (t0 > t1) {
                std::swap(t0, t1);
                entering = 1.0f;
            }

            if (t0 > near) {
                near = t0;
                axis = i;
                sign = entering;
            }

            far = std::min(far, t1);

            if (near > far) return std::nullopt;
        }

        if (axis < 0) return std::nullopt;

        vector3_type normal = vector3_type::zero;

        normal[static_cast<std::size_t>(axis)] = sign;

        return ray_hit{near, normal};
    }

    /// \brief the normal of a rounded shape where a ray strikes it, aOffset from its core. On a shape so small that the
    /// offset is lost to rounding, it faces the ray
    [[nodiscard]] vector3_type round_normal(const vector3_type &aOffset, const vector3_type &aDirection) {
        const auto normal = impl_direction(aOffset);

        return normal == vector3_type::zero ? aDirection * -1.0f : normal;
    }

    // from Real-Time Collision Detection by Christer Ericson, published by Morgan Kaufmann Publishers, © 2005 Elsevier Inc
    [[nodiscard]] std::optional<ray_hit> ray_sphere(const vector3_type &aOrigin, const vector3_type &aDirection,
        const floating_point_type aMax, const vector3_type &aCentre, const floating_point_type aRadius) {
        if (aRadius <= 0) return std::nullopt;

        const auto offset = aOrigin - aCentre;
        const auto c = offset.length_squared() - aRadius * aRadius;

        if (c <= 0) {
            const auto length = offset.length();

            return ray_hit{0, length > 1e-12f ? offset * (1.0f / length) : aDirection * -1.0f};
        }

        const auto b = offset.dot_product(aDirection);

        if (b > 0) return std::nullopt;

        const auto closest = offset - aDirection * b;
        const auto discriminant = aRadius * aRadius - closest.length_squared();

        if (discriminant < 0) return std::nullopt;

        const auto t = -b - std::sqrt(discriminant);

        if (t > aMax) return std::nullopt;

        return ray_hit{std::max(0.0f, t), round_normal(aOrigin + aDirection * t - aCentre, aDirection)};
    }

    [[nodiscard]] std::optional<ray_hit> ray_capsule(const vector3_type &aOrigin, const vector3_type &aDirection,
        const floating_point_type aMax, const vector3_type &aA, const vector3_type &aB, const floating_point_type aRadius) {
        if (aRadius <= 0) return std::nullopt;

        const auto axis = aB - aA;
        const auto lengthSquared = axis.length_squared();

        {
            const auto t = lengthSquared > 1e-12f ? clamp01((aOrigin - aA).dot_product(axis) / lengthSquared) : 0.0f;
            const auto spine = aA + axis * t;
            const auto offset = aOrigin - spine;

            if (offset.length_squared() <= aRadius * aRadius) {
                const auto length = offset.length();

                return ray_hit{0, length > 1e-12f ? offset * (1.0f / length) : aDirection * -1.0f};
            }
        }

        std::optional<ray_hit> best;

        const auto keep = [&](const std::optional<ray_hit> &aHit) {
            if (aHit && (!best || aHit->distance < best->distance)) best = aHit;
        };

        keep(ray_sphere(aOrigin, aDirection, aMax, aA, aRadius));
        keep(ray_sphere(aOrigin, aDirection, aMax, aB, aRadius));

        if (lengthSquared > 1e-12f) {
            const auto unit = axis * (1.0f / std::sqrt(lengthSquared));
            const auto relative = aOrigin - aA;
            const auto d = aDirection - unit * aDirection.dot_product(unit);
            const auto m = relative - unit * relative.dot_product(unit);
            const auto a = d.length_squared();

            if (a > 1e-12f) {
                const auto nearest = -m.dot_product(d) / a;
                const auto closest = m + d * nearest;
                const auto discriminant = (aRadius * aRadius - closest.length_squared()) / a;

                if (discriminant >= 0) {
                    const auto t = nearest - std::sqrt(discriminant);

                    if (t >= 0 && t <= aMax) {
                        const auto at = aOrigin + aDirection * t;
                        const auto along = (at - aA).dot_product(unit);

                        if (along >= 0 && along * along <= lengthSquared)
                            keep(ray_hit{t, round_normal(at - (aA + unit * along), aDirection)});
                    }
                }
            }
        }

        return best;
    }

    [[nodiscard]] bool is_vertical(const vector3_type &aDirection) {
        return aDirection.x == 0 && aDirection.z == 0 && aDirection.y != 0;
    }

    [[nodiscard]] gdk::math::vector3<double> precise(const vector3_type &aPoint) {
        return {aPoint.x, aPoint.y, aPoint.z};
    }

    /// \brief how far along a ray strikes a triangle
    [[nodiscard]] std::optional<floating_point_type> distance_to_triangle(const vector3_type &aOrigin,
        const vector3_type &aDirection, const floating_point_type aMax, const vector3_type &aA, const vector3_type &aB,
        const vector3_type &aC) {
        if (is_vertical(aDirection)) {
            const auto first = precise(aB) - precise(aA), second = precise(aC) - precise(aA);
            const auto area = first.x * second.z - first.z * second.x;

            if (std::abs(area) < 1e-12) return std::nullopt;

            const auto inverse = 1.0 / area;
            const auto sx = static_cast<double>(aOrigin.x) - aA.x, sz = static_cast<double>(aOrigin.z) - aA.z;
            const auto u = (sx * second.z - sz * second.x) * inverse;

            if (u < -TRIANGLE_EDGE_SLACK || u > 1.0 + TRIANGLE_EDGE_SLACK) return std::nullopt;

            const auto v = (sz * first.x - sx * first.z) * inverse;

            if (v < -TRIANGLE_EDGE_SLACK || u + v > 1.0 + TRIANGLE_EDGE_SLACK) return std::nullopt;

            const auto t = (aA.y + first.y * u + second.y * v - aOrigin.y) / aDirection.y;

            if (t < 0 || t > aMax) return std::nullopt;

            return static_cast<floating_point_type>(t);
        }

        const auto edge1 = aB - aA, edge2 = aC - aA;

        const auto p = aDirection.cross_product(edge2);
        const auto determinant = edge1.dot_product(p);

        if (std::abs(determinant) < 1e-12f) return std::nullopt;

        const auto inverse = 1.0f / determinant;
        const auto s = aOrigin - aA;
        const auto u = s.dot_product(p) * inverse;

        if (u < -TRIANGLE_EDGE_SLACK || u > 1.0f + TRIANGLE_EDGE_SLACK) return std::nullopt;

        const auto q = s.cross_product(edge1);
        const auto v = aDirection.dot_product(q) * inverse;

        if (v < -TRIANGLE_EDGE_SLACK || u + v > 1.0f + TRIANGLE_EDGE_SLACK) return std::nullopt;

        const auto t = edge2.dot_product(q) * inverse;

        if (t < 0 || t > aMax) return std::nullopt;

        return t;
    }

    /// \brief distance_to_triangle for a ray that it may have turned away only for rounding. A ray through an edge or a corner
    /// of a closed surface can round to the outside of every triangle there, and so pass between them. This rounds by far less
    /// than one float is from the next, and lets in what is that near, so one of them at least is struck.
    [[nodiscard]] std::optional<floating_point_type> precise_distance_to_triangle(const vector3_type &aOrigin,
        const vector3_type &aDirection, const floating_point_type aMax, const vector3_type &aA, const vector3_type &aB,
        const vector3_type &aC) {
        using vector = gdk::math::vector3<double>;

        constexpr auto ROUNDING = 32 * std::numeric_limits<double>::epsilon();

        const auto size_of = [](const vector &aVector) {
            return std::abs(aVector.x) + std::abs(aVector.y) + std::abs(aVector.z);
        };

        const auto origin = precise(aOrigin), direction = precise(aDirection);
        const auto a = precise(aA) - origin, b = precise(aB) - origin, c = precise(aC) - origin;
        const auto ab = b - a, bc = c - b, ca = a - c;

        const auto normal = ab.cross_product(bc);
        const auto facing = normal.dot_product(direction);
        if (std::abs(facing) <= ROUNDING * size_of(ab) * size_of(bc)) return std::nullopt;

        const auto span = size_of(origin) + std::max({size_of(a), size_of(b), size_of(c)});

        const auto is_outside = [&](const vector &aCorner, const vector &aEdge) {
            const auto side = direction.dot_product(aCorner.cross_product(aEdge));

            return (facing < 0 ? -side : side) < -ROUNDING * span * size_of(aEdge);
        };

        if (is_outside(a, ab) || is_outside(b, bc) || is_outside(c, ca)) return std::nullopt;

        // where the ray begins or ends on the triangle, what distance_to_triangle rounded to stands
        const auto margin = 8 * std::numeric_limits<floating_point_type>::epsilon() * span;
        const auto distance = a.dot_product(normal) / facing;

        if (!(distance > margin && distance < aMax - margin)) return std::nullopt;

        return static_cast<floating_point_type>(distance);
    }

    /// \brief the normal of the face a ray strikes
    [[nodiscard]] vector3_type struck_normal(const vector3_type &aDirection, const vector3_type &aA,
        const vector3_type &aB, const vector3_type &aC) {
        vector3_type normal;

        if (is_vertical(aDirection)) normal = impl_triangle_normal(aA, aB, aC);
        else {
            normal = (aB - aA).cross_product(aC - aA).normal();

            // normal() gives zero for a small triangle's cross product too
            if (normal == vector3_type::zero) [[unlikely]] normal = impl_triangle_normal(aA, aB, aC);
        }

        return normal.dot_product(aDirection) > 0 ? normal * -1.0f : normal;
    }

    [[nodiscard]] std::optional<ray_hit> ray_triangle(const vector3_type &aOrigin, const vector3_type &aDirection,
        const floating_point_type aMax, const vector3_type &aA, const vector3_type &aB, const vector3_type &aC) {
        const auto distance = distance_to_triangle(aOrigin, aDirection, aMax, aA, aB, aC);

        if (!distance) return std::nullopt;

        return ray_hit{*distance, struck_normal(aDirection, aA, aB, aC)};
    }

    [[nodiscard]] floating_point_type furthest_component(const vector3_type &aVector) {
        return std::max({std::abs(aVector.x), std::abs(aVector.y), std::abs(aVector.z)});
    }

    /// \brief a bit for each triangle of a block that distance_to_triangle may say is struck within aLimit. aSpan is no less
    /// than any coordinate of the ray's origin and the block together.
    /// This is distance_to_triangle's arithmetic kept clear of the division. Every quantity is within ROUNDING of the same one
    /// there, both being within half of that of the exact one, so nothing it accepts is lost.
    [[nodiscard]] impl_lanes::mask_type may_strike(const impl_mesh_data::block &aBlock, const vector3_type &aOrigin,
        const vector3_type &aDirection, const floating_point_type aLimit, const floating_point_type aSpan) {
        constexpr auto ROUNDING = 64 * std::numeric_limits<floating_point_type>::epsilon();

        const auto all = impl_lanes::all;

        const auto direction = impl_lanes3::all(aDirection);

        const auto a = impl_lanes3::load(aBlock.corner[0]);
        const auto edge1 = impl_lanes3::load(aBlock.corner[1]) - a, edge2 = impl_lanes3::load(aBlock.corner[2]) - a;
        const auto s = impl_lanes3::all(aOrigin) - a;

        const auto p = direction.cross_product(edge2), q = s.cross_product(edge1);

        const auto determinant = edge1.dot_product(p);
        const auto size = determinant.magnitude();

        const auto u = s.dot_product(p).flipped_by(determinant);
        const auto v = direction.dot_product(q).flipped_by(determinant);
        const auto t = edge2.dot_product(q).flipped_by(determinant);

        const auto edge = aBlock.longest_edge;
        const auto loose = ROUNDING * edge * (aSpan + edge);

        const auto least = all(0) - (size * all(4 * TRIANGLE_EDGE_SLACK) + all(loose));

        return (least <= u) & (least <= v) & (u + v <= size - least) & (all(-loose * edge) <= t)
            & (t <= all(aLimit) * (size + all(ROUNDING * edge * edge)) + all(loose * edge));
    }

    /// \brief the nearest of the triangles a ray strikes, and of several at one distance the first in the surface's
    /// own order, whatever order they are offered in
    template <typename data_type>
    class nearest_triangle final {
    public:
        /// \param aSpan no less than any coordinate of the ray's origin and the surface together
        nearest_triangle(const data_type &aSurface, const vector3_type &aOrigin, const vector3_type &aDirection,
            const floating_point_type aMax, const floating_point_type aSpan)
        : m_Surface(aSurface)
        , m_Origin(aOrigin)
        , m_Direction(aDirection)
        , m_Max(aMax)
        , m_Rounding(4 * std::numeric_limits<floating_point_type>::epsilon() * aSpan)
        , m_Struck(aMax)
        , m_Slipped(aMax)
        {}

        void offer(const std::uint32_t aTriangle, const vector3_type &aA, const vector3_type &aB, const vector3_type &aC) {
            if (const auto distance = distance_to_triangle(m_Origin, m_Direction, m_Max, aA, aB, aC))
                keep(m_Struck, *distance, aTriangle, aA, aB, aC);
            else if (const auto closer = precise_distance_to_triangle(m_Origin, m_Direction, m_Max, aA, aB, aC)) [[unlikely]]
                keep(m_Slipped, *closer, aTriangle, aA, aB, aC);
        }

        /// \brief no triangle further than this can be the nearest
        [[nodiscard]] floating_point_type limit() const { return m_Struck.distance; }

        [[nodiscard]] std::optional<ray_hit> best() const {
            // a neighbour struck at the same place stands
            const auto slipped = m_Slipped.is_struck
                && (!m_Struck.is_struck || m_Slipped.distance < m_Struck.distance - m_Rounding);

            const auto &best = slipped ? m_Slipped : m_Struck;
            if (!best.is_struck) return std::nullopt;

            return ray_hit{best.distance, struck_normal(m_Direction, best.corners.a, best.corners.b, best.corners.c)};
        }

    private:
        struct candidate final {
            explicit candidate(const floating_point_type aDistance) : distance(aDistance) {}

            floating_point_type distance;
            bool is_struck = false;
            std::uint32_t triangle = 0;
            triangle_points corners;
        };

        void keep(candidate &aBest, const floating_point_type aDistance, const std::uint32_t aTriangle,
            const vector3_type &aA, const vector3_type &aB, const vector3_type &aC) const {
            if (aBest.is_struck && (aDistance > aBest.distance
                || (aDistance == aBest.distance && m_Surface.rank(aTriangle) > m_Surface.rank(aBest.triangle)))) return;

            aBest.distance = aDistance;
            aBest.is_struck = true;
            aBest.triangle = aTriangle;
            aBest.corners = {aA, aB, aC};
        }

        const data_type &m_Surface;
        vector3_type m_Origin;
        vector3_type m_Direction;
        floating_point_type m_Max;
        floating_point_type m_Rounding;

        candidate m_Struck;

        /// \brief the nearest that only precise_distance_to_triangle finds
        candidate m_Slipped;
    };

    template <typename data_type>
    [[nodiscard]] std::optional<ray_hit> nearest_of(const vector3_type &aOrigin, const vector3_type &aDirection,
        const floating_point_type aMax, const data_type &aData) {
        const auto &whole = aData.root_bounds();

        const auto span = std::max({furthest_component(whole.min), furthest_component(whole.max),
            furthest_component(aOrigin)});

        // distance_to_triangle reaches TRIANGLE_EDGE_SLACK of an edge past each edge
        const auto rounding = 64 * std::numeric_limits<floating_point_type>::epsilon() * span;
        const auto margin = aData.largest_triangle() * (4 * TRIANGLE_EDGE_SLACK) + vector3_type{rounding, rounding, rounding};

        const auto tip = aOrigin + aDirection * aMax;

        nearest_triangle nearest(aData, aOrigin, aDirection, aMax, span);

        const auto region = aData.region_under({vector3_type::min(aOrigin, tip), vector3_type::max(aOrigin, tip)});

        aData.visit_ray(region, aOrigin, aDirection, margin, aMax,
            [&](const impl_mesh_data::block &aBlock) {
                const auto possible = may_strike(aBlock, aOrigin, aDirection, nearest.limit(), span);

                for (std::uint32_t lane = 0; lane < aBlock.count; ++lane)
                    if ((possible & (1u << lane)) && aData.is_within(region, aBlock, lane))
                        nearest.offer(aBlock.triangle[lane], aBlock.at(0, lane), aBlock.at(1, lane), aBlock.at(2, lane));

                return nearest.limit();
            });

        return nearest.best();
    }

    template <typename data_type>
    [[nodiscard]] std::optional<ray_hit> ray_triangles(const vector3_type &aOrigin, const vector3_type &aDirection,
        const floating_point_type aMax, const data_type &aData, const shape_kinematics &aKinematics) {
        if (aData.triangle_count() == 0) return std::nullopt;

        const bool turned = !(aKinematics.orientation == quaternion_type::identity);

        const auto toLocal = aKinematics.orientation.inverse_unit();
        const auto origin = turned ? toLocal * (aOrigin - aKinematics.position) : aOrigin - aKinematics.position;
        const auto direction = turned ? toLocal * aDirection : aDirection;

        auto best = nearest_of(origin, direction, aMax, aData);

        if (best && turned) best->normal = aKinematics.orientation * best->normal;

        return best;
    }

    [[nodiscard]] std::optional<ray_hit> ray_shape(const vector3_type &aOrigin, const vector3_type &aDirection,
        const floating_point_type aMax, const shape_type &aShape, const shape_kinematics &aKinematics) {
        return std::visit(overloaded{
            [&](const sphere_shape &aSphere) { return ray_sphere(aOrigin, aDirection, aMax, aKinematics.position, aSphere.radius); },
            [&](const box_shape &aBox) {
                const auto box = bounds_of(aBox, aKinematics.position);

                return ray_box(aOrigin, aDirection, aMax, box.min, box.max);
            },
            [&](const obb_shape &aBox) -> std::optional<ray_hit> {
                const auto toLocal = aKinematics.orientation.inverse_unit();
                auto hit = ray_box(toLocal * (aOrigin - aKinematics.position), toLocal * aDirection, aMax,
                    aBox.half_extents * -1.0f, aBox.half_extents);

                if (hit) hit->normal = aKinematics.orientation * hit->normal;

                return hit;
            },
            [&](const capsule_shape &aCapsule) {
                const auto spine = segment_of(aCapsule, aKinematics);

                return ray_capsule(aOrigin, aDirection, aMax, spine.a, spine.b, aCapsule.radius);
            },
            [&](const plane_shape &) -> std::optional<ray_hit> {
                const auto plane = plane_of(aKinematics);
                const auto height = (aOrigin - plane.point).dot_product(plane.normal);

                if (height <= 0) return ray_hit{0, plane.normal};

                const auto rate = aDirection.dot_product(plane.normal);

                if (rate >= 0) return std::nullopt;

                const auto t = height / -rate;

                if (t > aMax) return std::nullopt;

                return ray_hit{t, plane.normal};
            },
            [&](const triangle_shape &aTriangle) {
                const auto corners = world_triangle(aTriangle, aKinematics);

                return ray_triangle(aOrigin, aDirection, aMax, corners.a, corners.b, corners.c);
            },
            [&](const mesh_shape &aMesh) -> std::optional<ray_hit> {
                if (!aMesh.data) return std::nullopt;

                return ray_triangles(aOrigin, aDirection, aMax, *aMesh.data, aKinematics);
            },
            [&](const heightfield_shape &aField) -> std::optional<ray_hit> {
                if (!aField.data) return std::nullopt;

                return ray_triangles(aOrigin, aDirection, aMax, *aField.data, aKinematics);
            },
        }, aShape);
    }
}

std::optional<overlap> gdk::collisions::ray_against_parts(const vector3_type &aOrigin, const vector3_type &aDirection,
    const floating_point_type aMaxDistance, std::span<const collider_part> aParts, const shape_kinematics &aCollider) {
    std::optional<ray_hit> best;

    for (const auto &part : aParts) {
        shape_kinematics placed;

        placed.position = aCollider.position + aCollider.orientation * part.position;
        placed.velocity = aCollider.velocity;
        placed.orientation = aCollider.orientation * part.rotation;

        const auto hit = ray_shape(aOrigin, aDirection, best ? best->distance : aMaxDistance, part.shape, placed);

        if (hit && (!best || hit->distance < best->distance)) best = hit;
    }

    if (!best) return std::nullopt;

    return overlap_of(*best, aOrigin, aDirection, aMaxDistance);
}

namespace {

    constexpr floating_point_type TOUCH = 1e-4f;

    struct flat_point final {
        floating_point_type x;
        floating_point_type z;
    };

    struct cylinder_frame final {
        floating_point_type x;
        floating_point_type z;
        floating_point_type low;
        floating_point_type high;
        floating_point_type radius;

        explicit cylinder_frame(const upright_cylinder &aCylinder)
        : x(aCylinder.base.x)
        , z(aCylinder.base.z)
        , low(aCylinder.base.y)
        , high(aCylinder.base.y + aCylinder.height)
        , radius(aCylinder.radius)
        {}

        [[nodiscard]] vector3_type nearest_to(const vector3_type &aPoint) const {
            const auto dx = aPoint.x - x, dz = aPoint.z - z;
            const auto across = std::sqrt(dx * dx + dz * dz);
            const auto scale = across > radius ? radius / across : 1.0f;

            return {x + dx * scale, std::max(low, std::min(high, aPoint.y)), z + dz * scale};
        }
    };

    [[nodiscard]] floating_point_type axis_to_segment(const cylinder_frame &aCylinder, const flat_point aA, const flat_point aB) {
        const auto ex = aB.x - aA.x, ez = aB.z - aA.z;
        const auto length = ex * ex + ez * ez;

        const auto t = length > 0 ? std::max(0.0f, std::min(1.0f, ((aCylinder.x - aA.x) * ex + (aCylinder.z - aA.z) * ez) / length))
            : 0.0f;

        const auto px = aA.x + ex * t - aCylinder.x, pz = aA.z + ez * t - aCylinder.z;

        return std::sqrt(px * px + pz * pz);
    }

    [[nodiscard]] bool triangle_in(const cylinder_frame &aCylinder, const vector3_type &aA, const vector3_type &aB,
        const vector3_type &aC) {
        std::array<vector3_type, 5> polygon{aA, aB, aC}, clipped{};
        std::size_t count = 3;

        const auto clip = [&](const floating_point_type aHeight, const bool aKeepAbove) {
            std::size_t kept = 0;

            const auto inside = [&](const vector3_type &aPoint) { return aKeepAbove ? aPoint.y > aHeight : aPoint.y < aHeight; };

            for (std::size_t i = 0; i < count; ++i) {
                const auto &from = polygon[i];
                const auto &to = polygon[(i + 1) % count];

                if (inside(from)) clipped[kept++] = from;

                if (inside(from) != inside(to)) {
                    const auto t = (aHeight - from.y) / (to.y - from.y);

                    clipped[kept++] = from + (to - from) * t;
                }
            }

            polygon = clipped;
            count = kept;
        };

        clip(aCylinder.low + TOUCH, true);

        if (count) clip(aCylinder.high - TOUCH, false);

        if (!count) return false;

        bool positive = false, negative = false;

        for (std::size_t i = 0; i < count; ++i) {
            const auto &from = polygon[i];
            const auto &to = polygon[(i + 1) % count];

            const auto turn = (to.x - from.x) * (aCylinder.z - from.z) - (to.z - from.z) * (aCylinder.x - from.x);

            if (turn > 0) positive = true;
            if (turn < 0) negative = true;
        }

        floating_point_type area = 0;

        for (std::size_t i = 0; i < count; ++i) {
            const auto &from = polygon[i];
            const auto &to = polygon[(i + 1) % count];

            // about the axis, as far from the origin the products are too large to leave the area in their difference
            area += (from.x - aCylinder.x) * (to.z - aCylinder.z) - (to.x - aCylinder.x) * (from.z - aCylinder.z);
        }

        if (std::abs(area) > TOUCH && !(positive && negative)) return true;

        for (std::size_t i = 0; i < count; ++i) {
            const auto &from = polygon[i];
            const auto &to = polygon[(i + 1) % count];

            if (axis_to_segment(aCylinder, {from.x, from.z}, {to.x, to.z}) < aCylinder.radius - TOUCH) return true;
        }

        return false;
    }

    [[nodiscard]] bool box_in(const cylinder_frame &aCylinder, const vector3_type &aMin, const vector3_type &aMax) {
        if (aMin.y >= aCylinder.high - TOUCH || aMax.y <= aCylinder.low + TOUCH) return false;

        const auto dx = std::max({aMin.x - aCylinder.x, 0.0f, aCylinder.x - aMax.x});
        const auto dz = std::max({aMin.z - aCylinder.z, 0.0f, aCylinder.z - aMax.z});

        return dx * dx + dz * dz < (aCylinder.radius - TOUCH) * (aCylinder.radius - TOUCH);
    }

    [[nodiscard]] floating_point_type distance_to(const cylinder_frame &aCylinder, const vector3_type &aPoint) {
        return (aPoint - aCylinder.nearest_to(aPoint)).length();
    }

    [[nodiscard]] bool obb_in(const cylinder_frame &aCylinder, const obb_shape &aBox, const shape_kinematics &aKinematics) {
        const auto toLocal = aKinematics.orientation.inverse_unit();
        const auto middle = toLocal * (vector3_type{aCylinder.x, (aCylinder.low + aCylinder.high) * 0.5f, aCylinder.z}
            - aKinematics.position);

        const auto &h = aBox.half_extents;

        if (std::abs(middle.x) < h.x && std::abs(middle.y) < h.y && std::abs(middle.z) < h.z) return true;

        const auto corner = [&](const int aX, const int aY, const int aZ) {
            return aKinematics.position + aKinematics.orientation * vector3_type{aX ? h.x : -h.x, aY ? h.y : -h.y, aZ ? h.z : -h.z};
        };

        static constexpr int FACES[6][4][3] = {
            {{0, 0, 0}, {0, 1, 0}, {0, 1, 1}, {0, 0, 1}}, {{1, 0, 0}, {1, 1, 0}, {1, 1, 1}, {1, 0, 1}},
            {{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}, {{0, 1, 0}, {1, 1, 0}, {1, 1, 1}, {0, 1, 1}},
            {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, {{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}};

        for (const auto &face : FACES) {
            const auto a = corner(face[0][0], face[0][1], face[0][2]), b = corner(face[1][0], face[1][1], face[1][2]);
            const auto c = corner(face[2][0], face[2][1], face[2][2]), d = corner(face[3][0], face[3][1], face[3][2]);

            if (triangle_in(aCylinder, a, b, c) || triangle_in(aCylinder, a, c, d)) return true;
        }

        return false;
    }

    [[nodiscard]] bool capsule_in(const cylinder_frame &aCylinder, const vector3_type &aA, const vector3_type &aB,
        const floating_point_type aRadius) {
        const auto along = [&](const floating_point_type t) { return distance_to(aCylinder, aA + (aB - aA) * t); };

        floating_point_type low = 0, high = 1;

        for (int each = 0; each < 48; ++each) {
            const auto first = low + (high - low) / 3, second = high - (high - low) / 3;

            if (along(first) < along(second)) high = second; else low = first;
        }

        return std::min({along(0), along(1), along((low + high) * 0.5f)}) < aRadius - TOUCH;
    }

    [[nodiscard]] bool plane_in(const cylinder_frame &aCylinder, const shape_kinematics &aKinematics) {
        const auto plane = plane_of(aKinematics);

        const auto height_of = [&](const floating_point_type aY) {
            return (vector3_type{aCylinder.x, aY, aCylinder.z} - plane.point).dot_product(plane.normal);
        };

        const auto sideways = std::sqrt(plane.normal.x * plane.normal.x + plane.normal.z * plane.normal.z);

        return std::min(height_of(aCylinder.low), height_of(aCylinder.high)) - aCylinder.radius * sideways < -TOUCH;
    }

    template <typename data_type>
    [[nodiscard]] bool triangles_in(const cylinder_frame &aCylinder, const data_type &aData, const shape_kinematics &aKinematics) {
        if (aData.triangle_count() == 0) return false;

        const auto toLocal = aKinematics.orientation.inverse_unit();

        typename data_type::bounds reach;

        for (int corner = 0; corner < 8; ++corner) {
            const auto local = toLocal * (vector3_type{corner & 1 ? aCylinder.x + aCylinder.radius : aCylinder.x - aCylinder.radius,
                corner & 2 ? aCylinder.high : aCylinder.low,
                corner & 4 ? aCylinder.z + aCylinder.radius : aCylinder.z - aCylinder.radius} - aKinematics.position);

            reach.min = corner ? vector3_type::min(reach.min, local) : local;
            reach.max = corner ? vector3_type::max(reach.max, local) : local;
        }

        thread_local impl_thread_kept<std::vector<std::uint32_t>> keptCandidates;
        auto &candidates = keptCandidates.get();

        candidates.clear();

        aData.query(reach, candidates);

        for (const auto candidate : candidates) {
            vector3_type a, b, c;

            aData.triangle(candidate, a, b, c);

            if (triangle_in(aCylinder, aKinematics.position + aKinematics.orientation * a,
                aKinematics.position + aKinematics.orientation * b, aKinematics.position + aKinematics.orientation * c))
                return true;
        }

        return false;
    }

    [[nodiscard]] bool shape_in(const cylinder_frame &aCylinder, const shape_type &aShape, const shape_kinematics &aKinematics) {
        return std::visit(overloaded{
            [&](const sphere_shape &aSphere) { return distance_to(aCylinder, aKinematics.position) < aSphere.radius - TOUCH; },
            [&](const box_shape &aBox) {
                const auto box = bounds_of(aBox, aKinematics.position);

                return box_in(aCylinder, box.min, box.max);
            },
            [&](const obb_shape &aBox) { return obb_in(aCylinder, aBox, aKinematics); },
            [&](const capsule_shape &aCapsule) {
                const auto spine = segment_of(aCapsule, aKinematics);

                return capsule_in(aCylinder, spine.a, spine.b, aCapsule.radius);
            },
            [&](const plane_shape &) { return plane_in(aCylinder, aKinematics); },
            [&](const triangle_shape &aTriangle) {
                const auto corners = world_triangle(aTriangle, aKinematics);

                return triangle_in(aCylinder, corners.a, corners.b, corners.c);
            },
            [&](const mesh_shape &aMesh) { return aMesh.data && triangles_in(aCylinder, *aMesh.data, aKinematics); },
            [&](const heightfield_shape &aField) { return aField.data && triangles_in(aCylinder, *aField.data, aKinematics); },
        }, aShape);
    }
}

bool gdk::collisions::cylinder_meets_parts(const upright_cylinder &aCylinder, std::span<const collider_part> aParts,
    const shape_kinematics &aCollider) {
    if (aCylinder.radius <= 0 || aCylinder.height <= 0) return false;

    const cylinder_frame cylinder(aCylinder);

    for (const auto &part : aParts) {
        shape_kinematics placed;

        placed.position = aCollider.position + aCollider.orientation * part.position;
        placed.velocity = aCollider.velocity;
        placed.orientation = aCollider.orientation * part.rotation;

        if (shape_in(cylinder, part.shape, placed)) return true;
    }

    return false;
}

namespace {

    constexpr floating_point_type CUBE_TOUCH = 1e-5f;

    struct parallelepiped_frame final {
        vector3_type corner;
        std::array<vector3_type, 3> edges;

        std::array<vector3_type, 3> inverse;

        bool flat = false;

        vector3_type low, high;

        explicit parallelepiped_frame(const parallelepiped &aVolume)
        : corner(aVolume.corner)
        , edges(aVolume.edges) {
            const auto c0 = edges[1].cross_product(edges[2]);
            const auto c1 = edges[2].cross_product(edges[0]);
            const auto c2 = edges[0].cross_product(edges[1]);
            const auto determinant = edges[0].dot_product(c0);

            flat = std::abs(determinant) <= 1e-12f;

            if (!flat) inverse = {c0 * (1.0f / determinant), c1 * (1.0f / determinant), c2 * (1.0f / determinant)};

            low = high = corner;

            for (int each = 1; each < 8; ++each) {
                const auto at = world(vector3_type{each & 1 ? 1.0f : 0.0f, each & 2 ? 1.0f : 0.0f, each & 4 ? 1.0f : 0.0f});

                low = vector3_type::min(low, at);
                high = vector3_type::max(high, at);
            }
        }

        [[nodiscard]] vector3_type local(const vector3_type &aWorld) const {
            const auto offset = aWorld - corner;

            return {inverse[0].dot_product(offset), inverse[1].dot_product(offset), inverse[2].dot_product(offset)};
        }

        [[nodiscard]] vector3_type world(const vector3_type &aLocal) const {
            return corner + edges[0] * aLocal.x + edges[1] * aLocal.y + edges[2] * aLocal.z;
        }

        [[nodiscard]] bool inside(const vector3_type &aWorld) const {
            const auto at = local(aWorld);

            return at.x > CUBE_TOUCH && at.x < 1 - CUBE_TOUCH && at.y > CUBE_TOUCH && at.y < 1 - CUBE_TOUCH
                && at.z > CUBE_TOUCH && at.z < 1 - CUBE_TOUCH;
        }
    };

    [[nodiscard]] bool triangle_in_cube(const vector3_type &aA, const vector3_type &aB, const vector3_type &aC) {
        constexpr floating_point_type HALF = 0.5f - CUBE_TOUCH;

        const vector3_type middle{0.5f, 0.5f, 0.5f};
        const auto a = aA - middle, b = aB - middle, c = aC - middle;

        const auto apart = [&](const vector3_type &aAxis) {
            if (aAxis.x * aAxis.x + aAxis.y * aAxis.y + aAxis.z * aAxis.z < 1e-20f) return false;

            const auto pa = a.dot_product(aAxis), pb = b.dot_product(aAxis), pc = c.dot_product(aAxis);
            const auto reach = HALF * (std::abs(aAxis.x) + std::abs(aAxis.y) + std::abs(aAxis.z));

            return std::min({pa, pb, pc}) >= reach || std::max({pa, pb, pc}) <= -reach;
        };

        const std::array<vector3_type, 3> faces{vector3_type{1, 0, 0}, vector3_type{0, 1, 0}, vector3_type{0, 0, 1}};

        for (const auto &face : faces) if (apart(face)) return false;

        const std::array<vector3_type, 3> sides{b - a, c - b, a - c};

        if (apart(sides[0].cross_product(sides[1]))) return false;

        for (const auto &face : faces)
            for (const auto &side : sides)
                if (apart(face.cross_product(side))) return false;

        return true;
    }

    [[nodiscard]] bool triangle_in(const parallelepiped_frame &aVolume, const vector3_type &aA, const vector3_type &aB,
        const vector3_type &aC) {
        return triangle_in_cube(aVolume.local(aA), aVolume.local(aB), aVolume.local(aC));
    }

    template <typename corner_type>
    [[nodiscard]] bool box_faces_in(const parallelepiped_frame &aVolume, const corner_type &aCorner) {
        static constexpr int FACES[6][4][3] = {
            {{0, 0, 0}, {0, 1, 0}, {0, 1, 1}, {0, 0, 1}}, {{1, 0, 0}, {1, 1, 0}, {1, 1, 1}, {1, 0, 1}},
            {{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}, {{0, 1, 0}, {1, 1, 0}, {1, 1, 1}, {0, 1, 1}},
            {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, {{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}};

        for (const auto &face : FACES) {
            const auto a = aCorner(face[0][0], face[0][1], face[0][2]), b = aCorner(face[1][0], face[1][1], face[1][2]);
            const auto c = aCorner(face[2][0], face[2][1], face[2][2]), d = aCorner(face[3][0], face[3][1], face[3][2]);

            if (triangle_in(aVolume, a, b, c) || triangle_in(aVolume, a, c, d)) return true;
        }

        return false;
    }

    [[nodiscard]] std::array<triangle_points, 12> faces_of(const parallelepiped_frame &aVolume) {
        static constexpr int FACES[6][4][3] = {
            {{0, 0, 0}, {0, 1, 0}, {0, 1, 1}, {0, 0, 1}}, {{1, 0, 0}, {1, 1, 0}, {1, 1, 1}, {1, 0, 1}},
            {{0, 0, 0}, {1, 0, 0}, {1, 0, 1}, {0, 0, 1}}, {{0, 1, 0}, {1, 1, 0}, {1, 1, 1}, {0, 1, 1}},
            {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, {{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}}};

        const auto corner = [&](const int (&aCorner)[3]) {
            return aVolume.world({static_cast<floating_point_type>(aCorner[0]), static_cast<floating_point_type>(aCorner[1]),
                static_cast<floating_point_type>(aCorner[2])});
        };

        std::array<triangle_points, 12> out;

        for (std::size_t face = 0; face < 6; ++face) {
            const auto a = corner(FACES[face][0]), b = corner(FACES[face][1]);
            const auto c = corner(FACES[face][2]), d = corner(FACES[face][3]);

            out[face * 2] = {a, b, c};
            out[face * 2 + 1] = {a, c, d};
        }

        return out;
    }

    [[nodiscard]] bool segment_crosses(const parallelepiped_frame &aVolume, const vector3_type &aA, const vector3_type &aB) {
        const auto from = aVolume.local(aA), to = aVolume.local(aB);

        floating_point_type enter = 0, leave = 1;

        for (std::size_t axis = 0; axis < 3; ++axis) {
            const auto start = from[axis], delta = to[axis] - start;

            if (std::abs(delta) < 1e-12f) {
                if (start <= CUBE_TOUCH || start >= 1 - CUBE_TOUCH) return false;

                continue;
            }

            auto low = (CUBE_TOUCH - start) / delta, high = (1 - CUBE_TOUCH - start) / delta;

            if (low > high) std::swap(low, high);

            enter = std::max(enter, low);
            leave = std::min(leave, high);

            if (enter >= leave) return false;
        }

        return true;
    }

    [[nodiscard]] floating_point_type distance_to_faces(const parallelepiped_frame &aVolume, const vector3_type &aA,
        const vector3_type &aB) {
        static const impl_std_tuning POLICY{};

        auto least = std::numeric_limits<floating_point_type>::infinity();

        for (const auto &face : faces_of(aVolume)) {
            const auto points = closest_points_segment_triangle(segment{aA, aB}, face, POLICY);

            least = std::min(least, (points.on_first - points.on_second).length());
        }

        return least;
    }

    [[nodiscard]] bool plane_in(const parallelepiped_frame &aVolume, const shape_kinematics &aKinematics) {
        const auto plane = plane_of(aKinematics);

        for (int each = 0; each < 8; ++each) {
            const auto at = aVolume.world({each & 1 ? 1.0f : 0.0f, each & 2 ? 1.0f : 0.0f, each & 4 ? 1.0f : 0.0f});

            if ((at - plane.point).dot_product(plane.normal) < -1e-4f) return true;
        }

        return false;
    }

    template <typename data_type>
    [[nodiscard]] bool triangles_in(const parallelepiped_frame &aVolume, const data_type &aData,
        const shape_kinematics &aKinematics) {
        if (aData.triangle_count() == 0) return false;

        const auto toLocal = aKinematics.orientation.inverse_unit();

        typename data_type::bounds reach;

        for (int corner = 0; corner < 8; ++corner) {
            const auto local = toLocal * (vector3_type{corner & 1 ? aVolume.high.x : aVolume.low.x,
                corner & 2 ? aVolume.high.y : aVolume.low.y, corner & 4 ? aVolume.high.z : aVolume.low.z} - aKinematics.position);

            reach.min = corner ? vector3_type::min(reach.min, local) : local;
            reach.max = corner ? vector3_type::max(reach.max, local) : local;
        }

        thread_local impl_thread_kept<std::vector<std::uint32_t>> keptCandidates;
        auto &candidates = keptCandidates.get();

        candidates.clear();

        aData.query(reach, candidates);

        for (const auto candidate : candidates) {
            vector3_type a, b, c;

            aData.triangle(candidate, a, b, c);

            if (triangle_in(aVolume, aKinematics.position + aKinematics.orientation * a,
                aKinematics.position + aKinematics.orientation * b, aKinematics.position + aKinematics.orientation * c))
                return true;
        }

        return false;
    }

    [[nodiscard]] bool shape_in(const parallelepiped_frame &aVolume, const shape_type &aShape,
        const shape_kinematics &aKinematics) {
        return std::visit(overloaded{
            [&](const sphere_shape &aSphere) {
                if (aVolume.inside(aKinematics.position)) return true;

                return distance_to_faces(aVolume, aKinematics.position, aKinematics.position) < aSphere.radius - 1e-4f;
            },
            [&](const box_shape &aBox) {
                const auto box = bounds_of(aBox, aKinematics.position);

                const auto middle = aVolume.world({0.5f, 0.5f, 0.5f});

                if (middle.x > box.min.x && middle.x < box.max.x && middle.y > box.min.y && middle.y < box.max.y
                    && middle.z > box.min.z && middle.z < box.max.z) return true;

                return box_faces_in(aVolume, [&](const int aX, const int aY, const int aZ) {
                    return vector3_type{aX ? box.max.x : box.min.x, aY ? box.max.y : box.min.y, aZ ? box.max.z : box.min.z};
                });
            },
            [&](const obb_shape &aBox) {
                const auto &h = aBox.half_extents;
                const auto middle = aKinematics.orientation.inverse_unit() * (aVolume.world({0.5f, 0.5f, 0.5f}) - aKinematics.position);

                if (std::abs(middle.x) < h.x && std::abs(middle.y) < h.y && std::abs(middle.z) < h.z) return true;

                return box_faces_in(aVolume, [&](const int aX, const int aY, const int aZ) {
                    return aKinematics.position + aKinematics.orientation * vector3_type{aX ? h.x : -h.x, aY ? h.y : -h.y,
                        aZ ? h.z : -h.z};
                });
            },
            [&](const capsule_shape &aCapsule) {
                const auto spine = segment_of(aCapsule, aKinematics);

                if (segment_crosses(aVolume, spine.a, spine.b)) return true;

                return distance_to_faces(aVolume, spine.a, spine.b) < aCapsule.radius - 1e-4f;
            },
            [&](const plane_shape &) { return plane_in(aVolume, aKinematics); },
            [&](const triangle_shape &aTriangle) {
                const auto corners = world_triangle(aTriangle, aKinematics);

                return triangle_in(aVolume, corners.a, corners.b, corners.c);
            },
            [&](const mesh_shape &aMesh) { return aMesh.data && triangles_in(aVolume, *aMesh.data, aKinematics); },
            [&](const heightfield_shape &aField) { return aField.data && triangles_in(aVolume, *aField.data, aKinematics); },
        }, aShape);
    }
}

bool gdk::collisions::parallelepiped_meets_parts(const parallelepiped &aVolume,
    std::span<const collider_part> aParts, const shape_kinematics &aCollider) {
    const parallelepiped_frame volume(aVolume);

    if (volume.flat) return false;

    for (const auto &part : aParts) {
        shape_kinematics placed;

        placed.position = aCollider.position + aCollider.orientation * part.position;
        placed.velocity = aCollider.velocity;
        placed.orientation = aCollider.orientation * part.rotation;

        if (shape_in(volume, part.shape, placed)) return true;
    }

    return false;
}

gdk::collisions::vector3_type gdk::collisions::parallelepiped_low(const parallelepiped &aVolume) {
    return parallelepiped_frame(aVolume).low;
}

gdk::collisions::vector3_type gdk::collisions::parallelepiped_high(const parallelepiped &aVolume) {
    return parallelepiped_frame(aVolume).high;
}
