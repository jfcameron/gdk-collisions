// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_shape_geometry.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <variant>

using namespace gdk::collisions;
using namespace gdk::collisions::geometry;

namespace {
    [[nodiscard]] vector3_type nearest_face_point(const box_bounds &aBounds,
        const vector3_type &aPoint) {
        const auto toLow = aPoint - aBounds.min;
        const auto toHigh = aBounds.max - aPoint;

        auto axis = std::size_t{0};
        auto depth = std::numeric_limits<floating_point_type>::infinity();
        auto atMax = false;

        for (std::size_t i = 0; i < 3; ++i) {
            if (toLow[i] < depth) { depth = toLow[i]; axis = i; atMax = false; }
            if (toHigh[i] < depth) { depth = toHigh[i]; axis = i; atMax = true; }
        }

        auto face = aPoint;
        face[axis] = atMax ? aBounds.max[axis] : aBounds.min[axis];
        return face;
    }

    enum class triangle_part { a, b, c, ab, bc, ca, face };

    template <typename component_type>
    struct triangle_nearest final {
        gdk::math::vector3<component_type> point;
        triangle_part part;

        /// \brief 0 unless rounding could have chosen the part, else how much rounding there was, as a squared
        /// parallelogram area
        component_type doubt = 0;

        /// \brief whether rounding could have put the point anywhere on the part
        bool unusable = false;
    };

    template <typename component_type>
    [[nodiscard]] triangle_nearest<component_type> nearest_on_triangle(const triangle_points &aTriangle,
        const vector3_type &aPoint) {
        using vector = gdk::math::vector3<component_type>;

        const auto widened = [](const vector3_type &aVector) { return vector{aVector.x, aVector.y, aVector.z}; };
        const auto size_of = [](const vector &aVector) {
            return std::abs(aVector.x) + std::abs(aVector.y) + std::abs(aVector.z);
        };

        const auto a = widened(aTriangle.a), b = widened(aTriangle.b), c = widened(aTriangle.c), p = widened(aPoint);

        const auto ab = b - a;
        const auto ac = c - a;
        const auto ap = p - a;

        const auto d1 = ab.dot_product(ap);
        const auto d2 = ac.dot_product(ap);
        if (d1 <= 0 && d2 <= 0) return {a, triangle_part::a};

        const auto bp = p - b;
        const auto d3 = ab.dot_product(bp);
        const auto d4 = ac.dot_product(bp);
        if (d3 >= 0 && d4 <= d3) return {b, triangle_part::b};

        constexpr component_type ROUNDING_UNITS = 8;
        const auto reach = size_of(ap) + size_of(ab);
        const auto rounding = ROUNDING_UNITS * std::numeric_limits<component_type>::epsilon()
            * size_of(ab) * size_of(ac) * reach * reach;

        const auto vc = d1 * d4 - d3 * d2;
        auto doubt = std::abs(vc) <= rounding ? rounding : component_type{0};
        if (vc <= 0 && d1 >= 0 && d3 <= 0) return {a + ab * (d1 / (d1 - d3)), triangle_part::ab, doubt, d1 == d3};

        const auto cp = p - c;
        const auto d5 = ab.dot_product(cp);
        const auto d6 = ac.dot_product(cp);
        if (d6 >= 0 && d5 <= d6) return {c, triangle_part::c, doubt};

        const auto vb = d5 * d2 - d1 * d6;
        if (std::abs(vb) <= rounding) doubt = rounding;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) return {a + ac * (d2 / (d2 - d6)), triangle_part::ca, doubt, d2 == d6};

        const auto va = d3 * d6 - d5 * d4;
        if (std::abs(va) <= rounding) doubt = rounding;
        if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
            const auto length = (d4 - d3) + (d5 - d6);
            return {b + (c - b) * ((d4 - d3) / length), triangle_part::bc, doubt, length == 0};
        }

        const auto sum = va + vb + vc;
        const auto denominator = 1 / sum;
        return {a + ab * (vb * denominator) + ac * (vc * denominator), triangle_part::face, doubt, !(sum > rounding)};
    }

    /// \brief the square of twice the triangle's area
    [[nodiscard]] double square_of(const triangle_points &aTriangle) {
        const auto &[a, b, c] = aTriangle;
        const gdk::math::vector3<double> ab{double{b.x} - a.x, double{b.y} - a.y, double{b.z} - a.z},
            ac{double{c.x} - a.x, double{c.y} - a.y, double{c.z} - a.z};

        return ab.cross_product(ac).length_squared();
    }

    /// \brief for a triangle whose corners are in line
    [[nodiscard]] vector3_type nearest_on_edges(const triangle_points &aTriangle, const vector3_type &aPoint) {
        auto nearest = aTriangle.a;

        for (const auto &edge : {segment{aTriangle.a, aTriangle.b}, segment{aTriangle.b, aTriangle.c},
            segment{aTriangle.c, aTriangle.a}}) {
            const auto along = edge.b - edge.a;
            const auto square = along.length_squared();
            const auto point = square > 0 ? edge.a + along * clamp01((aPoint - edge.a).dot_product(along) / square) : edge.a;

            if ((point - aPoint).length_squared() < (nearest - aPoint).length_squared()) nearest = point;
        }

        return nearest;
    }
}

namespace gdk::collisions::geometry {
    box_bounds bounds_of(const box_shape &aBox, const vector3_type &aPosition) {
        return box_bounds{aPosition - aBox.half_extents, aPosition + aBox.half_extents};
    }

    segment segment_of(const shape_type &aShape, const shape_kinematics &aKinematics) {
        const auto &position = aKinematics.position;
        return std::visit(overloaded{
            [&](const sphere_shape &) { return segment{position, position}; },
            [&](const box_shape &) { return segment{position, position}; },
            [&](const obb_shape &) { return segment{position, position}; },
            [&](const plane_shape &) { return segment{position, position}; },
            [&](const triangle_shape &) { return segment{position, position}; },
            [&](const mesh_shape &) { return segment{position, position}; },
            [&](const heightfield_shape &) { return segment{position, position}; },
            [&](const capsule_shape &aCapsule) {
                const auto offset = aKinematics.orientation * vector3_type{0, aCapsule.half_height, 0};
                return segment{position - offset, position + offset};
            },
        }, aShape);
    }

    triangle_points world_triangle(const triangle_shape &aTriangle,
        const shape_kinematics &aKinematics) {
        return triangle_points{
            aKinematics.position + aKinematics.orientation * aTriangle.a,
            aKinematics.position + aKinematics.orientation * aTriangle.b,
            aKinematics.position + aKinematics.orientation * aTriangle.c};
    }

    vector3_type closest_point_on_triangle(const triangle_points &aTriangle,
        const vector3_type &aPoint) {
        const auto quick = nearest_on_triangle<floating_point_type>(aTriangle, aPoint);
        if (quick.doubt == 0 && !quick.unusable) return quick.point;

        // Where parts meet, a wrong choice is as near as the right one, unless the triangle is a sliver: there it
        // can be anywhere along it, or no number at all, and a compiler that contracts multiplies and adds chooses
        // otherwise than one that does not.
        constexpr double SLIVER = 64;

        if (!quick.unusable && square_of(aTriangle) > SLIVER * quick.doubt) return quick.point;

        const auto precise = nearest_on_triangle<double>(aTriangle, aPoint);

        const auto settled = precise.unusable ? nearest_on_edges(aTriangle, aPoint)
            : vector3_type{static_cast<floating_point_type>(precise.point.x),
                static_cast<floating_point_type>(precise.point.y), static_cast<floating_point_type>(precise.point.z)};

        // a point on the rim that is as near is as good
        const auto spare = 8 * std::numeric_limits<floating_point_type>::epsilon()
            * std::max({std::abs(aPoint.x), std::abs(aPoint.y), std::abs(aPoint.z)});

        const auto keep = !quick.unusable && (quick.part == precise.part || (quick.part != triangle_part::face
            && (quick.point - aPoint).length() <= (settled - aPoint).length() + spare));

        return keep ? quick.point : settled;
    }

    closest_points closest_points_segment_triangle(const segment &aSegment,
        const triangle_points &aTriangle, const impl_std_tuning &aPolicy) {
        closest_points best;
        auto bestDistanceSquared = std::numeric_limits<floating_point_type>::infinity();

        const auto consider = [&](const vector3_type &aOnSegment,
            const vector3_type &aOnTriangle) {
            const auto distanceSquared = (aOnSegment - aOnTriangle).length_squared();
            if (distanceSquared >= bestDistanceSquared) return;
            bestDistanceSquared = distanceSquared;
            best = closest_points{aOnSegment, aOnTriangle, false};
        };

        consider(aSegment.a, closest_point_on_triangle(aTriangle, aSegment.a));
        if (!(aSegment.a == aSegment.b)) consider(aSegment.b, closest_point_on_triangle(aTriangle, aSegment.b));

        const segment edges[3] = {
            segment{aTriangle.a, aTriangle.b},
            segment{aTriangle.b, aTriangle.c},
            segment{aTriangle.c, aTriangle.a}};

        for (const auto &edge : edges) {
            const auto pair = closest_points_between_segments(aSegment, edge, aPolicy);
            consider(pair.on_first, pair.on_second);
        }

        return best;
    }

    vector3_type closest_point_on_box(const box_bounds &aBounds,
        const vector3_type &aPoint) {
        return vector3_type{
            std::max(aBounds.min.x, std::min(aPoint.x, aBounds.max.x)),
            std::max(aBounds.min.y, std::min(aPoint.y, aBounds.max.y)),
            std::max(aBounds.min.z, std::min(aPoint.z, aBounds.max.z)),
        };
    }

    closest_points closest_points_segment_box(const segment &aSegment,
        const box_bounds &aBounds, const impl_std_tuning &aPolicy) {
        const auto direction = aSegment.b - aSegment.a;

        const auto point_at = [&aSegment, &direction](const floating_point_type aT) {
            return aSegment.a + direction * aT;
        };

        std::array<floating_point_type, 2 + 6> candidates{};
        std::size_t candidateCount = 0;
        candidates[candidateCount++] = 0;
        if (!(aSegment.a == aSegment.b)) candidates[candidateCount++] = 1;

        const auto add_crossing = [&](const floating_point_type aStart,
            const floating_point_type aDelta, const floating_point_type aPlane) {
            if (aDelta == 0) return;                      
            const auto t = (aPlane - aStart) / aDelta;
            if (t > 0 && t < 1) candidates[candidateCount++] = t;
        };

        add_crossing(aSegment.a.x, direction.x, aBounds.min.x);
        add_crossing(aSegment.a.x, direction.x, aBounds.max.x);
        add_crossing(aSegment.a.y, direction.y, aBounds.min.y);
        add_crossing(aSegment.a.y, direction.y, aBounds.max.y);
        add_crossing(aSegment.a.z, direction.z, aBounds.min.z);
        add_crossing(aSegment.a.z, direction.z, aBounds.max.z);

        for (std::size_t i = 1; i < candidateCount; ++i)
            for (auto j = i; j > 0 && candidates[j] < candidates[j - 1]; --j) std::swap(candidates[j], candidates[j - 1]);

        auto bestT = floating_point_type{0};
        auto bestDistanceSquared = std::numeric_limits<floating_point_type>::max();

        const auto consider = [&](const floating_point_type aT) {
            const auto onSegment = point_at(aT);
            const auto squared = (onSegment - closest_point_on_box(aBounds, onSegment)).length_squared();
            if (squared < bestDistanceSquared) { bestDistanceSquared = squared; bestT = aT; }
        };

        for (std::size_t i = 0; i < candidateCount; ++i) consider(candidates[i]);

        for (std::size_t i = 0; i + 1 < candidateCount; ++i) {
            const auto low = candidates[i];
            const auto high = candidates[i + 1];
            if (high <= low) continue;

            const auto middle = point_at((low + high) * 0.5f);

            auto quadraticA = floating_point_type{0};
            auto quadraticB = floating_point_type{0};

            const auto accumulate = [&](const floating_point_type aStart,
                const floating_point_type aDelta, const floating_point_type aMid,
                const floating_point_type aMin, const floating_point_type aMax) {
                if (aMid >= aMin && aMid <= aMax) return;
                const auto face = aMid < aMin ? aMin : aMax;
                quadraticA += aDelta * aDelta;
                quadraticB += 2.0f * aDelta * (aStart - face);
            };

            accumulate(aSegment.a.x, direction.x, middle.x, aBounds.min.x, aBounds.max.x);
            accumulate(aSegment.a.y, direction.y, middle.y, aBounds.min.y, aBounds.max.y);
            accumulate(aSegment.a.z, direction.z, middle.z, aBounds.min.z, aBounds.max.z);

            if (quadraticA <= aPolicy.NORMALIZATION_THRESHOLD) continue;

            const auto vertex = -quadraticB / (2.0f * quadraticA);
            if (vertex > low && vertex < high) consider(vertex);
        }

        const auto onSegment = point_at(bestT);
        const auto onBox = closest_point_on_box(aBounds, onSegment);

        if (onBox.x == onSegment.x && onBox.y == onSegment.y && onBox.z == onSegment.z)
            return closest_points{onSegment, nearest_face_point(aBounds, onSegment), true};

        return closest_points{onSegment, onBox, false};
    }

    box_frame frame_of(const vector3_type &aHalfExtents,
        const vector3_type &aCentre, const quaternion_type &aOrientation) {
        box_frame frame;
        frame.centre = aCentre;
        frame.half_extents = aHalfExtents;
        frame.axis[0] = aOrientation * vector3_type{1, 0, 0};
        frame.axis[1] = aOrientation * vector3_type{0, 1, 0};
        frame.axis[2] = aOrientation * vector3_type{0, 0, 1};
        return frame;
    }

    floating_point_type projected_radius(const box_frame &aBox,
        const vector3_type &aAxis) {
        return std::abs(aAxis.dot_product(aBox.axis[0])) * aBox.half_extents.x
             + std::abs(aAxis.dot_product(aBox.axis[1])) * aBox.half_extents.y
             + std::abs(aAxis.dot_product(aBox.axis[2])) * aBox.half_extents.z;
    }

    plane_frame plane_of(const shape_kinematics &aKinematics) {
        return plane_frame{aKinematics.position,
            aKinematics.orientation * vector3_type{0, 1, 0}};
    }
}
