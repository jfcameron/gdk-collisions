// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_SHAPE_GEOMETRY_H
#define GDK_COLLISIONS_IMPL_SHAPE_GEOMETRY_H

#include <gdk/collisions/impl_std_tuning.h>
#include <gdk/collisions/impl_shape.h>

#include <algorithm>

namespace gdk::collisions {
    /// \brief closest points, frames and placements shared by contact generation and scene queries
    namespace geometry {
        struct box_bounds final {
            vector3_type min;
            vector3_type max;
        };

        struct segment final {
            vector3_type a;
            vector3_type b;
        };

        /// \brief the mutually closest pair of points between two pieces of geometry
        struct closest_points final {
            vector3_type on_first;
            vector3_type on_second;

            /// \brief set when on_first lies inside the other shape rather than outside it
            bool inside = false;
        };

        struct triangle_points final {
            vector3_type a;
            vector3_type b;
            vector3_type c;
        };

        struct box_frame final {
            vector3_type centre;
            vector3_type half_extents;
            vector3_type axis[3];
        };

        struct plane_frame final {
            vector3_type point;
            vector3_type normal;
        };

        [[nodiscard]] box_bounds bounds_of(const box_shape &aBox, const vector3_type &aPosition);

        /// \brief the interior segment of a shape at a position. Non-capsules degenerate to a point.
        [[nodiscard]] segment segment_of(const shape_type &aShape, const shape_kinematics &aKinematics);

        [[nodiscard]] inline floating_point_type clamp01(const floating_point_type aValue) {
            return std::max(0.0f, std::min(1.0f, aValue));
        }

        /// from Real-Time Collision Detection by Christer Ericson, published by Morgan Kaufmann Publishers, © 2005 Elsevier Inc
        // inline because the segments are often made just before: storing them and reading them back took longer than this does
        [[nodiscard]] inline closest_points closest_points_between_segments(const segment &aFirst,
            const segment &aSecond, const impl_std_tuning &aPolicy) {
            const auto d1 = aFirst.b - aFirst.a;
            const auto d2 = aSecond.b - aSecond.a;
            const auto r = aFirst.a - aSecond.a;

            const auto a = d1.dot_product(d1);
            const auto e = d2.dot_product(d2);
            const auto f = d2.dot_product(r);
            const auto epsilon = aPolicy.NORMALIZATION_THRESHOLD;

            floating_point_type s = 0;
            floating_point_type t = 0;

            if (a <= epsilon && e <= epsilon) {
            }
            else if (a <= epsilon) {
                t = clamp01(f / e);
            }
            else {
                const auto c = d1.dot_product(r);
                if (e <= epsilon) {
                    s = clamp01(-c / a);
                }
                else {
                    const auto b = d1.dot_product(d2);
                    const auto denominator = a * e - b * b;

                    s = denominator != 0.0f ? clamp01((b * f - c * e) / denominator) : 0.0f;
                    t = (b * s + f) / e;

                    if (t < 0.0f) { t = 0.0f; s = clamp01(-c / a); }
                    else if (t > 1.0f) { t = 1.0f; s = clamp01((b - c) / a); }
                }
            }

            return closest_points{aFirst.a + d1 * s, aSecond.a + d2 * t};
        }

        [[nodiscard]] triangle_points world_triangle(const triangle_shape &aTriangle,
            const shape_kinematics &aKinematics);

        /// from Real-Time Collision Detection by Christer Ericson, published by Morgan Kaufmann Publishers, © 2005 Elsevier Inc
        [[nodiscard]] vector3_type closest_point_on_triangle(const triangle_points &aTriangle,
            const vector3_type &aPoint);

        [[nodiscard]] closest_points closest_points_segment_triangle(const segment &aSegment,
            const triangle_points &aTriangle, const impl_std_tuning &aPolicy);

        [[nodiscard]] vector3_type closest_point_on_box(const box_bounds &aBounds, const vector3_type &aPoint);

        /// \brief inside is set when the segment's nearest point lies within the box
        [[nodiscard]] closest_points closest_points_segment_box(const segment &aSegment,
            const box_bounds &aBounds, const impl_std_tuning &aPolicy);

        [[nodiscard]] box_frame frame_of(const vector3_type &aHalfExtents,
            const vector3_type &aCentre, const quaternion_type &aOrientation);

        /// \brief half the box's width along aAxis
        [[nodiscard]] floating_point_type projected_radius(const box_frame &aBox, const vector3_type &aAxis);

        /// \brief a plane collider's surface: its position, and its local +Y turned into the world
        [[nodiscard]] plane_frame plane_of(const shape_kinematics &aKinematics);
    }
}

#endif
