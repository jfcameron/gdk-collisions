// © Joseph Cameron - MIT License

#include <gdk/collisions/exception.h>
#include <gdk/collisions/impl_collision_profile.h>
#include <gdk/collisions/impl_lanes.h>
#include <gdk/collisions/impl_narrow_phase.h>
#include <gdk/collisions/impl_shape_geometry.h>
#include <gdk/collisions/impl_thread_kept.h>
#include <gdk/collisions/impl_triangle_normal.h>

#include <variant>

#include <algorithm>
#include <array>
#include <concepts>
#include <cmath>
#include <limits>
#include <tuple>
#include <utility>
#include <vector>
#include <span>

using namespace gdk::collisions;
using namespace gdk::collisions::geometry;

namespace {
    template <typename shape> concept rounded_shape = std::same_as<shape, sphere_shape> || std::same_as<shape, capsule_shape>;
    template <typename shape> concept box_like_shape = std::same_as<shape, box_shape> || std::same_as<shape, obb_shape>;
    template <typename shape> concept solid_shape = rounded_shape<shape> || box_like_shape<shape>;
    template <typename shape> concept surface_shape = std::same_as<shape, mesh_shape> || std::same_as<shape, heightfield_shape>;

    constexpr gdk::collisions::floating_point_type ROUNDING_UNITS = 8;

    /// \brief how far apart two shapes are, and where
    struct separation final {
        floating_point_type distance;
        closest_points points;
    };

    /// \brief what to make of a contact that landed on a triangle's internal edge
    struct internal_edge_verdict final {
        /// \brief the subject is off this triangle's rim rather than over it
        bool doubtful = false;

        //! a replacement normal
        std::optional<vector3_type> normal;
    };

    [[nodiscard]] internal_edge_verdict corrected_internal_edge_normal(const std::uint8_t aInternalEdges,
                                                                       const triangle_points &aTriangle,
                                                                       const vector3_type &aContactPoint,
                                                                       const vector3_type &aContactNormal,
                                                                       const impl_std_tuning &aPolicy) {
        if (!aInternalEdges)
            return {};

        const auto precise = [](const vector3_type &aPoint) {
            return gdk::math::vector3<double>{aPoint.x, aPoint.y, aPoint.z};
        };
        const auto ab = precise(aTriangle.b) - precise(aTriangle.a);
        const auto ac = precise(aTriangle.c) - precise(aTriangle.a);
        const auto crossed = ab.cross_product(ac);
        const auto square = crossed.length_squared();
        if (square == 0)
            return {};
        const auto unit = crossed * (1 / std::sqrt(square));
        const vector3_type faceNormal{static_cast<floating_point_type>(unit.x),
                                      static_cast<floating_point_type>(unit.y),
                                      static_cast<floating_point_type>(unit.z)};

        const auto alignment = aContactNormal.dot_product(faceNormal);
        if (std::abs(alignment) >= 1.0f - aPolicy.FACE_CONTACT_COSINE_EPSILON)
            return {};

        const auto ap = precise(aContactPoint) - precise(aTriangle.a);
        // Cross products retain the small area lost by the Gram determinant on thin triangles.
        const auto v = ap.cross_product(ac).dot_product(crossed) / square;
        const auto w = ab.cross_product(ap).dot_product(crossed) / square;
        const auto u = 1.0f - v - w;

        const bool on[3] = {
            w <= aPolicy.BARYCENTRIC_EDGE_EPSILON, // edge a->b is opposite c
            u <= aPolicy.BARYCENTRIC_EDGE_EPSILON, // edge b->c is opposite a
            v <= aPolicy.BARYCENTRIC_EDGE_EPSILON, // edge c->a is opposite b
        };

        auto touched = false;

        for (int e = 0; e < 3; ++e) {
            if (!on[e])
                continue;
            if (!(aInternalEdges & (1u << e)))
                return {};
            touched = true;
        }

        if (!touched)
            return {};

        const auto snapped = alignment >= 0 ? faceNormal : faceNormal * -1.0f;

        return {std::abs(alignment) <= aPolicy.INTERNAL_EDGE_GHOST_COSINE, snapped};
    }

    /// \brief whether any of a segment is within a box, or no more than aSlack outside its faces
    [[nodiscard]] bool reaches(const box_frame &aBox, const segment &aSegment, const floating_point_type aSlack) {
        const auto from = aSegment.a - aBox.centre, along = aSegment.b - aSegment.a;
        floating_point_type first = 0, last = 1;

        for (std::size_t i = 0; i < 3; ++i) {
            const auto at = from.dot_product(aBox.axis[i]), pace = along.dot_product(aBox.axis[i]);
            const auto reach = aBox.half_extents[i] + aSlack;

            if (pace == 0) {
                if (std::abs(at) > reach) return false;
                continue;
            }

            const auto low = (-reach - at) / pace, high = (reach - at) / pace;

            first = std::max(first, std::min(low, high));
            last = std::min(last, std::max(low, high));
        }

        return first <= last;
    }

    /// \brief corrected_internal_edge_normal for a box, which can touch a triangle far from the point nearest its centre
    /// \param aBox where it is when it touches
    /// \param aFace the way the triangle faces
    /// \param aSlack how far apart they can be and be taken as touching
    [[nodiscard]] internal_edge_verdict corrected_internal_edge_normal(const std::uint8_t aInternalEdges,
        const triangle_points &aTriangle, const vector3_type &aFace, const box_frame &aBox, const overlap &aContact,
        const floating_point_type aSlack, const impl_std_tuning &aPolicy) {
        if (!aInternalEdges || aFace.is_effectively_zero()) return {};

        const auto alignment = aContact.contact_normal.dot_product(aFace);
        if (std::abs(alignment) >= 1.0f - aPolicy.FACE_CONTACT_COSINE_EPSILON) return {};

        // an edge of the surface itself holds a box off in the direction it faces
        constexpr floating_point_type LEAST_FACING = 0.01f;

        const auto across = aContact.contact_normal - aFace * alignment;
        const vector3_type corners[] = {aTriangle.a, aTriangle.b, aTriangle.c};

        for (std::size_t e = 0; e < 3; ++e) {
            if (aInternalEdges & (1u << e)) continue;

            const auto &from = corners[e], &to = corners[(e + 1) % 3], &third = corners[(e + 2) % 3];

            auto outward = (to - from).cross_product(aFace);
            if (outward.dot_product(third - from) > 0) outward = outward * -1.0f;

            if (outward.dot_product(across) > LEAST_FACING * outward.length() * across.length()
                && reaches(aBox, {from, to}, aSlack)) return {};
        }

        // a box that lies against the triangle's plane is held by nothing but its face. One through the plane may have met
        // the surface's edge at a corner of this triangle, and the edge is another's.
        const auto height = (aBox.centre - aTriangle.a).dot_product(aFace);

        floating_point_type reach = 0;
        for (std::size_t i = 0; i < 3; ++i) reach += aBox.half_extents[i] * std::abs(aBox.axis[i].dot_product(aFace));

        if (std::abs(height) < reach - aSlack) return corrected_internal_edge_normal(aInternalEdges, aTriangle,
            aContact.contact_point, aContact.contact_normal, aPolicy);

        return {std::abs(alignment) <= aPolicy.INTERNAL_EDGE_GHOST_COSINE, height >= 0 ? aFace : aFace * -1.0f};
    }

    [[nodiscard]] floating_point_type radius_of(const shape_type &aShape) {
        return std::visit(overloaded{
            [](const sphere_shape &aSphere) { return aSphere.radius; },
            [](const box_shape &) { return floating_point_type{0}; },
            [](const obb_shape &) { return floating_point_type{0}; },
            [](const triangle_shape &) { return floating_point_type{0}; },
            [](const mesh_shape &) { return floating_point_type{0}; },
            [](const heightfield_shape &) { return floating_point_type{0}; },
            [](const plane_shape &) { return floating_point_type{0}; },
            [](const capsule_shape &aCapsule) { return aCapsule.radius; },
        }, aShape);
    }

    /// \brief generic swept test for shapes whose separation is a distance query.
    /// \param aSampleAt gives the shapes' separation at a time
    template <typename sample_type>
    [[nodiscard]] std::optional<overlap> swept_by_separation(const floating_point_type aContactRadius,
        const vector3_type &aRelativeVelocity, const sample_type &aSampleAt, const delta_time_type aDeltaTime,
        const impl_std_tuning &aPolicy) {
        const auto relativeSpeed = aRelativeVelocity.length();

        const auto rounding_of = [](const separation &aSample) {
            const auto &a = aSample.points.on_first, &b = aSample.points.on_second;

            const auto scale = std::max({std::abs(a.x), std::abs(a.y), std::abs(a.z), std::abs(b.x), std::abs(b.y), std::abs(b.z)});

            return ROUNDING_UNITS * std::numeric_limits<floating_point_type>::epsilon() * scale;
        };

        std::optional<vector3_type> lastReadable;

        const auto readable_of = [&](const separation &aSample, const floating_point_type aRounding) -> std::optional<vector3_type> {
            const auto delta = aSample.points.inside
                ? aSample.points.on_second - aSample.points.on_first
                : aSample.points.on_first - aSample.points.on_second;

            const auto length = delta.length();

            if (length > aPolicy.NORMALIZATION_THRESHOLD + aRounding) return delta * (1.0f / length);

            return std::nullopt;
        };

        const auto contact_at = [&](const delta_time_type aTime, const separation &aSample) {
            const auto normal = readable_of(aSample, rounding_of(aSample)).value_or(lastReadable.value_or(
                relativeSpeed > aPolicy.NORMALIZATION_THRESHOLD
                    ? aRelativeVelocity.normal() * -1.0f
                    : vector3_type{0, 1, 0}));

            overlap result;
            result.entry_time = aTime;
            result.exit_time = aDeltaTime;
            result.penetration = std::max(0.0f, aContactRadius - aSample.distance);
            result.contact_normal = normal;
            result.contact_point = aSample.points.on_second;
            return result;
        };

        delta_time_type time = 0;
        auto previousGap = std::numeric_limits<floating_point_type>::infinity();

        for (std::size_t step = 0;; ++step) {
            const auto sample = aSampleAt(time);

            if (step > aPolicy.CONSERVATIVE_ADVANCEMENT_MAX_STEPS) return contact_at(time, sample);

            GDK_COLLISION_PROFILE_COUNT(advancement_iterations, 1);

            const auto gap = sample.distance - aContactRadius;

            const auto rounding = rounding_of(sample);
            const auto touching = gap <= aPolicy.PENETRATION_DEPTH_EPSILON + rounding;

            // nothing closes faster than relativeSpeed but for rounding, of which this allows many times too much
            if (time == 0 && !touching && gap > relativeSpeed * aDeltaTime * 1.0001f) return std::nullopt;

            const auto readable = readable_of(sample, rounding);
            if (readable) lastReadable = readable;

            const auto closing = readable ? -aRelativeVelocity.dot_product(*readable) : relativeSpeed;

            if (touching && (closing < aPolicy.MIN_SWEPT_SPEED || gap <= closing * aPolicy.TIME_OF_IMPACT_EPSILON))
                return contact_at(time, sample);

            if (relativeSpeed <= aPolicy.NORMALIZATION_THRESHOLD) return std::nullopt;

            if (closing < aPolicy.MIN_SWEPT_SPEED) return std::nullopt;

            if (gap >= previousGap) return touching ? std::optional(contact_at(time, sample)) : std::nullopt;
            previousGap = gap;

            const auto next = time + gap / closing;
            if (next > aDeltaTime) return std::nullopt;

            time = next;
        }
    }

    /// \brief a surface's triangle, turned as the surface is
    struct turned_triangle final {
        triangle_points corners;

        turned_triangle(const triangle_shape &aTriangle, const quaternion_type &aOrientation)
        : corners{aOrientation * aTriangle.a, aOrientation * aTriangle.b, aOrientation * aTriangle.c}
        {}

        [[nodiscard]] triangle_points at(const vector3_type &aPosition) const {
            return {aPosition + corners.a, aPosition + corners.b, aPosition + corners.c};
        }
    };

    /// \brief half of a rounded shape's interior segment, turned as the shape is
    [[nodiscard]] vector3_type half_segment(const sphere_shape &, const shape_kinematics &) { return vector3_type::zero; }
    [[nodiscard]] vector3_type half_segment(const capsule_shape &aCapsule, const shape_kinematics &aKinematics) {
        return aKinematics.orientation * vector3_type{0, aCapsule.half_height, 0};
    }

    /// \brief a rounded shape against another shape. Neither turns on the way, so each is turned only once
    template <rounded_shape subject_type, typename other_type>
    [[nodiscard]] std::optional<overlap> swept_by_separation(const subject_type &aSubjectShape, const shape_kinematics &aSubject,
        const other_type &aOtherShape, const shape_kinematics &aOther, const delta_time_type aDeltaTime,
        const impl_std_tuning &aPolicy) {
        const auto half = half_segment(aSubjectShape, aSubject);

        const auto swept = [&](const floating_point_type aRadius, const auto &aClosest) {
            return swept_by_separation(aRadius, aSubject.velocity - aOther.velocity, [&](const delta_time_type aTime) {
                const auto centre = aSubject.position + aSubject.velocity * aTime;
                const closest_points points = aClosest(segment{centre - half, centre + half}, aOther.position + aOther.velocity * aTime);
                const auto distance = (points.on_first - points.on_second).length();

                return separation{points.inside ? -distance : distance, points};
            }, aDeltaTime, aPolicy);
        };

        if constexpr (std::same_as<other_type, turned_triangle>)
            return swept(aSubjectShape.radius, [&](const segment &aSegment, const vector3_type &aPosition) {
                return closest_points_segment_triangle(aSegment, aOtherShape.at(aPosition), aPolicy);
            });
        else if constexpr (std::same_as<other_type, box_shape>)
            return swept(aSubjectShape.radius, [&](const segment &aSegment, const vector3_type &aPosition) {
                return closest_points_segment_box(aSegment, bounds_of(aOtherShape, aPosition), aPolicy);
            });
        else if constexpr (std::same_as<other_type, obb_shape>)
            return swept(aSubjectShape.radius, [&, inverse = aOther.orientation.inverse_unit()](const segment &aSegment,
                const vector3_type &aPosition) {
                const auto local = closest_points_segment_box({inverse * (aSegment.a - aPosition), inverse * (aSegment.b - aPosition)},
                    {aOtherShape.half_extents * -1.0f, aOtherShape.half_extents}, aPolicy);

                return closest_points{aOther.orientation * local.on_first + aPosition,
                    aOther.orientation * local.on_second + aPosition, local.inside};
            });
        else return swept(aSubjectShape.radius + aOtherShape.radius, [&, otherHalf = half_segment(aOtherShape, aOther)](
            const segment &aSegment, const vector3_type &aPosition) {
            return closest_points_between_segments(aSegment, {aPosition - otherHalf, aPosition + otherHalf}, aPolicy);
        });
    }

    /// \brief a rotation of four vectors, each just as if it were turned alone
    [[nodiscard]] impl_lanes3 turned(const quaternion_type &aRotation, const impl_lanes3 &aVectors) {
        const auto axis = impl_lanes3::all({aRotation.x, aRotation.y, aRotation.z});
        const auto twice = axis.cross_product(aVectors) * impl_lanes::all(2);

        return aVectors + twice * impl_lanes::all(aRotation.w) + axis.cross_product(twice);
    }

    /// \brief three vectors, the last of them twice
    [[nodiscard]] impl_lanes3 side_by_side(const vector3_type &a, const vector3_type &b, const vector3_type &c) {
        const floating_point_type each[3][impl_lanes::COUNT] = {{a.x, b.x, c.x, c.x}, {a.y, b.y, c.y, c.y}, {a.z, b.z, c.z, c.z}};

        return impl_lanes3::load(each);
    }

    [[nodiscard]] impl_lanes3 side_by_side(const vector3_type (&aAxes)[3]) { return side_by_side(aAxes[0], aAxes[1], aAxes[2]); }

    /// \brief geometry::projected_radius along four axes
    [[nodiscard]] impl_lanes projected_radius(const box_frame &aBox, const impl_lanes3 &aAxes) {
        const auto width = [&](const std::size_t aAxis) {
            return aAxes.dot_product(impl_lanes3::all(aBox.axis[aAxis])).magnitude() * impl_lanes::all(aBox.half_extents[aAxis]);
        };

        return width(0) + width(1) + width(2);
    }

    struct projected_intervals final {
        impl_lanes subjectLow, subjectHigh, otherLow, otherHigh;
    };

    /// \brief up to four axes to project on
    struct axis_group final {
        impl_lanes3 axes;
        std::size_t count;
    };

    // With fixed orientations, every projected interval moves linearly. A contact exists only
    // where all axes' time intervals overlap; crossing one triangle's extended plane is insufficient.
    template <std::size_t count, typename project_type>
    [[nodiscard]] std::optional<overlap> linear_sweep(const axis_group (&aGroups)[count],
        const project_type &aProject, const vector3_type &aRelativeVelocity,
        const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy) {
        struct projection final {
            floating_point_type square[impl_lanes::COUNT], below[impl_lanes::COUNT], above[impl_lanes::COUNT],
                speed[impl_lanes::COUNT], start[impl_lanes::COUNT], end[impl_lanes::COUNT], x[impl_lanes::COUNT],
                y[impl_lanes::COUNT], z[impl_lanes::COUNT];
        } found[count];

        const auto epsilon = impl_lanes::all(aPolicy.PENETRATION_DEPTH_EPSILON);
        auto latest = impl_lanes::all(0), soonest = impl_lanes::all(aDeltaTime);

        for (std::size_t i = 0; i < count; ++i) {
            const auto squares = aGroups[i].axes.dot_product(aGroups[i].axes);
            const auto axes = aGroups[i].axes * (impl_lanes::all(1) / squares.square_root());
            const projected_intervals ranges = aProject(axes);

            const auto speeds = impl_lanes3::all(aRelativeVelocity).dot_product(axes);
            const auto belows = ranges.otherLow - ranges.subjectHigh;
            const auto starts = (belows - epsilon) / speeds,
                ends = (ranges.otherHigh - ranges.subjectLow + epsilon) / speeds;

            auto &group = found[i];

            squares.store(group.square);
            belows.store(group.below);
            (ranges.subjectLow - ranges.otherHigh).store(group.above);
            speeds.store(group.speed);
            starts.store(group.start);
            ends.store(group.end);
            axes.x.store(group.x);
            axes.y.store(group.y);
            axes.z.store(group.z);

            // Most pairs are apart, which the times alone tell. An axis that is too short, or that nothing moves along,
            // is left to the loop below.
            const auto skipped = (squares <= impl_lanes::all(aPolicy.NORMALIZATION_THRESHOLD))
                | (speeds.magnitude() <= impl_lanes::all(0)) | (15u ^ ((starts <= ends) | (ends <= starts)));

            if (skipped) continue;

            latest = impl_lanes::max(latest, impl_lanes::min(starts, ends));
            soonest = impl_lanes::min(soonest, impl_lanes::max(starts, ends));

            floating_point_type entries[impl_lanes::COUNT], exits[impl_lanes::COUNT];

            latest.store(entries);
            soonest.store(exits);

            if (std::max(std::max(entries[0], entries[1]), std::max(entries[2], entries[3]))
                > std::min(std::min(exits[0], exits[1]), std::min(exits[2], exits[3]))) return std::nullopt;
        }

        delta_time_type entry = 0, exit = aDeltaTime;
        auto largestGap = -std::numeric_limits<floating_point_type>::infinity();
        auto overlapNormal = vector3_type::zero;
        auto entryNormal = vector3_type::zero;
        bool touching = true;

        for (std::size_t k = 0; k < count; ++k) {
            const auto &group = found[k];

            for (std::size_t i = 0; i < aGroups[k].count; ++i) {
                if (group.square[i] < aPolicy.NORMALIZATION_THRESHOLD) continue;

                const vector3_type axis{group.x[i], group.y[i], group.z[i]};
                const auto below = group.below[i], above = group.above[i], speed = group.speed[i];
                const auto gap = std::max(below, above);
                if (gap > largestGap + aPolicy.PENETRATION_DEPTH_EPSILON) {
                    largestGap = gap;
                    overlapNormal = above > below ? axis : axis * -1.0f;
                }
                if (gap > aPolicy.PENETRATION_DEPTH_EPSILON) touching = false;

                if (speed == 0) {
                    if (gap > aPolicy.PENETRATION_DEPTH_EPSILON) return std::nullopt;
                    continue;
                }
                auto first = group.start[i], last = group.end[i];
                if (first > last) std::swap(first, last);
                if (first > entry) {
                    if (first > entry + aPolicy.AXIS_ENTRY_EPSILON || entryNormal.is_effectively_zero())
                        entryNormal = speed > 0 ? axis * -1.0f : axis;
                    entry = first;
                }
                exit = std::min(exit, last);
                if (entry > exit) return std::nullopt;
            }
        }

        overlap result;
        result.entry_time = touching ? 0 : entry;
        result.exit_time = exit;
        result.penetration = touching ? std::max(0.0f, -largestGap) : 0;
        result.contact_normal = touching ? overlapNormal : entryNormal;
        return result;
    }

    [[nodiscard]] std::optional<overlap> swept_box_triangle(
        const vector3_type &aBoxExtents, const quaternion_type &aBoxOrientation,
        const shape_kinematics &aBox, const turned_triangle &aTriangleShape,
        const shape_kinematics &aTriangle, const delta_time_type aDeltaTime,
        const impl_std_tuning &aPolicy) {
        const auto box = frame_of(aBoxExtents, aBox.position, aBoxOrientation);
        const auto triangle = aTriangleShape.at(aTriangle.position);
        const auto ab = triangle.b - triangle.a, bc = triangle.c - triangle.b, ca = triangle.a - triangle.c;
        const auto edges = side_by_side(ab, bc, ca);

        const auto across = [&](const std::size_t aAxis) {
            return axis_group{impl_lanes3::all(box.axis[aAxis]).cross_product(edges), 3};
        };

        const axis_group groups[] = {{impl_lanes3::all(ab.cross_product(bc)), 1}, {side_by_side(box.axis), 3},
            across(0), across(1), across(2)};

        auto result = linear_sweep(groups, [&](const impl_lanes3 &aAxes) {
            const auto centre = impl_lanes3::all(box.centre).dot_product(aAxes), radius = projected_radius(box, aAxes);
            const auto a = impl_lanes3::all(triangle.a).dot_product(aAxes), b = impl_lanes3::all(triangle.b).dot_product(aAxes),
                c = impl_lanes3::all(triangle.c).dot_product(aAxes);
            return projected_intervals{centre - radius, centre + radius, impl_lanes::min(impl_lanes::min(a, b), c),
                impl_lanes::max(impl_lanes::max(a, b), c)};
        }, aBox.velocity - aTriangle.velocity, aDeltaTime, aPolicy);
        if (result) result->contact_point = closest_point_on_triangle(
            aTriangleShape.at(aTriangle.position + aTriangle.velocity * result->entry_time),
            aBox.position + aBox.velocity * result->entry_time);
        return result;
    }

    [[nodiscard]] std::optional<overlap> swept_box_pair(
        const vector3_type &aSubjectExtents, const quaternion_type &aSubjectOrientation,
        const shape_kinematics &aSubject,
        const vector3_type &aOtherExtents, const quaternion_type &aOtherOrientation,
        const shape_kinematics &aOther, const delta_time_type aDeltaTime,
        const impl_std_tuning &aPolicy) {
        const auto subject = frame_of(aSubjectExtents, aSubject.position, aSubjectOrientation);
        const auto other = frame_of(aOtherExtents, aOther.position, aOtherOrientation);
        const auto otherAxes = side_by_side(other.axis);

        const auto across = [&](const std::size_t aAxis) {
            return axis_group{impl_lanes3::all(subject.axis[aAxis]).cross_product(otherAxes), 3};
        };

        const axis_group groups[] = {{side_by_side(subject.axis), 3}, {otherAxes, 3}, across(0), across(1), across(2)};

        auto result = linear_sweep(groups, [&](const impl_lanes3 &aAxes) {
            const auto first = impl_lanes3::all(subject.centre).dot_product(aAxes), second = impl_lanes3::all(other.centre).dot_product(aAxes);
            const auto firstRadius = projected_radius(subject, aAxes), secondRadius = projected_radius(other, aAxes);
            return projected_intervals{first - firstRadius, first + firstRadius, second - secondRadius, second + secondRadius};
        }, aSubject.velocity - aOther.velocity, aDeltaTime, aPolicy);
        if (result) result->contact_point = other.centre + aOther.velocity * result->entry_time
            + result->contact_normal * projected_radius(other, result->contact_normal);
        return result;
    }

    [[nodiscard]] floating_point_type gap_to_plane(const shape_type &aShape,
        const shape_kinematics &aKinematics, const plane_frame &aPlane) {
        const auto centreHeight = (aKinematics.position - aPlane.point).dot_product(aPlane.normal);

        return std::visit(overloaded{
            [&](const sphere_shape &aSphere) { return centreHeight - aSphere.radius; },
            [&](const box_shape &aBox) {
                return centreHeight - projected_radius(
                    frame_of(aBox.half_extents, aKinematics.position, quaternion_type::identity),
                    aPlane.normal);
            },
            [&](const obb_shape &aBox) {
                return centreHeight - projected_radius(
                    frame_of(aBox.half_extents, aKinematics.position, aKinematics.orientation),
                    aPlane.normal);
            },
            [&](const capsule_shape &aCapsule) {
                const auto offset = (aKinematics.orientation * vector3_type{0, aCapsule.half_height, 0}).dot_product(aPlane.normal);
                return centreHeight - std::abs(offset) - aCapsule.radius;
            },
            [&](const triangle_shape &aTriangle) {
                const auto world = world_triangle(aTriangle, aKinematics);
                return std::min({
                    (world.a - aPlane.point).dot_product(aPlane.normal),
                    (world.b - aPlane.point).dot_product(aPlane.normal),
                    (world.c - aPlane.point).dot_product(aPlane.normal)});
            },
            [&](const heightfield_shape &) {
                return std::numeric_limits<floating_point_type>::max();
            },
            [&](const mesh_shape &) {
                return std::numeric_limits<floating_point_type>::max();
            },
            [&](const plane_shape &) -> floating_point_type {
                throw exception("gdk::collision: half-space against half-space is not a "
                    "supported pair -- two infinite planes have no bounded overlap to report");
            },
        }, aShape);
    }

    [[nodiscard]] std::optional<overlap> vs_plane(const shape_type &aSubjectShape,
        const shape_kinematics &aSubject, const shape_kinematics &aPlaneKinematics,
        const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy) {
        const auto plane = plane_of(aPlaneKinematics);
        const auto gap = gap_to_plane(aSubjectShape, aSubject, plane);

        const auto contact_at = [&](const delta_time_type aTime,
            const floating_point_type aGap) {
            overlap result;
            result.entry_time = aTime;
            result.exit_time = aDeltaTime;
            result.penetration = std::max(0.0f, -aGap);
            result.contact_normal = plane.normal;
            const auto centre = aSubject.position + aSubject.velocity * aTime;
            result.contact_point = centre - plane.normal * (centre - plane.point).dot_product(plane.normal);
            return result;
        };

        if (gap <= aPolicy.PENETRATION_DEPTH_EPSILON) return contact_at(0.0f, gap);

        const auto rate = (aSubject.velocity - aPlaneKinematics.velocity).dot_product(plane.normal);
        if (rate >= -aPolicy.MIN_SWEPT_SPEED) return std::nullopt;

        const auto time = gap / -rate;
        if (time > aDeltaTime) return std::nullopt;

        return contact_at(time, 0.0f);
    }

    std::optional<overlap> sphere_vs_sphere(const sphere_shape &aSubjectShape, const shape_kinematics &aSubject,
        const sphere_shape &aOtherShape, const shape_kinematics &aOther,
        const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy) {
        const auto p = aSubject.position - aOther.position;
        const auto v = aSubject.velocity - aOther.velocity;
        const auto r = aSubjectShape.radius + aOtherShape.radius;
        const auto a = v.dot_product(v);

        if (a < aPolicy.MIN_SWEPT_SPEED * aPolicy.MIN_SWEPT_SPEED) {
            const auto distSquared = p.dot_product(p);
            if (distSquared > r * r) return std::nullopt;

            const auto distance = std::sqrt(distSquared);
            const auto normal = distance > aPolicy.NORMALIZATION_THRESHOLD
                ? p * (1.0f / distance)
                : vector3_type{1.0f, 0.0f, 0.0f};

            overlap result;
            result.entry_time = 0.0f;
            result.exit_time = aDeltaTime;
            result.penetration = r - distance;
            result.contact_normal = normal;
            result.contact_point = aOther.position + normal * aOtherShape.radius;
            return result;
        }

        const auto b = 2.0f * p.dot_product(v);
        const auto c = p.dot_product(p) - r * r;

        const auto discriminant = b * b - 4 * a * c;
        if (discriminant < 0) return std::nullopt;

        const auto sqrtDisc = std::sqrt(discriminant);
        const auto t1 = (-b - sqrtDisc) / (2 * a);
        const auto t2 = (-b + sqrtDisc) / (2 * a);

        const auto entryTime = std::max(0.0f, t1);
        const auto exitTime = std::min(aDeltaTime, t2);

        if (entryTime > exitTime || exitTime < 0.0f || entryTime > aDeltaTime) return std::nullopt;

        const auto separationAtImpact = p + v * entryTime;
        const auto distanceAtImpact = separationAtImpact.length();
        const auto normal = distanceAtImpact > aPolicy.NORMALIZATION_THRESHOLD
            ? separationAtImpact * (1.0f / distanceAtImpact)
            : (v.length_squared() > aPolicy.MIN_SWEPT_SPEED * aPolicy.MIN_SWEPT_SPEED
                ? v.normal() * -1.0f
                : vector3_type{1.0f, 0.0f, 0.0f});

        overlap result;
        result.entry_time = entryTime;
        result.exit_time = exitTime;
        result.penetration = std::max(0.0f, r - distanceAtImpact);
        result.contact_normal = normal;
        result.contact_point = (aOther.position + aOther.velocity * entryTime) + normal * aOtherShape.radius;
        return result;
    }


    struct axis_list final {
        std::array<std::size_t, 3> axes{};
        std::size_t count = 0;

        void push(const std::size_t aAxis) { axes[count++] = aAxis; }

        [[nodiscard]] std::span<const std::size_t> view() const { return {axes.data(), count}; }
    };

    std::optional<overlap> box_vs_box(const box_shape &aSubjectShape, const shape_kinematics &aSubject,
        const box_shape &aOtherShape, const shape_kinematics &aOther,
        const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy) {
        const auto thisBroadPhaseBounds = bounds_of(aSubjectShape, aSubject.position);
        const auto otherBroadPhaseBounds = bounds_of(aOtherShape, aOther.position);
        const auto relativeVelocity = aSubject.velocity - aOther.velocity;

        const auto contact_at = [&](const std::span<const std::size_t> aAxes, const delta_time_type aToi) {
            const auto boundsA = bounds_of(aSubjectShape, aSubject.position + aSubject.velocity * aToi);
            const auto boundsB = bounds_of(aOtherShape, aOther.position + aOther.velocity * aToi);

            struct contact final {
                vector3_type normal = vector3_type::zero;
                floating_point_type penetration = std::numeric_limits<floating_point_type>::infinity();
                vector3_type point = vector3_type::zero;
            } best;

            for (const auto i : aAxes) {
                const auto penetration = std::min(boundsA.max[i] - boundsB.min[i],
                    boundsB.max[i] - boundsA.min[i]);

                if (penetration >= best.penetration) continue;

                const auto vi = relativeVelocity[i];
                const auto sign = std::abs(vi) >= aPolicy.MIN_SWEPT_SPEED
                    ? (vi > 0.0f ? -1.0f : 1.0f)
                    : ((boundsA.min[i] + boundsA.max[i]) < (boundsB.min[i] + boundsB.max[i]) ? -1.0f : 1.0f);

                auto normal = vector3_type::zero;
                normal[i] = sign;

                best.penetration = penetration;
                best.normal = normal;
            }

            const auto centre = aSubject.position + aSubject.velocity * aToi;
            best.point = vector3_type{
                std::max(boundsB.min.x, std::min(centre.x, boundsB.max.x)),
                std::max(boundsB.min.y, std::min(centre.y, boundsB.max.y)),
                std::max(boundsB.min.z, std::min(centre.z, boundsB.max.z)),
            };
            return best;
        };

        auto anyMoving = false;
        auto entryMax = -std::numeric_limits<floating_point_type>::infinity();
        auto exitMin = std::numeric_limits<floating_point_type>::infinity();
        auto minPenetration = std::numeric_limits<floating_point_type>::infinity();
        auto staticAxis = std::size_t{0};
        axis_list toiAxes;

        for (std::size_t i(0); i < 3; ++i) {
            const auto vi = relativeVelocity[i];

            if (std::abs(vi) < aPolicy.MIN_SWEPT_SPEED) {
                if (thisBroadPhaseBounds.max[i] < otherBroadPhaseBounds.min[i] || 
                    thisBroadPhaseBounds.min[i] > otherBroadPhaseBounds.max[i])
                    return std::nullopt;

                const auto overlap =
                    std::min(thisBroadPhaseBounds.max[i], otherBroadPhaseBounds.max[i]) -
                    std::max(thisBroadPhaseBounds.min[i], otherBroadPhaseBounds.min[i]);
                if (overlap < minPenetration) {
                    minPenetration = overlap;
                    staticAxis = i;
                }
                continue;
            }

            anyMoving = true;

            const floating_point_type invVi = 1.0f / vi;
            const floating_point_type t1 = (otherBroadPhaseBounds.min[i] - thisBroadPhaseBounds.max[i]) * invVi;
            const floating_point_type t2 = (otherBroadPhaseBounds.max[i] - thisBroadPhaseBounds.min[i]) * invVi;

            const floating_point_type axisEntry = std::min(t1, t2);
            const floating_point_type axisExit  = std::max(t1, t2);

            if (axisEntry > entryMax + aPolicy.AXIS_ENTRY_EPSILON) {
                entryMax = axisEntry;
                toiAxes.count = 0;
                toiAxes.push(i);
            } else if (std::abs(axisEntry - entryMax) <= aPolicy.AXIS_ENTRY_EPSILON) {
                toiAxes.push(i);
            }

            exitMin = std::min(exitMin, axisExit);

            if (entryMax > exitMin) return std::nullopt;
        }

        if (!anyMoving) {
            if (!std::isfinite(minPenetration)) return std::nullopt;

            const std::size_t only[1] = {staticAxis};
            const auto contact = contact_at(only, 0.0f);
            overlap result;
            result.entry_time = 0.0f;
            result.exit_time = aDeltaTime;
            result.penetration = contact.penetration;
            result.contact_normal = contact.normal;
            result.contact_point = contact.point;
            return result;
        }

        if (exitMin < 0.0f || entryMax > aDeltaTime) return std::nullopt;

        {
            axis_list valid;
            for (const auto i : toiAxes.view()) {
                const auto vi = relativeVelocity[i];
                const floating_point_type invVi = 1.0f / vi;
                const floating_point_type t1 = (otherBroadPhaseBounds.min[i] - thisBroadPhaseBounds.max[i]) * invVi;
                const floating_point_type t2 = (otherBroadPhaseBounds.max[i] - thisBroadPhaseBounds.min[i]) * invVi;
                const floating_point_type axisEntry = std::min(t1, t2);
                const floating_point_type axisExit  = std::max(t1, t2);

                if (axisEntry <= exitMin + aPolicy.AXIS_ENTRY_EPSILON && 
                    axisExit >= entryMax - aPolicy.AXIS_ENTRY_EPSILON) 
                    valid.push(i);
            }
            toiAxes = valid;
        }

        if (toiAxes.count == 0) return std::nullopt;

        const auto toi = std::max(entryMax, 0.0f);

        static constexpr std::size_t EVERY_AXIS[3] = {0, 1, 2};

        const auto contact = contact_at(toi <= aPolicy.TIME_OF_IMPACT_EPSILON
            ? std::span<const std::size_t>(EVERY_AXIS) : toiAxes.view(), toi);
        overlap result;
        result.entry_time = toi;
        result.exit_time = std::min(aDeltaTime, exitMin);
        result.penetration = contact.penetration;
        result.contact_normal = contact.normal;
        result.contact_point = contact.point;
        return result;
    }
}

namespace {
    [[nodiscard]] bool is_closing_contact(const overlap &aOverlap, const shape_kinematics &aSubject,
        const shape_kinematics &aOther, const impl_std_tuning &aPolicy) {
        return aOverlap.penetration > aPolicy.PENETRATION_DEPTH_EPSILON
            || is_closing(aOverlap, aSubject, aOther, aPolicy);
    }

    template <box_like_shape shape>
    [[nodiscard]] quaternion_type orientation_of(const shape_kinematics &aKinematics) {
        return std::same_as<shape, obb_shape> ? aKinematics.orientation : quaternion_type::identity;
    }

    using precise_vector = gdk::math::vector3<double>;

    [[nodiscard]] precise_vector precise(const vector3_type &aPoint) { return {aPoint.x, aPoint.y, aPoint.z}; }

    [[nodiscard]] double size_of(const precise_vector &aVector) {
        return std::abs(aVector.x) + std::abs(aVector.y) + std::abs(aVector.z);
    }

    /// \brief finds triangles of a surface that a shape is sure to have no contact with, four at a time and in the surface's own
    /// space, by the axes cheapest to try. Every reach is longer by more than the contact tests can lose to rounding
    template <solid_shape shape>
    class triangle_sieve final {
    public:
        triangle_sieve(const shape &aShape, const shape_kinematics &aSubject, const impl_mesh_data::bounds &aSurface,
            const shape_kinematics &aPlaced, const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy)
        : m_Time(aDeltaTime)
        , m_ShortSquare(2 * aPolicy.NORMALIZATION_THRESHOLD) {
            const auto toLocal = aPlaced.orientation.inverse_unit();
            const auto velocity = aSubject.velocity - aPlaced.velocity;
            const auto swept = velocity.length() * aDeltaTime;

            m_Centre = toLocal * (aSubject.position - aPlaced.position);

            if constexpr (box_like_shape<shape>) {
                m_Velocity = toLocal * velocity;
                m_Box = frame_of(aShape.half_extents, m_Centre, toLocal * orientation_of<shape>(aSubject));
                m_Size = 2 * size_of(aShape.half_extents) + swept;
            }
            else {
                // its test looks no further than it could go straight at a triangle, however it moves
                m_Reach = aShape.radius + swept;
                m_Half = toLocal * half_segment(aShape, aSubject);
                m_Size = 2 * size_of(m_Half) + m_Reach;
            }

            const auto span = size_of(aSurface.min) + size_of(aSurface.max) + size_of(m_Centre) + size_of(aPlaced.position)
                + size_of(aSubject.position) + m_Size;

            m_Rounding = 32 * std::numeric_limits<floating_point_type>::epsilon() * span;
            m_Reach += aPolicy.PENETRATION_DEPTH_EPSILON + m_Rounding;
            m_Usable = span < 1e6f;
        }

        /// \brief those of a block's triangles, given a bit for each, that there may be a contact with
        [[nodiscard]] impl_lanes::mask_type may_touch(const impl_mesh_data::block &aBlock, const impl_lanes::mask_type aFound) const {
            if (!m_Usable) return aFound;

            const auto all = impl_lanes::all;
            const auto none = all(0), one = all(1), reach = all(m_Reach);

            const auto a = impl_lanes3::load(aBlock.corner[0]);
            const auto ab = impl_lanes3::load(aBlock.corner[1]) - a, ac = impl_lanes3::load(aBlock.corner[2]) - a;
            const auto from = impl_lanes3::all(m_Centre) - a;

            const auto low = [&](const impl_lanes3 &aAxis) {
                return impl_lanes::min(none, impl_lanes::min(aAxis.dot_product(ab), aAxis.dot_product(ac)));
            };
            const auto high = [&](const impl_lanes3 &aAxis) {
                return impl_lanes::max(none, impl_lanes::max(aAxis.dot_product(ab), aAxis.dot_product(ac)));
            };

            // the way a triangle faces is off by as much as rounding moves its corners, times how far apart they are
            const auto face = ab.cross_product(ac);
            const auto square = face.dot_product(face);
            const auto faceReach = reach * square.square_root()
                + all(m_Rounding * aBlock.longest_edge * (aBlock.longest_edge + m_Size));

            if constexpr (box_like_shape<shape>) {
                auto entry = none, exit = all(m_Time);

                const auto pass = [&](const impl_lanes3 &aAxis, const impl_lanes &aReach) {
                    constexpr floating_point_type LEAST_SPEED = 1e-30f;

                    const auto speed = aAxis.dot_product(impl_lanes3::all(m_Velocity)), at = aAxis.dot_product(from);
                    const auto pace = one / impl_lanes::max(speed.magnitude(), all(LEAST_SPEED)).flipped_by(speed);
                    const auto first = (low(aAxis) - aReach - at) * pace, last = (high(aAxis) + aReach - at) * pace;

                    entry = impl_lanes::max(entry, impl_lanes::min(first, last));
                    exit = impl_lanes::min(exit, impl_lanes::max(first, last));
                };

                for (std::size_t i = 0; i < 3; ++i) pass(impl_lanes3::all(m_Box.axis[i]), all(m_Box.half_extents[i]) + reach);

                // its test passes over a triangle too small to tell which way it faces, so then everything is in reach
                pass(face, faceReach + projected_radius(m_Box, face) + impl_lanes::max(none, all(m_ShortSquare) - square) * all(1e30f));

                return aFound & (entry <= exit);
            }
            else {
                const auto within = [&](const impl_lanes3 &aAxis, const impl_lanes &aReach) {
                    const auto at = aAxis.dot_product(from);
                    auto reached = aReach;

                    if constexpr (std::same_as<shape, capsule_shape>)
                        reached = reached + aAxis.dot_product(impl_lanes3::all(m_Half)).magnitude();

                    return (low(aAxis) - reached <= at) & (at <= high(aAxis) + reached);
                };

                // from where an edge is nearest to the middle of the shape
                const auto within_nearest = [&](const impl_lanes3 &aEdge, const impl_lanes3 &aFrom) {
                    const auto along = aFrom.dot_product(aEdge) / impl_lanes::max(aEdge.dot_product(aEdge), all(1e-30f));
                    const auto axis = aFrom - aEdge * impl_lanes::max(none, impl_lanes::min(one, along));

                    return within(axis, reach * axis.length() + all(1e-12f));
                };

                auto met = aFound & within(face, faceReach);

                if (met) met &= within_nearest(ab, from) & within_nearest(ac, from);
                if (met) met &= within_nearest(ac - ab, from - ab);

                return met;
            }
        }

    private:
        [[nodiscard]] static floating_point_type size_of(const vector3_type &aVector) {
            return std::abs(aVector.x) + std::abs(aVector.y) + std::abs(aVector.z);
        }

        delta_time_type m_Time;
        floating_point_type m_ShortSquare;
        vector3_type m_Centre;
        vector3_type m_Velocity = vector3_type::zero;
        vector3_type m_Half = vector3_type::zero;
        box_frame m_Box;
        floating_point_type m_Reach = 0;
        floating_point_type m_Size;
        floating_point_type m_Rounding;
        bool m_Usable;
    };

    /// \brief the way a triangle faces, or zero for one too thin for its corners to say: that would be rounding,
    /// which differs between builds that contract multiplies and adds and builds that do not
    [[nodiscard]] vector3_type face_of(const triangle_points &aTriangle, const impl_std_tuning &aPolicy) {
        const auto a = precise(aTriangle.a), b = precise(aTriangle.b), c = precise(aTriangle.c);
        const auto longest = std::max({(b - a).length_squared(), (c - b).length_squared(), (a - c).length_squared()});
        const auto thinnest = aPolicy.NORMALIZATION_THRESHOLD + ROUNDING_UNITS
            * std::numeric_limits<floating_point_type>::epsilon() * std::max({size_of(a), size_of(b), size_of(c)});

        return (b - a).cross_product(c - a).length_squared() > longest * thinnest * thinnest
            ? impl_triangle_normal(aTriangle.a, aTriangle.b, aTriangle.c) : vector3_type::zero;
    }

    /// \brief where a segment passes through a triangle, if it does. Neighbouring triangles leave no gap at their
    /// edge. A segment lying in the triangle's plane does not pass through it
    [[nodiscard]] std::optional<vector3_type> crossing_of(const segment &aSegment, const triangle_points &aTriangle) {
        const auto low = vector3_type::min(aTriangle.a, vector3_type::min(aTriangle.b, aTriangle.c));
        const auto high = vector3_type::max(aTriangle.a, vector3_type::max(aTriangle.b, aTriangle.c));

        for (std::size_t i = 0; i < 3; ++i)
            if (std::min(aSegment.a[i], aSegment.b[i]) > high[i] || std::max(aSegment.a[i], aSegment.b[i]) < low[i])
                return std::nullopt;

        const auto start = precise(aSegment.a), along = precise(aSegment.b) - start;
        const auto a = precise(aTriangle.a) - start, b = precise(aTriangle.b) - start, c = precise(aTriangle.c) - start;

        const auto u = along.dot_product(b.cross_product(c)), v = along.dot_product(c.cross_product(a)),
            w = along.dot_product(a.cross_product(b));

        if ((u < 0 || v < 0 || w < 0) && (u > 0 || v > 0 || w > 0)) return std::nullopt;

        const auto sum = u + v + w;
        const auto rounding = ROUNDING_UNITS * std::numeric_limits<double>::epsilon() * size_of(along)
            * (size_of(b) * size_of(c) + size_of(c) * size_of(a) + size_of(a) * size_of(b));
        if (std::abs(sum) <= rounding) return std::nullopt;

        const auto crossing = (a * u + b * v + c * w) * (1 / sum);
        const auto reached = crossing.dot_product(along);
        if (reached < 0 || reached > along.length_squared()) return std::nullopt;

        const auto point = crossing + start;

        return vector3_type{static_cast<floating_point_type>(point.x), static_cast<floating_point_type>(point.y),
            static_cast<floating_point_type>(point.z)};
    }

    /// \brief the contact of a capsule whose axis begins on a triangle. It has no direction to the triangle but the
    /// face's: it comes off toward the side most of it is on, once its other end is through.
    [[nodiscard]] overlap begins_across(const segment &aAxis, const triangle_points &aTriangle,
        const vector3_type &aFace, const vector3_type &aRelativeVelocity, overlap aContact) {
        const auto a = (aAxis.a - aTriangle.a).dot_product(aFace), b = (aAxis.b - aTriangle.a).dot_product(aFace);
        const auto side = a == -b ? -aRelativeVelocity.dot_product(aFace) : a + b;

        aContact.contact_normal = side < 0 ? aFace * -1.0f : aFace;
        if ((a < 0) != (b < 0)) aContact.penetration += std::min(std::abs(a), std::abs(b));
        return aContact;
    }

    /// \brief the contact of a capsule whose axis passes through a triangle, if it does
    [[nodiscard]] std::optional<overlap> begins_across(const capsule_shape &aCapsule, const segment &aAxis,
        const triangle_points &aTriangle, const vector3_type &aRelativeVelocity, const delta_time_type aDeltaTime,
        const impl_std_tuning &aPolicy) {
        const auto crossing = crossing_of(aAxis, aTriangle);
        if (!crossing) return std::nullopt;

        const auto face = face_of(aTriangle, aPolicy);
        if (face.is_effectively_zero()) return std::nullopt;

        return begins_across(aAxis, aTriangle, face, aRelativeVelocity,
            overlap{0, aDeltaTime, aCapsule.radius, vector3_type::zero, *crossing});
    }

    /// \brief where a capsule first touches one triangle of a surface, moving from where it stands
    [[nodiscard]] std::optional<overlap> first_touch(const capsule_shape &aCapsule, const shape_kinematics &aSubject,
        const triangle_shape &aTriangle, const std::uint8_t aFlatSeams, const shape_kinematics &aSurface,
        const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy) {
        const auto triangle = world_triangle(aTriangle, aSurface);
        const auto axis = segment_of(aCapsule, aSubject);
        const auto relativeVelocity = aSubject.velocity - aSurface.velocity;
        const auto face = face_of(triangle, aPolicy);
        const auto faces = !face.is_effectively_zero();

        if (const auto across = begins_across(aCapsule, axis, triangle, relativeVelocity, aDeltaTime, aPolicy)) return across;

        // neither turns on the way, so both are turned only once
        const auto turnedAxis = segment_of(aCapsule, {vector3_type::zero, vector3_type::zero, aSubject.orientation});
        const auto turned = world_triangle(aTriangle, {vector3_type::zero, vector3_type::zero, aSurface.orientation});

        auto touch = swept_by_separation(aCapsule.radius, relativeVelocity, [&](const delta_time_type aTime) {
            const auto centre = aSubject.position + aSubject.velocity * aTime;
            const auto position = aSurface.position + aSurface.velocity * aTime;

            const auto points = closest_points_segment_triangle({centre + turnedAxis.a, centre + turnedAxis.b},
                {position + turned.a, position + turned.b, position + turned.c}, aPolicy);

            return separation{(points.on_first - points.on_second).length(), points};
        }, aDeltaTime, aPolicy);

        if (!touch) return std::nullopt;

        if (touch->entry_time == 0 && touch->penetration > aPolicy.PENETRATION_DEPTH_EPSILON)
            return faces && aCapsule.radius - touch->penetration <= aPolicy.NORMALIZATION_THRESHOLD
                ? begins_across(axis, triangle, face, relativeVelocity, *touch) : *touch;

        const auto closing = -relativeVelocity.dot_product(touch->contact_normal);

        if (closing < aPolicy.MIN_SWEPT_SPEED) return std::nullopt;

        // Rounding in a long advance can carry the capsule past the touch and into the surface.
        touch->entry_time = std::max(0.0f, touch->entry_time - touch->penetration / closing);
        touch->penetration = 0;

        if (!faces) return touch;

        // A capsule sliding along a flat surface it touches is not stopped by the seams in it, however little
        // the contact's normal leans off the face's.
        auto anyLean = aPolicy;
        anyLean.FACE_CONTACT_COSINE_EPSILON = 0;

        const auto seam = corrected_internal_edge_normal(aFlatSeams, triangle, touch->contact_point,
            touch->contact_normal, anyLean);

        if (seam.normal && !seam.doubtful && relativeVelocity.dot_product(*seam.normal) > -aPolicy.MIN_SWEPT_SPEED)
            return std::nullopt;

        return touch;
    }

    /// \brief the box round everywhere a shape goes, in a surface's own space
    [[nodiscard]] impl_mesh_data::bounds swept_bounds(const shape_kinematics &aSubject, const vector3_type &aExtents,
        const vector3_type &aSweep, const shape_kinematics &aSurface) {
        impl_mesh_data::bounds world;
        world.min = vector3_type::min(aSubject.position - aExtents,
            aSubject.position - aExtents + aSweep);
        world.max = vector3_type::max(aSubject.position + aExtents,
            aSubject.position + aExtents + aSweep);

        const auto low = world.min - aSurface.position, high = world.max - aSurface.position;
        const auto toLocal = aSurface.orientation.inverse_unit();

        const floating_point_type x[] = {low.x, high.x, low.x, high.x}, y[] = {low.y, low.y, high.y, high.y};

        impl_mesh_data::bounds local;

        const auto corners = [&](const floating_point_type aZ) {
            return turned(toLocal, {impl_lanes::load(x), impl_lanes::load(y), impl_lanes::all(aZ)});
        };

        const auto near = corners(low.z), far = corners(high.z);

        const auto reach = [](const impl_lanes &aNear, const impl_lanes &aFar, floating_point_type &aLow, floating_point_type &aHigh) {
            floating_point_type least[impl_lanes::COUNT], most[impl_lanes::COUNT];

            impl_lanes::min(aNear, aFar).store(least);
            impl_lanes::max(aNear, aFar).store(most);

            aLow = *std::min_element(std::begin(least), std::end(least));
            aHigh = *std::max_element(std::begin(most), std::end(most));
        };

        reach(near.x, far.x, local.min.x, local.max.x);
        reach(near.y, far.y, local.min.y, local.max.y);
        reach(near.z, far.z, local.min.z, local.max.z);

        return local;
    }

    /// \brief a capsule's way past the triangles of a surface, in the surface's space, to tell without its exact path
    /// which triangles it cannot touch
    class capsule_path final {
    public:
        /// \param aPad how far short of the capsule a triangle can be and still be taken as touched
        capsule_path(const vector3_type &aCentre, const vector3_type &aHalfAxis, const floating_point_type aRadius,
            const vector3_type &aExtents, const vector3_type &aVelocity, const floating_point_type aSpan,
            const floating_point_type aPad)
        : m_Centre(aCentre)
        , m_HalfAxis(aHalfAxis)
        , m_Velocity(aVelocity)
        , m_Extents(aExtents + vector3_type{aPad, aPad, aPad})
        , m_Radius(aRadius + aPad)
        , m_Pad(aPad)
        , m_Rounding(64 * std::numeric_limits<floating_point_type>::epsilon() * aSpan)
        , m_Graze(16 * aPad * aPad * aVelocity.length_squared() / std::max(aRadius, aPad))
        , m_PerLength(1 / std::max(aHalfAxis.length_squared(), LEAST_SQUARE)) {
            for (std::size_t axis = 0; axis < 3; ++axis)
                m_Pace[axis] = 1 / std::copysign(std::max(std::abs(aVelocity[axis]), LEAST_SPEED), aVelocity[axis]);
        }

        /// \brief a bit for each triangle of a block that may be touched within aLimit and at least aDepth deep, and a time
        /// no touch is before. A capsule and a triangle are apart while they are apart along any one axis.
        [[nodiscard]] impl_lanes::mask_type may_touch(const impl_mesh_data::block &aBlock, const floating_point_type aLimit,
            const floating_point_type aDepth, floating_point_type (&aEntry)[impl_lanes::COUNT]) const {
            const auto all = impl_lanes::all;

            const auto a = impl_lanes3::load(aBlock.corner[0]), b = impl_lanes3::load(aBlock.corner[1]),
                c = impl_lanes3::load(aBlock.corner[2]);
            const auto ab = b - a, ac = c - a, bc = c - b;
            const auto from = impl_lanes3::all(m_Centre) - a, fromB = impl_lanes3::all(m_Centre) - b;

            const auto velocity = impl_lanes3::all(m_Velocity), halfAxis = impl_lanes3::all(m_HalfAxis);
            const auto none = all(0), one = all(1);

            // to be aDepth deep is to touch with a radius that much smaller
            const auto shrunk = std::min(aDepth, m_Radius - m_Pad);
            const auto radius = all(m_Radius - shrunk);

            auto entry = none, exit = all(aLimit);

            // the triangle reaches from aLow to aHigh, where the capsule is at aAt and takes aPace to move by one
            const auto pass = [&](const impl_lanes &aAt, const impl_lanes &aPace, const impl_lanes &aLow, const impl_lanes &aHigh) {
                const auto first = (aLow - aAt) * aPace, other = (aHigh - aAt) * aPace;

                entry = impl_lanes::max(entry, impl_lanes::min(first, other));
                exit = impl_lanes::min(exit, impl_lanes::max(first, other));
            };

            const auto pace_along = [&](const impl_lanes3 &aAxis) {
                const auto speed = aAxis.dot_product(velocity);

                return one / impl_lanes::max(speed.magnitude(), all(LEAST_SPEED)).flipped_by(speed);
            };

            const auto pass_box = [&](const impl_lanes &aAt, const impl_lanes &aB, const impl_lanes &aC, const std::size_t aAxis) {
                const auto extent = all(m_Extents[aAxis] - shrunk);

                pass(aAt, all(m_Pace[aAxis]), impl_lanes::min(none, impl_lanes::min(aB, aC)) - extent,
                    impl_lanes::max(none, impl_lanes::max(aB, aC)) + extent);
            };

            pass_box(from.x, ab.x, ac.x, 0);
            pass_box(from.y, ab.y, ac.y, 1);
            pass_box(from.z, ab.z, ac.z, 2);

            const auto edge = aBlock.longest_edge;

            // a triangle with no area is on every plane at once, and squaring what is this small gives nothing
            constexpr floating_point_type LEAST_REACH = 1e-15f;

            const auto face = ab.cross_product(ac);
            const auto thickness = radius * face.length() + face.dot_product(halfAxis).magnitude()
                + all(m_Rounding * edge * edge + LEAST_REACH);

            pass(face.dot_product(from), pace_along(face), none - thickness, thickness);

            auto met = entry <= exit;

            if (met) {
                const auto length = halfAxis.dot_product(halfAxis), perLength = all(m_PerLength);

                const auto clamped = [&](const impl_lanes &aValue, const impl_lanes &aLow) {
                    return impl_lanes::max(aLow, impl_lanes::min(one, aValue));
                };

                // From where an edge is nearest to the capsule at entry. A triangle in one surface with the triangle
                // touched is often apart along this axis only. Were it not quite the nearest, it would still be an axis.
                // A capsule that grazes an edge is taken to touch it much too early, so then the triangle is held closer.
                const auto pass_nearest = [&](const impl_lanes3 &aEdge, const impl_lanes3 &aFrom, const impl_lanes3 &aThird) {
                    const auto at = aFrom + velocity * entry;

                    const auto across = halfAxis.dot_product(aEdge);
                    const auto along = halfAxis.dot_product(at), up = aEdge.dot_product(at);
                    const auto square = impl_lanes::max(aEdge.dot_product(aEdge), all(LEAST_SQUARE));
                    const auto skew = impl_lanes::max(length * square - across * across, all(LEAST_SQUARE));

                    const auto guess = clamped((across * up - square * along) / skew, none - one);
                    const auto onEdge = clamped((up + guess * across) / square, none);
                    const auto onAxis = clamped((onEdge * across - along) * perLength, none - one);

                    const auto axis = at + halfAxis * onAxis - aEdge * onEdge;
                    const auto second = axis.dot_product(aEdge), third = axis.dot_product(aThird);
                    const auto axisLength = axis.length(), pace = pace_along(axis), grazing = axisLength * pace;
                    const auto reach = (radius + grazing * grazing * all(m_Graze)) * axisLength
                        + axis.dot_product(halfAxis).magnitude() + all(LEAST_REACH);

                    pass(axis.dot_product(aFrom), pace, impl_lanes::min(none, impl_lanes::min(second, third)) - reach,
                        impl_lanes::max(none, impl_lanes::max(second, third)) + reach);
                };

                pass_nearest(ab, from, ac);
                pass_nearest(ac, from, ab);
                pass_nearest(bc, fromB, a - b);

                met &= entry <= exit;
            }

            entry.store(aEntry);

            return met;
        }

    private:
        vector3_type m_Centre;
        vector3_type m_HalfAxis;
        vector3_type m_Velocity;
        vector3_type m_Extents;
        floating_point_type m_Radius;
        floating_point_type m_Pad;

        floating_point_type m_Rounding;

        /// \brief how much closer than its reach a triangle is held along an axis the capsule moves straight along, for
        /// rounding. It grows with the square of how little it moves along the axis.
        floating_point_type m_Graze;

        /// \brief one over the square of m_HalfAxis' length, and over the speed along each axis
        floating_point_type m_PerLength;
        vector3_type m_Pace;

        /// \brief what is less is taken for this, so that nothing is divided by zero
        static constexpr floating_point_type LEAST_SPEED = 1e-30f;
        static constexpr floating_point_type LEAST_SQUARE = 1e-30f;
    };

    [[nodiscard]] floating_point_type furthest_component(const vector3_type &aVector) {
        return std::max({std::abs(aVector.x), std::abs(aVector.y), std::abs(aVector.z)});
    }

    /// \brief where a capsule first touches a surface: at the earliest first_touch of its triangles, then the deepest, then
    /// the one on the first triangle
    template <typename data_type>
    [[nodiscard]] std::optional<overlap> first_touch_of(const capsule_shape &aCapsule, const shape_kinematics &aSubject,
        const data_type &aSurface, const shape_kinematics &aPlaced, const impl_mesh_data::bounds &aReach,
        const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy) {
        const auto toLocal = aPlaced.orientation.inverse_unit();
        const auto centre = toLocal * (aSubject.position - aPlaced.position);
        const auto velocity = toLocal * (aSubject.velocity - aPlaced.velocity);
        const auto halfAxis = toLocal * (aSubject.orientation * vector3_type{0, aCapsule.half_height, 0});

        const auto &whole = aSurface.root_bounds();

        const auto span = std::max({furthest_component(whole.min), furthest_component(whole.max), furthest_component(centre)})
            + furthest_component(aPlaced.position) + furthest_component(aSubject.position) + aCapsule.radius + aCapsule.half_height;

        // a touch is taken a little early, within PENETRATION_DEPTH_EPSILON and rounding
        const auto pad = 2 * aPolicy.PENETRATION_DEPTH_EPSILON + 64 * std::numeric_limits<floating_point_type>::epsilon() * span;

        const auto extents = vector3_type{std::abs(halfAxis.x), std::abs(halfAxis.y), std::abs(halfAxis.z)}
            + vector3_type{aCapsule.radius, aCapsule.radius, aCapsule.radius};

        const capsule_path path(centre, halfAxis, aCapsule.radius, extents, velocity, span, pad);

        std::optional<overlap> nearest;
        std::uint32_t nearestTriangle = 0;

        const auto region = aSurface.region_under(aReach);

        aSurface.visit_ray(region, centre, velocity, extents + vector3_type{pad, pad, pad}, aDeltaTime,
            [&](const impl_mesh_data::block &aBlock) {
                const auto limit = [&] { return nearest ? nearest->entry_time : aDeltaTime; };
                const auto depth = [&] { return nearest ? nearest->penetration : 0; };

                floating_point_type entry[impl_lanes::COUNT];

                for (auto possible = path.may_touch(aBlock, limit(), depth(), entry); possible;) {
                    std::uint32_t lane = impl_lanes::COUNT;

                    for (std::uint32_t each = 0; each < impl_lanes::COUNT; ++each)
                        if ((possible & (1u << each)) && (lane == impl_lanes::COUNT || entry[each] < entry[lane])) lane = each;

                    if (entry[lane] > limit()) break;

                    possible &= ~(1u << lane);

                    if (lane >= aBlock.count || !aSurface.is_within(region, aBlock, lane)) continue;

                    GDK_COLLISION_PROFILE_COUNT(triangle_tests, 1);

                    const auto triangle = aBlock.triangle[lane];

                    // all the way, as a touch is corrected once found and may first be found too late
                    const auto touch = first_touch(aCapsule, aSubject,
                        triangle_shape{aBlock.at(0, lane), aBlock.at(1, lane), aBlock.at(2, lane)},
                        aSurface.flat_seams(triangle), aPlaced, aDeltaTime, aPolicy);

                    if (touch && (!nearest || std::tuple(touch->entry_time, -touch->penetration, triangle)
                        < std::tuple(nearest->entry_time, -nearest->penetration, nearestTriangle))) {
                        nearest = touch;
                        nearestTriangle = triangle;

                        if (possible && depth() > 0) possible &= path.may_touch(aBlock, limit(), depth(), entry);
                    }
                }

                return limit();
            });

        return nearest;
    }

    /// \brief where a line from a point of a rounded shape's core comes out of its surface, or the point itself for any
    /// other shape, whose contacts are on its surface already
    [[nodiscard]] vector3_type surface_point(const shape_type &aShape, const shape_kinematics &aKinematics,
        const vector3_type &aPoint, const vector3_type &aNormal) {
        const auto radius = radius_of(aShape);
        if (radius <= 0) return aPoint;

        auto distance = radius;

        // Unless their cores cross, two shapes touch square to a capsule's side or on its end, a radius away.
        if (const auto *const pCapsule = std::get_if<capsule_shape>(&aShape)) {
            const auto axis = aKinematics.orientation * vector3_type{0, 1, 0};
            const auto leaving = aNormal.dot_product(axis);
            const auto up = leaving < 0 ? -1.0f : 1.0f;
            const auto shortOfEnd = pCapsule->half_height - (aPoint - aKinematics.position).dot_product(axis) * up;
            const auto side = std::sqrt(std::max(0.0f, 1 - leaving * leaving));

            if (radius * std::abs(leaving) <= shortOfEnd * side) distance = radius / side;
            else distance = shortOfEnd * std::abs(leaving)
                + std::sqrt(std::max(0.0f, radius * radius - shortOfEnd * shortOfEnd * side * side));
        }

        return aPoint + aNormal * distance;
    }

    struct narrow_phase final {
        const shape_type &subject_shape;
        const shape_kinematics &subject;
        const shape_type &other_shape;
        const shape_kinematics &other;
        delta_time_type deltaTime;
        const impl_std_tuning &policy;
        contact_rule rule = contact_rule::step;

        template <typename subject_type, surface_shape other_type>
        [[nodiscard]] std::optional<overlap> against_triangles(const subject_type &aSubject, const other_type &aOther) const {
            if (!aOther.data || aOther.data->triangle_count() == 0) return std::nullopt;

            const auto &surface = *aOther.data;
            const auto extents = shape_extents(subject_shape, subject.orientation);
            const auto sweep = (subject.velocity - other.velocity) * deltaTime;

            if constexpr (std::same_as<subject_type, capsule_shape>)
                if (rule == contact_rule::first_touch) return first_touch_of(aSubject, subject, surface, other,
                    swept_bounds(subject, extents, sweep, other), deltaTime, policy);

            thread_local impl_thread_kept<std::vector<std::uint32_t>> keptCandidates;
            auto &candidates = keptCandidates.get();

            candidates.clear();

            GDK_COLLISION_PROFILE_COUNT(mesh_queries, 1);
            GDK_COLLISION_PROFILE_BEGIN(bvh_query_ns);

            if constexpr (std::same_as<subject_type, plane_shape>) {
                const auto toLocal = other.orientation.inverse_unit();
                const auto normal = toLocal * (subject.orientation * vector3_type{0, 1, 0});

                surface.query_below(toLocal * (subject.position - other.position), normal,
                    std::max(0.0f, (toLocal * sweep).dot_product(normal)) + policy.PENETRATION_DEPTH_EPSILON, candidates);
            }
            else if (std::isinf(extents.x) || std::isinf(extents.y) || std::isinf(extents.z)) surface.all(candidates);
            else {
                std::optional<triangle_sieve<subject_type>> sieve;

                surface.query(swept_bounds(subject, extents, sweep, other), candidates,
                    [&](const impl_mesh_data::block &aBlock, const impl_lanes::mask_type aFound) {
                    if (!sieve) sieve.emplace(aSubject, subject, surface.root_bounds(), other, deltaTime, policy);

                    return sieve->may_touch(aBlock, aFound);
                });
            }

            GDK_COLLISION_PROFILE_END(bvh_query_ns);
            GDK_COLLISION_PROFILE_COUNT(mesh_candidates, candidates.size());
            GDK_COLLISION_PROFILE_BEGIN(triangle_test_ns);

            std::optional<overlap> nearest;

            std::optional<overlap> doubtful;

            for (const auto candidate : candidates) {
                GDK_COLLISION_PROFILE_COUNT(triangle_tests, 1);

                triangle_shape triangle;
                surface.triangle(candidate, triangle.a, triangle.b, triangle.c);

                const turned_triangle turned(triangle, other.orientation);

                auto result = [&] {
                    if constexpr (solid_shape<subject_type>) return contact(aSubject, turned);
                    else {
                        const shape_type triangleShape{triangle};

                        return narrow_phase{subject_shape, subject, triangleShape, other, deltaTime, policy}(aSubject, triangle);
                    }
                }();

                if (!result) continue;

                const auto verdict = [&] {
                    const auto edges = surface.internal_edges(candidate);

                    if constexpr (box_like_shape<subject_type>) {
                        const auto time = result->entry_time;
                        const auto centre = subject.position + subject.velocity * time;

                        // in the surface's own space a thin triangle has not lost the way it faces to rounding
                        return corrected_internal_edge_normal(edges, turned.at(other.position + other.velocity * time),
                            other.orientation * impl_triangle_normal(triangle.a, triangle.b, triangle.c),
                            frame_of(aSubject.half_extents, centre, orientation_of<subject_type>(subject)), *result,
                            policy.PENETRATION_DEPTH_EPSILON + policy.AXIS_ENTRY_EPSILON * (subject.velocity - other.velocity).length()
                                + ROUNDING_UNITS * std::numeric_limits<floating_point_type>::epsilon() * centre.length(), policy);
                    }
                    else return corrected_internal_edge_normal(edges, turned.at(other.position), result->contact_point,
                        result->contact_normal, policy);
                }();

                if (verdict.normal) result->contact_normal = *verdict.normal;

                if (!is_closing_contact(*result, subject, other, policy)) continue;

                auto &into = verdict.doubtful ? doubtful : nearest;

                if (!into
                    || result->entry_time < into->entry_time - policy.AXIS_ENTRY_EPSILON
                    || (result->entry_time <= into->entry_time + policy.AXIS_ENTRY_EPSILON
                        && result->penetration > into->penetration))
                    into = result;
            }

            GDK_COLLISION_PROFILE_END(triangle_test_ns);

            return nearest ? nearest : doubtful;
        }

        [[nodiscard]] std::optional<overlap> contact(const sphere_shape &aSubject, const sphere_shape &aOther) const {
            return sphere_vs_sphere(aSubject, subject, aOther, other, deltaTime, policy);
        }

        template <rounded_shape subject_type, typename other_type>
        requires (solid_shape<other_type> || std::same_as<other_type, turned_triangle>)
            && (!std::same_as<subject_type, sphere_shape> || !std::same_as<other_type, sphere_shape>)
        [[nodiscard]] std::optional<overlap> contact(const subject_type &aSubject, const other_type &aOther) const {
            return swept_by_separation(aSubject, subject, aOther, other, deltaTime, policy);
        }

        [[nodiscard]] std::optional<overlap> contact(const capsule_shape &aSubject, const turned_triangle &aOther) const {
            // the distance between them does not tell that one is through the other
            if (const auto across = begins_across(aSubject, segment_of(aSubject, subject), aOther.at(other.position),
                subject.velocity - other.velocity, deltaTime, policy)) return across;

            return swept_by_separation(aSubject, subject, aOther, other, deltaTime, policy);
        }

        [[nodiscard]] std::optional<overlap> contact(const box_shape &aSubject, const box_shape &aOther) const {
            return box_vs_box(aSubject, subject, aOther, other, deltaTime, policy);
        }

        template <box_like_shape subject_type, box_like_shape other_type>
        requires (!std::same_as<subject_type, box_shape> || !std::same_as<other_type, box_shape>)
        [[nodiscard]] std::optional<overlap> contact(const subject_type &aSubject, const other_type &aOther) const {
            return swept_box_pair(aSubject.half_extents, orientation_of<subject_type>(subject), subject,
                aOther.half_extents, orientation_of<other_type>(other), other, deltaTime, policy);
        }

        template <box_like_shape subject_type>
        [[nodiscard]] std::optional<overlap> contact(const subject_type &aSubject, const turned_triangle &aOther) const {
            return swept_box_triangle(aSubject.half_extents, orientation_of<subject_type>(subject), subject,
                aOther, other, deltaTime, policy);
        }

        template <solid_shape subject_type>
        [[nodiscard]] std::optional<overlap> contact(const subject_type &aSubject, const triangle_shape &aOther) const {
            return contact(aSubject, turned_triangle(aOther, other.orientation));
        }

        template <typename subject_type>
        requires solid_shape<subject_type> || std::same_as<subject_type, triangle_shape>
        [[nodiscard]] std::optional<overlap> contact(const subject_type &, const plane_shape &) const {
            return vs_plane(subject_shape, subject, other, deltaTime, policy);
        }

        template <typename subject_type, surface_shape other_type>
        requires solid_shape<subject_type> || std::same_as<subject_type, plane_shape>
        [[nodiscard]] std::optional<overlap> contact(const subject_type &aSubject, const other_type &aOther) const {
            return against_triangles(aSubject, aOther);
        }

        template <typename subject_type, typename other_type>
        [[nodiscard]] std::optional<overlap> operator()(const subject_type &aSubject, const other_type &aOther) const {
            if constexpr (requires { contact(aSubject, aOther); }) return contact(aSubject, aOther);
            else if constexpr (requires { contact(aOther, aSubject); }) {
                auto result = narrow_phase{other_shape, other, subject_shape, subject, deltaTime, policy}.contact(aOther, aSubject);
                if (result) result->contact_normal = result->contact_normal * -1.0f;
                return result;
            }
            else if constexpr (std::same_as<subject_type, plane_shape> && std::same_as<other_type, plane_shape>)
                throw exception("gdk::collision: half-space against half-space is not a "
                    "supported pair -- two infinite planes have no bounded overlap to report");
            else if constexpr (std::same_as<subject_type, triangle_shape> && std::same_as<other_type, triangle_shape>)
                throw exception("gdk::collision: triangle against triangle was reached, which "
                    "should be impossible -- the mesh pair is intercepted before decomposition");
            else return std::nullopt;
        }
    };
}

bool gdk::collisions::is_closing(const overlap &aOverlap, const shape_kinematics &aSubject,
    const shape_kinematics &aOther, const impl_std_tuning &aPolicy) {
    const auto relativeVelocity = aSubject.velocity - aOther.velocity;
    return relativeVelocity.dot_product(aOverlap.contact_normal) <= -aPolicy.MIN_SWEPT_SPEED;
}

std::optional<overlap> gdk::collisions::narrow_phase_overlap(
    const shape_type &aSubjectShape, const shape_kinematics &aSubject,
    const shape_type &aOtherShape, const shape_kinematics &aOther,
    const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy, const contact_rule aRule) {
    auto result = std::visit(narrow_phase{aSubjectShape, aSubject, aOtherShape, aOther, aDeltaTime, aPolicy, aRule},
        aSubjectShape, aOtherShape);

    if (result && !is_closing_contact(*result, aSubject, aOther, aPolicy)) return std::nullopt;

    // a step keeps the point on the core, which games replay on
    if (result && aRule == contact_rule::first_touch)
        result->contact_point = surface_point(aOtherShape, aOther, result->contact_point, result->contact_normal);

    return result;
}

std::optional<overlap> gdk::collisions::narrow_phase_overlap_parts(
    std::span<const collider_part> aSubjectParts, const shape_kinematics &aSubject,
    std::span<const collider_part> aOtherParts, const shape_kinematics &aOther,
    const delta_time_type aDeltaTime, const impl_std_tuning &aPolicy, const contact_rule aRule) {
    const auto world_of = [](const collider_part &aPart, const shape_kinematics &aCollider) {
        shape_kinematics kinematics;
        kinematics.position = aCollider.position + aCollider.orientation * aPart.position;
        kinematics.velocity = aCollider.velocity;
        kinematics.orientation = aCollider.orientation * aPart.rotation;
        return kinematics;
    };

    std::optional<overlap> earliest;

    for (const auto &subjectPart : aSubjectParts) {
        const auto subject = world_of(subjectPart, aSubject);

        for (const auto &otherPart : aOtherParts) {
            const auto other = world_of(otherPart, aOther);

            const auto result = narrow_phase_overlap(subjectPart.shape, subject,
                otherPart.shape, other, aDeltaTime, aPolicy, aRule);


            if (result && (!earliest || result->entry_time < earliest->entry_time))
                earliest = result;
        }
    }

    return earliest;
}
