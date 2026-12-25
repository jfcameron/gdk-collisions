// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_BOUNDS_GROUP_H
#define GDK_COLLISIONS_IMPL_BOUNDS_GROUP_H

#include <gdk/collisions/kernels/tables.h>
#include <gdk/collisions/types.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace gdk::collisions {
    //! how far rounding can carry an exact test beyond a body's bounds, for each unit of coordinate
    inline constexpr floating_point_type BOUNDS_ROUNDING = 64 * std::numeric_limits<floating_point_type>::epsilon();

    //! how far apart a sweep may hold bodies to be touching, besides the scene's own tolerance
    inline constexpr floating_point_type TOUCH_SLACK = 1e-3f;

    [[nodiscard]] inline bool is_finite(const vector3_type &aValue) {
        return std::isfinite(aValue.x) && std::isfinite(aValue.y) && std::isfinite(aValue.z);
    }

    [[nodiscard]] inline floating_point_type largest_component(const vector3_type &aValue) {
        return std::max({std::abs(aValue.x), std::abs(aValue.y), std::abs(aValue.z)});
    }

    /// \brief a box moving in a straight line, a ray when it has no size, made ready to be tested against bounds
    class bounds_path final {
    public:
        /// \param aDirection unit length
        /// \param aSlack how far outside its bounds a body may still be met, besides what rounding allows
        bounds_path(const vector3_type &aOrigin, const vector3_type &aDirection, const vector3_type &aHalfExtents,
            const floating_point_type aSlack);

        //! false when nothing can be ruled out
        [[nodiscard]] bool is_finite() const { return m_Finite; }

    private:
        friend struct bounds_group;

        std::array<floating_point_type, 3> m_ToNear;
        std::array<floating_point_type, 3> m_ToFar;
        std::array<floating_point_type, 3> m_Inverse;
        std::array<bool, 3> m_Backward;
        bool m_Finite;
    };

    /// \brief a box standing still, looked for as a path is
    struct bounds_overlapped final {
        bounds box;

        [[nodiscard]] bool is_finite() const {
            return collisions::is_finite(box.min) && collisions::is_finite(box.max);
        }
    };

    /// \brief eight bounds side by side, so that one loop tests them all. An empty lane meets nothing
    struct bounds_group final {
        static constexpr std::size_t SIZE = 8;

        using lanes = std::array<floating_point_type, SIZE>;

        std::array<lanes, 3> low;
        std::array<lanes, 3> high;

        bounds_group() {
            for (std::size_t lane = 0; lane < SIZE; ++lane) clear(lane);
        }

        void clear(const std::size_t aLane) {
            constexpr auto NOWHERE = std::numeric_limits<floating_point_type>::infinity();

            for (std::size_t axis = 0; axis < 3; ++axis) {
                low[axis][aLane] = NOWHERE;
                high[axis][aLane] = -NOWHERE;
            }
        }

        void set(const std::size_t aLane, const bounds &aBounds) {
            low[0][aLane] = aBounds.min.x;
            low[1][aLane] = aBounds.min.y;
            low[2][aLane] = aBounds.min.z;
            high[0][aLane] = aBounds.max.x;
            high[1][aLane] = aBounds.max.y;
            high[2][aLane] = aBounds.max.z;
        }

        [[nodiscard]] bounds at(const std::size_t aLane) const {
            return bounds{{low[0][aLane], low[1][aLane], low[2][aLane]}, {high[0][aLane], high[1][aLane], high[2][aLane]}};
        }

        //! what holds every lane
        [[nodiscard]] bounds all() const {
            auto out = at(0);

            for (std::size_t lane = 1; lane < SIZE; ++lane) {
                const auto each = at(lane);
                out.min = vector3_type::min(out.min, each.min);
                out.max = vector3_type::max(out.max, each.max);
            }

            return out;
        }

        /// \brief which lanes the path reaches within aDistance, and how far along it reaches each
        [[nodiscard]] std::array<std::uint32_t, SIZE> met_by(const bounds_path &aPath,
            const floating_point_type aDistance, lanes &aEntry) const {
            const auto &nearX = aPath.m_Backward[0] ? high[0] : low[0], &farX = aPath.m_Backward[0] ? low[0] : high[0];
            const auto &nearY = aPath.m_Backward[1] ? high[1] : low[1], &farY = aPath.m_Backward[1] ? low[1] : high[1];
            const auto &nearZ = aPath.m_Backward[2] ? high[2] : low[2], &farZ = aPath.m_Backward[2] ? low[2] : high[2];

            const auto larger = [](const floating_point_type aA, const floating_point_type aB) { return aA > aB ? aA : aB; };
            const auto smaller = [](const floating_point_type aA, const floating_point_type aB) { return aA < aB ? aA : aB; };

            std::array<std::uint32_t, SIZE> out;

            for (std::size_t lane = 0; lane < SIZE; ++lane) {
                const auto entry = larger(larger((nearX[lane] - aPath.m_ToNear[0]) * aPath.m_Inverse[0],
                    (nearY[lane] - aPath.m_ToNear[1]) * aPath.m_Inverse[1]),
                    larger((nearZ[lane] - aPath.m_ToNear[2]) * aPath.m_Inverse[2], 0));
                const auto exit = smaller(smaller((farX[lane] - aPath.m_ToFar[0]) * aPath.m_Inverse[0],
                    (farY[lane] - aPath.m_ToFar[1]) * aPath.m_Inverse[1]),
                    smaller((farZ[lane] - aPath.m_ToFar[2]) * aPath.m_Inverse[2], aDistance));

                aEntry[lane] = entry;
                out[lane] = entry <= exit ? 1 : 0;
            }

            return out;
        }

        /// \brief which lanes a finite box overlaps or touches
        [[nodiscard]] std::array<std::uint32_t, SIZE> met_by(const bounds_overlapped &aOverlapped,
            const floating_point_type, lanes &) const {
            const auto [min, max] = aOverlapped.box;

            const auto larger = [](const floating_point_type aA, const floating_point_type aB) { return aA > aB ? aA : aB; };

            std::array<std::uint32_t, SIZE> out;

            for (std::size_t lane = 0; lane < SIZE; ++lane) {
                const auto apart = larger(larger(larger(low[0][lane] - max.x, min.x - high[0][lane]),
                    larger(low[1][lane] - max.y, min.y - high[1][lane])),
                    larger(low[2][lane] - max.z, min.z - high[2][lane]));

                out[lane] = apart > 0 ? 0 : 1;
            }

            return out;
        }
    };

    inline bounds_path::bounds_path(const vector3_type &aOrigin, const vector3_type &aDirection,
        const vector3_type &aHalfExtents, const floating_point_type aSlack)
    : m_Finite(collisions::is_finite(aOrigin) && collisions::is_finite(aDirection) && collisions::is_finite(aHalfExtents)) {
        // Large enough to put a slab the path does not cross out of reach, small enough that nothing overflows to a NaN.
        constexpr floating_point_type LEAST_SPEED = 1e-18f;

        const auto slack = aSlack + BOUNDS_ROUNDING * largest_component(aOrigin);

        for (std::size_t axis = 0; axis < 3; ++axis) {
            const auto speed = aDirection[axis];
            const auto around = std::abs(aHalfExtents[axis]) + slack;

            m_Backward[axis] = speed < 0;
            m_Inverse[axis] = 1 / (std::abs(speed) < LEAST_SPEED ? (speed < 0 ? -LEAST_SPEED : LEAST_SPEED) : speed);
            m_ToNear[axis] = m_Backward[axis] ? aOrigin[axis] - around : aOrigin[axis] + around;
            m_ToFar[axis] = m_Backward[axis] ? aOrigin[axis] + around : aOrigin[axis] - around;
        }
    }
}

#endif
