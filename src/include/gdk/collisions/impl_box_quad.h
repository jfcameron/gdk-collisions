// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_BOX_QUAD_H
#define GDK_COLLISIONS_IMPL_BOX_QUAD_H

#include <gdk/collisions/impl_lanes.h>
#include <gdk/collisions/types.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace gdk::collisions {
    /// \brief a grid fine enough to round boxes to 16 bits a side. A rounded box always holds the box it came from.
    struct impl_box_grid final {
        vector3_type origin = vector3_type::zero;

        /// \brief the size of a cell on each axis, and how many go in a unit
        vector3_type step = vector3_type::one;
        vector3_type scale = vector3_type::one;

        /// \brief far more than arithmetic on 65536 cells can lose, and far less than a cell
        static constexpr floating_point_type ROUNDING = 1.0f / 16;

        static constexpr floating_point_type LAST = 65535;

        impl_box_grid() = default;

        impl_box_grid(const vector3_type &aMin, const vector3_type &aMax)
        : origin(aMin) {
            const auto furthest = std::max({std::abs(aMin.x), std::abs(aMin.y), std::abs(aMin.z), std::abs(aMax.x),
                std::abs(aMax.y), std::abs(aMax.z)});

            for (std::size_t axis = 0; axis < 3; ++axis) {
                constexpr floating_point_type CELLS = LAST - 1;

                // halves first, as the whole difference may be too large for a float
                const auto across = aMax[axis] / CELLS - aMin[axis] / CELLS;

                step[axis] = std::max({across, furthest * 1e-6f, 1e-30f});
                scale[axis] = 1 / step[axis];
            }
        }

        [[nodiscard]] floating_point_type cells(const std::size_t aAxis, const floating_point_type aValue) const {
            return (aValue - origin[aAxis]) * scale[aAxis];
        }

        [[nodiscard]] std::uint16_t below(const std::size_t aAxis, const floating_point_type aValue) const {
            return static_cast<std::uint16_t>(std::clamp(cells(aAxis, aValue) - ROUNDING, 0.0f, LAST));
        }

        [[nodiscard]] std::uint16_t above(const std::size_t aAxis, const floating_point_type aValue) const {
            const auto at = std::clamp(cells(aAxis, aValue) + ROUNDING, 0.0f, LAST);
            const auto below = static_cast<std::uint16_t>(at);

            return static_cast<std::uint16_t>(below + (below < at ? 1 : 0));
        }
    };

    /// \brief four boxes, laid out so that one loop over the lanes tests them all
    template <typename component_type>
    struct impl_box_quad final {
        static constexpr std::size_t LANES = impl_lanes::COUNT;

        /// \brief the least x, y and z of each box, then the greatest
        component_type side[6][LANES];

        [[nodiscard]] impl_lanes lanes(const std::size_t aSide) const { return impl_lanes::load(side[aSide]); }

        /// \brief a bit for each box meeting the one given, itself the least x, y and z and then the greatest
        [[nodiscard]] impl_lanes::mask_type overlapping(const floating_point_type (&aBox)[6]) const {
            auto met = ~impl_lanes::mask_type{0};

            for (std::size_t axis = 0; axis < 3; ++axis)
                met &= (impl_lanes::load(side[axis]) <= impl_lanes::all(aBox[axis + 3]))
                    & (impl_lanes::all(aBox[axis]) <= impl_lanes::load(side[axis + 3]));

            return met;
        }
    };

    /// \brief a line's walk past boxes on a grid, each grown by a margin
    struct impl_slab_ray final {
        std::size_t enter[3];
        std::size_t leave[3];
        floating_point_type enter_from[3];
        floating_point_type leave_from[3];
        floating_point_type inverse[3];

        impl_slab_ray(const impl_box_grid &aGrid, const vector3_type &aOrigin, const vector3_type &aDirection,
            const vector3_type &aMargin) {
            // bounded, so that a box touching the origin's plane never makes a NaN
            constexpr floating_point_type STEEPEST = 1e30f;

            for (std::size_t axis = 0; axis < 3; ++axis) {
                const auto direction = aDirection[axis] * aGrid.scale[axis];
                const bool backward = direction < 0;
                const auto origin = aGrid.cells(axis, aOrigin[axis]);
                const auto margin = aMargin[axis] * aGrid.scale[axis] + impl_box_grid::ROUNDING;

                enter[axis] = backward ? axis + 3 : axis;
                leave[axis] = backward ? axis : axis + 3;
                enter_from[axis] = origin + (backward ? -margin : margin);
                leave_from[axis] = origin - (backward ? -margin : margin);
                inverse[axis] = std::abs(direction) < 1 / STEEPEST ? (backward ? -STEEPEST : STEEPEST) : 1 / direction;
            }
        }

        /// \brief a bit for each of four boxes, in cells, that the line meets within aLimit, and how far along it does
        template <typename boxes_type>
        [[nodiscard]] impl_lanes::mask_type crossing(const boxes_type &aBoxes, const floating_point_type aLimit,
            floating_point_type (&aEntry)[impl_lanes::COUNT]) const {
            const auto across = [&](const std::size_t (&aSide)[3], const floating_point_type (&aFrom)[3],
                const std::size_t aAxis) {
                return (aBoxes.lanes(aSide[aAxis]) - impl_lanes::all(aFrom[aAxis]))
                    * impl_lanes::all(inverse[aAxis]);
            };

            const auto entry = impl_lanes::max(impl_lanes::max(across(enter, enter_from, 0), across(enter, enter_from, 1)),
                impl_lanes::max(across(enter, enter_from, 2), impl_lanes::all(0)));
            const auto exit = impl_lanes::min(impl_lanes::min(across(leave, leave_from, 0), across(leave, leave_from, 1)),
                impl_lanes::min(across(leave, leave_from, 2), impl_lanes::all(aLimit)));

            entry.store(aEntry);

            return entry <= exit;
        }
    };
}

#endif
