// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_DIRECTION_H
#define GDK_COLLISIONS_IMPL_DIRECTION_H

#include <gdk/collisions/types.h>

#include <cmath>

namespace gdk::collisions {
    /// \brief a vector's direction, however short or long it is. Only zero has none, and gives zero
    [[nodiscard]] inline vector3_type impl_direction(const vector3_type &aVector) {
        const auto usual = aVector.normal();
        if (!usual.is_effectively_zero()) [[likely]] return usual;

        // normal() gives zero for a vector its squares are too small or too large for
        const gdk::math::vector3<double> precise{aVector.x, aVector.y, aVector.z};
        const auto square = precise.length_squared();
        if (square == 0) return vector3_type::zero;

        const auto unit = precise * (1 / std::sqrt(square));

        return {static_cast<floating_point_type>(unit.x), static_cast<floating_point_type>(unit.y),
            static_cast<floating_point_type>(unit.z)};
    }
}

#endif
