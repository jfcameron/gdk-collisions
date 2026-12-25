// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_MOVER_INDEX_H
#define GDK_COLLISIONS_IMPL_MOVER_INDEX_H

#include <gdk/collisions/impl_bounds_index.h>
#include <gdk/collisions/impl_collision_types.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <vector>

namespace gdk::collisions {
    /// \brief finds which of a scene's movers a query could meet, wherever they stand when it is asked.
    ///
    /// A mover notes when its bounds change, and the next query looks at those that did and no others.
    /// \note reached_by may run on several threads at once between the other calls
    class impl_mover_index final {
    public:
        /// \brief watch a body, unless it has died, in a row after every row before it
        static void watch(const std::shared_ptr<impl_mover_index> &aIndex, const impl_collider_weak_ptr_type &aBody);

        /// \brief forget the rows of the dead once they outnumber the living, who are aBodies in the order they were made
        static void forget_dead(const std::shared_ptr<impl_mover_index> &aIndex,
            std::span<const impl_collider_weak_ptr_type> aBodies);

        /// \brief have the next query look at where a row's body stands. Once is enough until it has
        void note(const std::uint32_t aRow);

        /// \brief the bodies a path could reach within aDistance, in the order they were made
        [[nodiscard]] std::vector<impl_collider_ptr_type> reached_by(const bounds_path &aPath,
            const floating_point_type aDistance) const;

    private:
        void look_again() const;

        std::vector<impl_collider_weak_ptr_type> m_Bodies;

        mutable std::mutex m_Mutex;
        mutable std::atomic<bool> m_AnyNoted{false};
        mutable std::vector<std::uint32_t> m_Noted;

        mutable impl_bounds_index m_Bounds;
    };
}

#endif
