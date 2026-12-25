// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_BOUNDS_INDEX_H
#define GDK_COLLISIONS_IMPL_BOUNDS_INDEX_H

#include <gdk/collisions/impl_bounds_group.h>
#include <gdk/collisions/impl_bounds_tree.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>
#include <vector>

namespace gdk::collisions {
    /// \brief finds which rows a path could meet.
    ///
    /// Queries look through every row until a tree would have paid for itself; one of them then builds it. Rows that
    /// change after that are looked through beside the tree, until there are so many that it must be fitted to them or
    /// built again, which waits for as many queries.
    /// \note visit_path may run on several threads at once between the other calls, and takes a lock only to build
    class impl_bounds_index final {
    public:
        /// \brief place the row of a body with these bounds and parts, or move it
        void place(const std::uint32_t aRow, const bounds &aBounds, std::span<const part_record> aParts);

        void remove(const std::uint32_t aRow);

        void clear();

        /// \brief visit, once each, every row a path could reach within aDistance, and perhaps rows since removed.
        /// aVisit returns the distance left to look within
        template <typename visit_type>
        void visit_path(const bounds_path &aPath, floating_point_type aDistance, visit_type &&aVisit) const {
            if (visit_outside_tree(aPath, aDistance, aVisit)) m_Tree.visit_path(aPath, aDistance, [&](const std::uint32_t aRow) {
                if (m_LooseAt[aRow] == NOT_LOOSE) aDistance = aVisit(aRow);

                return aDistance;
            });
        }

        /// \brief visit the same rows as visit_path, or those a box overlaps, but in no order and never looking less far,
        /// which is quicker when all are wanted
        template <typename path_type, typename visit_type>
        void visit_all(const path_type &aPath, floating_point_type aDistance, visit_type &&aVisit) const {
            const auto visit = [&](const std::uint32_t aRow) {
                aVisit(aRow);
                return aDistance;
            };

            if (visit_outside_tree(aPath, aDistance, visit))
                m_Tree.visit_all(aPath, aDistance, [&](const std::uint32_t aRow) {
                    if (m_LooseAt[aRow] == NOT_LOOSE) aVisit(aRow);
                });
        }

    private:
        static constexpr std::size_t WIDTH = bounds_group::SIZE;
        static constexpr std::uint32_t NOT_LOOSE = ~std::uint32_t{0};

        /// \brief visit the rows a path reaches that no tree holds, lowering aDistance to what is left to look within
        /// \return whether a tree holds the rest
        template <typename path_type, typename visit_type>
        [[nodiscard]] bool visit_outside_tree(const path_type &aPath, floating_point_type &aDistance,
            visit_type &&aVisit) const {
            if (!aPath.is_finite()) {
                for (std::uint32_t row = 0; row < m_Rows; ++row) aVisit(row);

                return false;
            }

            if (!m_HasTree.load(std::memory_order_acquire) && !build_when_due()) {
                look_through(m_Groups, aPath, aDistance, [&](const std::size_t aIndex) {
                    return aVisit(static_cast<std::uint32_t>(aIndex));
                });

                return false;
            }

            aDistance = look_through(m_LooseGroups, aPath, aDistance, [&](const std::size_t aIndex) {
                return aVisit(m_Loose[aIndex]);
            });

            return true;
        }

        /// \brief visit each of aGroups' bounds the path reaches, by its index
        /// \return the distance left to look within
        template <typename path_type, typename visit_type>
        static floating_point_type look_through(const std::vector<bounds_group> &aGroups,
            const path_type &aPath, floating_point_type aDistance, visit_type &&aVisit) {
            for (std::size_t group = 0; group < aGroups.size(); ++group) {
                bounds_group::lanes entry;
                const auto met = aGroups[group].met_by(aPath, aDistance, entry);

                for (std::size_t lane = 0; lane < WIDTH; ++lane)
                    if (met[lane]) aDistance = aVisit(group * WIDTH + lane);
            }

            return aDistance;
        }

        /// \return whether there is a tree
        [[nodiscard]] bool build_when_due() const;

        void changed(const std::uint32_t aRow);

        void look_beside_tree_for(const std::uint32_t aRow) const;

        //! how many rows may be left beside the tree
        [[nodiscard]] std::size_t most_loose() const { return m_Rows / 8; }

        std::vector<bounds_group> m_Groups;
        std::uint32_t m_Rows = 0;

        mutable std::mutex m_Mutex;
        mutable std::atomic<bool> m_HasTree{false};
        mutable std::atomic<std::uint32_t> m_Looks{0};

        //! holds the rows below m_TreeRows
        mutable impl_bounds_tree m_Tree;
        mutable std::uint32_t m_TreeRows = 0;
        mutable floating_point_type m_CostWhenBuilt = 0;

        //! rows to look through beside the tree
        mutable std::vector<std::uint32_t> m_Loose;
        mutable std::vector<bounds_group> m_LooseGroups;

        //! where in m_Loose each row is
        mutable std::vector<std::uint32_t> m_LooseAt;
    };
}

#endif
