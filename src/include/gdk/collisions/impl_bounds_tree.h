// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_BOUNDS_TREE_H
#define GDK_COLLISIONS_IMPL_BOUNDS_TREE_H

#include <gdk/collisions/impl_bounds_group.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace gdk::collisions {
    /// \brief a tree of bounds, one for each row
    class impl_bounds_tree final {
    public:
        struct item final {
            bounds box;
            std::uint32_t row = 0;
        };

        /// \brief hold the rows of aItems, reordering them. Nothing may be asked of the tree until fit
        /// \param aItems where each row is, more or less, and finite
        void build(std::span<item> aItems);

        /// \brief move every row to its place in aGroups, eight rows to a group
        /// \return how much of space queries must look through, to compare with the same tree fitted at another time
        floating_point_type fit(std::span<const bounds_group> aGroups);

        /// \brief visit the rows a path reaches within aDistance, those whose bounds it reaches first before the rest.
        /// aVisit returns the distance left to look within
        template <typename visit_type>
        void visit_path(const bounds_path &aPath, floating_point_type aDistance, visit_type &&aVisit) const {
            struct waiting final {
                floating_point_type entry;
                std::uint32_t child;
            };

            std::array<waiting, MAX_WAITING> stack;
            std::size_t count = 1;
            stack[0] = {0, 0};

            while (count > 0) {
                const auto next = stack[--count];
                if (next.entry > aDistance) continue;

                if (next.child & ROW) {
                    aDistance = aVisit(next.child & ~ROW);
                    continue;
                }

                const auto &node = m_Nodes[next.child];

                bounds_group::lanes entry;
                const auto met = node.boxes.met_by(aPath, aDistance, entry);

                const auto first = count;

                // Written whether met or not, as a branch here would often be mispredicted.
                for (std::size_t lane = 0; lane < WIDTH; ++lane) {
                    stack[count] = {entry[lane], node.children[lane]};
                    count += met[lane];
                }

                for (auto i = first + 1; i < count; ++i)
                    for (auto at = i; at > first && stack[at - 1].entry < stack[at].entry; --at)
                        std::swap(stack[at - 1], stack[at]);
            }
        }

        /// \brief visit the rows a path reaches within aDistance, or a box overlaps, in no order, which is quicker when
        /// all are wanted
        template <typename path_type, typename visit_type>
        void visit_all(const path_type &aPath, const floating_point_type aDistance, visit_type &&aVisit) const {
            std::array<std::uint32_t, MAX_WAITING> stack;
            std::size_t count = 1;
            stack[0] = 0;

            while (count > 0) {
                const auto next = stack[--count];

                if (next & ROW) {
                    aVisit(next & ~ROW);
                    continue;
                }

                const auto &node = m_Nodes[next];

                bounds_group::lanes entry;
                const auto met = node.boxes.met_by(aPath, aDistance, entry);

                for (std::size_t lane = 0; lane < WIDTH; ++lane) {
                    stack[count] = node.children[lane];
                    count += met[lane];
                }
            }
        }

    private:
        static constexpr std::size_t WIDTH = bounds_group::SIZE;
        static constexpr std::uint32_t ROW = std::uint32_t{1} << 31;

        //! the root is below no node
        static constexpr std::uint32_t NOTHING = 0;

        //! a node this many levels up has room for 8^12 rows, more than can be numbered
        static constexpr std::size_t MAX_DEPTH = 12;
        static constexpr std::size_t MAX_WAITING = WIDTH * MAX_DEPTH;

        struct node final {
            bounds_group boxes;

            //! nodes, rows with ROW set, or NOTHING
            std::array<std::uint32_t, WIDTH> children{};
        };

        std::vector<node> m_Nodes;
    };
}

#endif
