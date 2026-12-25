// © Joseph Cameron - MIT License

#include <gdk/collisions/impl_collider.h>
#include <gdk/collisions/impl_mover_index.h>
#include <gdk/collisions/impl_thread_kept.h>

#include <algorithm>
#include <utility>

using namespace gdk::collisions;

namespace {
    //! rows of the dead not worth forgetting
    constexpr std::size_t FEW = 64;
}

void impl_mover_index::watch(const std::shared_ptr<impl_mover_index> &aIndex, const impl_collider_weak_ptr_type &aBody) {
    const auto pBody = aBody.lock();
    if (!pBody) return;

    auto &index = *aIndex;
    const auto row = static_cast<std::uint32_t>(index.m_Bodies.size());

    index.m_Bodies.push_back(aBody);

    // So that noting a change never allocates.
    if (index.m_Noted.capacity() < index.m_Bodies.size()) index.m_Noted.reserve(index.m_Bodies.capacity());

    pBody->be_watched_by(aIndex, row);
}

void impl_mover_index::forget_dead(const std::shared_ptr<impl_mover_index> &aIndex,
    std::span<const impl_collider_weak_ptr_type> aBodies) {
    auto &index = *aIndex;

    if (index.m_Bodies.size() <= aBodies.size() * 2 + FEW) return;

    index.m_Bodies.clear();
    index.m_Noted.clear();
    index.m_Bounds.clear();

    for (const auto &each : aBodies) watch(aIndex, each);
}

void impl_mover_index::note(const std::uint32_t aRow) {
    m_Noted.push_back(aRow);
    m_AnyNoted.store(true, std::memory_order_relaxed);
}

void impl_mover_index::look_again() const {
    const std::lock_guard lock(m_Mutex);

    if (!m_AnyNoted.load(std::memory_order_relaxed)) return;

    for (const auto row : m_Noted)
        if (const auto pBody = m_Bodies[row].lock()) {
            pBody->bounds_seen();
            m_Bounds.place(row, pBody->world_bounds(), pBody->parts());
        }

    m_Noted.clear();
    m_AnyNoted.store(false, std::memory_order_release);
}

std::vector<impl_collider_ptr_type> impl_mover_index::reached_by(const bounds_path &aPath,
    const floating_point_type aDistance) const {
    if (m_AnyNoted.load(std::memory_order_acquire)) look_again();

    thread_local impl_thread_kept<std::vector<std::uint32_t>> keptRows;
    auto &rows = keptRows.get();
    rows.clear();

    m_Bounds.visit_all(aPath, aDistance, [&](const std::uint32_t aRow) { rows.push_back(aRow); });

    std::sort(rows.begin(), rows.end());

    std::vector<impl_collider_ptr_type> reached;
    reached.reserve(rows.size());

    for (const auto row : rows) if (auto pBody = m_Bodies[row].lock()) reached.push_back(std::move(pBody));

    return reached;
}
