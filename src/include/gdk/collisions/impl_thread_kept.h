// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_THREAD_KEPT_H
#define GDK_COLLISIONS_IMPL_THREAD_KEPT_H

namespace gdk::collisions {
    /// \brief what a thread keeps from call to call, to save allocating it again. Declare it thread_local
    template <typename value_type>
    class impl_thread_kept final {
    public:
        [[nodiscard]] value_type &get() { return m_Value; }

    private:
#if defined(__MINGW32__)
        // MinGW may free a thread's storage before it destroys what is there, so this is left behind when a thread ends
        value_type &m_Value = *new value_type;
#else
        value_type m_Value;
#endif
    };
}

#endif
