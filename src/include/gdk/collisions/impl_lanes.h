// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_LANES_H
#define GDK_COLLISIONS_IMPL_LANES_H

#include <gdk/collisions/types.h>
#include <gdk/math/batch.h>

#include <cmath>
#include <cstddef>
#include <cstdint>

#if GDK_MATH_BATCH_SSE2
#include <emmintrin.h>
#elif GDK_MATH_BATCH_NEON
#include <arm_neon.h>
#endif

namespace gdk::collisions {
    /// \brief four floats worked on together. Written out rather than left to the optimiser, which gives up on loops
    /// this short once they are inlined.
    class impl_lanes final {
    public:
        static constexpr std::size_t COUNT = 4;

        /// \brief a bit for each lane, the first lane lowest
        using mask_type = unsigned;

#if GDK_MATH_BATCH_SSE2
        using native_type = __m128;

        [[nodiscard]] static impl_lanes all(const float aValue) { return _mm_set1_ps(aValue); }
        [[nodiscard]] static impl_lanes load(const float *const pFrom) { return _mm_loadu_ps(pFrom); }
        [[nodiscard]] static impl_lanes load(const std::uint16_t *const pFrom) {
            return _mm_cvtepi32_ps(_mm_unpacklo_epi16(_mm_loadl_epi64(reinterpret_cast<const __m128i *>(pFrom)),
                _mm_setzero_si128()));
        }

        void store(float *const pTo) const { _mm_storeu_ps(pTo, m_Lanes); }

        [[nodiscard]] impl_lanes operator+(const impl_lanes &that) const { return _mm_add_ps(m_Lanes, that.m_Lanes); }
        [[nodiscard]] impl_lanes operator-(const impl_lanes &that) const { return _mm_sub_ps(m_Lanes, that.m_Lanes); }
        [[nodiscard]] impl_lanes operator*(const impl_lanes &that) const { return _mm_mul_ps(m_Lanes, that.m_Lanes); }
        [[nodiscard]] impl_lanes operator/(const impl_lanes &that) const { return _mm_div_ps(m_Lanes, that.m_Lanes); }

        [[nodiscard]] static impl_lanes min(const impl_lanes &a, const impl_lanes &b) { return _mm_min_ps(a.m_Lanes, b.m_Lanes); }
        [[nodiscard]] static impl_lanes max(const impl_lanes &a, const impl_lanes &b) { return _mm_max_ps(a.m_Lanes, b.m_Lanes); }

        [[nodiscard]] impl_lanes square_root() const { return _mm_sqrt_ps(m_Lanes); }

        /// \brief negated where aSign is negative
        [[nodiscard]] impl_lanes flipped_by(const impl_lanes &aSign) const {
            return _mm_xor_ps(m_Lanes, _mm_and_ps(aSign.m_Lanes, _mm_set1_ps(-0.0f)));
        }

        [[nodiscard]] mask_type operator<=(const impl_lanes &that) const {
            return static_cast<mask_type>(_mm_movemask_ps(_mm_cmple_ps(m_Lanes, that.m_Lanes)));
        }
#elif GDK_MATH_BATCH_NEON
        using native_type = float32x4_t;

        [[nodiscard]] static impl_lanes all(const float aValue) { return vdupq_n_f32(aValue); }
        [[nodiscard]] static impl_lanes load(const float *const pFrom) { return vld1q_f32(pFrom); }
        [[nodiscard]] static impl_lanes load(const std::uint16_t *const pFrom) {
            return vcvtq_f32_u32(vmovl_u16(vld1_u16(pFrom)));
        }

        void store(float *const pTo) const { vst1q_f32(pTo, m_Lanes); }

        [[nodiscard]] impl_lanes operator+(const impl_lanes &that) const { return vaddq_f32(m_Lanes, that.m_Lanes); }
        [[nodiscard]] impl_lanes operator-(const impl_lanes &that) const { return vsubq_f32(m_Lanes, that.m_Lanes); }
        [[nodiscard]] impl_lanes operator*(const impl_lanes &that) const { return vmulq_f32(m_Lanes, that.m_Lanes); }
        [[nodiscard]] impl_lanes operator/(const impl_lanes &that) const { return vdivq_f32(m_Lanes, that.m_Lanes); }

        [[nodiscard]] static impl_lanes min(const impl_lanes &a, const impl_lanes &b) { return vminq_f32(a.m_Lanes, b.m_Lanes); }
        [[nodiscard]] static impl_lanes max(const impl_lanes &a, const impl_lanes &b) { return vmaxq_f32(a.m_Lanes, b.m_Lanes); }

        [[nodiscard]] impl_lanes square_root() const { return vsqrtq_f32(m_Lanes); }

        /// \brief negated where aSign is negative
        [[nodiscard]] impl_lanes flipped_by(const impl_lanes &aSign) const {
            const auto sign = vandq_u32(vreinterpretq_u32_f32(aSign.m_Lanes), vdupq_n_u32(0x80000000u));

            return vreinterpretq_f32_u32(veorq_u32(vreinterpretq_u32_f32(m_Lanes), sign));
        }

        [[nodiscard]] mask_type operator<=(const impl_lanes &that) const {
            constexpr std::uint32_t BITS[COUNT] = {1, 2, 4, 8};

            return vaddvq_u32(vandq_u32(vcleq_f32(m_Lanes, that.m_Lanes), vld1q_u32(BITS)));
        }
#else
        struct native_type final { float lane[COUNT]; };

        [[nodiscard]] static impl_lanes all(const float aValue) { return native_type{{aValue, aValue, aValue, aValue}}; }

        template <typename component_type>
        [[nodiscard]] static impl_lanes load(const component_type *const pFrom) {
            return made([&](const std::size_t i) { return static_cast<float>(pFrom[i]); });
        }

        void store(float *const pTo) const { for (std::size_t i = 0; i < COUNT; ++i) pTo[i] = m_Lanes.lane[i]; }

        [[nodiscard]] impl_lanes operator+(const impl_lanes &that) const {
            return made([&](const std::size_t i) { return m_Lanes.lane[i] + that.m_Lanes.lane[i]; });
        }
        [[nodiscard]] impl_lanes operator-(const impl_lanes &that) const {
            return made([&](const std::size_t i) { return m_Lanes.lane[i] - that.m_Lanes.lane[i]; });
        }
        [[nodiscard]] impl_lanes operator*(const impl_lanes &that) const {
            return made([&](const std::size_t i) { return m_Lanes.lane[i] * that.m_Lanes.lane[i]; });
        }
        [[nodiscard]] impl_lanes operator/(const impl_lanes &that) const {
            return made([&](const std::size_t i) { return m_Lanes.lane[i] / that.m_Lanes.lane[i]; });
        }

        [[nodiscard]] static impl_lanes min(const impl_lanes &a, const impl_lanes &b) {
            return made([&](const std::size_t i) { return a.m_Lanes.lane[i] < b.m_Lanes.lane[i] ? a.m_Lanes.lane[i] : b.m_Lanes.lane[i]; });
        }
        [[nodiscard]] static impl_lanes max(const impl_lanes &a, const impl_lanes &b) {
            return made([&](const std::size_t i) { return a.m_Lanes.lane[i] > b.m_Lanes.lane[i] ? a.m_Lanes.lane[i] : b.m_Lanes.lane[i]; });
        }

        [[nodiscard]] impl_lanes square_root() const {
            return made([&](const std::size_t i) { return std::sqrt(m_Lanes.lane[i]); });
        }

        /// \brief negated where aSign is negative
        [[nodiscard]] impl_lanes flipped_by(const impl_lanes &aSign) const {
            return made([&](const std::size_t i) { return std::signbit(aSign.m_Lanes.lane[i]) ? -m_Lanes.lane[i] : m_Lanes.lane[i]; });
        }

        [[nodiscard]] mask_type operator<=(const impl_lanes &that) const {
            mask_type out = 0;

            for (std::size_t i = 0; i < COUNT; ++i) out |= (m_Lanes.lane[i] <= that.m_Lanes.lane[i] ? 1u : 0u) << i;

            return out;
        }
#endif

        [[nodiscard]] impl_lanes magnitude() const { return flipped_by(*this); }

    private:
        impl_lanes(const native_type &aLanes)
        : m_Lanes(aLanes)
        {}

#if !GDK_MATH_BATCH_SIMD
        template <typename lane_type>
        [[nodiscard]] static impl_lanes made(const lane_type &aLane) {
            return native_type{{aLane(0), aLane(1), aLane(2), aLane(3)}};
        }
#endif

        native_type m_Lanes;
    };

    /// \brief four vectors worked on together
    struct impl_lanes3 final {
        impl_lanes x, y, z;

        [[nodiscard]] static impl_lanes3 all(const vector3_type &aValue) {
            return {impl_lanes::all(aValue.x), impl_lanes::all(aValue.y), impl_lanes::all(aValue.z)};
        }

        /// \param aFrom by axis, then lane
        [[nodiscard]] static impl_lanes3 load(const float (&aFrom)[3][impl_lanes::COUNT]) {
            return {impl_lanes::load(aFrom[0]), impl_lanes::load(aFrom[1]), impl_lanes::load(aFrom[2])};
        }

        [[nodiscard]] impl_lanes3 operator+(const impl_lanes3 &that) const { return {x + that.x, y + that.y, z + that.z}; }
        [[nodiscard]] impl_lanes3 operator*(const impl_lanes &aFactor) const { return {x * aFactor, y * aFactor, z * aFactor}; }
        [[nodiscard]] impl_lanes3 operator-(const impl_lanes3 &that) const { return {x - that.x, y - that.y, z - that.z}; }

        [[nodiscard]] impl_lanes dot_product(const impl_lanes3 &that) const { return x * that.x + y * that.y + z * that.z; }

        [[nodiscard]] impl_lanes3 cross_product(const impl_lanes3 &that) const {
            return {y * that.z - z * that.y, z * that.x - x * that.z, x * that.y - y * that.x};
        }

        [[nodiscard]] impl_lanes length() const { return dot_product(*this).square_root(); }
    };
}

#endif
