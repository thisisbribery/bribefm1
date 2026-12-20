#pragma once
/* Scalar stand-ins for the NEON intrinsics the BRUNO106 code uses: same results, one lane at a time (the FM-1 has no SIMD). */
#include <stdint.h>
struct float32x4_t { float v[4]; };
struct uint32x4_t { uint32_t v[4]; };
struct int32x4_t { int32_t v[4]; };
struct float32x2_t { float v[2]; };
#define N4(T, e) T r; for (int i = 0; i < 4; i++) r.v[i] = (e); return r
static inline float32x4_t vdupq_n_f32(float x) { N4(float32x4_t, x); }
static inline uint32x4_t vdupq_n_u32(uint32_t x) { N4(uint32x4_t, x); }
static inline float32x4_t vaddq_f32(float32x4_t a, float32x4_t b) { N4(float32x4_t, a.v[i] + b.v[i]); }
static inline float32x4_t vsubq_f32(float32x4_t a, float32x4_t b) { N4(float32x4_t, a.v[i] - b.v[i]); }
static inline float32x4_t vmulq_f32(float32x4_t a, float32x4_t b) { N4(float32x4_t, a.v[i] * b.v[i]); }
static inline float32x4_t vmulq_n_f32(float32x4_t a, float b) { N4(float32x4_t, a.v[i] * b); }
static inline float32x4_t vmlaq_f32(float32x4_t a, float32x4_t b, float32x4_t c) { N4(float32x4_t, a.v[i] + b.v[i] * c.v[i]); }
static inline float32x4_t vmlaq_n_f32(float32x4_t a, float32x4_t b, float c) { N4(float32x4_t, a.v[i] + b.v[i] * c); }
static inline float32x4_t vminq_f32(float32x4_t a, float32x4_t b) { N4(float32x4_t, a.v[i] < b.v[i] ? a.v[i] : b.v[i]); }
static inline float32x4_t vmaxq_f32(float32x4_t a, float32x4_t b) { N4(float32x4_t, a.v[i] > b.v[i] ? a.v[i] : b.v[i]); }
static inline uint32x4_t vaddq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] + b.v[i]); }
static inline uint32x4_t vmulq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] * b.v[i]); }
static inline uint32x4_t vmlaq_u32(uint32x4_t a, uint32x4_t b, uint32x4_t c) { N4(uint32x4_t, a.v[i] + b.v[i] * c.v[i]); }
static inline uint32x4_t vld1q_u32(const uint32_t* p) { N4(uint32x4_t, p[i]); }
static inline float32x4_t vld1q_f32(const float* p) { N4(float32x4_t, p[i]); }
static inline void vst1q_f32(float* p, float32x4_t a) { for (int i = 0; i < 4; i++) p[i] = a.v[i]; }
static inline void vst1q_u32(uint32_t* p, uint32x4_t a) { for (int i = 0; i < 4; i++) p[i] = a.v[i]; }
static inline int32x4_t vreinterpretq_s32_u32(uint32x4_t a) { N4(int32x4_t, (int32_t)a.v[i]); }
static inline uint32x4_t vreinterpretq_u32_s32(int32x4_t a) { N4(uint32x4_t, (uint32_t)a.v[i]); }
#define vcvtq_n_f32_s32(a, n) ({ int32x4_t a_ = (a); float32x4_t r_; for (int i_ = 0; i_ < 4; i_++) r_.v[i_] = (float)a_.v[i_] * (1.f / (float)(1ull << (n))); r_; })
#define vcvtq_n_f32_u32(a, n) ({ uint32x4_t a_ = (a); float32x4_t r_; for (int i_ = 0; i_ < 4; i_++) r_.v[i_] = (float)a_.v[i_] * (1.f / (float)(1ull << (n))); r_; })
static inline float32x2_t vdup_n_f32(float x) { float32x2_t r; r.v[0] = r.v[1] = x; return r; }
static inline float32x2_t vmin_f32(float32x2_t a, float32x2_t b) { float32x2_t r; for (int i = 0; i < 2; i++) r.v[i] = a.v[i] < b.v[i] ? a.v[i] : b.v[i]; return r; }
static inline float32x2_t vmax_f32(float32x2_t a, float32x2_t b) { float32x2_t r; for (int i = 0; i < 2; i++) r.v[i] = a.v[i] > b.v[i] ? a.v[i] : b.v[i]; return r; }
#define vget_lane_f32(a, l) ((a).v[l])
#define vgetq_lane_f32(a, l) ((a).v[l])
#define vgetq_lane_u32(a, l) ((a).v[l])
static inline uint32x4_t vcltq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] < b.v[i] ? 0xFFFFFFFFu : 0u); }
static inline float32x4_t vbslq_f32(uint32x4_t m, float32x4_t a, float32x4_t b) { N4(float32x4_t, m.v[i] ? a.v[i] : b.v[i]); }
