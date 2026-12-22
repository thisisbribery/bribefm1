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
/* ---- and what BROOG, BROPHET, LXR and their filters use besides (the five-engine speed test) */
struct int32x2_t { int32_t v[2]; };
struct uint32x2_t { uint32_t v[2]; };
struct float32x4x2_t { float32x4_t val[2]; };
#define N2(T, e) T r; for (int i = 0; i < 2; i++) r.v[i] = (e); return r
static inline int32x4_t vdupq_n_s32(int32_t x) { N4(int32x4_t, x); }
static inline int32x4_t vaddq_s32(int32x4_t a, int32x4_t b) { N4(int32x4_t, (int32_t)((uint32_t)a.v[i] + (uint32_t)b.v[i])); }
static inline int32x4_t vsubq_s32(int32x4_t a, int32x4_t b) { N4(int32x4_t, (int32_t)((uint32_t)a.v[i] - (uint32_t)b.v[i])); }
static inline int32x4_t vminq_s32(int32x4_t a, int32x4_t b) { N4(int32x4_t, a.v[i] < b.v[i] ? a.v[i] : b.v[i]); }
static inline uint32x4_t vsubq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] - b.v[i]); }
static inline uint32x4_t vmulq_n_u32(uint32x4_t a, uint32_t b) { N4(uint32x4_t, a.v[i] * b); }
static inline uint32x4_t vandq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] & b.v[i]); }
static inline uint32x4_t vorrq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] | b.v[i]); }
static inline uint32x4_t vmaxq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] > b.v[i] ? a.v[i] : b.v[i]); }
static inline uint32x4_t vcgeq_u32(uint32x4_t a, uint32x4_t b) { N4(uint32x4_t, a.v[i] >= b.v[i] ? 0xFFFFFFFFu : 0u); }
static inline uint32x4_t vcgeq_s32(int32x4_t a, int32x4_t b) { N4(uint32x4_t, a.v[i] >= b.v[i] ? 0xFFFFFFFFu : 0u); }
static inline uint32x4_t vcltq_s32(int32x4_t a, int32x4_t b) { N4(uint32x4_t, a.v[i] < b.v[i] ? 0xFFFFFFFFu : 0u); }
static inline uint32x4_t vshlq_u32(uint32x4_t a, int32x4_t s) { N4(uint32x4_t, s.v[i] >= 0 ? a.v[i] << s.v[i] : a.v[i] >> -s.v[i]); }
static inline float32x4_t vcvtq_f32_s32(int32x4_t a) { N4(float32x4_t, (float)a.v[i]); }
static inline float32x4_t vcvtq_f32_u32(uint32x4_t a) { N4(float32x4_t, (float)a.v[i]); }
static inline float32x4_t vnegq_f32(float32x4_t a) { N4(float32x4_t, -a.v[i]); }
static inline float32x4_t vmlsq_f32(float32x4_t a, float32x4_t b, float32x4_t c) { N4(float32x4_t, a.v[i] - b.v[i] * c.v[i]); }
static inline int32_t neon_sat_s32(float x) { return x >= 2147483648.f ? 2147483647 : x < -2147483648.f ? (-2147483647 - 1) : (int32_t)x; }
static inline uint32_t neon_sat_u32(float x) { return x >= 4294967296.f ? 4294967295u : x <= 0.f ? 0u : (uint32_t)x; }
#define vcvtq_n_s32_f32(a, n) ({ float32x4_t a_ = (a); int32x4_t r_; for (int i_ = 0; i_ < 4; i_++) r_.v[i_] = neon_sat_s32(a_.v[i_] * (float)(1ull << (n))); r_; })
#define vcvtq_n_u32_f32(a, n) ({ float32x4_t a_ = (a); uint32x4_t r_; for (int i_ = 0; i_ < 4; i_++) r_.v[i_] = neon_sat_u32(a_.v[i_] * (float)(1ull << (n))); r_; })
#define vsetq_lane_f32(x, a, l) ({ float32x4_t r_ = (a); r_.v[l] = (x); r_; })
#define vsetq_lane_u32(x, a, l) ({ uint32x4_t r_ = (a); r_.v[l] = (x); r_; })
#define vget_lane_u32(a, l) ((a).v[l])
#define vdupq_lane_u32(a, l) vdupq_n_u32((a).v[l])
static inline float32x2_t vld1_f32(const float* p) { N2(float32x2_t, p[i]); }
static inline float32x4_t vcombine_f32(float32x2_t a, float32x2_t b) { float32x4_t r = {{a.v[0], a.v[1], b.v[0], b.v[1]}}; return r; }
static inline uint32x2_t vget_low_u32(uint32x4_t a) { N2(uint32x2_t, a.v[i]); }
static inline uint32x2_t vget_high_u32(uint32x4_t a) { N2(uint32x2_t, a.v[i + 2]); }
static inline uint32x2_t vorr_u32(uint32x2_t a, uint32x2_t b) { N2(uint32x2_t, a.v[i] | b.v[i]); }
static inline uint32x2_t vpmax_u32(uint32x2_t a, uint32x2_t b) { uint32x2_t r = {{a.v[0] > a.v[1] ? a.v[0] : a.v[1], b.v[0] > b.v[1] ? b.v[0] : b.v[1]}}; return r; }
#define vextq_u32(a, b, n) ({ uint32x4_t a_ = (a), b_ = (b), r_; for (int i_ = 0; i_ < 4; i_++) r_.v[i_] = i_ + (n) < 4 ? a_.v[i_ + (n)] : b_.v[i_ + (n) - 4]; r_; })
#define vextq_f32(a, b, n) ({ float32x4_t a_ = (a), b_ = (b), r_; for (int i_ = 0; i_ < 4; i_++) r_.v[i_] = i_ + (n) < 4 ? a_.v[i_ + (n)] : b_.v[i_ + (n) - 4]; r_; })
static inline float32x4x2_t vuzpq_f32(float32x4_t a, float32x4_t b) { float32x4x2_t r = {{{{a.v[0], a.v[2], b.v[0], b.v[2]}}, {{a.v[1], a.v[3], b.v[1], b.v[3]}}}}; return r; }
static inline int32x4_t vld1q_s32(const int32_t* p) { N4(int32x4_t, p[i]); }
static inline void vst1q_s32(int32_t* p, int32x4_t a) { for (int i = 0; i < 4; i++) p[i] = a.v[i]; }
static inline int32x4_t vcvtq_s32_f32(float32x4_t a) { N4(int32x4_t, neon_sat_s32(a.v[i])); }
static inline int32x4_t vmulq_n_s32(int32x4_t a, int32_t b) { N4(int32x4_t, (int32_t)((uint32_t)a.v[i] * (uint32_t)b)); }
static inline int32_t neon_qadd(int32_t a, int32_t b) { int32_t r; if (!__builtin_add_overflow(a, b, &r)) return r; return a < 0 ? (-2147483647 - 1) : 2147483647; }
static inline int32x4_t vqaddq_s32(int32x4_t a, int32x4_t b) { N4(int32x4_t, neon_qadd(a.v[i], b.v[i])); }
static inline int32x4_t vqdmulhq_s32(int32x4_t a, int32x4_t b) { N4(int32x4_t, (int32_t)(((int64_t)a.v[i] * b.v[i]) >> 31)); }
