/*
 * H.265 video codec.
 * Copyright (c) 2026 Michael Wallner, SmugMug, Inc.
 *
 * This file is part of libde265.
 *
 * libde265 is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as
 * published by the Free Software Foundation, either version 3 of
 * the License, or (at your option) any later version.
 *
 * libde265 is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with libde265.  If not, see <http://www.gnu.org/licenses/>.
 */

// NEON inverse DCTs (4x4 to 32x32) for 8-bit and 9-16-bit pixels.
//
// They produce the same pixels as transform_idct_add() in fallback-dct.cc.
// Both passes use the partial butterfly (even/odd decomposition), which adds
// up the same integer products as the matrix multiplication, without
// overflowing int32. The first pass rounds by 7 bits and saturates to int16
// (vqrshrn), as the scalar Clip3(-32768,32767,...) does. The second pass rounds
// by 20-bit_depth bits in int32, without clipping to int16, and its sum with the
// prediction is clipped to the bit depth.
//
// A pass transforms four lines at a time (int16x4 in, int32x4 out). The first
// pass stores its output transposed, so that the second pass reads its input
// lines the same way. The second pass's output is transposed back in 4x4 tiles
// as it is added to the prediction.
//
// Coefficient blocks are mostly sparse: the first pass reads only the rows up
// to the last nonzero one and skips the four-column groups past the last
// nonzero column, whose output is zero, and the second pass reads only that
// many input lines. A block with only a DC coefficient adds a constant.

#include "arm64/transform-neon.h"

#include <arm_neon.h>
#include <string.h>

namespace {

// The inverse transform matrix of H.265 8.6.4.2, the same as mat_dct in
// fallback-dct.cc. Row j is the basis function of frequency j.
constexpr int8_t kMat[32][32] = {
  { 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64,      64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64},
  { 90, 90, 88, 85, 82, 78, 73, 67, 61, 54, 46, 38, 31, 22, 13,  4,      -4,-13,-22,-31,-38,-46,-54,-61,-67,-73,-78,-82,-85,-88,-90,-90},
  { 90, 87, 80, 70, 57, 43, 25,  9, -9,-25,-43,-57,-70,-80,-87,-90,     -90,-87,-80,-70,-57,-43,-25, -9,  9, 25, 43, 57, 70, 80, 87, 90},
  { 90, 82, 67, 46, 22, -4,-31,-54,-73,-85,-90,-88,-78,-61,-38,-13,      13, 38, 61, 78, 88, 90, 85, 73, 54, 31,  4,-22,-46,-67,-82,-90},
  { 89, 75, 50, 18,-18,-50,-75,-89,-89,-75,-50,-18, 18, 50, 75, 89,      89, 75, 50, 18,-18,-50,-75,-89,-89,-75,-50,-18, 18, 50, 75, 89},
  { 88, 67, 31,-13,-54,-82,-90,-78,-46, -4, 38, 73, 90, 85, 61, 22,     -22,-61,-85,-90,-73,-38,  4, 46, 78, 90, 82, 54, 13,-31,-67,-88},
  { 87, 57,  9,-43,-80,-90,-70,-25, 25, 70, 90, 80, 43, -9,-57,-87,     -87,-57, -9, 43, 80, 90, 70, 25,-25,-70,-90,-80,-43,  9, 57, 87},
  { 85, 46,-13,-67,-90,-73,-22, 38, 82, 88, 54, -4,-61,-90,-78,-31,      31, 78, 90, 61,  4,-54,-88,-82,-38, 22, 73, 90, 67, 13,-46,-85},
  { 83, 36,-36,-83,-83,-36, 36, 83, 83, 36,-36,-83,-83,-36, 36, 83,      83, 36,-36,-83,-83,-36, 36, 83, 83, 36,-36,-83,-83,-36, 36, 83},
  { 82, 22,-54,-90,-61, 13, 78, 85, 31,-46,-90,-67,  4, 73, 88, 38,     -38,-88,-73, -4, 67, 90, 46,-31,-85,-78,-13, 61, 90, 54,-22,-82},
  { 80,  9,-70,-87,-25, 57, 90, 43,-43,-90,-57, 25, 87, 70, -9,-80,     -80, -9, 70, 87, 25,-57,-90,-43, 43, 90, 57,-25,-87,-70,  9, 80},
  { 78, -4,-82,-73, 13, 85, 67,-22,-88,-61, 31, 90, 54,-38,-90,-46,      46, 90, 38,-54,-90,-31, 61, 88, 22,-67,-85,-13, 73, 82,  4,-78},
  { 75,-18,-89,-50, 50, 89, 18,-75,-75, 18, 89, 50,-50,-89,-18, 75,      75,-18,-89,-50, 50, 89, 18,-75,-75, 18, 89, 50,-50,-89,-18, 75},
  { 73,-31,-90,-22, 78, 67,-38,-90,-13, 82, 61,-46,-88, -4, 85, 54,     -54,-85,  4, 88, 46,-61,-82, 13, 90, 38,-67,-78, 22, 90, 31,-73},
  { 70,-43,-87,  9, 90, 25,-80,-57, 57, 80,-25,-90, -9, 87, 43,-70,     -70, 43, 87, -9,-90,-25, 80, 57,-57,-80, 25, 90,  9,-87,-43, 70},
  { 67,-54,-78, 38, 85,-22,-90,  4, 90, 13,-88,-31, 82, 46,-73,-61,      61, 73,-46,-82, 31, 88,-13,-90, -4, 90, 22,-85,-38, 78, 54,-67},
  { 64,-64,-64, 64, 64,-64,-64, 64, 64,-64,-64, 64, 64,-64,-64, 64,      64,-64,-64, 64, 64,-64,-64, 64, 64,-64,-64, 64, 64,-64,-64, 64},
  { 61,-73,-46, 82, 31,-88,-13, 90, -4,-90, 22, 85,-38,-78, 54, 67,     -67,-54, 78, 38,-85,-22, 90,  4,-90, 13, 88,-31,-82, 46, 73,-61},
  { 57,-80,-25, 90, -9,-87, 43, 70,-70,-43, 87,  9,-90, 25, 80,-57,     -57, 80, 25,-90,  9, 87,-43,-70, 70, 43,-87, -9, 90,-25,-80, 57},
  { 54,-85, -4, 88,-46,-61, 82, 13,-90, 38, 67,-78,-22, 90,-31,-73,      73, 31,-90, 22, 78,-67,-38, 90,-13,-82, 61, 46,-88,  4, 85,-54},
  { 50,-89, 18, 75,-75,-18, 89,-50,-50, 89,-18,-75, 75, 18,-89, 50,      50,-89, 18, 75,-75,-18, 89,-50,-50, 89,-18,-75, 75, 18,-89, 50},
  { 46,-90, 38, 54,-90, 31, 61,-88, 22, 67,-85, 13, 73,-82,  4, 78,     -78, -4, 82,-73,-13, 85,-67,-22, 88,-61,-31, 90,-54,-38, 90,-46},
  { 43,-90, 57, 25,-87, 70,  9,-80, 80, -9,-70, 87,-25,-57, 90,-43,     -43, 90,-57,-25, 87,-70, -9, 80,-80,  9, 70,-87, 25, 57,-90, 43},
  { 38,-88, 73, -4,-67, 90,-46,-31, 85,-78, 13, 61,-90, 54, 22,-82,      82,-22,-54, 90,-61,-13, 78,-85, 31, 46,-90, 67,  4,-73, 88,-38},
  { 36,-83, 83,-36,-36, 83,-83, 36, 36,-83, 83,-36,-36, 83,-83, 36,      36,-83, 83,-36,-36, 83,-83, 36, 36,-83, 83,-36,-36, 83,-83, 36},
  { 31,-78, 90,-61,  4, 54,-88, 82,-38,-22, 73,-90, 67,-13,-46, 85,     -85, 46, 13,-67, 90,-73, 22, 38,-82, 88,-54, -4, 61,-90, 78,-31},
  { 25,-70, 90,-80, 43,  9,-57, 87,-87, 57, -9,-43, 80,-90, 70,-25,     -25, 70,-90, 80,-43, -9, 57,-87, 87,-57,  9, 43,-80, 90,-70, 25},
  { 22,-61, 85,-90, 73,-38, -4, 46,-78, 90,-82, 54,-13,-31, 67,-88,      88,-67, 31, 13,-54, 82,-90, 78,-46,  4, 38,-73, 90,-85, 61,-22},
  { 18,-50, 75,-89, 89,-75, 50,-18,-18, 50,-75, 89,-89, 75,-50, 18,      18,-50, 75,-89, 89,-75, 50,-18,-18, 50,-75, 89,-89, 75,-50, 18},
  { 13,-38, 61,-78, 88,-90, 85,-73, 54,-31,  4, 22,-46, 67,-82, 90,     -90, 82,-67, 46,-22, -4, 31,-54, 73,-85, 90,-88, 78,-61, 38,-13},
  {  9,-25, 43,-57, 70,-80, 87,-90, 90,-87, 80,-70, 57,-43, 25, -9,      -9, 25,-43, 57,-70, 80,-87, 90,-90, 87,-80, 70,-57, 43,-25,  9},
  {  4,-13, 22,-31, 38,-46, 54,-61, 67,-73, 78,-82, 85,-88, 90,-90,      90,-90, 88,-85, 82,-78, 73,-67, 61,-54, 46,-38, 31,-22, 13, -4}
};

// The coefficients of the odd parts. The N-point transform takes row j of
// kMat[(32/N)*j], so its odd row 2m+1 is kMat[(32/N)*(2m+1)], and output k of
// the odd part (k < N/2) uses column k:
//   odd32[m][k] = kMat[2m+1][k], odd16[m][k] = kMat[2(2m+1)][k],
//   odd8[m][k]  = kMat[4(2m+1)][k].
struct OddTables {
  int16_t odd32[16][16];
  int16_t odd16[8][8];
  int16_t odd8[4][4];
};

constexpr OddTables make_odd_tables()
{
  OddTables t{};
  for (int m=0;m<16;m++) for (int k=0;k<16;k++) t.odd32[m][k] = kMat[2*m+1][k];
  for (int m=0;m<8;m++)  for (int k=0;k<8;k++)  t.odd16[m][k] = kMat[2*(2*m+1)][k];
  for (int m=0;m<4;m++)  for (int k=0;k<4;k++)  t.odd8[m][k]  = kMat[4*(2*m+1)][k];
  return t;
}

alignas(16) constexpr OddTables kOdd = make_odd_tables();


// O[k] += v * t[k] for k = 0..7 (lane k of t).
#define MLAL_LANEQ_8(O, v, t)                  \
  (O)[0] = vmlal_laneq_s16((O)[0], v, t, 0);   \
  (O)[1] = vmlal_laneq_s16((O)[1], v, t, 1);   \
  (O)[2] = vmlal_laneq_s16((O)[2], v, t, 2);   \
  (O)[3] = vmlal_laneq_s16((O)[3], v, t, 3);   \
  (O)[4] = vmlal_laneq_s16((O)[4], v, t, 4);   \
  (O)[5] = vmlal_laneq_s16((O)[5], v, t, 5);   \
  (O)[6] = vmlal_laneq_s16((O)[6], v, t, 6);   \
  (O)[7] = vmlal_laneq_s16((O)[7], v, t, 7)

// O[k] += v * t[k] for k = 0..3.
#define MLAL_LANE_4(O, v, t)                   \
  (O)[0] = vmlal_lane_s16((O)[0], v, t, 0);    \
  (O)[1] = vmlal_lane_s16((O)[1], v, t, 1);    \
  (O)[2] = vmlal_lane_s16((O)[2], v, t, 2);    \
  (O)[3] = vmlal_lane_s16((O)[3], v, t, 3)


// Odd part of the N-point transform: adds odd input row 2m+1 (v) to O[0..N/2-1].
template <int N> inline void odd_mac(int32x4_t* O, int16x4_t v, int m);

template <> inline void odd_mac<32>(int32x4_t* O, int16x4_t v, int m)
{
  const int16x8_t t0 = vld1q_s16(kOdd.odd32[m]);
  const int16x8_t t1 = vld1q_s16(kOdd.odd32[m] + 8);
  MLAL_LANEQ_8(O, v, t0);
  MLAL_LANEQ_8(O+8, v, t1);
}

template <> inline void odd_mac<16>(int32x4_t* O, int16x4_t v, int m)
{
  const int16x8_t t = vld1q_s16(kOdd.odd16[m]);
  MLAL_LANEQ_8(O, v, t);
}

template <> inline void odd_mac<8>(int32x4_t* O, int16x4_t v, int m)
{
  const int16x4_t t = vld1_s16(kOdd.odd8[m]);
  MLAL_LANE_4(O, v, t);
}


// The 4-point transform of rows s0..s3 (four lanes each), without rounding.
inline void idct4_core(int16x4_t s0, int16x4_t s1, int16x4_t s2, int16x4_t s3, int32x4_t* out)
{
  int32x4_t e0 = vmull_n_s16(s0, 64);
  int32x4_t e1 = e0;
  e0 = vmlal_n_s16(e0, s2, 64);         // 64*s0 + 64*s2
  e1 = vmlsl_n_s16(e1, s2, 64);         // 64*s0 - 64*s2
  int32x4_t o0 = vmull_n_s16(s1, 83);
  int32x4_t o1 = vmull_n_s16(s1, 36);
  o0 = vmlal_n_s16(o0, s3, 36);         // 83*s1 + 36*s3
  o1 = vmlsl_n_s16(o1, s3, 83);         // 36*s1 - 83*s3

  out[0] = vaddq_s32(e0, o0);
  out[1] = vaddq_s32(e1, o1);
  out[2] = vsubq_s32(e1, o1);
  out[3] = vsubq_s32(e0, o0);
}


// The 4-point inverse DST of rows s0..s3 (8.6.4.2, transMatrix for nTbS=4 and
// trType=1, mat_8_357 in fallback-dct.cc), without rounding.
inline void idst4_core(int16x4_t s0, int16x4_t s1, int16x4_t s2, int16x4_t s3, int32x4_t* out)
{
  int32x4_t o0 = vmull_n_s16(s0, 29);
  int32x4_t o1 = vmull_n_s16(s0, 55);
  int32x4_t o2 = vmull_n_s16(s0, 74);
  int32x4_t o3 = vmull_n_s16(s0, 84);
  o0 = vmlal_n_s16(o0, s1, 74);
  o1 = vmlal_n_s16(o1, s1, 74);
  o3 = vmlsl_n_s16(o3, s1, 74);
  o0 = vmlal_n_s16(o0, s2, 84);
  o1 = vmlsl_n_s16(o1, s2, 29);
  o2 = vmlsl_n_s16(o2, s2, 74);
  o3 = vmlal_n_s16(o3, s2, 55);
  o0 = vmlal_n_s16(o0, s3, 55);
  o1 = vmlsl_n_s16(o1, s3, 84);
  o2 = vmlal_n_s16(o2, s3, 74);
  o3 = vmlsl_n_s16(o3, s3, 29);

  out[0] = o0;
  out[1] = o1;
  out[2] = o2;
  out[3] = o3;
}


// One-dimensional N-point inverse transform of four lines at once, without
// rounding: input row r of the lines is src[r*rs .. r*rs+3]. Rows from 'rows'
// on are zero and not read (in the second pass they hold no data). out[k]
// receives output k.
template <int N> inline void idct_1d(const int16_t* src, ptrdiff_t rs, int rows, int32x4_t* out);

template <> inline void idct_1d<4>(const int16_t* src, ptrdiff_t rs, int rows, int32x4_t* out)
{
  const int16x4_t zero = vdup_n_s16(0);
  const int16x4_t s0 = vld1_s16(src);
  const int16x4_t s1 = rows > 1 ? vld1_s16(src +   rs) : zero;
  const int16x4_t s2 = rows > 2 ? vld1_s16(src + 2*rs) : zero;
  const int16x4_t s3 = rows > 3 ? vld1_s16(src + 3*rs) : zero;
  idct4_core(s0,s1,s2,s3, out);
}

template <int N> inline void idct_1d(const int16_t* src, ptrdiff_t rs, int rows, int32x4_t* out)
{
  // even part: the N/2-point transform of the even rows
  int32x4_t E[N/2];
  idct_1d<N/2>(src, 2*rs, (rows+1)>>1, E);

  // odd part
  int32x4_t O[N/2];
  for (int k=0;k<N/2;k++) {
    O[k] = vdupq_n_s32(0);
  }

  const int nOdd = rows>>1;
  for (int m=0;m<nOdd;m++) {
    odd_mac<N>(O, vld1_s16(src + (2*m+1)*rs), m);
  }

  for (int k=0;k<N/2;k++) {
    out[k]     = vaddq_s32(E[k], O[k]);
    out[N-1-k] = vsubq_s32(E[k], O[k]);
  }
}


inline void transpose4x4(int16x4_t& a0, int16x4_t& a1, int16x4_t& a2, int16x4_t& a3)
{
  const int32x2_t b0 = vreinterpret_s32_s16(vtrn1_s16(a0, a1));  // a0[0] a1[0] a0[2] a1[2]
  const int32x2_t b1 = vreinterpret_s32_s16(vtrn2_s16(a0, a1));  // a0[1] a1[1] a0[3] a1[3]
  const int32x2_t b2 = vreinterpret_s32_s16(vtrn1_s16(a2, a3));
  const int32x2_t b3 = vreinterpret_s32_s16(vtrn2_s16(a2, a3));
  a0 = vreinterpret_s16_s32(vtrn1_s32(b0, b2));
  a1 = vreinterpret_s16_s32(vtrn1_s32(b1, b3));
  a2 = vreinterpret_s16_s32(vtrn2_s32(b0, b2));
  a3 = vreinterpret_s16_s32(vtrn2_s32(b1, b3));
}

inline void transpose4x4(int32x4_t& a0, int32x4_t& a1, int32x4_t& a2, int32x4_t& a3)
{
  const int64x2_t b0 = vreinterpretq_s64_s32(vtrn1q_s32(a0, a1));  // a0[0] a1[0] a0[2] a1[2]
  const int64x2_t b1 = vreinterpretq_s64_s32(vtrn2q_s32(a0, a1));  // a0[1] a1[1] a0[3] a1[3]
  const int64x2_t b2 = vreinterpretq_s64_s32(vtrn1q_s32(a2, a3));
  const int64x2_t b3 = vreinterpretq_s64_s32(vtrn2q_s32(a2, a3));
  a0 = vreinterpretq_s32_s64(vtrn1q_s64(b0, b2));
  a1 = vreinterpretq_s32_s64(vtrn1q_s64(b1, b3));
  a2 = vreinterpretq_s32_s64(vtrn2q_s64(b0, b2));
  a3 = vreinterpretq_s32_s64(vtrn2q_s64(b1, b3));
}


// --- adding the residual to the prediction ---

// dst[0..3] = Clip(dst[0..3] + r)
inline void add4(uint8_t* dst, int32x4_t r, int /* bit_depth */)
{
  uint32_t px;
  memcpy(&px, dst, 4);
  const uint16x8_t p = vmovl_u8(vreinterpret_u8_u32(vdup_n_u32(px)));
  const int32x4_t s = vaddq_s32(vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(p))), r);
  const uint16x4_t c = vqmovun_s32(s);                     // clip to [0,65535]
  const uint8x8_t b = vqmovn_u16(vcombine_u16(c, c));      // clip to [0,255]
  px = vget_lane_u32(vreinterpret_u32_u8(b), 0);
  memcpy(dst, &px, 4);
}

inline void add4(uint16_t* dst, int32x4_t r, int bit_depth)
{
  const int32x4_t s = vaddq_s32(vreinterpretq_s32_u32(vmovl_u16(vld1_u16(dst))), r);
  const uint16x4_t c = vqmovun_s32(s);                     // clip to [0,65535]
  vst1_u16(dst, vmin_u16(c, vdup_n_u16((1<<bit_depth)-1)));
}


// A block whose only nonzero coefficient is the DC one (or none) adds the
// same residual to every pixel: the first pass gives Clip3(-32768,32767,
// (64*dc+64)>>7) in column 0 and zero elsewhere, the second pass multiplies
// that by 64 again. dc_add<N> adds it for N = 8, 16 or 32.
inline int dc_residual(int16_t dc, int bit_depth)
{
  const int postShift = 20-bit_depth;
  int g = (64*dc + 64) >> 7;
  g = g < -32768 ? -32768 : g > 32767 ? 32767 : g;
  return (64*g + (1<<(postShift-1))) >> postShift;
}

template <int N>
void dc_add(uint8_t* dst, ptrdiff_t stride, int r, int /* bit_depth */)
{
  // dst = Clip1_8bit(dst + r), as a saturating add or subtract of |r| (at most 255)
  const bool neg = r < 0;
  const int a = neg ? (-r > 255 ? 255 : -r) : (r > 255 ? 255 : r);

  if (N == 8) {
    const uint8x8_t va = vdup_n_u8(a);
    for (int y=0;y<8;y++) {
      const uint8x8_t p = vld1_u8(dst + y*stride);
      vst1_u8(dst + y*stride, neg ? vqsub_u8(p, va) : vqadd_u8(p, va));
    }
  }
  else {
    const uint8x16_t va = vdupq_n_u8(a);
    for (int y=0;y<N;y++) {
      for (int x=0;x<N;x+=16) {
        const uint8x16_t p = vld1q_u8(dst + y*stride + x);
        vst1q_u8(dst + y*stride + x, neg ? vqsubq_u8(p, va) : vqaddq_u8(p, va));
      }
    }
  }
}

template <int N>
void dc_add(uint16_t* dst, ptrdiff_t stride, int r, int bit_depth)
{
  // dst = Clip_BitDepth(dst + r): a saturating add or subtract of |r| (at most
  // 65535), then the clip to the bit depth
  const bool neg = r < 0;
  const int a = neg ? (-r > 65535 ? 65535 : -r) : (r > 65535 ? 65535 : r);
  const uint16_t maxval = (1<<bit_depth)-1;

  const uint16x8_t va = vdupq_n_u16(a);
  const uint16x8_t vmax = vdupq_n_u16(maxval);
  for (int y=0;y<N;y++) {
    for (int x=0;x<N;x+=8) {
      const uint16x8_t p = vld1q_u16(dst + y*stride + x);
      vst1q_u16(dst + y*stride + x, vminq_u16(neg ? vqsubq_u16(p, va) : vqaddq_u16(p, va), vmax));
    }
  }
}


// The last row and column of the block that hold a nonzero coefficient (-1 if
// there is none). N is 8, 16 or 32.
template <int N>
inline void nonzero_extent(const int16_t* coeffs, int& lastRow, int& lastCol)
{
  int16x8_t colOr[N/8];
  for (int q=0;q<N/8;q++) {
    colOr[q] = vdupq_n_s16(0);
  }

  lastRow = -1;
  for (int r=0;r<N;r++) {
    int16x8_t rowOr = vdupq_n_s16(0);
    for (int q=0;q<N/8;q++) {
      const int16x8_t v = vld1q_s16(coeffs + r*N + 8*q);
      colOr[q] = vorrq_s16(colOr[q], v);
      rowOr = vorrq_s16(rowOr, v);
    }
    if (vmaxvq_u16(vreinterpretq_u16_s16(rowOr))) {
      lastRow = r;
    }
  }

  int16_t cols[N];
  for (int q=0;q<N/8;q++) {
    vst1q_s16(cols + 8*q, colOr[q]);
  }

  lastCol = N-1;
  while (lastCol >= 0 && cols[lastCol] == 0) {
    lastCol--;
  }
}


// First pass: transforms the columns of the coefficient block, four at a time,
// for the four-column groups up to the last nonzero column, reading the rows up
// to the last nonzero one. Stores the result transposed: tmp[c*N+i] is output
// row i of column c.
template <int N>
inline void idct_pass1(const int16_t* coeffs, int rows, int colGroups, int16_t* tmp)
{
  for (int cg=0; cg<colGroups; cg++) {
    int32x4_t out[N];
    idct_1d<N>(coeffs + 4*cg, N, rows, out);

    for (int i=0;i<N;i+=4) {
      // Clip3(-32768,32767, (sum+64)>>7)
      int16x4_t g0 = vqrshrn_n_s32(out[i+0], 7);
      int16x4_t g1 = vqrshrn_n_s32(out[i+1], 7);
      int16x4_t g2 = vqrshrn_n_s32(out[i+2], 7);
      int16x4_t g3 = vqrshrn_n_s32(out[i+3], 7);
      transpose4x4(g0,g1,g2,g3);

      vst1_s16(tmp + (4*cg+0)*N + i, g0);
      vst1_s16(tmp + (4*cg+1)*N + i, g1);
      vst1_s16(tmp + (4*cg+2)*N + i, g2);
      vst1_s16(tmp + (4*cg+3)*N + i, g3);
    }
  }
}


// Second pass: transforms the rows of the first pass's output, four at a time
// (lines of tmp, of which the first 'rows' hold data), rounds by 20-bit_depth
// bits and adds the result to the prediction.
template <int N, class pixel_t>
inline void idct_pass2_add(const int16_t* tmp, int rows, pixel_t* dst, ptrdiff_t stride,
                           int bit_depth)
{
  const int32x4_t shift = vdupq_n_s32(-(20-bit_depth));

  for (int yg=0; yg<N/4; yg++) {
    int32x4_t out[N];
    idct_1d<N>(tmp + 4*yg, N, rows, out);

    pixel_t* d = dst + 4*yg*stride;

    for (int i=0;i<N;i+=4) {
      // (sum + (1<<(postShift-1))) >> postShift
      int32x4_t r0 = vrshlq_s32(out[i+0], shift);
      int32x4_t r1 = vrshlq_s32(out[i+1], shift);
      int32x4_t r2 = vrshlq_s32(out[i+2], shift);
      int32x4_t r3 = vrshlq_s32(out[i+3], shift);
      transpose4x4(r0,r1,r2,r3);

      add4(d +          i, r0, bit_depth);
      add4(d +   stride+i, r1, bit_depth);
      add4(d + 2*stride+i, r2, bit_depth);
      add4(d + 3*stride+i, r3, bit_depth);
    }
  }
}


// The 4x4 inverse DCT (core = idct4_core) or DST (core = idst4_core), added to
// the prediction. The block fits into registers, so it needs no temporary buffer.
template <class pixel_t, void (*core)(int16x4_t, int16x4_t, int16x4_t, int16x4_t, int32x4_t*)>
void transform_4x4_add(pixel_t* dst, ptrdiff_t stride, const int16_t* coeffs, int bit_depth)
{
  int32x4_t out[4];
  core(vld1_s16(coeffs), vld1_s16(coeffs+4), vld1_s16(coeffs+8), vld1_s16(coeffs+12), out);

  int16x4_t g0 = vqrshrn_n_s32(out[0], 7);
  int16x4_t g1 = vqrshrn_n_s32(out[1], 7);
  int16x4_t g2 = vqrshrn_n_s32(out[2], 7);
  int16x4_t g3 = vqrshrn_n_s32(out[3], 7);
  transpose4x4(g0,g1,g2,g3);

  core(g0,g1,g2,g3, out);

  const int32x4_t shift = vdupq_n_s32(-(20-bit_depth));
  int32x4_t r0 = vrshlq_s32(out[0], shift);
  int32x4_t r1 = vrshlq_s32(out[1], shift);
  int32x4_t r2 = vrshlq_s32(out[2], shift);
  int32x4_t r3 = vrshlq_s32(out[3], shift);
  transpose4x4(r0,r1,r2,r3);

  add4(dst,          r0, bit_depth);
  add4(dst+  stride, r1, bit_depth);
  add4(dst+2*stride, r2, bit_depth);
  add4(dst+3*stride, r3, bit_depth);
}


template <int N, class pixel_t>
void idct_add(pixel_t* dst, ptrdiff_t stride, const int16_t* coeffs, int bit_depth)
{
  int lastRow, lastCol;
  nonzero_extent<N>(coeffs, lastRow, lastCol);

  if (lastRow <= 0 && lastCol <= 0) {
    dc_add<N>(dst, stride, dc_residual(coeffs[0], bit_depth), bit_depth);
    return;
  }

  int16_t tmp[N*N];
  idct_pass1<N>(coeffs, lastRow+1, (lastCol>>2)+1, tmp);
  idct_pass2_add<N>(tmp, lastCol+1, dst, stride, bit_depth);
}

} // namespace


void transform_4x4_dst_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride)
{
  transform_4x4_add<uint8_t, idst4_core>(dst, stride, coeffs, 8);
}

void transform_4x4_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride)
{
  transform_4x4_add<uint8_t, idct4_core>(dst, stride, coeffs, 8);
}

void transform_8x8_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride)
{
  idct_add<8>(dst, stride, coeffs, 8);
}

void transform_16x16_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride)
{
  idct_add<16>(dst, stride, coeffs, 8);
}

void transform_32x32_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride)
{
  idct_add<32>(dst, stride, coeffs, 8);
}


void transform_4x4_dst_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth)
{
  transform_4x4_add<uint16_t, idst4_core>(dst, stride, coeffs, bit_depth);
}

void transform_4x4_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth)
{
  transform_4x4_add<uint16_t, idct4_core>(dst, stride, coeffs, bit_depth);
}

void transform_8x8_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth)
{
  idct_add<8>(dst, stride, coeffs, bit_depth);
}

void transform_16x16_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth)
{
  idct_add<16>(dst, stride, coeffs, bit_depth);
}

void transform_32x32_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth)
{
  idct_add<32>(dst, stride, coeffs, bit_depth);
}
