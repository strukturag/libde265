/*
 * H.265 video codec.
 * Copyright (c) 2026 Michael Wallner, SmugMug, Inc.
 *
 * This file is part of libde265.
 *
 * libde265 is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * libde265 is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with libde265.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "tests.h"

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "libde265/fallback-dct.h"

// the NEON kernels are used on little-endian AArch64 only (see arm64/arm64.cc)
#if HAVE_ARM64 && !defined(__AARCH64EB__)
#define TEST_NEON_TRANSFORMS 1
#include "libde265/arm64/transform-neon.h"
#endif

#include <stdio.h>
#include <stdint.h>
#include <sys/time.h>

namespace {

#if TEST_NEON_TRANSFORMS

struct RNG {
  uint32_t s;
  explicit RNG(uint32_t seed) : s(seed ? seed : 1) {}
  uint32_t next() { s ^= s<<13; s ^= s>>17; s ^= s<<5; return s; }
  int range(int lo, int hi) { return lo + (int)(next() % (uint32_t)(hi-lo+1)); }
};

double now_sec() { struct timeval tv; gettimeofday(&tv,0); return tv.tv_sec + tv.tv_usec*1e-6; }

typedef void (*tfunc8)(uint8_t*, const int16_t*, ptrdiff_t);
typedef void (*tfunc16)(uint16_t*, const int16_t*, ptrdiff_t, int);

struct Kern {
  int nT;
  const char* name;
  tfunc8 scalar8, neon8;
  tfunc16 scalar16, neon16;
};

const Kern kerns[] = {
  { 4, "dst 4x4",  transform_4x4_luma_add_8_fallback, transform_4x4_dst_add_8_neon,
                   transform_4x4_luma_add_16_fallback, transform_4x4_dst_add_16_neon },
  { 4, "dct 4x4",  transform_4x4_add_8_fallback,   transform_4x4_add_8_neon,
                   transform_4x4_add_16_fallback,   transform_4x4_add_16_neon },
  { 8, "dct 8x8",  transform_8x8_add_8_fallback,   transform_8x8_add_8_neon,
                   transform_8x8_add_16_fallback,   transform_8x8_add_16_neon },
  {16, "dct 16x16", transform_16x16_add_8_fallback, transform_16x16_add_8_neon,
                    transform_16x16_add_16_fallback, transform_16x16_add_16_neon },
  {32, "dct 32x32", transform_32x32_add_8_fallback, transform_32x32_add_8_neon,
                    transform_32x32_add_16_fallback, transform_32x32_add_16_neon },
};

// Rows of the pixel buffer are wider than the block; the extra pixels must
// stay untouched.
const int GUARD = 8;
const int STRIDE = 32 + 2*GUARD;
const int NSCENARIOS = 7;

// Fill a coefficient block. The NEON kernels skip the rows and columns past
// the last nonzero coefficient and treat DC-only blocks separately, so the
// scenarios cover those shapes as well as dense and full-range blocks, which
// exercise the intermediate int16 saturation.
void fillCoeffs(int16_t* c, int nT, int scenario, RNG& rng) {
  const int N = nT*nT;
  for (int i=0;i<N;i++) c[i]=0;
  switch (scenario) {
  case 0: {                                // sparse, small (typical)
    int nnz = rng.range(1, N/8 + 1);
    for (int k=0;k<nnz;k++) c[rng.range(0,N-1)] = (int16_t)rng.range(-512,512);
    break;
  }
  case 1: {                                // low frequencies only, in a random box
    int rows = rng.range(1,nT), cols = rng.range(1,nT);
    for (int y=0;y<rows;y++)
      for (int x=0;x<cols;x++)
        if (rng.range(0,3)==0) c[y*nT+x] = (int16_t)rng.range(-4096,4096);
    break;
  }
  case 2:                                  // DC only
    c[0] = (int16_t)rng.range(-32768,32767);
    break;
  case 3:                                  // a single coefficient anywhere
    c[rng.range(0,N-1)] = (int16_t)rng.range(-32768,32767);
    break;
  case 4: {                                // first row or first column only
    const int step = rng.range(0,1) ? 1 : nT;
    for (int i=0;i<nT;i++) c[i*step] = (int16_t)rng.range(-2048,2048);
    break;
  }
  case 5:                                  // dense moderate
    for (int i=0;i<N;i++) c[i]=(int16_t)rng.range(-2048,2048);
    break;
  default:                                 // full int16 range (saturation stress)
    for (int i=0;i<N;i++) c[i]=(int16_t)rng.range(-32768,32767);
    break;
  }
}

// Runs the scalar and NEON kernel on identical inputs and compares the whole
// pixel buffer (bit_depth 8: the 8-bit kernels, else the 16-bit ones).
template <class pixel_t>
bool runCase(const Kern& k, int bit_depth, int scenario, RNG& rng, bool quiet) {
  int16_t coeffs[32*32];
  pixel_t ref[(32+2*GUARD)*STRIDE], cand[(32+2*GUARD)*STRIDE];
  const int n = (k.nT+2*GUARD)*STRIDE;

  fillCoeffs(coeffs, k.nT, scenario, rng);

  // pixels within the bit depth, and some above it in the 16-bit kernels,
  // which both clip the same way
  const int maxval = (1<<bit_depth)-1;
  for (int i=0;i<n;i++) {
    int p = rng.range(0,maxval);
    if (sizeof(pixel_t)==2 && rng.range(0,15)==0) p = rng.range(0,65535);
    ref[i] = cand[i] = (pixel_t)p;
  }

  pixel_t* r = ref  + GUARD*STRIDE + GUARD;
  pixel_t* c = cand + GUARD*STRIDE + GUARD;
  if (sizeof(pixel_t)==1) {
    k.scalar8((uint8_t*)r, coeffs, STRIDE);
    k.neon8  ((uint8_t*)c, coeffs, STRIDE);
  }
  else {
    k.scalar16((uint16_t*)r, coeffs, STRIDE, bit_depth);
    k.neon16  ((uint16_t*)c, coeffs, STRIDE, bit_depth);
  }

  for (int i=0;i<n;i++) {
    if (ref[i]!=cand[i]) {
      if (!quiet)
        printf("  MISMATCH %s bit depth %d scen=%d at (x=%d,y=%d): ref=%d neon=%d\n",
               k.name, bit_depth, scenario, i%STRIDE-GUARD, i/STRIDE-GUARD, (int)ref[i], (int)cand[i]);
      return false;
    }
  }
  return true;
}

// ns per call on a dense (scenario 5) or sparse (scenario 0) block
template <class pixel_t>
double timeFunc(const Kern& k, bool neon, int bit_depth, int scenario, RNG& rng) {
  int16_t coeffs[32*32];
  pixel_t dst[32*STRIDE];
  fillCoeffs(coeffs, k.nT, scenario, rng);
  for (int i=0;i<k.nT*STRIDE;i++) dst[i]=(pixel_t)rng.range(0,(1<<bit_depth)-1);

  const int iters = 3200000 / (k.nT*k.nT);
  double t0=0;
  for (int i=-1;i<iters;i++) {             // i == -1: warmup
    if (i==0) t0=now_sec();
    if (sizeof(pixel_t)==1) (neon ? k.neon8  : k.scalar8 )((uint8_t*)dst, coeffs, STRIDE);
    else                    (neon ? k.neon16 : k.scalar16)((uint16_t*)dst, coeffs, STRIDE, bit_depth);
  }
  return (now_sec()-t0)/iters*1e9;
}

#endif // TEST_NEON_TRANSFORMS

} // namespace


class TransformNEONTest : public Test
{
public:
  const char* getName() const { return "transform-neon"; }
  const char* getDescription() const {
    return "compare the NEON inverse transforms against the scalar ones, and benchmark";
  }

  bool work(bool quiet) {
#if TEST_NEON_TRANSFORMS
    RNG rng(0x5EED2026);
    bool ok = true;
    int n = 0;

    const int bitDepths[] = { 8, 9, 10, 12, 14, 16 };

    for (const Kern& k : kerns)
      for (int bd : bitDepths)
        for (int scen=0; scen<NSCENARIOS; scen++)
          for (int rep=0; rep<200; rep++) {
            n++;
            if (bd==8 && !runCase<uint8_t>(k, bd, scen, rng, quiet)) ok=false;
            if (!runCase<uint16_t>(k, bd, scen, rng, quiet)) ok=false;
          }

    if (!quiet) {
      printf("ran %d transform comparison cases: %s\n\n", n, ok?"all passed":"FAILURES");
      printf("inverse-transform timing, ns/call (sparse / dense block):\n");
      for (const Kern& k : kerns) {
        double s8  = timeFunc<uint8_t> (k, false, 8, 0, rng), n8  = timeFunc<uint8_t> (k, true, 8, 0, rng);
        double d8  = timeFunc<uint8_t> (k, false, 8, 5, rng), m8  = timeFunc<uint8_t> (k, true, 8, 5, rng);
        double s10 = timeFunc<uint16_t>(k, false,10, 0, rng), n10 = timeFunc<uint16_t>(k, true,10, 0, rng);
        double d10 = timeFunc<uint16_t>(k, false,10, 5, rng), m10 = timeFunc<uint16_t>(k, true,10, 5, rng);
        printf("  %-9s  8-bit: scalar %8.1f / %8.1f  neon %7.1f / %7.1f   x%.1f / x%.1f\n",
               k.name, s8, d8, n8, m8, s8/n8, d8/m8);
        printf("  %-9s 10-bit: scalar %8.1f / %8.1f  neon %7.1f / %7.1f   x%.1f / x%.1f\n",
               k.name, s10, d10, n10, m10, s10/n10, d10/m10);
      }
    }
    return ok;
#else
    if (!quiet) printf("not a little-endian AArch64 build -- skipping.\n");
    return true;
#endif
  }
} transformNEONTest;
