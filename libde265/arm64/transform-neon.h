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

#ifndef DE265_ARM64_TRANSFORM_NEON_H
#define DE265_ARM64_TRANSFORM_NEON_H

#include <stddef.h>
#include <stdint.h>

// inverse DST (4x4 intra luma) and add to the prediction
void transform_4x4_dst_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride);
void transform_4x4_dst_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth);

// inverse DCT and add to the prediction, 8-bit pixels
void transform_4x4_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride);
void transform_8x8_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride);
void transform_16x16_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride);
void transform_32x32_add_8_neon(uint8_t *dst, const int16_t *coeffs, ptrdiff_t stride);

// inverse DCT and add to the prediction, 9-16-bit pixels
void transform_4x4_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth);
void transform_8x8_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth);
void transform_16x16_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth);
void transform_32x32_add_16_neon(uint16_t *dst, const int16_t *coeffs, ptrdiff_t stride, int bit_depth);

#endif
