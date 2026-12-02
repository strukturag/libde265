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

#include "arm64/arm64.h"
#include "arm64/transform-neon.h"


void init_acceleration_functions_arm64(struct acceleration_functions* accel)
{
#if !defined(__AARCH64EB__)
  // (not verified on big-endian: the transforms reinterpret vectors between
  // lane widths and move four 8-bit pixels as one 32-bit word)
  accel->transform_4x4_dst_add_8  = transform_4x4_dst_add_8_neon;
  accel->transform_4x4_dst_add_16 = transform_4x4_dst_add_16_neon;

  accel->transform_add_8[0] = transform_4x4_add_8_neon;
  accel->transform_add_8[1] = transform_8x8_add_8_neon;
  accel->transform_add_8[2] = transform_16x16_add_8_neon;
  accel->transform_add_8[3] = transform_32x32_add_8_neon;

  accel->transform_add_16[0] = transform_4x4_add_16_neon;
  accel->transform_add_16[1] = transform_8x8_add_16_neon;
  accel->transform_add_16[2] = transform_16x16_add_16_neon;
  accel->transform_add_16[3] = transform_32x32_add_16_neon;
#endif
}
