/* Included before the Cycles CUDA kernel when parsing it with clang instead
 * of nvcc, for ref-refactor analysis only. */

#pragma once

/* Cycles defines these for nvcc, clang's CUDA headers already have them. */
#define __float_as_int ccl_rr_float_as_int
#define __int_as_float ccl_rr_int_as_float
#define __float_as_uint ccl_rr_float_as_uint
#define __uint_as_float ccl_rr_uint_as_float

/* Surface functions of the CUDA runtime that clang does not provide. */
template<typename T>
__device__ void surf2Dwrite(T data, cudaSurfaceObject_t surface, int x, int y);
template<typename T>
__device__ void surf2Dread(T *data, cudaSurfaceObject_t surface, int x, int y);
