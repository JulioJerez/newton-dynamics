/* Copyright (c) <2003-2022> <Julio Jerez, Newton Game Dynamics>
* 
* This software is provided 'as-is', without any express or implied
* warranty. In no event will the authors be held liable for any damages
* arising from the use of this software.
* 
* Permission is granted to anyone to use this software for any purpose,
* including commercial applications, and to alter it and redistribute it
* freely, subject to the following restrictions:
* 
* 1. The origin of this software must not be misrepresented; you must not
* claim that you wrote the original software. If you use this software
* in a product, an acknowledgment in the product documentation would be
* appreciated but is not required.
* 
* 2. Altered source versions must be plainly marked as such, and must not be
* misrepresented as being the original software.
* 
* 3. This notice may not be removed or altered from any source distribution.
*/

#include "ndCoreStdafx.h"
#include "ndTypes.h"
#include "ndVector.h"
#include "ndMatrix.h"
#include "ndVector8.h"
#include "ndVector16.h"
#include "ndSpatialVector.h"
#include "ndSpatialMatrix.h"

#if defined(__clang__)
	#pragma clang diagnostic push
	#pragma clang diagnostic ignored "-Wglobal-constructors"
#endif

#ifndef D_NEWTON_USE_DOUBLE

	ndVector ndVector::m_xMask(ndInt32(-1), ndInt32(0), ndInt32(0), ndInt32(0));
	ndVector ndVector::m_yMask(ndInt32(0), ndInt32(-1), ndInt32(0), ndInt32(0));
	ndVector ndVector::m_zMask(ndInt32(0), ndInt32(0), ndInt32(-1), ndInt32(0));
	ndVector ndVector::m_wMask(ndInt32(0), ndInt32(0), ndInt32(0), ndInt32(-1));
	ndVector ndVector::m_xyzwMask(ndInt32(-1), ndInt32(-1), ndInt32(-1), ndInt32(-1));
	ndVector ndVector::m_triplexMask(ndInt32(-1), ndInt32(-1), ndInt32(-1), ndInt32(0));
	ndVector ndVector::m_signMask(ndVector(ndInt32(-1), ndInt32(-1), ndInt32(-1), ndInt32(-1)).ShiftRightLogical(1));

	ndVector ndVector::m_zero(ndFloat32(0.0f));
	ndVector ndVector::m_one(ndFloat32(1.0f));
	ndVector ndVector::m_two(ndFloat32(2.0f));
	ndVector ndVector::m_half(ndFloat32(0.5f));
	ndVector ndVector::m_three(ndFloat32(3.0f));
	ndVector ndVector::m_negOne(ndFloat32(-1.0f));
	ndVector ndVector::m_epsilon(ndFloat32(1.0e-20f));
	ndVector ndVector::m_wOne(ndFloat32(0.0f), ndFloat32(0.0f), ndFloat32(0.0f), ndFloat32(1.0f));
#endif

ndBigVector ndBigVector::m_zero (ndFloat64 (0.0f));
ndBigVector ndBigVector::m_one (ndFloat64 (1.0f));
ndBigVector ndBigVector::m_two (ndFloat64 (2.0f));
ndBigVector ndBigVector::m_half (ndFloat64(0.5f));
ndBigVector ndBigVector::m_three (ndFloat64(3.0f));
ndBigVector ndBigVector::m_negOne (ndFloat64(-1.0f));
ndBigVector ndBigVector::m_epsilon(ndFloat64(1.0e-20f));
ndBigVector ndBigVector::m_wOne (ndFloat64(0.0f), ndFloat64(0.0f), ndFloat64(0.0f), ndFloat64(1.0f));
ndBigVector ndBigVector::m_triplexMask (ndInt32 (-1), ndInt32 (-1),	ndInt32 (-1), ndInt32 (0));
ndBigVector ndBigVector::m_signMask (ndBigVector(ndInt32 (-1), ndInt32 (-1), ndInt32 (-1), ndInt32 (-1)).ShiftRightLogical(1));

ndBigVector ndBigVector::m_xMask (ndInt32 (-1), ndInt32 ( 0),	ndInt32 ( 0), ndInt32 ( 0));
ndBigVector ndBigVector::m_yMask (ndInt32 ( 0), ndInt32 (-1),	ndInt32 ( 0), ndInt32 ( 0));
ndBigVector ndBigVector::m_zMask (ndInt32 ( 0), ndInt32 ( 0),	ndInt32 (-1), ndInt32 ( 0));
ndBigVector ndBigVector::m_wMask (ndInt32 ( 0), ndInt32 ( 0),	ndInt32 ( 0), ndInt32 (-1));
ndBigVector ndBigVector::m_xyzwMask (ndInt32(-1), ndInt32(-1), ndInt32(-1), ndInt32(-1));

ndVector8 ndVector8::m_mask(-1);
ndVector8 ndVector8::m_one(ndFloat32(1.0f));
ndVector8 ndVector8::m_zero(ndFloat32(0.0f));
ndVector8 ndVector8::m_ordinals(ndVector(0, 1, 2, 3), ndVector(4, 5, 6, 7));

ndVector16 ndVector16::m_mask(-1);
ndVector16 ndVector16::m_one(ndFloat32(1.0f));
ndVector16 ndVector16::m_zero(ndFloat32(0.0f));
ndVector16 ndVector16::m_ordinals(ndVector(0, 1, 2, 3), ndVector(4, 5, 6, 7), ndVector(8, 9, 10, 11), ndVector(12, 13, 14, 15));

#if defined(__clang__)
	[[clang::no_destroy]] 
#endif
ndSpatialVector ndSpatialVector::m_zero(0.0);

#if defined(__clang__)
	[[clang::no_destroy]] 
#endif
ndSpatialMatrix ndSpatialMatrix::m_zero(0.0);

#if defined(__clang__)
	#pragma clang diagnostic pop
#endif


//void ndVector8::Transpose(
//	ndVector8& dst0, ndVector8& dst1, ndVector8& dst2, ndVector8& dst3,
//	ndVector8& dst4, ndVector8& dst5, ndVector8& dst6, ndVector8& dst7,
//	const ndVector8& src0, const ndVector8& src1, const ndVector8& src2, const ndVector8& src3,
//	const ndVector8& src4, const ndVector8& src5, const ndVector8& src6, const ndVector8& src7)
//{
//#if defined(__clang__) && !defined(D_NEWTON_USE_DOUBLE)
//
//	// using clang intriscis instead of visual studio's
//	// I hate to do this, but it seems clang is incapable to vectorize
//	// code wich requireds permute of swizeling intructions
//	
//	typedef ndReal v8sf __attribute__((ext_vector_type(8), aligned(4)));
//
//	// 1. 8 contiguous 256-bit loads (vmovups)
//	const v8sf r0(reinterpret_cast<const v8sf&>(src0));
//	const v8sf r1(reinterpret_cast<const v8sf&>(src1));
//	const v8sf r2(reinterpret_cast<const v8sf&>(src2));
//	const v8sf r3(reinterpret_cast<const v8sf&>(src3));
//	const v8sf r4(reinterpret_cast<const v8sf&>(src4));
//	const v8sf r5(reinterpret_cast<const v8sf&>(src5));
//	const v8sf r6(reinterpret_cast<const v8sf&>(src6));
//	const v8sf r7(reinterpret_cast<const v8sf&>(src7));
//
//	// 2. Stage 1: Interleave pairs (vunpcklps / vunpckhps)
//	v8sf t0 = __builtin_shufflevector(r0, r1, 0, 8, 1, 9, 4, 12, 5, 13);
//	v8sf t1 = __builtin_shufflevector(r0, r1, 2, 10, 3, 11, 6, 14, 7, 15);
//	v8sf t2 = __builtin_shufflevector(r2, r3, 0, 8, 1, 9, 4, 12, 5, 13);
//	v8sf t3 = __builtin_shufflevector(r2, r3, 2, 10, 3, 11, 6, 14, 7, 15);
//	v8sf t4 = __builtin_shufflevector(r4, r5, 0, 8, 1, 9, 4, 12, 5, 13);
//	v8sf t5 = __builtin_shufflevector(r4, r5, 2, 10, 3, 11, 6, 14, 7, 15);
//	v8sf t6 = __builtin_shufflevector(r6, r7, 0, 8, 1, 9, 4, 12, 5, 13);
//	v8sf t7 = __builtin_shufflevector(r6, r7, 2, 10, 3, 11, 6, 14, 7, 15);
//
//	// 3. Stage 2: Shuffle 64-bit chunks within 128-bit lanes (vshufps)
//	v8sf s0 = __builtin_shufflevector(t0, t2, 0, 1, 8, 9, 4, 5, 12, 13);
//	v8sf s1 = __builtin_shufflevector(t0, t2, 2, 3, 10, 11, 6, 7, 14, 15);
//	v8sf s2 = __builtin_shufflevector(t1, t3, 0, 1, 8, 9, 4, 5, 12, 13);
//	v8sf s3 = __builtin_shufflevector(t1, t3, 2, 3, 10, 11, 6, 7, 14, 15);
//	v8sf s4 = __builtin_shufflevector(t4, t6, 0, 1, 8, 9, 4, 5, 12, 13);
//	v8sf s5 = __builtin_shufflevector(t4, t6, 2, 3, 10, 11, 6, 7, 14, 15);
//	v8sf s6 = __builtin_shufflevector(t5, t7, 0, 1, 8, 9, 4, 5, 12, 13);
//	v8sf s7 = __builtin_shufflevector(t5, t7, 2, 3, 10, 11, 6, 7, 14, 15);
//
//	reinterpret_cast<v8sf&>(dst0) = __builtin_shufflevector(s0, s4, 0, 1, 2, 3, 8, 9, 10, 11);
//	reinterpret_cast<v8sf&>(dst1) = __builtin_shufflevector(s1, s5, 0, 1, 2, 3, 8, 9, 10, 11);
//	reinterpret_cast<v8sf&>(dst2) = __builtin_shufflevector(s2, s6, 0, 1, 2, 3, 8, 9, 10, 11);
//	reinterpret_cast<v8sf&>(dst3) = __builtin_shufflevector(s3, s7, 0, 1, 2, 3, 8, 9, 10, 11);
//	reinterpret_cast<v8sf&>(dst4) = __builtin_shufflevector(s0, s4, 4, 5, 6, 7, 12, 13, 14, 15);
//	reinterpret_cast<v8sf&>(dst5) = __builtin_shufflevector(s1, s5, 4, 5, 6, 7, 12, 13, 14, 15);
//	reinterpret_cast<v8sf&>(dst6) = __builtin_shufflevector(s2, s6, 4, 5, 6, 7, 12, 13, 14, 15);
//	reinterpret_cast<v8sf&>(dst7) = __builtin_shufflevector(s3, s7, 4, 5, 6, 7, 12, 13, 14, 15);
//
//#else
//
//	dst0 = ndVector8(ndVector(src0.m_float[0], src1.m_float[0], src2.m_float[0], src3.m_float[0]), ndVector(src4.m_float[0], src5.m_float[0], src6.m_float[0], src7.m_float[0]));
//	dst1 = ndVector8(ndVector(src0.m_float[1], src1.m_float[1], src2.m_float[1], src3.m_float[1]), ndVector(src4.m_float[1], src5.m_float[1], src6.m_float[1], src7.m_float[1]));
//	dst2 = ndVector8(ndVector(src0.m_float[2], src1.m_float[2], src2.m_float[2], src3.m_float[2]), ndVector(src4.m_float[2], src5.m_float[2], src6.m_float[2], src7.m_float[2]));
//	dst3 = ndVector8(ndVector(src0.m_float[3], src1.m_float[3], src2.m_float[3], src3.m_float[3]), ndVector(src4.m_float[3], src5.m_float[3], src6.m_float[3], src7.m_float[3]));
//	
//	dst4 = ndVector8(ndVector(src0.m_float[4], src1.m_float[4], src2.m_float[4], src3.m_float[4]), ndVector(src4.m_float[4], src5.m_float[4], src6.m_float[4], src7.m_float[4]));
//	dst5 = ndVector8(ndVector(src0.m_float[5], src1.m_float[5], src2.m_float[5], src3.m_float[5]), ndVector(src4.m_float[5], src5.m_float[5], src6.m_float[5], src7.m_float[5]));
//	dst6 = ndVector8(ndVector(src0.m_float[6], src1.m_float[6], src2.m_float[6], src3.m_float[6]), ndVector(src4.m_float[6], src5.m_float[6], src6.m_float[6], src7.m_float[6]));
//	dst7 = ndVector8(ndVector(src0.m_float[7], src1.m_float[7], src2.m_float[7], src3.m_float[7]), ndVector(src4.m_float[7], src5.m_float[7], src6.m_float[7], src7.m_float[7]));
//#endif
//}

