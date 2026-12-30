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

#ifndef ND_VECTOR8_SCALAR_H_
#define ND_VECTOR8_SCALAR_H_

#include "ndVector.h"

#ifdef D_NEWTON_USE_DOUBLE
D_MSV_NEWTON_CLASS_ALIGN_32
class ndVector8
{
	public:
	inline ndVector8()
	{
	}

	inline ndVector8(const ndFloat32 val)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = val;
		}
	}

	inline ndVector8(const ndInt32 val)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_int[i] = ndInt64(val);
		}
	}

	inline ndVector8(const ndVector8& src)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = src.m_float[i];
		}
	}

	inline ndVector8(const ndVector& low, const ndVector& high)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE / 2; ++i)
		{
			m_float[i] = low[i];
			m_float[i + ND_SIMD8_WORK_GROUP_SIZE / 2] = high[i];
		}
	}

	inline ndVector8(const ndVector8* const baseAddr, const ndVector8& index)
	{
		const ndFloat32* const base = (ndFloat32*)baseAddr;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = base[index.m_int[i]];
		}
	}

	inline ndFloat32& operator[] (ndInt32 i)
	{
		ndAssert(i >= 0);
		ndAssert(i < ND_SIMD8_WORK_GROUP_SIZE);
		return m_float[i];
	}

	inline const ndFloat32& operator[] (ndInt32 i) const
	{
		ndAssert(i >= 0);
		ndAssert(i < ND_SIMD8_WORK_GROUP_SIZE);
		return m_float[i];
	}

	inline ndVector8& operator= (const ndVector8& A)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = A.m_float[i];
		}
		return *this;
	}

	inline ndVector8 operator+ (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] + A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 operator- (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] - A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 operator* (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] * A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 MulAdd(const ndVector8& A, const ndVector8& B) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] + B.m_float[i] * A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 MulSub(const ndVector8& A, const ndVector8& B) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] - B.m_float[i] * A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 operator> (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_float[i] > A.m_float[i] ? ndInt64(-1) : ndInt64(0);
		}
		return ret;
	}

	inline ndVector8 operator< (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_float[i] < A.m_float[i] ? ndInt64(-1) : ndInt64(0);
		}
		return ret;
	}

	inline ndVector8 operator| (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_int[i] | A.m_int[i];
		}
		return ret;
	}

	inline ndVector8 operator& (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_int[i] & A.m_int[i];
		}
		return ret;
	}

	inline ndVector8 GetMin(const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = ndMin(m_float[i], A.m_float[i]);
		}
		return ret;
	}

	inline ndVector8 GetMax(const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = ndMax(m_float[i], A.m_float[i]);
		}
		return ret;
	}

	inline ndVector8 Select(const ndVector8& data, const ndVector8& mask) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = (mask.m_int[i] == 0) ? m_float[i] : data.m_float[i];
		}
		return ret;
	}

	inline ndVector GetLow() const
	{
		return m_pair.m_linear;
	}

	inline ndVector GetHigh() const
	{
		return m_pair.m_angular;
	}

	inline ndFloat32 GetMax() const
	{
		ndFloat32 ret = ndFloat32(-1.0e20f);
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret = ndMax(ret, m_float[i]);
		}
		return ret;
	}

	inline ndFloat32 AddHorizontal() const
	{
		ndFloat32 ret = ndFloat32(0.0f);
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret += m_float[i];
		}
		return ret;
	}

	static inline void FlushRegisters()
	{
	}

	static inline void Transpose(
		ndVector8& dst0, ndVector8& dst1, ndVector8& dst2, ndVector8& dst3,
		ndVector8& dst4, ndVector8& dst5, ndVector8& dst6, ndVector8& dst7,
		const ndVector8& src0, const ndVector8& src1, const ndVector8& src2, const ndVector8& src3,
		const ndVector8& src4, const ndVector8& src5, const ndVector8& src6, const ndVector8& src7)
	{
		dst0 = ndVector8(ndBigVector(src0.m_float[0], src1.m_float[0], src2.m_float[0], src3.m_float[0]), ndBigVector(src4.m_float[0], src5.m_float[0], src6.m_float[0], src7.m_float[0]));
		dst1 = ndVector8(ndBigVector(src0.m_float[1], src1.m_float[1], src2.m_float[1], src3.m_float[1]), ndBigVector(src4.m_float[1], src5.m_float[1], src6.m_float[1], src7.m_float[1]));
		dst2 = ndVector8(ndBigVector(src0.m_float[2], src1.m_float[2], src2.m_float[2], src3.m_float[2]), ndBigVector(src4.m_float[2], src5.m_float[2], src6.m_float[2], src7.m_float[2]));
		dst3 = ndVector8(ndBigVector(src0.m_float[3], src1.m_float[3], src2.m_float[3], src3.m_float[3]), ndBigVector(src4.m_float[3], src5.m_float[3], src6.m_float[3], src7.m_float[3]));

		dst4 = ndVector8(ndBigVector(src0.m_float[4], src1.m_float[4], src2.m_float[4], src3.m_float[4]), ndBigVector(src4.m_float[4], src5.m_float[4], src6.m_float[4], src7.m_float[4]));
		dst5 = ndVector8(ndBigVector(src0.m_float[5], src1.m_float[5], src2.m_float[5], src3.m_float[5]), ndBigVector(src4.m_float[5], src5.m_float[5], src6.m_float[5], src7.m_float[5]));
		dst6 = ndVector8(ndBigVector(src0.m_float[6], src1.m_float[6], src2.m_float[6], src3.m_float[6]), ndBigVector(src4.m_float[6], src5.m_float[6], src6.m_float[6], src7.m_float[6]));
		dst7 = ndVector8(ndBigVector(src0.m_float[7], src1.m_float[7], src2.m_float[7], src3.m_float[7]), ndBigVector(src4.m_float[7], src5.m_float[7], src6.m_float[7], src7.m_float[7]));
	}

	struct pair
	{
		ndBigVector m_linear;
		ndBigVector m_angular;
	};

	union
	{
		ndFloat64 m_float[ND_SIMD8_WORK_GROUP_SIZE];
		ndInt64 m_int[ND_SIMD8_WORK_GROUP_SIZE];
		pair m_pair;
	};

	D_CORE_API static ndVector8 m_one;
	D_CORE_API static ndVector8 m_zero;
	D_CORE_API static ndVector8 m_mask;
	D_CORE_API static ndVector8 m_ordinals;
} D_GCC_NEWTON_CLASS_ALIGN_32;

#else
D_MSV_NEWTON_CLASS_ALIGN_32
class ndVector8
{
	public:
	inline ndVector8()
	{
	}

	inline ndVector8(const ndFloat32 val)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = val;
		}
	}

	inline ndVector8(const ndInt32 val)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_int[i] = val;
		}
	}

	inline ndVector8(const ndVector8& src)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = src.m_float[i];
		}
	}

	inline ndVector8(const ndVector& low, const ndVector& high)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE/2; ++i)
		{
			m_float[i] = low[i];
			m_float[i + ND_SIMD8_WORK_GROUP_SIZE / 2] = high[i];
		}
	}

	inline ndVector8(const ndVector8* const baseAddr, const ndVector8& index)
	{
		//const ndFloat32* const base = (ndFloat32*)baseAddr;
		const ndFloat32* const base = static_cast<const ndFloat32*>(&baseAddr->m_float[0]);
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = base[index.m_int[i]];
		}
	}

	inline ndFloat32& operator[] (ndInt32 i)
	{
		ndAssert(i >= 0);
		ndAssert(i < ND_SIMD8_WORK_GROUP_SIZE);
		return m_float[i];
	}

	inline const ndFloat32& operator[] (ndInt32 i) const
	{
		ndAssert(i >= 0);
		ndAssert(i < ND_SIMD8_WORK_GROUP_SIZE);
		return m_float[i];
	}

	inline ndVector8& operator= (const ndVector8& A)
	{
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			m_float[i] = A.m_float[i];
		}
		return *this;
	}

	inline ndVector8 operator+ (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] + A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 operator- (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] - A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 operator* (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] * A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 MulAdd(const ndVector8& A, const ndVector8& B) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] + B.m_float[i] * A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 MulSub(const ndVector8& A, const ndVector8& B) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = m_float[i] - B.m_float[i] * A.m_float[i];
		}
		return ret;
	}

	inline ndVector8 operator> (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_float[i] > A.m_float[i] ? -1 : 0;
		}
		return ret;
	}

	inline ndVector8 operator< (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_float[i] < A.m_float[i] ? -1 : 0;
		}
		return ret;
	}

	inline ndVector8 operator| (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_int[i] | A.m_int[i];
		}
		return ret;
	}

	inline ndVector8 operator& (const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_int[i] = m_int[i] & A.m_int[i];
		}
		return ret;
	}

	inline ndVector8 GetMin(const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = ndMin(m_float[i], A.m_float[i]);
		}
		return ret;
	}

	inline ndVector8 GetMax(const ndVector8& A) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = ndMax(m_float[i], A.m_float[i]);
		}
		return ret;
	}

	inline ndVector8 Select(const ndVector8& data, const ndVector8& mask) const
	{
		ndVector8 ret;
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret.m_float[i] = (mask.m_int[i] == 0) ? m_float[i] : data.m_float[i];
		}
		return ret;
	}

	inline ndVector GetLow() const
	{
		return m_pair.m_linear;
	}

	inline ndVector GetHigh() const
	{
		return m_pair.m_angular;
	}

	inline ndFloat32 GetMax() const
	{
		ndFloat32 ret = ndFloat32(-1.0e20f);
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret  = ndMax(ret, m_float[i]);
		}
		return ret;
	}

	inline ndFloat32 AddHorizontal() const
	{
		ndFloat32 ret = ndFloat32(0.0f);
		for (ndInt32 i = 0; i < ND_SIMD8_WORK_GROUP_SIZE; ++i)
		{
			ret += m_float[i];
		}
		return ret;
	}

	static inline void FlushRegisters()
	{
	}

	static inline void Transpose(
		ndVector8& dst0, ndVector8& dst1, ndVector8& dst2, ndVector8& dst3,
		ndVector8& dst4, ndVector8& dst5, ndVector8& dst6, ndVector8& dst7,
		const ndVector8& src0, const ndVector8& src1, const ndVector8& src2, const ndVector8& src3,
		const ndVector8& src4, const ndVector8& src5, const ndVector8& src6, const ndVector8& src7)
	{
#if defined(__clang__) && !defined(D_NEWTON_USE_DOUBLE)

		// using clang intriscis instead of visual studio's
		// I hate to do this, but it seems clang is incapable to vectorize
		// code wich requireds permute of swizeling intructions

		typedef ndReal v8sf __attribute__((ext_vector_type(8), aligned(4)));

		// 1. 8 contiguous 256-bit loads (vmovups)
		const v8sf r0(reinterpret_cast<const v8sf&>(src0));
		const v8sf r1(reinterpret_cast<const v8sf&>(src1));
		const v8sf r2(reinterpret_cast<const v8sf&>(src2));
		const v8sf r3(reinterpret_cast<const v8sf&>(src3));
		const v8sf r4(reinterpret_cast<const v8sf&>(src4));
		const v8sf r5(reinterpret_cast<const v8sf&>(src5));
		const v8sf r6(reinterpret_cast<const v8sf&>(src6));
		const v8sf r7(reinterpret_cast<const v8sf&>(src7));

		// 2. Stage 1: Interleave pairs (vunpcklps / vunpckhps)
		const v8sf t0 (__builtin_shufflevector(r0, r1, 0, 8, 1, 9, 4, 12, 5, 13));
		const v8sf t1 (__builtin_shufflevector(r0, r1, 2, 10, 3, 11, 6, 14, 7, 15));
		const v8sf t2 (__builtin_shufflevector(r2, r3, 0, 8, 1, 9, 4, 12, 5, 13));
		const v8sf t3 (__builtin_shufflevector(r2, r3, 2, 10, 3, 11, 6, 14, 7, 15));
		const v8sf t4 (__builtin_shufflevector(r4, r5, 0, 8, 1, 9, 4, 12, 5, 13));
		const v8sf t5 (__builtin_shufflevector(r4, r5, 2, 10, 3, 11, 6, 14, 7, 15));
		const v8sf t6 (__builtin_shufflevector(r6, r7, 0, 8, 1, 9, 4, 12, 5, 13));
		const v8sf t7 (__builtin_shufflevector(r6, r7, 2, 10, 3, 11, 6, 14, 7, 15));

		// 3. Stage 2: Shuffle 64-bit chunks within 128-bit lanes (vshufps)
		const v8sf s0 (__builtin_shufflevector(t0, t2, 0, 1, 8, 9, 4, 5, 12, 13));
		const v8sf s1 (__builtin_shufflevector(t0, t2, 2, 3, 10, 11, 6, 7, 14, 15));
		const v8sf s2 (__builtin_shufflevector(t1, t3, 0, 1, 8, 9, 4, 5, 12, 13));
		const v8sf s3 (__builtin_shufflevector(t1, t3, 2, 3, 10, 11, 6, 7, 14, 15));
		const v8sf s4 (__builtin_shufflevector(t4, t6, 0, 1, 8, 9, 4, 5, 12, 13));
		const v8sf s5 (__builtin_shufflevector(t4, t6, 2, 3, 10, 11, 6, 7, 14, 15));
		const v8sf s6 (__builtin_shufflevector(t5, t7, 0, 1, 8, 9, 4, 5, 12, 13));
		const v8sf s7 (__builtin_shufflevector(t5, t7, 2, 3, 10, 11, 6, 7, 14, 15));

		reinterpret_cast<v8sf&>(dst0) = __builtin_shufflevector(s0, s4, 0, 1, 2, 3, 8, 9, 10, 11);
		reinterpret_cast<v8sf&>(dst1) = __builtin_shufflevector(s1, s5, 0, 1, 2, 3, 8, 9, 10, 11);
		reinterpret_cast<v8sf&>(dst2) = __builtin_shufflevector(s2, s6, 0, 1, 2, 3, 8, 9, 10, 11);
		reinterpret_cast<v8sf&>(dst3) = __builtin_shufflevector(s3, s7, 0, 1, 2, 3, 8, 9, 10, 11);
		reinterpret_cast<v8sf&>(dst4) = __builtin_shufflevector(s0, s4, 4, 5, 6, 7, 12, 13, 14, 15);
		reinterpret_cast<v8sf&>(dst5) = __builtin_shufflevector(s1, s5, 4, 5, 6, 7, 12, 13, 14, 15);
		reinterpret_cast<v8sf&>(dst6) = __builtin_shufflevector(s2, s6, 4, 5, 6, 7, 12, 13, 14, 15);
		reinterpret_cast<v8sf&>(dst7) = __builtin_shufflevector(s3, s7, 4, 5, 6, 7, 12, 13, 14, 15);

#else

		dst0 = ndVector8(ndVector(src0.m_float[0], src1.m_float[0], src2.m_float[0], src3.m_float[0]), ndVector(src4.m_float[0], src5.m_float[0], src6.m_float[0], src7.m_float[0]));
		dst1 = ndVector8(ndVector(src0.m_float[1], src1.m_float[1], src2.m_float[1], src3.m_float[1]), ndVector(src4.m_float[1], src5.m_float[1], src6.m_float[1], src7.m_float[1]));
		dst2 = ndVector8(ndVector(src0.m_float[2], src1.m_float[2], src2.m_float[2], src3.m_float[2]), ndVector(src4.m_float[2], src5.m_float[2], src6.m_float[2], src7.m_float[2]));
		dst3 = ndVector8(ndVector(src0.m_float[3], src1.m_float[3], src2.m_float[3], src3.m_float[3]), ndVector(src4.m_float[3], src5.m_float[3], src6.m_float[3], src7.m_float[3]));

		dst4 = ndVector8(ndVector(src0.m_float[4], src1.m_float[4], src2.m_float[4], src3.m_float[4]), ndVector(src4.m_float[4], src5.m_float[4], src6.m_float[4], src7.m_float[4]));
		dst5 = ndVector8(ndVector(src0.m_float[5], src1.m_float[5], src2.m_float[5], src3.m_float[5]), ndVector(src4.m_float[5], src5.m_float[5], src6.m_float[5], src7.m_float[5]));
		dst6 = ndVector8(ndVector(src0.m_float[6], src1.m_float[6], src2.m_float[6], src3.m_float[6]), ndVector(src4.m_float[6], src5.m_float[6], src6.m_float[6], src7.m_float[6]));
		dst7 = ndVector8(ndVector(src0.m_float[7], src1.m_float[7], src2.m_float[7], src3.m_float[7]), ndVector(src4.m_float[7], src5.m_float[7], src6.m_float[7], src7.m_float[7]));
#endif
	}

	struct pair
	{
		ndVector m_linear;
		ndVector m_angular;
	};

	union
	{
		ndFloat32 m_float[ND_SIMD8_WORK_GROUP_SIZE];
		ndInt32 m_int[ND_SIMD8_WORK_GROUP_SIZE];
		pair m_pair;
	};

	D_CORE_API static ndVector8 m_one;
	D_CORE_API static ndVector8 m_zero;
	D_CORE_API static ndVector8 m_mask;
	D_CORE_API static ndVector8 m_ordinals;
} D_GCC_NEWTON_CLASS_ALIGN_32;
#endif

#endif

