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

#ifndef NDG_AABB_POLYGONSOUP_H_
#define NDG_AABB_POLYGONSOUP_H_

#include "ndCoreStdafx.h"
#include "ndTypes.h"
#include "ndUtils.h"
#include "ndArray.h"
#include "ndFastRay.h"
#include "ndFastAabb.h"
#include "ndIntersections.h"
#include "ndPolygonSoupDatabase.h"

class ndPolygonSoupBuilder;

// index format: i0, i1, i2, ... , id, normal, e0Normal, e1Normal, e2Normal, ..., faceSize
#define D_CONCAVE_EDGE_MASK			0x80000000
#define D_FACE_CLIP_DIAGONAL_SCALE	ndFloat32 (0.25f)

enum ndIntersectStatus
{
	m_stopSearch,
	m_continueSearh
};

typedef ndIntersectStatus(*ndAaabbIntersectCallback) (
	void* const context, const ndVector* const vertexBuffer, 
	const ndInt32* const indexArray, ndInt32 indexCount, ndFloat32 hitDistance);

typedef ndFloat32(*ndRayIntersectCallback) (
	void* const context, const ndVector* const vertexBuffer,
	const ndInt32* const indexArray, ndInt32 indexCount);

/// Base class for creating a leafless bounding box hierarchy for queering a polygon list index list mesh.
class ndAabbPolygonSoup: public ndPolygonSoupDatabase
{
	public:
	class ndNode
	{
		public:
		enum ndNodeType
		{
			m_binary = 0,
			m_leaf,
		};

		class ndLeafNodePtr
		{
			#define DG_INDEX_COUNT_BITS 6

			public:
			inline ndLeafNodePtr ()
			{
				ndAssert (0);
			}

			inline ndLeafNodePtr (ndUnsigned32 node)
			{
				m_node = node;
				ndAssert (!IsLeaf());
			}

			inline ndUnsigned32 IsLeaf () const 
			{
				return m_node & 0x80000000;
			}

			inline ndUnsigned32 GetCount() const 
			{
				ndAssert (IsLeaf());
				return (m_node & (~0x80000000)) >> (32 - DG_INDEX_COUNT_BITS - 1);
			}

			inline ndUnsigned32 GetIndex() const 
			{
				ndAssert (IsLeaf());
				return m_node & (~(-(1 << (32 - DG_INDEX_COUNT_BITS - 1))));
			}

			inline ndLeafNodePtr (ndUnsigned32 faceIndexCount, ndUnsigned32 faceIndexStart)
			{
				ndAssert (faceIndexCount < (1<<DG_INDEX_COUNT_BITS));
				m_node = 0x80000000 | (faceIndexCount << (32 - DG_INDEX_COUNT_BITS - 1)) | faceIndexStart;
			}

			inline ndNode* GetNode (const void* const root) const
			{
				//return ((ndNode*) root) + m_node;
				void* const nonConstRoot = const_cast<void*>(root);
				return reinterpret_cast<ndNode*>(nonConstRoot) + m_node;
			}

			ndUnsigned32 m_node;
		};

		ndNode ()
			:m_indexBox0(0)
			,m_indexBox1(0)
			,m_leftInfo(0)
			,m_rightInfo(0)
		{
		}

		inline ndFloat32 RayDistance (const ndFastRay& ray, const ndVector* const vertexArray) const
		{
			const ndVector minBox = vertexArray[m_indexBox0];
			const ndVector maxBox = vertexArray[m_indexBox1];
			return ray.BoxIntersect(minBox, maxBox);
		}

		inline ndFloat32 BoxPenetration(const ndFastAabb& obb, const ndVector* const vertexArray) const
		{
			const ndVector& p0 = vertexArray[m_indexBox0];
			const ndVector& p1 = vertexArray[m_indexBox1];
			const ndVector minBox (p0 - obb.m_p1);
			const ndVector maxBox (p1 - obb.m_p0);
			ndAssert(maxBox.m_x >= minBox.m_x);
			ndAssert(maxBox.m_y >= minBox.m_y);
			ndAssert(maxBox.m_z >= minBox.m_z);

			const ndVector mask ((minBox * maxBox) < ndVector::m_zero);
			ndVector dist (maxBox.GetMin (minBox.Abs()) & mask);
			dist = dist.GetMin(dist.ShiftTripleRight());
			dist = dist.GetMin(dist.ShiftTripleRight());

			if (dist.GetScalar() > ndFloat32 (0.0f)) 
			{
				ndVector origin (ndVector::m_half * (p1 + p0));
				ndVector size (ndVector::m_half * (p1 - p0));

				origin = obb.UntransformVector(origin);
				size = obb.m_absDir.RotateVector(size);
				const ndVector q0 (origin - size);
				const ndVector q1 (origin + size);
				const ndVector minBox1 (q0 - obb.m_size);
				const ndVector maxBox1 (q1 + obb.m_size);
				ndAssert(maxBox1.m_x >= minBox1.m_x);
				ndAssert(maxBox1.m_y >= minBox1.m_y);
				ndAssert(maxBox1.m_z >= minBox1.m_z);
				const ndVector mask1 ((minBox1 * maxBox1) < ndVector::m_zero);
				ndVector dist1 (maxBox1.GetMin (minBox1.Abs()) & mask1);
				dist1 = dist1.GetMin(dist1.ShiftTripleRight());
				dist1 = dist1.GetMin(dist1.ShiftTripleRight());
				dist = dist.GetMin(dist1);
			} 
			else 
			{
				const ndVector p1p0((minBox.Abs()).GetMin(maxBox.Abs()).AndNot(mask));
				dist = p1p0.DotProduct(p1p0);
				dist = dist.Sqrt() * ndVector::m_negOne;
			}
			return	dist.GetScalar();
		}

		inline ndFloat32 BoxIntersect (const ndFastRay& ray, const ndFastRay& obbRay, const ndFastAabb& obb, const ndVector* const vertexArray) const
		{
			const ndVector& p0 = vertexArray[m_indexBox0];
			const ndVector& p1 = vertexArray[m_indexBox1];
			const ndVector minBox (p0 - obb.m_p1);
			const ndVector maxBox (p1 - obb.m_p0);
			ndFloat32 dist = ray.BoxIntersect(minBox, maxBox);
			if (dist < ndFloat32 (1.0f)) 
			{
				ndVector origin (ndVector::m_half * (p1 + p0));
				ndVector size (ndVector::m_half * (p1 - p0));

				origin = obb.UntransformVector(origin);
				size = obb.m_absDir.RotateVector(size);
				const ndVector q0 (origin - size);
				const ndVector q1 (origin + size);

				const ndVector minBox1 (q0 - obb.m_size);
				const ndVector maxBox1 (q1 + obb.m_size);
				ndFloat32 dist1 = obbRay.BoxIntersect(minBox1, maxBox1);
				dist = (dist1  > ndFloat32 (1.0f)) ? dist1 : ndMax (dist1, dist);
			}
			return dist;
		}

		ndInt32 m_indexBox0;
		ndInt32 m_indexBox1;
		ndLeafNodePtr m_leftInfo;
		ndLeafNodePtr m_rightInfo;
	};

	class ndNodeBuilder;

	/// get the root node bounding box of the mesh.
	D_CORE_API virtual void GetAABB (ndVector& p0, ndVector& p1) const;

	/// writes the entire database to a binary file named path.
	D_CORE_API virtual void Serialize (const char* const path) const;

	/// Reads a previously saved database binary file named path.
	D_CORE_API virtual void Deserialize (const char* const path);

	D_CORE_API void Serialize(ndArray<ndVector>& points, ndArray<ndInt32>& indices, ndArray<ndNode>& nodes) const;

	/// Get the root node of the hierarchy.
	ndNode* GetRootNode() const;

	/// Returns the back child node of the hierarchy.
	/// Return nullptr if node was a leaf.
	ndNode* GetBackNode(const ndNode* const node) const;

	/// Returns the front child node of the hierarchy.
	/// Return nullptr if node was a leaf.
	ndNode* GetFrontNode(const ndNode* const node) const;

	/// Returns the bounding box of node in point p0 and p1.
	void GetNodeAabb(const ndNode* const node, ndVector& p0, ndVector& p1) const;

	protected:
	D_CORE_API ndAabbPolygonSoup();
	D_CORE_API ndAabbPolygonSoup(const ndArray<ndVector>& points, const ndArray<ndInt32>& indices, const ndArray<ndNode>& nodes);
	D_CORE_API virtual ~ndAabbPolygonSoup() override;

	D_CORE_API void Create(const ndPolygonSoupBuilder& builder);
	D_CORE_API void CalculateAdjacent();
	D_CORE_API virtual ndVector ForAllSectorsSupportVertex(const ndVector& dir) const;
	D_CORE_API virtual void ForAllSectorsRayHit(const ndFastRay& ray, ndFloat32 maxT, ndRayIntersectCallback callback, void* const context) const;
	D_CORE_API virtual void ForAllSectors(const ndFastAabb& obbAabb, const ndVector& boxDistanceTravel, ndFloat32 maxT, ndAaabbIntersectCallback callback, void* const context) const;
	D_CORE_API virtual void ForThisSector(const ndAabbPolygonSoup::ndNode* const node, const ndFastAabb& obbAabb, const ndVector& boxDistanceTravel, ndFloat32 maxT, ndAaabbIntersectCallback callback, void* const context) const;

	D_CORE_API void ApplyScale(const ndVector& scale);

	private:
	ndNodeBuilder* BuildBottomUp(ndNodeBuilder* const array, ndInt32 count) const;
	ndNodeBuilder* BuildTopDown (ndNodeBuilder* const leafArray, ndInt32 firstBox, ndInt32 lastBox, ndNodeBuilder** const allocator) const;
	ndFloat32 CalculateFaceMaxDiagonal (const ndVector* const vertex, ndInt32 indexCount, const ndInt32* const indexArray) const;
	static ndIntersectStatus CalculateAllFaceEdgeNormals(void* const context, const ndVector* const polygon, const ndInt32* const indexArray, ndInt32 indexCount, ndFloat32 hitDistance);
	
	ndNode* m_aabb;
	ndInt32* m_indices;
	ndInt32 m_nodesCount;
	ndInt32 m_indexCount;
	friend class ndContactSolver;
};

/// Get the root node of the hierarchy.
inline ndAabbPolygonSoup::ndNode* ndAabbPolygonSoup::GetRootNode() const
{
	return m_aabb;
}

/// Returns the back child node of the hierarchy.
/// Return nullptr if node was a leaf.
inline ndAabbPolygonSoup::ndNode* ndAabbPolygonSoup::GetBackNode(const ndNode* const node) const
{
	return node->m_leftInfo.IsLeaf() ? nullptr : node->m_leftInfo.GetNode(m_aabb);
}

/// Returns the front child node of the hierarchy.
/// Return nullptr if node was a leaf.
inline ndAabbPolygonSoup::ndNode* ndAabbPolygonSoup::GetFrontNode(const ndNode* const node) const
{
	return node->m_rightInfo.IsLeaf() ? nullptr : node->m_rightInfo.GetNode(m_aabb);
}

/// Returns the bounding box of node in point p0 and p1.
inline void ndAabbPolygonSoup::GetNodeAabb(const ndNode* const node, ndVector& p0, ndVector& p1) const
{
	p0 = m_localVertex[node->m_indexBox0];
	p1 = m_localVertex[node->m_indexBox1];
}

#endif


