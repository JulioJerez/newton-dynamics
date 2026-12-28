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
#include "ndCollisionStdafx.h"
#include "ndContact.h"
#include "ndBodyKinematic.h"
#include "ndShapeInstance.h"
#include "ndPolygonMeshDesc.h"
#include "ndShapeStatic_bvh.h"
#include "ndMeshBaseComponents.h"

class ndCollisionBvhShowPolyContext
{
	public:
	ndMatrix m_matrix;
	void* m_userData;
	ndShapeDebugNotify* m_callback;
};

D_MSV_NEWTON_CLASS_ALIGN_32 
class ndBvhRay: public ndFastRay 
{
	public:
	ndBvhRay(const ndVector& l0, const ndVector& l1)
		:ndFastRay (l0, l1)
	{
	}

	ndMatrix m_matrix;
	ndVector m_normal;
	ndUnsigned32 m_id;
	ndFloat32 m_t;
	ndRayCastNotify* m_callback;
	const ndBodyKinematic* m_myBody;
	const ndShapeStatic_bvh* m_me;
} D_GCC_NEWTON_CLASS_ALIGN_32;

ndShapeStatic_bvh::ndShapeStatic_bvh()
	:ndShapeStaticMesh(m_boundingBoxHierachy)
	,ndAabbPolygonSoup()
	,m_trianglesCount(0)
{
}

ndShapeStatic_bvh::ndShapeStatic_bvh(const ndPolygonSoupBuilder& builder)
	:ndShapeStaticMesh(m_boundingBoxHierachy)
	,ndAabbPolygonSoup()
	,m_trianglesCount(0)
{
	Create(builder);
	CalculateAdjacent();

	ndVector p0;
	ndVector p1;
	GetAABB(p0, p1);
	m_boxSize = (p1 - p0) * ndVector::m_half;
	m_boxOrigin = (p1 + p0) * ndVector::m_half;

	ndMeshVertexListIndexList data;
	data.m_indexList = nullptr;
	data.m_userDataList = nullptr;
	data.m_maxIndexCount = 1000000000;
	data.m_triangleCount = 0;
	ndVector zero(ndVector::m_zero);
	ndFastAabb box(ndGetIdentityMatrix(), ndVector(ndFloat32(1.0e15f)));
	ForAllSectors(box, zero, ndFloat32(1.0f), GetTriangleCount, &data);
	m_trianglesCount = data.m_triangleCount;
}

ndShapeStatic_bvh::ndShapeStatic_bvh(const ndArray<ndVector>& points, const ndArray<ndInt32>& indices, const ndArray<ndNode>& nodes)
	:ndShapeStaticMesh(m_boundingBoxHierachy)
	,ndAabbPolygonSoup(points, indices, nodes)
	,m_trianglesCount(0)
{
	ndVector p0;
	ndVector p1;
	GetAABB(p0, p1);
	m_boxSize = (p1 - p0) * ndVector::m_half;
	m_boxOrigin = (p1 + p0) * ndVector::m_half;

	ndMeshVertexListIndexList data;
	data.m_indexList = nullptr;
	data.m_userDataList = nullptr;
	data.m_maxIndexCount = 1000000000;
	data.m_triangleCount = 0;
	ndVector zero(ndVector::m_zero);
	ndFastAabb box(ndGetIdentityMatrix(), ndVector(ndFloat32(1.0e15f)));
	ForAllSectors(box, zero, ndFloat32(1.0f), GetTriangleCount, &data);
	m_trianglesCount = data.m_triangleCount;
}

ndShapeStatic_bvh::~ndShapeStatic_bvh(void)
{
}

void* ndShapeStatic_bvh::operator new (size_t size)
{
	return ndShapeStaticMesh::operator new (size);
}

void ndShapeStatic_bvh::operator delete (void* ptr)
{
	ndShapeStaticMesh::operator delete(ptr);
}

ndIntersectStatus ndShapeStatic_bvh::GetTriangleCount(void* const context, const ndVector* const, const ndInt32* const, ndInt32 indexCount, ndFloat32)
{
	ndMeshVertexListIndexList& data = *reinterpret_cast<ndMeshVertexListIndexList*>(context);

	if ((data.m_triangleCount + indexCount - 2) * 3 > data.m_maxIndexCount) 
	{
		return m_stopSearch;
	}

	data.m_triangleCount += (indexCount - 2);
	ndAssert((data.m_triangleCount * 3) <= data.m_maxIndexCount);
	return m_continueSearh;
}

ndShapeInfo ndShapeStatic_bvh::GetShapeInfo() const
{
	ndShapeInfo info(ndShapeStaticMesh::GetShapeInfo());

	info.m_bvh.m_vertexCount = GetVertexCount();
	info.m_bvh.m_indexCount = m_trianglesCount * 3;
	return info;
}

ndIntersectStatus ndShapeStatic_bvh::ShowDebugPolygon(void* const context, const ndVector* const vextexBuffer, const ndInt32* const indexArray, ndInt32 indexCount, ndFloat32)
{
	ndVector poly[128];
	ndShapeDebugNotify::ndEdgeType edgeType[128];

	ndCollisionBvhShowPolyContext& data = *reinterpret_cast<ndCollisionBvhShowPolyContext*>(context);
	for (ndInt32 i = 0; i < indexCount; ++i) 
	{
		const ndVector& p = vextexBuffer[indexArray[i]];
		poly[i] = data.m_matrix.TransformVector(p);
		ndInt32 edgeIndexType = (indexArray[i + indexCount + 2]) & ndInt32(D_CONCAVE_EDGE_MASK);
		edgeType[i] = edgeIndexType ? ndShapeDebugNotify::m_open : ndShapeDebugNotify::m_shared;
	}
	data.m_callback->DrawPolygon(indexCount, poly, edgeType);
	return m_continueSearh;
}

void ndShapeStatic_bvh::DebugShape(const ndMatrix& matrix, ndShapeDebugNotify& debugCallback) const
{
	ndCollisionBvhShowPolyContext context;

	context.m_matrix = matrix;
	context.m_userData = const_cast<ndShapeStatic_bvh*>(this);
	context.m_callback = &debugCallback;

	ndFastAabb box(ndGetIdentityMatrix(), ndVector(1.0e15f));
	ForAllSectors(box, ndVector::m_zero, ndFloat32(1.0f), ShowDebugPolygon, &context);
}

ndFloat32 ndShapeStatic_bvh::RayHit(void* const context, const ndVector* const vertexBuffer, const ndInt32* const indexArray, ndInt32 indexCount)
{
	ndBvhRay& me = *reinterpret_cast<ndBvhRay*>(context);
	const ndVector normal(vertexBuffer[indexArray[indexCount + 1]]);
	ndFloat32 t = me.PolygonIntersect(normal, me.m_t, vertexBuffer, indexArray, indexCount);
	if (t <= (me.m_t * ndFloat32(1.0001f))) 
	{
		me.m_t = t;
		me.m_normal = normal;
		me.m_id = me.m_me->GetTagId(indexArray, indexCount);
	}
	return t;
}

ndFloat32 ndShapeStatic_bvh::RayCast(ndRayCastNotify& callback, const ndVector& localP0, const ndVector& localP1, ndFloat32 maxT, const ndBody* const body, ndContactPoint& contactOut, ndShapeInstance* const) const
{
	ndBvhRay ray(localP0, localP1);
	ray.m_t = ndFloat32(1.0f);
	ray.m_me = this;
	//ray.m_myBody = ((ndBody*)body)->GetAsBodyKinematic();
	ray.m_myBody = const_cast<ndBody*>(body)->GetAsBodyKinematic();
	ray.m_callback = &callback;
	ndFloat32 t = ndFloat32 (1.2f);
	ForAllSectorsRayHit(ray, maxT, RayHit, &ray);
	if ((ray.m_t < maxT) && (ray.m_t < ndFloat32(1.0f)))
	{
		t = ray.m_t;
		ray.m_normal = ray.m_normal & ndVector::m_triplexMask;
		ndAssert(ray.m_normal.DotProduct(ray.m_normal).GetScalar() > ndFloat32(0.0f));
		contactOut.m_normal = ray.m_normal.Normalize();
		contactOut.m_shapeId0 = ray.m_id;
		contactOut.m_shapeId1 = ray.m_id;
	}
	return t;
}

ndIntersectStatus ndShapeStatic_bvh::CalculateHash(
	void* const context, const ndVector* const vertexBuffer,
	const ndInt32* const indexArray, ndInt32 indexCount, ndFloat32)
{
	ndUnsigned64* hash = reinterpret_cast<ndUnsigned64*>(context);

	for (ndInt32 i = 0; i < indexCount; ++i)
	{
		ndInt32 j = indexArray[i];
		const ndVector p(vertexBuffer[j]);
		*hash = ndCRC64(&p.m_x, ndInt32 (sizeof(ndVector)), *hash);
	}
	*hash = ndCRC64(&indexArray[indexCount], ndInt32 (sizeof(ndInt32)), *hash);

	return m_continueSearh;
}

ndUnsigned64 ndShapeStatic_bvh::GetHash(ndUnsigned64 hash) const
{
	ndVector p0(ndFloat32(-1.0e15f), ndFloat32(-1.0e15f), ndFloat32(-1.0e15f), ndFloat32(0.0f));
	ndVector p1(ndFloat32(1.0e15f), ndFloat32(1.0e15f), ndFloat32(1.0e15f), ndFloat32(0.0f));
	ndFastAabb aabb(p0, p1);

	ndUnsigned64 tempHash = hash;
	ForAllSectors(aabb, ndVector::m_zero, ndFloat32 (0.0f), CalculateHash, &tempHash);

	return tempHash;
}

ndVector ndShapeStatic_bvh::SupportVertexSpecial(const ndVector& dir, ndFloat32) const
{
	ndVector support (ForAllSectorsSupportVertex(dir));
	return support;
}

ndIntersectStatus ndShapeStatic_bvh::GetBoxTest(void* const context, const ndVector* const, const ndInt32* const, ndInt32, ndFloat32)
{
	// if any polygon interset the aabb, we stop the search
	// we can do a better test here. 
	ndPatchMesh& data = *reinterpret_cast<ndPatchMesh*>(context);
	data.m_pointArray.PushBack(ndVector::m_zero);
	return m_stopSearch;
}

void ndShapeStatic_bvh::GetFacesPatch(ndPatchMesh& patch) const
{
	ndAssert(patch.m_queryType == ndPatchMesh::m_vertexListOnly);
	ndFastAabb aabbInfo(patch.m_boxP0, patch.m_boxP1);
	ForAllSectors(aabbInfo, ndVector::m_zero, ndFloat32 (0.0f), GetBoxTest, &patch);
	//ndAssert(patch.m_pointArray.GetCount());
}

ndIntersectStatus ndShapeStatic_bvh::GetPolygon(void* const context, const ndVector* const, const ndInt32* const indexArray, ndInt32 indexCount, ndFloat32 hitDistance)
{
	ndPolygonMeshDesc& data = *reinterpret_cast<ndPolygonMeshDesc*>(context);
	ndPolygonMeshDesc::ndStaticMeshFaceQuery& query = *data.m_staticMeshQuery;

	ndInt32 count = indexCount * 2 + 3;
	query.m_hitDistance.PushBack(hitDistance);
	query.m_faceIndexCount.PushBack(indexCount);
	query.m_faceIndexStart.PushBack(ndInt32(query.m_faceVertexIndex.GetCount()));

	for (ndInt32 i = 0; i < count; ++i)
	{
		query.m_faceVertexIndex.PushBack(indexArray[i]);
	}
	return m_continueSearh;
}

void ndShapeStatic_bvh::GetCollidingFaces(ndPolygonMeshDesc* const data) const
{
	data->m_pointArray = GetLocalVertexPool();
	ForAllSectors(*data, data->m_boxDistanceTravelInMeshSpace, data->m_maxT, GetPolygon, data);
}

ndSharedPtr<ndMeshCollisionShape> ndShapeStatic_bvh::GetMeshShape() const
{
	ndMeshCollisionShapeTree* const shape = new ndMeshCollisionShapeTree;

	ndAabbPolygonSoup::Serialize(shape->m_points, shape->m_indices, shape->m_nodes);

	return ndSharedPtr<ndMeshCollisionShape>(shape);
}

void ndShapeStatic_bvh::ApplyScale(const ndVector& scale)
{
	ndAabbPolygonSoup::ApplyScale(scale);
}
