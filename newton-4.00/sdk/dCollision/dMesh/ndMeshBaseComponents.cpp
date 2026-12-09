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
#include "ndBody.h"
#include "ndMesh.h"
#include "ndShapeBox.h"
#include "ndCollision.h"
#include "ndShapeSphere.h"
#include "ndShapeCapsule.h"
#include "ndShapeCylinder.h"
#include "ndShapeCompound.h"
#include "ndShapeConvexHull.h"
#include "ndMeshBaseComponents.h"
#include "ndShapeChamferCylinder.h"
#include "ndJointBilateralConstraint.h"

ndMeshCollisionShape::ndMeshCollisionShape()
	:ndClassAlloc()
{
}

ndMeshCollisionShape::ndMeshCollisionShape(const ndMeshCollisionShape&)
	:ndClassAlloc()
{
}

ndMeshCollisionShape::~ndMeshCollisionShape()
{
}

ndMeshCollisionShape* ndMeshCollisionShape::Duplicate() const
{
	ndAssert(0);
	return nullptr;
}

bool ndMeshCollisionShape::operator==(const ndMeshCollisionShape& other) const
{
	bool test = (strcmp (ClassName(), other.ClassName()) == 0);
	return test;
}

void ndMeshCollisionShape::SerializeToXml(nd::TiXmlElement* const parent) const
{
	//xmlSaveParam(parent, "constructor", m_constructor.GetStr());
	xmlSaveParam(parent, "constructor", ClassName());
}

void ndMeshCollisionShape::DeserializeFromXml(const nd::TiXmlElement* const)
{
	// TODO: check the constructor label
}

ndMeshCollisionShapeNull::ndMeshCollisionShapeNull()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeNull::ndMeshCollisionShapeNull(const ndMeshCollisionShapeNull& other)
	:ndMeshCollisionShape(other)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeNull::Duplicate() const
{
	return new ndMeshCollisionShapeNull(*this);
}

bool ndMeshCollisionShapeNull::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	return test;
}

void ndMeshCollisionShapeNull::ApplyTransform(const ndMatrix&)
{
}

void ndMeshCollisionShapeNull::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
}

void ndMeshCollisionShapeNull::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
}

ndShape* ndMeshCollisionShapeNull::CreateObject() const
{
	return new ndShapeNull();
}

ndMeshCollisionShapeSphere::ndMeshCollisionShapeSphere()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeSphere::ndMeshCollisionShapeSphere(const ndMeshCollisionShapeSphere& other)
	:ndMeshCollisionShape(other)
	,m_radius(other.m_radius)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeSphere::Duplicate() const
{
	return new ndMeshCollisionShapeSphere(*this);
}

bool ndMeshCollisionShapeSphere::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		const ndMeshCollisionShapeSphere* const otherShape = static_cast<const ndMeshCollisionShapeSphere*>(&other);
		test = test && (m_radius == otherShape->m_radius);
	}
	return test;
}

void ndMeshCollisionShapeSphere::ApplyTransform(const ndMatrix& matrix)
{
	ndVector size(matrix.RotateVector(ndVector(m_radius, m_radius, m_radius, ndFloat32(0.0f))));
	m_radius = size.m_x;
}

void ndMeshCollisionShapeSphere::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
	xmlSaveParam(parent, "radius", m_radius);
}

void ndMeshCollisionShapeSphere::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
	m_radius = xmlGetFloat(parent, "radius");
}

ndShape* ndMeshCollisionShapeSphere::CreateObject() const
{
	return new ndShapeSphere(m_radius);
}

ndMeshCollisionShapeBox::ndMeshCollisionShapeBox()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeBox::ndMeshCollisionShapeBox(const ndMeshCollisionShapeBox& other)
	:ndMeshCollisionShape(other)
	,m_x(other.m_x)
	,m_y(other.m_y) 
	,m_z(other.m_z)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeBox::Duplicate() const
{
	return new ndMeshCollisionShapeBox(*this);
}

bool ndMeshCollisionShapeBox::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		const ndMeshCollisionShapeBox* const otherShape = static_cast<const ndMeshCollisionShapeBox*>(&other);
		test = test && (m_x == otherShape->m_x);
		test = test && (m_y == otherShape->m_y);
		test = test && (m_z == otherShape->m_z);
	}
	return test;
}

void ndMeshCollisionShapeBox::ApplyTransform(const ndMatrix& matrix)
{
	ndVector size(matrix.RotateVector(ndVector(m_x, m_y, m_z, ndFloat32(0.0f))));
	m_x = size.m_x;
	m_y = size.m_y;
	m_z = size.m_z;
}

void ndMeshCollisionShapeBox::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
	xmlSaveParam(parent, "x", m_x);
	xmlSaveParam(parent, "y", m_y);
	xmlSaveParam(parent, "z", m_z);
}

void ndMeshCollisionShapeBox::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
	m_x = xmlGetFloat(parent, "x");
	m_y = xmlGetFloat(parent, "y");
	m_z = xmlGetFloat(parent, "z");
}

ndShape* ndMeshCollisionShapeBox::CreateObject() const
{
	return new ndShapeBox(m_x, m_y, m_z);
}

ndMeshCollisionShapeCapsule::ndMeshCollisionShapeCapsule()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeCapsule::ndMeshCollisionShapeCapsule(const ndMeshCollisionShapeCapsule& other)
	:ndMeshCollisionShape(other)
	,m_height(other.m_height)
	,m_radius0(other.m_radius0)
	,m_radius1(other.m_radius1)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeCapsule::Duplicate() const
{
	return new ndMeshCollisionShapeCapsule(*this);
}

bool ndMeshCollisionShapeCapsule::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		const ndMeshCollisionShapeCapsule* const otherShape = static_cast<const ndMeshCollisionShapeCapsule*>(&other);
		test = test && (m_height == otherShape->m_height);
		test = test && (m_radius0 == otherShape->m_radius0);
		test = test && (m_radius1 == otherShape->m_radius1);
	}
	return test;
}

void ndMeshCollisionShapeCapsule::ApplyTransform(const ndMatrix& matrix)
{
	ndVector size0(matrix.RotateVector(ndVector(m_radius0, m_height, ndFloat32(0.0f), ndFloat32(0.0f))));
	ndVector size1(matrix.RotateVector(ndVector(m_radius1, m_height, ndFloat32(0.0f), ndFloat32(0.0f))));
	m_radius0 *= size0.m_x;
	m_radius1 *= size1.m_x;
	m_height *= size0.m_y;
}

void ndMeshCollisionShapeCapsule::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
	xmlSaveParam(parent, "radio0", m_radius0);
	xmlSaveParam(parent, "radio1", m_radius1);
	xmlSaveParam(parent, "heigh", m_height);
}

void ndMeshCollisionShapeCapsule::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
	m_radius0 = xmlGetFloat(parent, "radio0");
	m_radius1 = xmlGetFloat(parent, "radio0");
	m_height = xmlGetFloat(parent, "heigh");
}

ndShape* ndMeshCollisionShapeCapsule::CreateObject() const
{
	return new ndShapeCapsule(m_radius0, m_radius1, m_height);
}

ndMeshCollisionShapeCylinder::ndMeshCollisionShapeCylinder()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeCylinder::ndMeshCollisionShapeCylinder(const ndMeshCollisionShapeCylinder& other)
	:ndMeshCollisionShape(other)
	,m_height(other.m_height)
	,m_radius0(other.m_radius0)
	,m_radius1(other.m_radius1)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeCylinder::Duplicate() const
{
	return new ndMeshCollisionShapeCylinder(*this);
}

bool ndMeshCollisionShapeCylinder::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		const ndMeshCollisionShapeCylinder* const otherShape = static_cast<const ndMeshCollisionShapeCylinder*>(&other);
		test = test && (m_height == otherShape->m_height);
		test = test && (m_radius0 == otherShape->m_radius0);
		test = test && (m_radius1 == otherShape->m_radius1);
	}
	return test;
}

void ndMeshCollisionShapeCylinder::ApplyTransform(const ndMatrix& matrix)
{
	//m_radius0 *= scale;
	//m_radius1 *= scale;
	//m_height *= scale;
	ndVector size0(matrix.RotateVector(ndVector(m_radius0, m_height, ndFloat32(0.0f), ndFloat32(0.0f))));
	ndVector size1(matrix.RotateVector(ndVector(m_radius1, m_height, ndFloat32(0.0f), ndFloat32(0.0f))));
	m_radius0 *= size0.m_x;
	m_radius1 *= size1.m_x;
	m_height *= size0.m_y;
}

void ndMeshCollisionShapeCylinder::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
	xmlSaveParam(parent, "radio0", m_radius0);
	xmlSaveParam(parent, "radio1", m_radius1);
	xmlSaveParam(parent, "heigh", m_height);
}

void ndMeshCollisionShapeCylinder::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
	m_radius0 = xmlGetFloat(parent, "radio0");
	m_radius1 = xmlGetFloat(parent, "radio0");
	m_height = xmlGetFloat(parent, "heigh");
}

ndShape* ndMeshCollisionShapeCylinder::CreateObject() const
{
	return new ndShapeCylinder(m_radius0, m_radius1, m_height);
}

ndMeshCollisionShapeChamferCylinder::ndMeshCollisionShapeChamferCylinder()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeChamferCylinder::ndMeshCollisionShapeChamferCylinder(const ndMeshCollisionShapeChamferCylinder& other)
	:ndMeshCollisionShape(other)
	,m_height(other.m_height)
	,m_radius(other.m_radius)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeChamferCylinder::Duplicate() const
{
	return new ndMeshCollisionShapeChamferCylinder(*this);
}

bool ndMeshCollisionShapeChamferCylinder::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		const ndMeshCollisionShapeChamferCylinder* const otherShape = static_cast<const ndMeshCollisionShapeChamferCylinder*>(&other);
		test = test && (m_height == otherShape->m_height);
		test = test && (m_radius == otherShape->m_radius);
	}
	return test;
}

void ndMeshCollisionShapeChamferCylinder::ApplyTransform(const ndMatrix& matrix)
{
	//m_height *= scale;
	//m_radius *= scale;
	ndVector size(matrix.RotateVector(ndVector(m_height, m_radius, ndFloat32(0.0f), ndFloat32(0.0f))));
	m_height *= size.m_x;
	m_radius *= size.m_y;
}

void ndMeshCollisionShapeChamferCylinder::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
	xmlSaveParam(parent, "radio", m_radius);
	xmlSaveParam(parent, "heigh", m_height);
}

void ndMeshCollisionShapeChamferCylinder::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
	m_height = xmlGetFloat(parent, "heigh");
	m_radius = xmlGetFloat(parent, "radio");
}

ndShape* ndMeshCollisionShapeChamferCylinder::CreateObject() const
{
	return new ndShapeChamferCylinder(m_radius, m_height);
}

ndMeshCollisionShapeWheel::ndMeshCollisionShapeWheel()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeWheel::ndMeshCollisionShapeWheel(const ndMeshCollisionShapeWheel& other)
	:ndMeshCollisionShape(other)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeWheel::Duplicate() const
{
	return new ndMeshCollisionShapeWheel(*this);
}

bool ndMeshCollisionShapeWheel::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	return test;
}

void ndMeshCollisionShapeWheel::ApplyTransform(const ndMatrix&)
{
	ndAssert(0);
}

void ndMeshCollisionShapeWheel::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
}

void ndMeshCollisionShapeWheel::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
}

ndShape* ndMeshCollisionShapeWheel::CreateObject() const
{
	return new ndShapeWheel();
}

ndMeshCollisionShapeConvexHull::ndMeshCollisionShapeConvexHull()
	:ndMeshCollisionShape()
	,m_points()
	,m_tolarence(ndFloat32 (0.0f))
	,m_maxPointCount(256)
{
}

ndMeshCollisionShapeConvexHull::ndMeshCollisionShapeConvexHull(const ndMeshCollisionShapeConvexHull& other)
	:ndMeshCollisionShape(other)
	,m_tolarence(other.m_tolarence)
	,m_maxPointCount(other.m_maxPointCount)
{
	for (ndInt32 i = 0; i < other.m_points.GetCount(); ++i)
	{
		m_points.PushBack(other.m_points[i]);
	}
}

ndMeshCollisionShape* ndMeshCollisionShapeConvexHull::Duplicate() const
{
	return new ndMeshCollisionShapeConvexHull(*this);
}

bool ndMeshCollisionShapeConvexHull::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		const ndMeshCollisionShapeConvexHull* const otherShape = static_cast<const ndMeshCollisionShapeConvexHull*>(&other);
		test = test && (m_tolarence == otherShape->m_tolarence);
		test = test && (m_maxPointCount == otherShape->m_maxPointCount);
		for (ndInt32 i = 0; test && (i < m_points.GetCount()); ++i)
		{
			const ndVector diff(m_points[i] - otherShape->m_points[i]);
			ndFloat32 err2 = diff.DotProduct(diff & ndVector::m_triplexMask).GetScalar();
			test = test && (err2 < ndFloat32 (1.0e-6f));
		}
	}
	return test;
}

void ndMeshCollisionShapeConvexHull::ApplyTransform(const ndMatrix& matrix)
{
	ndAssert(0);
	//for (ndInt32 i = 0; i < m_points.GetCount(); ++i)
	//{
	//	m_points[i] = m_points[i].Scale(scale);
	//	m_points[i].m_w = ndFloat32(1.0f);
	//}
}

void ndMeshCollisionShapeConvexHull::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
	xmlSaveParam(parent, "pointcloud", m_points);
	xmlSaveParam(parent, "tolerance", m_tolarence);
	xmlSaveParam(parent, "maxPoints", m_maxPointCount);
}

void ndMeshCollisionShapeConvexHull::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
	m_points.SetCount(0);
	xmlGetFloatArray3(parent, "pointcloud", m_points);
	m_tolarence = ndFloat32(0.0f);
	m_maxPointCount = ndInt32 (m_points.GetCount());
	if (xmlHasParam(parent, "tolerance"))
	{
		m_maxPointCount = xmlGetInt(parent, "maxPoints");
		m_tolarence = xmlGetFloat(parent, "tolerance");
	}
}

ndShape* ndMeshCollisionShapeConvexHull::CreateObject() const
{
	ndShape* const hull = new ndShapeConvexHull(ndInt32(m_points.GetCount()), sizeof(ndVector), m_tolarence, &m_points[0].m_x, m_maxPointCount);
	//ndShapeInfo info(hull->GetShapeInfo());
	//ndMeshCollisionShapeConvexHull* const self = (ndMeshCollisionShapeConvexHull*)this;
	//self->m_maxPointCount = info.m_convexhull.m_vertexCount;
	return hull;
}

//
ndMeshCollisionShapeTree::ndMeshCollisionShapeTree()
	:ndMeshCollisionShape()
	,m_points()
	,m_indices()
	,m_nodes()
{
}

ndMeshCollisionShapeTree::ndMeshCollisionShapeTree(const ndMeshCollisionShapeTree& other)
	:ndMeshCollisionShape(other)
	,m_points(other.m_points)
	,m_indices(other.m_indices)
	,m_nodes(other.m_nodes)
{
}

ndMeshCollisionShape* ndMeshCollisionShapeTree::Duplicate() const
{
	return new ndMeshCollisionShapeTree(*this);
}

bool ndMeshCollisionShapeTree::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		ndAssert(0);
		//const ndMeshCollisionShapeTree* const otherShape = (ndMeshCollisionShapeTree*)&other;
		//test = test && (m_tolarence == otherShape->m_tolarence);
		//test = test && (m_maxPointCount == otherShape->m_maxPointCount);
		//for (ndInt32 i = 0; test && (i < m_points.GetCount()); ++i)
		//{
		//	const ndVector diff(m_points[i] - otherShape->m_points[i]);
		//	ndFloat32 err2 = diff.DotProduct(diff & ndVector::m_triplexMask).GetScalar();
		//	test = test && (err2 < ndFloat32(1.0e-6f));
		//}
	}
	return test;
}

void ndMeshCollisionShapeTree::ApplyTransform(const ndMatrix& matrix)
{
	// only uniform scale is allow.
	ndAssert(ndAbs(matrix[0][0] - matrix[1][1]) < ndFloat32(1.0e-5f));
	ndAssert(ndAbs(matrix[0][0] - matrix[2][2]) < ndFloat32(1.0e-5f));
	ndAssert(ndAbs(matrix[0][1]) < ndFloat32(1.0e-5f));
	ndAssert(ndAbs(matrix[0][2]) < ndFloat32(1.0e-5f));
	
	ndShapeStatic_bvh mesh(m_points, m_indices, m_nodes);
	mesh.ApplyScale(matrix[0][0]);
	mesh.Serialize(m_points, m_indices, m_nodes);
}

void ndMeshCollisionShapeTree::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);

	class ndNodesList : public ndArray<ndInt32>
	{
		public:
		ndNodesList(const ndArray<ndAabbPolygonSoup::ndNode>& nodes)
			:ndArray<ndInt32>()
		{
			m_array = reinterpret_cast<ndInt32*>(const_cast<ndAabbPolygonSoup::ndNode*>(&nodes[0]));
			m_size = ndInt64(nodes.GetCount() * sizeof(ndAabbPolygonSoup::ndNode) / sizeof(ndInt32));
		}

		~ndNodesList()
		{
			m_array = nullptr;
		}
	};
	const ndNodesList nodeList(m_nodes);

	xmlSaveParam(parent, "points", m_points);
	xmlSaveParam(parent, "indices", m_indices);
	xmlSaveParam(parent, "nodes", nodeList);
}

void ndMeshCollisionShapeTree::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);

	ndArray<ndInt32> nodes;
	xmlGetFloatArray3(parent, "points", m_points);
	xmlGetInt(parent, "indices", m_indices);
	xmlGetInt(parent, "nodes", nodes);

	const ndInt32 nodesSize = ndInt32 (sizeof(ndAabbPolygonSoup::ndNode) / sizeof (ndInt32));
	const ndInt32 nodesCount = ndInt32 (nodes.GetCount() / nodesSize);
	for (ndInt32 i = 0; i < nodesCount; ++i)
	{
		ndAabbPolygonSoup::ndNode data;
		ndInt32* const ptr = reinterpret_cast<ndInt32*>(&data);
		for (ndInt32 j = 0; j < nodesSize; ++j)
		{
			ptr[j] = nodes[i * nodesSize + j];
		}
		m_nodes.PushBack(data);
	}
}

ndShape* ndMeshCollisionShapeTree::CreateObject() const
{
	ndShape* const tree = new ndShapeStatic_bvh(m_points, m_indices, m_nodes);
	return tree;
}

ndMeshCollisionShapeCompound::ndMeshCollisionShapeCompound()
	:ndMeshCollisionShape()
{
}

ndMeshCollisionShapeCompound::ndMeshCollisionShapeCompound(const ndMeshCollisionShapeCompound& other)
	:ndMeshCollisionShape(other)
{
	for (ndList<ndSharedPtr<ndMeshShapeInstance>>::ndNode* node = other.m_subShapes.GetFirst(); node; node = node->GetNext())
	{
		ndSharedPtr<ndMeshShapeInstance>& otherInstance = node->GetInfo();
		ndSharedPtr<ndMeshShapeInstance> instance (new ndMeshShapeInstance(**otherInstance));
		m_subShapes.Append(instance);
	}
}

ndMeshCollisionShape* ndMeshCollisionShapeCompound::Duplicate() const
{
	return new ndMeshCollisionShapeCompound(*this);
}

bool ndMeshCollisionShapeCompound::operator==(const ndMeshCollisionShape& other) const
{
	bool test = ndMeshCollisionShape::operator==(other);
	if (test)
	{
		const ndMeshCollisionShapeCompound* const otherShape = static_cast<const ndMeshCollisionShapeCompound*>(&other);
		test = test && (m_subShapes.GetCount() == otherShape->m_subShapes.GetCount());
		ndList<ndSharedPtr<ndMeshShapeInstance>>::ndNode* selftNode = m_subShapes.GetFirst();
		for (ndList<ndSharedPtr<ndMeshShapeInstance>>::ndNode* node = otherShape->m_subShapes.GetFirst(); node; node = node->GetNext())
		{
			const ndSharedPtr<ndMeshShapeInstance>& otherInstance = node->GetInfo();
			const ndSharedPtr<ndMeshShapeInstance>& selfInstance = selftNode->GetInfo();
			test = test && (**selfInstance == **otherInstance);
			selftNode = selftNode->GetNext();
		}
	}
	return test;
}

void ndMeshCollisionShapeCompound::ApplyTransform(const ndMatrix& matrix)
{
	ndAssert(0);
	//ndShapeCompound* const compoundShape = new ndShapeCompound();
	//compoundShape->BeginAddRemove();
	//ndMatrix scaleMatrix(ndGetIdentityMatrix());
	//scaleMatrix[0][0] = scale;
	//scaleMatrix[1][1] = scale;
	//scaleMatrix[2][2] = scale;
	//for (ndList<ndSharedPtr<ndMeshShapeInstance>>::ndNode* node = m_subShapes.GetFirst(); node; node = node->GetNext())
	//{
	//	ndSharedPtr<ndMeshShapeInstance>& subMeshInstancePtr = node->GetInfo();
	//	ndMeshShapeInstance* const subMeshInstance = *subMeshInstancePtr;
	//	subMeshInstance->ApplyScale(scaleMatrix);
	//}
	//compoundShape->EndAddRemove();
}

ndShape* ndMeshCollisionShapeCompound::CreateObject() const
{
	ndShapeCompound* const compoundShape = new ndShapeCompound();
	compoundShape->BeginAddRemove();
	for (ndList<ndSharedPtr<ndMeshShapeInstance>>::ndNode* node = m_subShapes.GetFirst(); node; node = node->GetNext())
	{
		const ndSharedPtr<ndMeshShapeInstance>& subMeshInstancePtr = node->GetInfo();
		const ndMeshShapeInstance* const subMeshInstance = *subMeshInstancePtr;
		ndSharedPtr<ndShapeInstance> subIntance(subMeshInstance->CreateObject());
		compoundShape->AddCollision(*subIntance);
	}
	compoundShape->EndAddRemove();

	return compoundShape;
}

void ndMeshCollisionShapeCompound::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCollisionShape::SerializeToXml(parent);
	for (ndList<ndSharedPtr<ndMeshShapeInstance>>::ndNode* node = m_subShapes.GetFirst(); node; node = node->GetNext())
	{
		nd::TiXmlElement* const subInstanceNode = new nd::TiXmlElement("collisionInstance");
		parent->LinkEndChild(subInstanceNode);
		ndSharedPtr<ndMeshShapeInstance>& subInstance = node->GetInfo();
		subInstance->SerializeToXml(subInstanceNode);
	}
}

void ndMeshCollisionShapeCompound::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCollisionShape::DeserializeFromXml(parent);
	for (const nd::TiXmlNode* node = parent->FirstChild("collisionInstance"); node; node = node->NextSibling("collisionInstance"))
	{
		ndSharedPtr<ndMeshShapeInstance> instance(new ndMeshShapeInstance);
		instance->DeserializeFromXml(static_cast<const nd::TiXmlElement*>(node));
		m_subShapes.Append(instance);
	}
}

ndMeshShapeInstance::ndMeshShapeInstance()
	:ndClassAlloc()
	,m_localMatrix(ndGetIdentityMatrix())
	,m_alignmentMatrix(ndGetIdentityMatrix())
	,m_scale(ndVector::m_one)
	,m_shape(nullptr)
	,m_collidable(true)
{
}

ndMeshShapeInstance::ndMeshShapeInstance(const ndShapeInstance& instance)
	:ndClassAlloc()
	,m_localMatrix(instance.GetLocalMatrix())
	,m_alignmentMatrix(instance.GetAlignmentMatrix())
	,m_scale(instance.GetScale())
	,m_shape(instance.GetShape()->GetMeshShape())
	,m_collidable(instance.GetCollisionMode())
{
}

ndMeshShapeInstance::~ndMeshShapeInstance()
{
}

ndMeshShapeInstance::ndMeshShapeInstance(const ndMeshShapeInstance& other)
	:ndClassAlloc()
	,m_localMatrix(other.m_localMatrix)
	,m_alignmentMatrix(other.m_alignmentMatrix)
	,m_scale(other.m_scale)
	,m_shape(ndSharedPtr<ndMeshCollisionShape>(other.m_shape->Duplicate()))
	,m_collidable(other.m_collidable)
{
}

ndMeshShapeInstance& ndMeshShapeInstance::operator=(const ndMeshShapeInstance& other)
{
	m_scale = other.m_scale;
	m_localMatrix = other.m_localMatrix;
	m_alignmentMatrix = other.m_alignmentMatrix;
	m_shape = other.m_shape;
	return *this;
}

bool ndMeshShapeInstance::operator == (const ndMeshShapeInstance& other) const
{
	bool test = (m_localMatrix * other.m_localMatrix.OrthoInverse()).TestIdentity(ndFloat32 (1.0e-5f));
	test = test && (m_alignmentMatrix * other.m_alignmentMatrix.OrthoInverse()).TestIdentity(ndFloat32(1.0e-5f));
	test = test && ((m_scale - other.m_scale).DotProduct(m_scale - other.m_scale)).GetScalar() < ndFloat32 (1.0e-6f);
	test = test && (**m_shape == **other.m_shape);
	test = test && (m_collidable == other.m_collidable);
	return test;
}

//void ndMeshShapeInstance::ApplyScale(const ndMatrix& scaleMatrix)
void ndMeshShapeInstance::ApplyTransform(const ndMatrix& transform)
{
	ndMatrix scale(ndGetIdentityMatrix());
	scale[0][0] = m_scale[0];
	scale[1][1] = m_scale[1];
	scale[2][2] = m_scale[2];

	const ndMatrix matrix(m_alignmentMatrix * scale * m_localMatrix * transform);
	
	ndVector localScale;
	ndMatrix stretchAxis;
	matrix.PolarDecomposition(m_localMatrix, localScale, stretchAxis);
	if (stretchAxis.TestIdentity())
	{
		scale[0][0] = localScale[0];
		scale[1][1] = localScale[1];
		scale[2][2] = localScale[2];
		ndMatrix shapeMatrix(m_alignmentMatrix * scale);
		m_shape->ApplyTransform(shapeMatrix);
		m_scale = ndVector::m_one & ndVector::m_triplexMask;
	}
	else
	{
		m_alignmentMatrix = stretchAxis;
		m_scale = localScale & ndVector::m_triplexMask;
	}
}

void ndMeshShapeInstance::SerializeToXml(nd::TiXmlElement* const parent) const
{
	xmlSaveParam(parent, "localMatrix", m_localMatrix);
	xmlSaveParam(parent, "alignmentMatrix", m_alignmentMatrix);
	xmlSaveParam(parent, "scale", m_scale);
	xmlSaveParam(parent, "collidable", m_collidable ? 1 : 0);

	nd::TiXmlElement* const shapeNode = new nd::TiXmlElement("shape");
	parent->LinkEndChild(shapeNode);
	ndAssert(*m_shape);
	m_shape->SerializeToXml(shapeNode);
}

void ndMeshShapeInstance::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	m_localMatrix = xmlGetMatrix(parent, "localMatrix");
	m_alignmentMatrix = xmlGetMatrix(parent, "alignmentMatrix");
	m_scale = xmlGetVector3(parent, "scale");
	if (xmlHasParam(parent, "collidable"))
	{
		m_collidable = xmlGetInt(parent, "collidable") ? true : false;
	}

	const nd::TiXmlElement* const xmlShape = static_cast<const nd::TiXmlElement*>(parent->FirstChild("shape"));
	ndAssert(xmlShape);

	const char* const constructor = xmlGetString(xmlShape, "constructor");
	if (strcmp(constructor, ndMeshCollisionShapeBox::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeBox());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeSphere::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeSphere());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeCapsule::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeCapsule());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeCylinder::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeCylinder());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeWheel::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeWheel());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeChamferCylinder::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeChamferCylinder());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeConvexHull::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeConvexHull());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeTree::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeTree());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else if (strcmp(constructor, ndMeshCollisionShapeCompound::StaticClassName()) == 0)
	{
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeCompound());
		m_shape->DeserializeFromXml(xmlShape);
	}
	else
	{
		ndExpandTraceMessage("warning ndMesh has a null shape\n");
		m_shape = ndSharedPtr<ndMeshCollisionShape>(new ndMeshCollisionShapeNull());
		m_shape->DeserializeFromXml(xmlShape);
	}
}

ndShapeInstance* ndMeshShapeInstance::CreateObject() const
{
	ndShapeInstance* const shapeInstance = new ndShapeInstance(m_shape->CreateObject());
	shapeInstance->SetLocalMatrix(m_localMatrix);
	shapeInstance->SetScale(m_scale);
	shapeInstance->m_alignmentMatrix = m_alignmentMatrix;
	shapeInstance->SetCollisionMode(m_collidable);
	return shapeInstance;
}

ndMeshBody::ndMeshBody(const ndMesh* const owner)
	:ndClassAlloc()
	,m_localCentreOfMass(ndVector::m_wOne)
	,m_owner(owner)
{
}

ndMeshBody::ndMeshBody(const ndMeshBody& other)
	:ndClassAlloc()
	,m_localCentreOfMass(other.m_localCentreOfMass)
	,m_owner(other.m_owner)
{
}

ndMeshBody* ndMeshBody::Duplicate() const
{
	ndAssert(0);
	return nullptr;
}

void ndMeshBody::DuplicateFixDependencies(const ndMesh* const root)
{
	m_owner = root->FindByName(m_owner->GetName());
	ndAssert(m_owner);
}

bool ndMeshBody::operator==(const ndMeshBody& other) const
{
	bool test = (ClassName() == other.ClassName());

	ndVector diff(m_localCentreOfMass - other.m_localCentreOfMass);
	test = test && diff.DotProduct(diff & ndVector::m_triplexMask).GetScalar() < ndFloat32(1.0e-6f);
	return test;
}

ndMeshBody::~ndMeshBody()
{
}

void ndMeshBody::SerializeToXml(nd::TiXmlElement* const parent) const
{
	xmlSaveParam(parent, "com", m_localCentreOfMass);
}

void ndMeshBody::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	m_localCentreOfMass = xmlGetVector3(parent, "com");
	m_localCentreOfMass.m_w = ndFloat32(1.0f);
}

ndBody* ndMeshBody::CreateObject() const
{
	ndAssert(0);
	return nullptr;
}

void ndMeshBody::ApplyTransform(const ndMatrix& matrix)
{
	//ndAssert(0);
	//do nothing
}

ndMeshBodyKinematic::ndMeshBodyKinematic(const ndMesh* const owner)
	:ndMeshBody(owner)
	,m_shapeInstance()
	,m_invMass(ndVector::m_zero)
	,m_inertiaPrincipalAxis(ndVector::m_zero)
	,m_maxAngleStep(ndFloat32 (45.0f))
	,m_maxLinearStep(ndFloat32(2.0f))
	,m_massVolumeWeigh(ndFloat32(1.0f))
{
}

ndMeshBodyKinematic::ndMeshBodyKinematic(const ndMeshBodyKinematic& other)
	:ndMeshBody(other)
	,m_shapeInstance(other.m_shapeInstance)
	,m_invMass(other.m_invMass)
	,m_inertiaPrincipalAxis(other.m_inertiaPrincipalAxis)
	,m_maxAngleStep(other.m_maxAngleStep)
	,m_maxLinearStep(other.m_maxLinearStep)
	,m_massVolumeWeigh(other.m_massVolumeWeigh)
{
}

ndMeshBody* ndMeshBodyKinematic::Duplicate() const
{
	return new ndMeshBodyKinematic(*this);
}

bool ndMeshBodyKinematic::operator==(const ndMeshBody& other) const
{
	bool test = ndMeshBody::operator==(other);

	auto Compare = [](const ndVector& a, const ndVector& b)
	{
		ndVector diff(a - b);
		return diff.DotProduct(diff).GetScalar() < ndFloat32(1.0e-6f);
	};

	const ndMeshBodyKinematic* const otherBody = static_cast<const ndMeshBodyKinematic*>(&other);
	test = test && (m_shapeInstance == otherBody->m_shapeInstance);
	test = test && Compare(m_invMass, otherBody->m_invMass);
	test = test && Compare(m_inertiaPrincipalAxis & ndVector::m_triplexMask, otherBody->m_inertiaPrincipalAxis & ndVector::m_triplexMask);
	test = test && (m_maxAngleStep == otherBody->m_maxAngleStep);
	test = test && (m_maxLinearStep == otherBody->m_maxLinearStep);
	test = test && (m_massVolumeWeigh == otherBody->m_massVolumeWeigh);
	return test;
}

void ndMeshBodyKinematic::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshBody::SerializeToXml(parent);

	xmlSaveParam(parent, "inverseMass", m_invMass.m_w);
	xmlSaveParam(parent, "inverseDiagonalInertia", m_invMass);
	xmlSaveParam(parent, "principalAxis", m_inertiaPrincipalAxis);
	xmlSaveParam(parent, "maxAngleStep", m_maxAngleStep);
	xmlSaveParam(parent, "maxLinearStep", m_maxLinearStep);
	xmlSaveParam(parent, "massVolumeWeigh", m_massVolumeWeigh);

	nd::TiXmlElement* const collisionInstance = new nd::TiXmlElement("collisionInstance");
	parent->LinkEndChild(collisionInstance);
	m_shapeInstance.SerializeToXml(collisionInstance);
}

void ndMeshBodyKinematic::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshBody::DeserializeFromXml(parent);

	m_invMass = xmlGetVector3(parent, "inverseDiagonalInertia");
	m_invMass.m_w = xmlGetFloat(parent, "inverseMass");
	m_inertiaPrincipalAxis = xmlGetFloat(parent, "principalAxis");
	m_maxAngleStep = xmlGetFloat(parent, "maxAngleStep");
	m_maxLinearStep = xmlGetFloat(parent, "maxLinearStep");

	m_massVolumeWeigh = ndFloat32(1.0f);
	if (xmlHasParam(parent, "massVolumeWeigh"))
	{
		m_massVolumeWeigh = xmlGetFloat(parent, "massVolumeWeigh");
	}

	const nd::TiXmlElement* const xmlShape = static_cast<const nd::TiXmlElement*>(parent->FirstChild("collisionInstance"));
	ndAssert(xmlShape);
	m_shapeInstance.DeserializeFromXml(xmlShape);
}

ndBody* ndMeshBodyKinematic::CreateObject() const
{
	ndAssert(0);
	return nullptr;
}

void ndMeshBodyKinematic::ApplyTransform(const ndMatrix& matrix)
{
	ndMeshBody::ApplyTransform(matrix);

	m_localCentreOfMass = matrix.TransformVector(m_localCentreOfMass);
	m_localCentreOfMass.m_w = ndFloat32(1.0f);

	ndVector scaleGeo;
	ndMatrix axisGeo;
	ndMatrix orthoMatrixGeo;
	matrix.PolarDecomposition(orthoMatrixGeo, scaleGeo, axisGeo);
	ndVector inertiaAxis(m_inertiaPrincipalAxis.Scale(ndDegreeToRad));
	ndMatrix axisAngles(ndPitchMatrix(inertiaAxis[0]) * ndYawMatrix(inertiaAxis[1]) * ndRollMatrix(inertiaAxis[2]) * orthoMatrixGeo);
	ndVector tmp;
	m_inertiaPrincipalAxis = axisAngles.CalcPitchYawRoll(tmp).Scale(ndRadToDegree);

	ndMatrix scaleMatrix(ndGetIdentityMatrix());
	scaleMatrix[0][0] = scaleGeo[0];
	scaleMatrix[1][1] = scaleGeo[1];
	scaleMatrix[2][2] = scaleGeo[2];
	ndMatrix parentMatrix (axisGeo * scaleMatrix);
	m_shapeInstance.ApplyTransform(parentMatrix);
}

ndMeshJoint::ndMeshJoint(const ndMesh* const owner)
	:ndClassAlloc()
	,m_localFrame0(ndGetIdentityMatrix())
	,m_localFrame1(ndGetIdentityMatrix())
	,m_owner(ndWeakPtr<const ndMesh>(owner))
{
}

ndMeshJoint::ndMeshJoint(const ndMesh* const owner, const ndJointBilateralConstraint* const joint)
	:ndClassAlloc()
	,m_localFrame0(joint->GetLocalMatrix0())
	,m_localFrame1(joint->GetLocalMatrix1())
	,m_owner(ndWeakPtr<const ndMesh>(owner))
{
}

ndMeshJoint::ndMeshJoint(const ndMeshJoint& other)
	:ndClassAlloc()
	,m_localFrame0(other.m_localFrame0)
	,m_localFrame1(other.m_localFrame1)
	,m_owner(ndWeakPtr<const ndMesh>(other.m_owner))
{
}

ndMeshJoint::~ndMeshJoint()
{
}

ndMeshJoint* ndMeshJoint::Duplicate() const
{
	ndAssert(0);
	return nullptr;
}

void ndMeshJoint::DuplicateFixDependencies(const ndMesh* const root)
{
	m_owner = root->FindByName(m_owner->GetName());
	ndAssert(m_owner);
}

bool ndMeshJoint::operator==(const ndMeshJoint& other) const
{
	bool test = true;
	test = test && (ClassName() == other.ClassName());
	test = test && (m_localFrame0 * other.m_localFrame0.OrthoInverse()).TestIdentity(ndFloat32(1.0e-6f));
	test = test && (m_localFrame1 * other.m_localFrame1.OrthoInverse()).TestIdentity(ndFloat32(1.0e-6f));

	return test;
}

void ndMeshJoint::ApplyTransform(const ndMatrix& transform)
{
	ndMatrix matrix0(m_localFrame0 * transform);
	ndMatrix matrix1(m_localFrame1 * transform);

	ndVector scale;
	ndMatrix stretchAxis;
	ndMatrix transformMatrix;

	matrix0.PolarDecomposition(transformMatrix, scale, stretchAxis);
	m_localFrame0 = transformMatrix;

	matrix1.PolarDecomposition(transformMatrix, scale, stretchAxis);
	m_localFrame1 = transformMatrix;
}

void ndMeshJoint::SerializeToXml(nd::TiXmlElement* const parent) const
{
	xmlSaveParam(parent, "constructor", ClassName());
	xmlSaveParam(parent, "localFrame0", m_localFrame0);
	xmlSaveParam(parent, "localFrame1", m_localFrame1);
}

void ndMeshJoint::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	// do not need to parse the construct name.
	m_localFrame0 = xmlGetMatrix(parent, "localFrame0");
	m_localFrame1 = xmlGetMatrix(parent, "localFrame1");
}

ndJointBilateralConstraint* ndMeshJoint::CreateObject(ndBodyKinematic* const, ndBodyKinematic* const) const
{
	ndExpandTraceMessage("ndMesh joint: %s serialization not Implemented", ClassName());
	ndAssert(0);
	return nullptr;
}

ndMeshCollidingPair::ndMeshCollidingPair()
	:ndClassAlloc()
{
	ndAssert(0);
}

ndMeshCollidingPair::ndMeshCollidingPair(const ndMesh* const node0, const ndMesh* const node1)
	:ndClassAlloc()
	,m_childNode((node0->GetName() < node1->GetName()) ? node0 : node1)
	,m_parentNode((node0->GetName() < node1->GetName()) ? node1 : node0)
{
}

ndMeshCollidingPair::~ndMeshCollidingPair()
{
}

void ndMeshCollidingPair::SerializeToXml(nd::TiXmlElement* const parent) const
{
	xmlSaveParam(parent, "reference0", m_childNode->GetName().GetStr());
	xmlSaveParam(parent, "reference1", m_parentNode->GetName().GetStr());
}

//void ndMeshCollidingPair::DeserializeFromXml(const nd::TiXmlElement* const parent)
void ndMeshCollidingPair::DeserializeFromXml(const nd::TiXmlElement* const)
{
	ndAssert(0);
}

ndMeshTransformModifier::ndMeshTransformModifier(const ndMesh* const owner, const ndMesh* const target)
	:ndClassAlloc()
	,m_owner(owner)
	,m_target(target)
{
}

ndMeshTransformModifier::ndMeshTransformModifier(const ndMeshTransformModifier& other)
	:ndClassAlloc()
	,m_owner(other.m_owner)
	,m_target(other.m_target)
{
}

ndMeshTransformModifier::~ndMeshTransformModifier()
{
}

ndMeshTransformModifier* ndMeshTransformModifier::Duplicate() const
{
	ndAssert(0);
	return nullptr;
}

void ndMeshTransformModifier::DuplicateFixDependencies(const ndMesh* const root)
{
	m_owner = root->FindByName(m_owner->GetName());
	ndAssert(m_owner);

	if (m_target)
	{
		m_target = root->FindByName(m_target->GetName());
		ndAssert(m_target);
	}
}

ndFixSizeArray<const ndMesh*, 256> ndMeshTransformModifier::GetAffectedNodes() const
{
	return ndFixSizeArray<const ndMesh*, 256>(0);
}

void ndMeshTransformModifier::SerializeToXml(nd::TiXmlElement* const parent) const
{
	xmlSaveParam(parent, "constructor", ClassName());
	xmlSaveParam(parent, "owner", m_owner->GetName().GetStr());
	if (m_target)
	{
		xmlSaveParam(parent, "target", m_target->GetName().GetStr());
	}
}

void ndMeshTransformModifier::DeserializeFromXml(const nd::TiXmlElement* const xmlModifier)
{
	const ndMesh* const root = m_owner->GetRoot();
	const char* const ownerName = xmlGetString(xmlModifier, "owner");
	m_owner = root->FindByName(ownerName);
	ndAssert(m_owner);
	m_target = nullptr;
	if (xmlHasParam(xmlModifier, "target"))
	{
		const char* const targetName = xmlGetString(xmlModifier, "target");
		m_target = root->FindByName(targetName);
	}
	if (!m_target)
	{
		ndTrace(("modifier has not target\n"));
	}
}

//bool ndMeshTransformModifier::operator==(const ndMeshTransformModifier& other) const
bool ndMeshTransformModifier::operator==(const ndMeshTransformModifier&) const
{
	ndAssert(0);
	return false;
}

ndMeshTransformModifierLookAt::ndMeshTransformModifierLookAt(const ndMesh* const owner, const ndMesh* const target)
	:ndMeshTransformModifier(owner, target)
{
}

ndMeshTransformModifierLookAt::ndMeshTransformModifierLookAt(const ndMeshTransformModifierLookAt& other)
	:ndMeshTransformModifier(other)
{
}

ndMeshTransformModifier* ndMeshTransformModifierLookAt::Duplicate() const
{
	return new ndMeshTransformModifierLookAt(*this);
}

bool ndMeshTransformModifierLookAt::operator==(const ndMeshTransformModifier& other) const
{
	bool test = ndMeshTransformModifier::operator==(other);
	return test;
}

ndMeshTransformModifierTwoLinksIK::ndMeshTransformModifierTwoLinksIK(const ndMesh* const owner, const ndMesh* const target)
	:ndMeshTransformModifier(owner, target)
	,m_childLink(nullptr)
	,m_solutionSign(ndFloat32 (-1.0f))
{
	if (owner->GetChildren().GetFirst())
	{
		m_childLink = *owner->GetChildren().GetFirst()->GetInfo();
	}
}

ndMeshTransformModifierTwoLinksIK::ndMeshTransformModifierTwoLinksIK(const ndMeshTransformModifierTwoLinksIK& other)
	:ndMeshTransformModifier(other)
	,m_childLink(other.m_childLink)
	,m_solutionSign(other.m_solutionSign)
{
}

ndMeshTransformModifier* ndMeshTransformModifierTwoLinksIK::Duplicate() const
{
	return new ndMeshTransformModifierTwoLinksIK(*this);
}

void ndMeshTransformModifierTwoLinksIK::DeserializeFromXml(const nd::TiXmlElement* const xmlModifier)
{
	ndMeshTransformModifier::DeserializeFromXml(xmlModifier);

	const ndMesh* const root = m_owner->GetRoot();
	const char* const linkName = xmlGetString(xmlModifier, "child");
	m_solutionSign = xmlGetFloat(xmlModifier, "solutionSign");

	m_childLink = root->FindByName(linkName);
	ndAssert(m_childLink);
}

void ndMeshTransformModifierTwoLinksIK::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshTransformModifier::SerializeToXml(parent);
	xmlSaveParam(parent, "child", m_childLink->GetName().GetStr());
	xmlSaveParam(parent, "solutionSign", m_solutionSign);
}

bool ndMeshTransformModifierTwoLinksIK::operator==(const ndMeshTransformModifier& other) const
{
	bool test = ndMeshTransformModifier::operator==(other);
	return test;
}

void ndMeshTransformModifierTwoLinksIK::DuplicateFixDependencies(const ndMesh* const root)
{
	ndMeshTransformModifier::DuplicateFixDependencies(root);
	if (m_childLink)
	{
		m_childLink = root->FindByName(m_childLink->GetName());
		ndAssert(m_childLink);
	}
}

ndFixSizeArray<const ndMesh*, 256> ndMeshTransformModifierTwoLinksIK::GetAffectedNodes() const
{
	ndFixSizeArray<const ndMesh*, 256> array(0);
	array.PushBack(*m_childLink);
	return array;
}

ndMeshTransformModifierUserDefined::ndMeshTransformModifierUserDefined(const ndMesh* const owner)
	:ndMeshTransformModifier(owner, nullptr)
	,m_userConstructor("unnamed")
{
}

ndMeshTransformModifierUserDefined::ndMeshTransformModifierUserDefined(const ndMeshTransformModifierUserDefined& other)
	:ndMeshTransformModifier(other)
	,m_userConstructor(other.m_userConstructor)
{
}

ndMeshTransformModifier* ndMeshTransformModifierUserDefined::Duplicate() const
{
	return new ndMeshTransformModifierUserDefined(*this);
}

bool ndMeshTransformModifierUserDefined::operator==(const ndMeshTransformModifier& other) const
{
	const ndMeshTransformModifierUserDefined* const otherUser = static_cast<const ndMeshTransformModifierUserDefined*>(&other);
	bool test = ndMeshTransformModifier::operator==(other);
	return test && (m_userConstructor == otherUser->m_userConstructor);
}

void ndMeshTransformModifierUserDefined::DeserializeFromXml(const nd::TiXmlElement* const xmlModifier)
{
	ndMeshTransformModifier::DeserializeFromXml(xmlModifier);

	m_userConstructor = ndString (xmlGetString(xmlModifier, "constructor"));
}

void ndMeshTransformModifierUserDefined::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshTransformModifier::SerializeToXml(parent);
	xmlSaveParam(parent, "constructor", m_userConstructor.GetStr());
}

//
ndMeshCustomProperty::ndMeshCustomProperty(ndMesh* const owner)
	:ndClassAlloc()
	,m_name("unnamed")
	,m_owner(owner)
{
}

ndMeshCustomProperty::ndMeshCustomProperty(ndMesh* const owner, const ndMeshCustomProperty& other)
	:ndClassAlloc()
	,m_name(other.m_name)
	,m_owner(owner)
{
}

ndMeshCustomProperty::~ndMeshCustomProperty()
{
}

bool ndMeshCustomProperty::operator==(const ndMeshCustomProperty& other) const
{
	bool test = m_name == other.m_name;
	test = test && (m_owner->GetName() == other.m_owner->GetName());
	return test;
}

void ndMeshCustomProperty::SerializeToXml(nd::TiXmlElement* const parent) const
{
	xmlSaveParam(parent, "className", ClassName());
	xmlSaveParam(parent, "variableName", m_name.GetStr());
}

void ndMeshCustomProperty::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	m_name = ndString(xmlGetString(parent, "variableName"));
}

//
ndMeshCustomPropertyFloat::ndMeshCustomPropertyFloat(ndMesh* const owner)
	:ndMeshCustomProperty(owner)
	,m_value(0.0f)
{
}

ndMeshCustomPropertyFloat::ndMeshCustomPropertyFloat(ndMesh* const owner, const ndMeshCustomPropertyFloat& other)
	:ndMeshCustomProperty(owner, other)
	,m_value(other.m_value)
{
}

bool ndMeshCustomPropertyFloat::operator==(const ndMeshCustomProperty& other) const
{
	bool test = ndMeshCustomProperty::operator==(other);
	const ndMeshCustomPropertyFloat* const otherProp = static_cast<const ndMeshCustomPropertyFloat*>(&other);
	return test && (m_value == otherProp->m_value);
}

ndMeshCustomProperty* ndMeshCustomPropertyFloat::Duplicate(ndMesh* const owner) const
{
	return new ndMeshCustomPropertyFloat(owner, *this);
}

void ndMeshCustomPropertyFloat::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCustomProperty::SerializeToXml(parent);
	xmlSaveParam(parent, "value", m_value);
}

void ndMeshCustomPropertyFloat::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCustomProperty::DeserializeFromXml(parent);
	m_value = ndReal (xmlGetFloat(parent, "value"));
}

//
ndMeshCustomPropertyString::ndMeshCustomPropertyString(ndMesh* const owner)
	:ndMeshCustomProperty(owner)
	,m_value("")
{
}

ndMeshCustomPropertyString::ndMeshCustomPropertyString(ndMesh* const owner, const ndMeshCustomPropertyString& other)
	:ndMeshCustomProperty(owner, other)
	,m_value(other.m_value)
{
}

bool ndMeshCustomPropertyString::operator==(const ndMeshCustomProperty& other) const
{
	bool test = ndMeshCustomProperty::operator==(other);
	const ndMeshCustomPropertyString* const otherProp = static_cast<const ndMeshCustomPropertyString*>(&other);
	return test && (m_value == otherProp->m_value);
}

ndMeshCustomProperty* ndMeshCustomPropertyString::Duplicate(ndMesh* const owner) const
{
	return new ndMeshCustomPropertyString(owner, *this);
}

void ndMeshCustomPropertyString::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCustomProperty::SerializeToXml(parent);
	xmlSaveParam(parent, "value", m_value.GetStr());
}

void ndMeshCustomPropertyString::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCustomProperty::DeserializeFromXml(parent);
	m_value = ndString(xmlGetString(parent, "value"));
}

//
ndMeshCustomPropertyNode::ndMeshCustomPropertyNode(ndMesh* const owner)
	:ndMeshCustomProperty(owner)
	,m_value(nullptr)
{
}

ndMeshCustomPropertyNode::ndMeshCustomPropertyNode(ndMesh* const owner, const ndMeshCustomPropertyNode& other)
	:ndMeshCustomProperty(owner, other)
	,m_value(other.m_value)
{
}

bool ndMeshCustomPropertyNode::operator==(const ndMeshCustomProperty& other) const
{
	bool test = ndMeshCustomProperty::operator==(other);
	//const ndMeshCustomPropertyNode* const otherProp = (ndMeshCustomPropertyNode*)&other;
	//return test && (m_value == otherProp->m_value);
	return test;
}

ndMeshCustomProperty* ndMeshCustomPropertyNode::Duplicate(ndMesh* const owner) const
{
	return new ndMeshCustomPropertyNode(owner, *this);
}

void ndMeshCustomPropertyNode::SerializeToXml(nd::TiXmlElement* const parent) const
{
	ndMeshCustomProperty::SerializeToXml(parent);
	if (m_value)
	{
		xmlSaveParam(parent, "value", m_value->GetName().GetStr());
	}
}

void ndMeshCustomPropertyNode::DeserializeFromXml(const nd::TiXmlElement* const parent)
{
	ndMeshCustomProperty::DeserializeFromXml(parent);
	if (xmlHasParam(parent, "value"))
	{
		const char* const name = xmlGetString(parent, "value");
		m_value = ndWeakPtr<ndMesh>(m_owner->GetRoot()->FindByName(name));
	}
}
