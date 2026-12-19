/* Copyright (c) <2003-2022> <Newton Game Dynamics>
* 
* This software is provided 'as-is', without any express or implied
* warranty. In no event will the authors be held liable for any damages
* arising from the use of this software.
* 
* Permission is granted to anyone to use this software for any purpose,
* including commercial applications, and to alter it and redistribute it
* freely
*/

#include "ndNewAssetStdafx.h"
#include "ndUsdImportExport.h"

ndUsdImportExport::ndUsdImportExport(ndRender* const renderer)
	:ndRenderMeshLoader(renderer)
	,m_file(nullptr)
{
}

bool ndUsdImportExport::Import(const ndString& ndPath)
{
#if (defined(WIN32) || defined(_WIN32))
	char commandLine[1024];

	char appPath[256];
	GetModuleFileNameA(nullptr, appPath, sizeof(appPath));
	const ndString selfPath(appPath);
	const ndString usdPath(selfPath.GetPath());

	ndInt32 ret = 0;
	snprintf(commandLine, sizeof(commandLine) - 1, "%susdToMesh.exe %s", usdPath.GetStr(), ndPath.GetStr());
	ret = std::system(commandLine);
	if (ret)
	{
		ndTrace(("import failed\n"));
		return false;
	}

	const ndString path(ndPath.GetPath() + ndPath.GetName() + ".nd");
	LoadMesh(path);
	MeshToRenderSceneNode(ndPath.GetPath());
	return true;
#else
	return false;
#endif
}

bool ndUsdImportExport::Export(const ndString&, const ndString& urdOuputPath)
{
	m_file = fopen(urdOuputPath.GetStr(), "wb");
	if (!m_file)
	{
		return false;
	}

	BuildCollingPairs();

	WriteComment();
	WriteMetaData();

	ndString indent("");
	WriteHierarchy(*m_mesh, indent);

	fclose(m_file);
	return true;
}

void ndUsdImportExport::WriteComment()
{
	fprintf(m_file, "#usda 1.0\n");
	fprintf(m_file, "#Newton Game Dynmaic 4 usda export\n");
}

void ndUsdImportExport::WriteMetaData()
{
	fprintf(m_file, "(\n");
	fprintf(m_file, "   defaultPrim = \"%s\"\n", m_mesh->GetName().GetStr());
	fprintf(m_file, "   startTimeCode = 0\n");
	fprintf(m_file, "   endTimeCode = 100\n");
	fprintf(m_file, "   timeCodesPerSecond = 24\n");
	fprintf(m_file, "   metersPerUnit = 1.0\n");
	fprintf(m_file, "   upAxis = \"Y\"\n");
	fprintf(m_file, "   kilogramsPerUnit = 1.0\n");
	fprintf(m_file, ")\n");

	//fprintf(m_file, "\n");
	// write the physics node
	fprintf(m_file, "def PhysicsScene \"PhysicsScene\"\n");
	fprintf(m_file, "{\n");
	fprintf(m_file, "}\n");
	fprintf(m_file, "\n");
	//return;
}

void ndUsdImportExport::WriteHierarchy(const ndMesh* const rootNode, const ndString& indent)
{
	BeginMeshNode(rootNode, indent);

	const ndString indentLevel(indent + "   ");
	for (ndList<ndSharedPtr<ndMesh>>::ndNode* childNode = rootNode->GetChildren().GetFirst(); childNode; childNode = childNode->GetNext())
	{
		ndMesh* const child = *childNode->GetInfo();
		WriteHierarchy(child, indentLevel);
	}
	EndMeshNode(rootNode, indent);

	if (rootNode->GetJoint())
	{
		WriteJointProperties(rootNode->GetParent(), rootNode, *rootNode->GetJoint(), indent);
	}

	if (!rootNode->GetParent())
	{
		WriteLoopJointProperties(indent);
	}
}

void ndUsdImportExport::BuildCollingPairs()
{
	ndArray<const ndMesh*> nodes;
	auto GetNodeArray = [&](ndMesh* const node)
	{
		if (node->GetRigidBody())
		{
			nodes.PushBack(node);
			PairBucket bucket;
			m_pair.Insert(bucket, node);
		}
	};
	m_mesh->NodeIterator(GetNodeArray);

	for (ndInt32 i = 0; i < nodes.GetCount(); ++i)
	{
		ndTree<PairBucket, const ndMesh*>::ndNode* const headNodePtr = m_pair.Find(nodes[i]);
		const ndMesh* const meshKey = headNodePtr->GetKey();
		PairBucket& headPtr = headNodePtr->GetInfo();
		const ndMeshBodyKinematic* const heardBody = static_cast<ndMeshBodyKinematic*>(const_cast<ndMeshBody*>(*meshKey->GetRigidBody()));
		if (heardBody->m_invMass.m_w > ndFloat32(0.0f))
		{
			for (ndInt32 j = i + 1; j < nodes.GetCount(); ++j)
			{
				headPtr.Insert(0, nodes[j]);
			}
		}
		else
		{
			for (ndInt32 j = i + 1; j < nodes.GetCount(); ++j)
			{
				ndTree<PairBucket, const ndMesh*>::ndNode* const reverseNodePtr = m_pair.Find(nodes[j]);
				PairBucket& reverseHead = reverseNodePtr->GetInfo();
				const ndMesh* const reverseKey = reverseNodePtr->GetKey();
				const ndMeshBodyKinematic* const reverseBody = static_cast<ndMeshBodyKinematic*>(const_cast<ndMeshBody*>(*reverseKey->GetRigidBody()));
				if (reverseBody->m_invMass.m_w > ndFloat32(0.0f))
				{
					reverseHead.Insert(0, nodes[i]);
				}
			}
			m_pair.Remove(headNodePtr);
		}
	}

	ndTree<PairBucket, const ndMesh*>::Iterator iter(m_pair);
	for (iter.Begin(); iter;)
	{
		ndTree<PairBucket, const ndMesh*>::ndNode* node = iter.GetNode();
		iter++;
		if (node->GetInfo().GetCount() == 0)
		{
			m_pair.Remove(node);
		}
	}

	const ndCollidingPairs* const meshPairs = m_mesh->GetCollingPairs();
	for (ndList<ndSharedPtr<ndMeshCollidingPair>>::ndNode* node = meshPairs->m_collidingPairs.GetFirst(); node; node = node->GetNext())
	{
		const ndMeshCollidingPair* pair = *node->GetInfo();

		ndTree<PairBucket, const ndMesh*>::ndNode* const bucketNode0 = m_pair.Find(*pair->m_childNode);
		if (bucketNode0)
		{
			PairBucket& bucket = bucketNode0->GetInfo();
			bucket.Remove(*pair->m_parentNode);
			if (!bucket.GetCount())
			{
				m_pair.Remove(bucketNode0);
			}
		}

		ndTree<PairBucket, const ndMesh*>::ndNode* const bucketNode1 = m_pair.Find(*pair->m_parentNode);
		if (bucketNode1)
		{
			PairBucket& bucket = bucketNode1->GetInfo();
			bucket.Remove(*pair->m_childNode);
			if (!bucket.GetCount())
			{
				m_pair.Remove(bucketNode1);
			}
		}
	}
}

const char* ndUsdImportExport::GetNodeType(const ndMesh* const node) const
{
	ndMesh::ndGeometryPrimitiveType type = node->GetGeometryPrimitiveType();
	switch (type)
	{
		case ndMesh::m_none:
		{
			return "Xform";
		}

		case ndMesh::m_sphere:
		{
			return "Sphere";
		}

		case ndMesh::m_cube:
		{
			return "Cube";
		}

		case ndMesh::m_convexHull:
		case ndMesh::m_polygonalMesh:
		{
			return "Mesh";
		}

		default:
			ndAssert(0);
	}
	return "Mesh";
}

void ndUsdImportExport::EndMeshNode(const ndMesh* const node, const ndString& indent)
{
	if (node->GetAsMesh())
	{
		fprintf(m_file, "%s}\n", indent.GetStr());
	}
}

void ndUsdImportExport::WriteCollsionChildNode(const ndMesh* const node, const ndString& indent)
{
	fprintf(m_file, "%sdef %s \"%s_child\"\n", indent.GetStr(), GetNodeType(node), node->GetName().GetStr());
	WriteCollisionMeta(node, indent);

	fprintf(m_file, "%s{\n", indent.GetStr());

	ndMesh::ndGeometryPrimitiveType type = node->GetGeometryPrimitiveType();
	switch (type)
	{
		case ndMesh::m_none:
		{
			WriteXformProperties(node, indent + "   ");
			break;
		}
	
		case ndMesh::m_sphere:
		{
			WriteSphereProperties(node, indent + "   ");
			break;
		}
	
		case ndMesh::m_cube:
		{
			WriteCubeProperties(node, indent + "   ");
			break;
		}
	
		case ndMesh::m_convexHull:
		case ndMesh::m_polygonalMesh:
		{
			WriteMeshProperties(node, indent + "   ");
			break;
		}
	
		default:
			ndAssert(0);
	}

	fprintf(m_file, "%s}\n", indent.GetStr());
}

void ndUsdImportExport::BeginMeshNode(const ndMesh* const node, const ndString& indent)
{
	// special case the parent node
	if (!node->GetAsMesh())
	{
		return;
	}

	//fprintf(m_file, "%sdef %s \"%s\"\n", indent.GetStr(), GetNodeType(node), node->GetName().GetStr());
	fprintf(m_file, "%sdef Xform \"%s\"\n", indent.GetStr(), node->GetName().GetStr());
	
	WriteRigidBodyMeta(node, indent);
	fprintf(m_file, "%s{\n", indent.GetStr());
	WriteRigidBodyProperties(node, indent + "   ");

	if (node->GetGeometryPrimitiveType() != ndMesh::m_node)
	{
		WriteCollsionChildNode(node, indent + "   ");
	}
}

void ndUsdImportExport::WriteRigidBodyMeta(const ndMesh* const node, const ndString& indent)
{
	if (node->GetRigidBody())
	{
		const ndMeshBodyDynamic* const body = static_cast<ndMeshBodyDynamic*>(const_cast<ndMeshBody*>(*node->GetRigidBody()));
		fprintf(m_file, "%s(\n", indent.GetStr());
		ndString schema("prepend apiSchemas = [\"PhysicsRigidBodyAPI\"");
		if (body->m_invMass.m_w > 0.0f)
		{
			schema += ", \"PhysicsMassAPI\"";
		}
		if (m_pair.Find(node))
		{
			schema += ", \"PhysicsFilteredPairsAPI\"";
		}
		schema += "]";

		fprintf(m_file, "   %s%s\n", indent.GetStr(), schema.GetStr());
		fprintf(m_file, "%s)\n", indent.GetStr());
	}
}

void ndUsdImportExport::WriteCollisionMeta(const ndMesh* const node, const ndString& indent)
{
	if (node->GetRigidBody())
	{
		const ndMeshBodyDynamic* const body = static_cast<ndMeshBodyDynamic*>(const_cast<ndMeshBody*>(*node->GetRigidBody()));
		fprintf(m_file, "%s(\n", indent.GetStr());
		ndString schema("prepend apiSchemas = [\"PhysicsCollisionAPI\"");
		if (body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeTree::StaticClassName()) ||
			body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeConvexHull::StaticClassName()))
		{
			schema += ", \"PhysicsMeshCollisionAPI\"";
		}
		//if (body->m_invMass.m_w > 0.0f)
		//{
		//	schema += ", \"PhysicsMassAPI\"";
		//}
		//if (m_pair.Find(node))
		//{
		//	schema += ", \"PhysicsFilteredPairsAPI\"";
		//}
		schema += "]";

		fprintf(m_file, "   %s%s\n", indent.GetStr(), schema.GetStr());
		fprintf(m_file, "%s)\n", indent.GetStr());
	}
}

void ndUsdImportExport::WriteMassProperty(const ndMesh* const node, const ndString& indent)
{
	if (node->GetRigidBody())
	{
		const ndMeshBodyDynamic* const body = static_cast<ndMeshBodyDynamic*>(const_cast<ndMeshBody*>(*node->GetRigidBody()));
		if (body->m_invMass.m_w > ndFloat32(0.0f))
		{
			fprintf(m_file, "%sfloat physics:mass = %g\n", indent.GetStr(), ndFloat32 (1.0f) / body->m_invMass.m_w);
		}
		else
		{
			fprintf(m_file, "%sbool physics:kinematicEnabled = true\n", indent.GetStr());
		}
	}
}

void ndUsdImportExport::WriteMaterialProperty(const ndMesh* const node, const ndString& indent)
{
	ndSharedPtr<ndMeshEffect> geometry(node->GetGeometry());
	ndAssert(geometry);
	const ndMeshEffect::ndMaterial& material = geometry->GetMaterials()[0];
	fprintf(m_file, "%scolor3f[] primvars:displayColor = [(%g, %g, %g)]\n", indent.GetStr(), material.m_diffuse.m_x, material.m_diffuse.m_y, material.m_diffuse.m_z);
}

void ndUsdImportExport::WriteGeomtryTransformProperty(const ndMesh* const node, const ndString& indent)
{
	ndMatrix matrix(node->GetGeometryMatrix());
	ndVector euler0;
	ndVector euler (matrix.CalcPitchYawRoll(euler0).Scale(ndRadToDegree));
	ndVector scale(ndVector::m_one);

	ndMesh::ndPrimitveTypeParameters parameters(node->GetPrimitiveTypeParameters());
	switch (node->GetGeometryPrimitiveType())
	{
		case ndMesh::m_sphere:
		{
			scale.m_x = parameters.m_sphere.m_radius;
			scale.m_y = parameters.m_sphere.m_radius;
			scale.m_z = parameters.m_sphere.m_radius;
			break;
		}

		case ndMesh::m_cube:
		{
			scale.m_x = parameters.m_box.m_x;
			scale.m_y = parameters.m_box.m_y;
			scale.m_z = parameters.m_box.m_z;
			break;
		}

		case ndMesh::m_convexHull:
		case ndMesh::m_polygonalMesh:
		{
			scale.m_x = ndFloat32(1.0f);
			scale.m_y = ndFloat32(1.0f);
			scale.m_z = ndFloat32(1.0f);
			break;
		}

		default:
			ndAssert(0);
	}

	fprintf(m_file, "%sdouble3 xformOp:scale = (%g, %g, %g)\n", indent.GetStr(), scale.m_x, scale.m_y, scale.m_z);
	fprintf(m_file, "%sdouble3 xformOp:rotateXYZ = (%g, %g, %g)\n", indent.GetStr(), euler.m_x, euler.m_y, euler.m_z);
	fprintf(m_file, "%sdouble3 xformOp:translate = (%g, %g, %g)\n", indent.GetStr(), matrix.m_posit.m_x, matrix.m_posit.m_y, matrix.m_posit.m_z);
	fprintf(m_file, "%suniform token[] xformOpOrder = [\"xformOp:translate\", \"xformOp:rotateXYZ\", \"xformOp:scale\"]\n", indent.GetStr());
}

void ndUsdImportExport::WriteCollisionProperty(const ndMesh* const node, const ndString& indent)
{
	ndTree<PairBucket, const ndMesh*>::ndNode* const pairsBucketPtr = m_pair.Find(node);
	if (!pairsBucketPtr)
	{
		return;
	}

	const ndString tag("/");
	if (pairsBucketPtr->GetInfo().GetCount() == 1)
	{
		// special case of one pair
		ndString chain("");
		for (const ndMesh* chainNode = pairsBucketPtr->GetInfo().GetRoot()->GetKey(); chainNode; chainNode = chainNode->GetParent())
		{
			chain = tag + chainNode->GetName() + chain;
		}
		fprintf(m_file, "%sprepend rel physics:filteredPairs = <%s>\n", indent.GetStr(), chain.GetStr());
	}
	else
	{
		fprintf(m_file, "%sprepend rel physics:filteredPairs = [\n", indent.GetStr());
		PairBucket::Iterator it(pairsBucketPtr->GetInfo());
		for (it.Begin(); it; )
		{
			ndString chain("");
			for (const ndMesh* chainNode = it.GetKey(); chainNode; chainNode = chainNode->GetParent())
			{
				chain = tag + chainNode->GetName() + chain;
			}
			it++;
			if (it)
			{
				fprintf(m_file, "%s   <%s>,\n", indent.GetStr(), chain.GetStr());
			}
			else
			{
				fprintf(m_file, "%s   <%s>\n", indent.GetStr(), chain.GetStr());
			}
		}
		fprintf(m_file, "%s]\n", indent.GetStr());
	}
}

void ndUsdImportExport::WriteXformProperties(const ndMesh* const node, const ndString& indent)
{
	WriteMaterialProperty(node, indent);
	WriteGeomtryTransformProperty(node, indent);
	WriteCollisionProperty(node, indent);
}

void ndUsdImportExport::WriteRigidBodyProperties(const ndMesh* const node, const ndString& indent)
{
	WriteMassProperty(node, indent);
	ndMatrix matrix(node->GetMatrix());
	ndVector euler0;
	ndVector euler(matrix.CalcPitchYawRoll(euler0).Scale(ndRadToDegree));
	ndVector scale(ndVector::m_one);

	//fprintf(m_file, "%sdouble3 xformOp:scale = (%g, %g, %g)\n", indent.GetStr(), scale.m_x, scale.m_y, scale.m_z);
	fprintf(m_file, "%sdouble3 xformOp:rotateXYZ = (%g, %g, %g)\n", indent.GetStr(), euler.m_x, euler.m_y, euler.m_z);
	fprintf(m_file, "%sdouble3 xformOp:translate = (%g, %g, %g)\n", indent.GetStr(), matrix.m_posit.m_x, matrix.m_posit.m_y, matrix.m_posit.m_z);
	fprintf(m_file, "%suniform token[] xformOpOrder = [\"xformOp:translate\", \"xformOp:rotateXYZ\"]\n", indent.GetStr());
}

void ndUsdImportExport::WriteCubeProperties(const ndMesh* const node, const ndString& indent)
{
	WriteMaterialProperty(node, indent);
	WriteGeomtryTransformProperty(node, indent);
	WriteCollisionProperty(node, indent);
	fprintf(m_file, "%sdouble size = 1\n", indent.GetStr());
}

void ndUsdImportExport::WriteSphereProperties(const ndMesh* const node, const ndString& indent)
{
	WriteMaterialProperty(node, indent);
	WriteGeomtryTransformProperty(node, indent);
	WriteCollisionProperty(node, indent);
	fprintf(m_file, "%sdouble radius = 1\n", indent.GetStr());
}

void ndUsdImportExport::WriteMeshProperties(const ndMesh* const node, const ndString& indent)
{
	WriteMaterialProperty(node, indent);
	WriteGeomtryTransformProperty(node, indent);
	WriteCollisionProperty(node, indent);
	fprintf(m_file, "%suniform token subdivisionScheme = \"none\"\n", indent.GetStr());
	if (node->GetGeometryPrimitiveType() == ndMesh::m_convexHull)
	{
		fprintf(m_file, "%suniform token physics:approximation = \"convexHull\"\n", indent.GetStr());
	}

	ndSharedPtr<ndMeshEffect> mesh(node->GetGeometry());

	ndArray<ndInt32> vertexIndex;
	ndArray<ndInt32> faceIndexCount;
	ndArray<ndVector> pointsArray;
	ndArray<ndVector> nomalsArray;
	ndArray<ndVector> uvsArray;

	const ndMatrix geomMatrix(node->GetGeometryMatrix());
	const ndInt32 vertexStride = mesh->GetVertexStrideInByte() / ndInt32(sizeof (ndFloat64));
	const ndFloat64* const vertexPool = mesh->GetVertexPool();

	ndInt32 mark = mesh->IncLRU();
	mesh->BeginFace();
	ndPolyhedra::Iterator iter(**mesh);
	
	ndArray<ndInt32> attributeRemapIndex;
	const ndMeshEffect::ndAttibuteFormat& attributes = mesh->GetVertexAtributes();
	for (ndInt32 i = 0; i < attributes.GetCount(); ++i)
	{
		attributeRemapIndex.PushBack(-1);
	}

	ndInt32 indexCount = 0;
	for (iter.Begin(); iter; iter++)
	{
		ndEdge* const edge = &(*iter);

		if ((edge->m_incidentFace > 0) && (edge->m_mark != mark))
		{
			ndInt32 faceVertexCount = 0;
			ndEdge* face = edge;
			do
			{
				face->m_mark = mark;
				ndInt32 index = ndInt32(face->m_userData);
				if (attributeRemapIndex[index] == -1)
				{
					attributeRemapIndex[index] = indexCount;
					indexCount++;

					const ndInt32 vIndex = vertexStride * attributes.m_pointChannel[index];
					const ndVector p(ndFloat32(vertexPool[vIndex + 0]), ndFloat32(vertexPool[vIndex + 1]), ndFloat32(vertexPool[vIndex + 2]), ndFloat32(0.0f));
					pointsArray.PushBack(geomMatrix.TransformVector(p));

					ndMeshEffect::ndNormal n(attributes.m_normalChannel[index]);
					nomalsArray.PushBack(geomMatrix.RotateVector(ndVector(ndFloat32(n.m_x), ndFloat32(n.m_y), ndFloat32(n.m_z), ndFloat32(0.0f))));

					ndMeshEffect::ndUV uv(attributes.m_uv0Channel[index]);
					uvsArray.PushBack(ndVector(ndFloat32(uv.m_u), ndFloat32(uv.m_v), ndFloat32(0.0f), ndFloat32(0.0f)));
				}
				vertexIndex.PushBack(attributeRemapIndex[index]);

				faceVertexCount++;
				face = face->m_next;
			} while (face != edge);

			faceIndexCount.PushBack(faceVertexCount);
		}
	}

	auto WriteIndexList = [&](const char* const name, const ndArray<ndInt32>& indexList)
	{
		fprintf(m_file, "%sint[] %s = [", indent.GetStr(), name);
		for (ndInt32 i = 0; i < indexList.GetCount() - 1; ++i)
		{
			fprintf(m_file, "%d, ", indexList[i]);
		}
		fprintf(m_file, "%d]\n", indexList[indexList.GetCount() - 1]);
	};

	auto WritePointList = [&](const char* const typeName, const char* const propName, const ndArray<ndVector>& points, ndInt32 elements)
	{
		auto WritePoint = [&, elements](const ndVector& p)
		{
			fprintf(m_file, "(");
			for (ndInt32 i = 0; i < elements - 1; ++i)
			{
				fprintf(m_file, "%g, ", p[i]);
			}
			fprintf(m_file, "%g)", p[elements - 1]);
		};
		fprintf(m_file, "%s%s[] %s = [", indent.GetStr(), typeName, propName);
		for (ndInt32 i = 0; i < points.GetCount() - 1; ++i)
		{
			WritePoint(points[i]);
			fprintf(m_file, ", ");
		}
		WritePoint(points[points.GetCount() - 1]);
		fprintf(m_file, "]\n");
	};

	WriteIndexList("faceVertexCounts", faceIndexCount);
	WriteIndexList("faceVertexIndices", vertexIndex);
	WritePointList("point3f", "points", pointsArray, 3);
	WritePointList("normal3f", "normals", nomalsArray, 3);
	//fprintf(m_file, "%s   (interpolation = \"faceVarying\")\n", indent.GetStr());
	WritePointList("texCoord2f", "primvars:st", uvsArray, 2);
	//fprintf(m_file, "%s   (interpolation = \"faceVarying\")\n", indent.GetStr());
}

void ndUsdImportExport::WriteJointTrasnform(
	const ndMesh* const node0, const ndMesh* const node1, 
	const ndMeshJoint* const joint, const ndString& indent)
{
	const ndString tag("/");
	ndString relPath0 ("");
	for (const ndMesh* parent = node0; parent; parent = parent->GetParent())
	{
		relPath0 = tag + parent->GetName().GetStr() + relPath0;
	}
	fprintf(m_file, "%s   rel physics:body0 = <%s>\n", indent.GetStr(), relPath0.GetStr());

	ndString relPath1("");
	for (const ndMesh* parent = node1; parent; parent = parent->GetParent())
	{
		relPath1 = tag + parent->GetName().GetStr() + relPath1;
	}
	fprintf(m_file, "%s   rel physics:body1 = <%s>\n", indent.GetStr(), relPath1.GetStr());

	const ndMatrix matrix0(joint->m_localFrame1);
	//const ndMatrix matrix0(joint->m_localFrame0);
	const ndQuaternion rot0(matrix0);
	fprintf(m_file, "%s   point3f physics:localPos0 = (%g, %g, %g)\n", indent.GetStr(), matrix0.m_posit.m_x, matrix0.m_posit.m_y, matrix0.m_posit.m_z);
	fprintf(m_file, "%s   quatf physics:localRot0 = (%g, %g, %g, %g)\n", indent.GetStr(), rot0.m_w, rot0.m_x, rot0.m_y, rot0.m_z);

	const ndMatrix matrix1(joint->m_localFrame0);
	//const ndMatrix matrix1(joint->m_localFrame1);
	const ndQuaternion rot1(matrix1);
	fprintf(m_file, "%s   point3f physics:localPos1 = (%g, %g, %g)\n", indent.GetStr(), matrix1.m_posit.m_x, matrix1.m_posit.m_y, matrix1.m_posit.m_z);
	fprintf(m_file, "%s   quatf physics:localRot1 = (%g, %g, %g, %g)\n", indent.GetStr(), rot1.m_w, rot1.m_x, rot1.m_y, rot1.m_z);
}

ndString ndUsdImportExport::GetJointUniqueName(const ndMeshJoint* const joint)
{
	ndInt32 index = 0;
	ndString name(joint->ClassName());
	while (m_nameFilter.Find(name))
	{
		name = ndString(joint->ClassName()) + ndString(index);
		index++;
	}
	m_nameFilter.Insert(0, name);
	name.Replace(0, ndInt32(strlen("ndMeshJoint")), "Physics");
	return name;
}

void ndUsdImportExport::WriteJointPropertiesFix6dof(const ndMesh* const node0, const ndMesh* const node1, const ndMeshJoint* const joint, const ndString& indent)
{
	ndString name(GetJointUniqueName(joint));
	fprintf(m_file, "%sdef PhysicsFixedJoint \"%s\"\n", indent.GetStr(), name.GetStr());
	fprintf(m_file, "%s{\n", indent.GetStr());
	
	WriteJointTrasnform(node0, node1, joint, indent);
	
	fprintf(m_file, "%s}\n", indent.GetStr());
}

void ndUsdImportExport::WriteJointPropertiesHinge(const ndMesh* const node0, const ndMesh* const node1, const ndMeshJoint* const joint, const ndString& indent)
{
	ndString name(GetJointUniqueName(joint));
	fprintf(m_file, "%sdef PhysicsRevoluteJoint \"%s\"\n", indent.GetStr(), name.GetStr());
	
	fprintf(m_file, "%s{\n", indent.GetStr());
	WriteJointTrasnform(node0, node1, joint, indent);
	fprintf(m_file, "%s   uniform token physics:axis = \"X\"\n", indent.GetStr());
	
	fprintf(m_file, "%s}\n", indent.GetStr());
}

void ndUsdImportExport::WriteJointPropertiesSlider(const ndMesh* const node0, const ndMesh* const node1, const ndMeshJoint* const joint, const ndString& indent)
{
	ndString name(GetJointUniqueName(joint));
	fprintf(m_file, "%sdef PhysicsPrismaticJoint \"%s\"\n", indent.GetStr(), name.GetStr());

	fprintf(m_file, "%s{\n", indent.GetStr());
	WriteJointTrasnform(node0, node1, joint, indent);
	fprintf(m_file, "%s   uniform token physics:axis = \"X\"\n", indent.GetStr());

	fprintf(m_file, "%s}\n", indent.GetStr());
}

void ndUsdImportExport::WriteJointProperties(const ndMesh* const node0, const ndMesh* const node1, const ndMeshJoint* const joint, const ndString& indent)
{
	if (joint->IsType(ndMeshJointFix6dof::StaticClassName()))
	{
		WriteJointPropertiesFix6dof(node0, node1, joint, indent);
	}
	else if (joint->IsType(ndMeshJointHinge::StaticClassName()))
	{
		WriteJointPropertiesHinge(node0, node1, joint, indent);
	}
	else if (joint->IsType(ndMeshJointSlider::StaticClassName()))
	{
		WriteJointPropertiesSlider(node0, node1, joint, indent);
	}
	else
	{
		ndAssert(0);
		WriteJointPropertiesFix6dof(node0, node1, joint, indent);
	}
}

void ndUsdImportExport::WriteLoopJointProperties(const ndString& indent)
{
	ndCloseLoopConstraints* loops = m_mesh->GetLoopJoints();
	for (ndList<ndSharedPtr<ndMeshLoopJoint>>::ndNode* node = loops->m_loopJoints.GetFirst(); node; node = node->GetNext())
	{
		ndMeshLoopJoint* const loopjoint = *node->GetInfo();
		ndMeshJoint* const joint = *loopjoint->m_joint;
		ndSwap(joint->m_localFrame0, joint->m_localFrame1);
		WriteJointProperties(*loopjoint->m_childNode, *loopjoint->m_parentNode, joint, indent);
		ndSwap(joint->m_localFrame0, joint->m_localFrame1);
	}
}
