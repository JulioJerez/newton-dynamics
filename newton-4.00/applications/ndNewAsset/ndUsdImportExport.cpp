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
		ndTrace(("export failed\n"));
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
}

const char* ndUsdImportExport::GetNodeType(const ndMesh* const node) const
{
	//const char* nodeClassName = "Mesh";
	switch (node->GetGeometryPrimitiveType())
	{
		case ndMesh::m_cube:
		{
			return "Cube";
		}

		case ndMesh::m_polygonalMesh:
		{
			return "Mesh";
		}

		default:
			ndAssert(0);
	}
	return "Mesh";
}

void ndUsdImportExport::WriteNodeMeta(const ndMesh* const node, const ndString& indent)
{
	if (node->GetRigidBody())
	{
		const ndMeshBodyDynamic* const body = static_cast<ndMeshBodyDynamic*>(const_cast<ndMeshBody*>(*node->GetRigidBody()));
		fprintf(m_file, "%s(\n", indent.GetStr());
		ndString schema("prepend apiSchemas = [\"PhysicsCollisionAPI\", \"PhysicsRigidBodyAPI\"");
		if (body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeTree::StaticClassName()) ||
			body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeConvexHull::StaticClassName()))
		{
			schema += ", \"PhysicsMeshCollisionAPI\"";
		}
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

void ndUsdImportExport::BeginMeshNode(const ndMesh* const node, const ndString& indent)
{
	// special case the parent node
	if (!node->GetAsMesh())
	{
		return;
	}
	if (!node->GetParent())
	{
		fprintf(m_file, "%sdef Xform \"%s\"\n", indent.GetStr(), node->GetName().GetStr());
		fprintf(m_file, "%s{\n", indent.GetStr());

		// write the physics node
		fprintf(m_file, "%s   %s\n", indent.GetStr(), "def PhysicsScene \"PhysicsScene\"");
		fprintf(m_file, "%s   {\n", indent.GetStr());
		fprintf(m_file, "%s   }\n", indent.GetStr());
		return;
	}

	fprintf(m_file, "%sdef %s \"%s\"\n", indent.GetStr(), GetNodeType(node), node->GetName().GetStr());
	WriteNodeMeta(node, indent);
	fprintf(m_file, "%s{\n", indent.GetStr());
}

void ndUsdImportExport::EndMeshNode(const ndMesh* const node, const ndString& indent)
{
	if (node->GetAsMesh())
	{
		fprintf(m_file, "%s}\n", indent.GetStr());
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
