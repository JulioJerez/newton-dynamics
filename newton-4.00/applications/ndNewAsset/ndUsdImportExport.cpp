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

//bool ndUsdImportExport::Export(const ndString& ndPath, const ndString& urdOuputPath)
bool ndUsdImportExport::Export(const ndString&, const ndString& urdOuputPath)
{
	m_file = fopen(urdOuputPath.GetStr(), "wb");
	if (!m_file)
	{
		return false;
	}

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
	fprintf(m_file, "   defaultPrim = %s\n", m_mesh->GetName().GetStr());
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
		schema += "]";

		fprintf(m_file, "   %s%s\n", indent.GetStr(), schema.GetStr());
		//fprintf(m_file, "   %sprepend apiSchemas = [\"PhysicsCollisionAPI\", \"PhysicsRigidBodyAPI\", \"PhysicsFilteredPairsAPI\"]\n", indent.GetStr());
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