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
{
}

bool ndUsdImportExport::Export(const ndString& ndPath, const ndString& fbxOuputPath)
{
#if (defined(WIN32) || defined(_WIN32))
	char commandLine[1024];

	char appPath[256];
	GetModuleFileNameA(nullptr, appPath, sizeof(appPath));
	const ndString selfPath(appPath);
	const ndString meshToFbxPath(selfPath.GetPath());

	ndInt32 ret = 0;
	snprintf(commandLine, sizeof(commandLine) - 1, "%smeshToFbx.exe %s %s", meshToFbxPath.GetStr(), ndPath.GetStr(), fbxOuputPath.GetStr());
	ret = std::system(commandLine);
	if (ret)
	{
		ndTrace(("export failed\n"));
		return false;
	}
	return true;
#else
	return false;
#endif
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