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

#ifndef ND_USD_IMPORT_EXPORT_H_
#define ND_USD_IMPORT_EXPORT_H_

#include "ndNewAssetStdafx.h"

class ndUsdImportExport : public ndRenderMeshLoader
{
	public:
	ndUsdImportExport(ndRender* const renderer);
	
	bool Import(const ndString& ndPath);
	bool Export(const ndString& ndPath, const ndString& usdOuputPath);

	private:
	// export sericalization;
	void WriteComment();
	void WriteMetaData();
	void WriteNodeMeta(const ndMesh* const node, const ndString& indent);
	void WriteHierarchy(const ndMesh* const rootNode, const ndString& indent);
	void BeginMeshNode(const ndMesh* const node, const ndString& indent);
	void EndMeshNode(const ndMesh* const node, const ndString& indent);

	
	const char* GetNodeType(const ndMesh* const node) const;

	FILE* m_file;
};

#endif
