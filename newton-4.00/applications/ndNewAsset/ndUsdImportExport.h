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
	class PairBucket : public ndTree<ndInt32, const ndMesh*>
	{
		public:
		PairBucket()
			:ndTree<ndInt32, const ndMesh*>()
		{
		}

		PairBucket(const PairBucket&)
			:ndTree<ndInt32, const ndMesh*>()
		{
		}
	};
	ndUsdImportExport(ndRender* const renderer);
	
	bool Import(const ndString& ndPath);
	bool Export(const ndString& ndPath, const ndString& usdOuputPath);

	private:
	// export functions
	void WriteComment();
	void WriteMetaData();
	void WriteNodeMeta(const ndMesh* const node, const ndString& indent);
	void WriteHierarchy(const ndMesh* const rootNode, const ndString& indent);
	void BeginMeshNode(const ndMesh* const node, const ndString& indent);
	void EndMeshNode(const ndMesh* const node, const ndString& indent);

	void WriteMassProperty(const ndMesh* const node, const ndString& indent);
	void WriteMaterialProperty(const ndMesh* const node, const ndString& indent);
	void WriteCollisionProperty(const ndMesh* const node, const ndString& indent);
	void WriteTransformProperty(const ndMesh* const node, const ndString& indent);

	void WriteXformProperties(const ndMesh* const node, const ndString& indent);
	void WriteMeshProperties(const ndMesh* const node, const ndString& indent);
	void WriteCubeProperties(const ndMesh* const node, const ndString& indent);
	void WriteSphereProperties(const ndMesh* const node, const ndString& indent);

	void WriteJointTrasnform(const ndMesh* const node, const ndString& indent);
	void WriteJointProperties(const ndMesh* const node, const ndString& indent);
	void WriteJointPropertiesHinge(const ndMesh* const node, const ndString& indent);
	void WriteJointPropertiesFix6dof(const ndMesh* const node, const ndString& indent);

	void BuildCollingPairs();
	const char* GetNodeType(const ndMesh* const node) const;

	FILE* m_file;
	ndTree<PairBucket, const ndMesh*> m_pair;
};

#endif
