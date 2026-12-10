/* Copyright (c) <2003-2018> <Newton Game Dynamics>
*
* This software is provided 'as-is', without any express or implied
* warranty. In no event will the authors be held liable for any damages
* arising from the use of this software.
*
* Permission is granted to anyone to use this software for any purpose,
* including commercial applications, and to alter it and redistribute it
* freely
*/

#include "stdafx.h"

using namespace lightusd;

class ParcelContext : public ndTree<ndSharedPtr<ndMesh>, const PrimSpec*>
{
	public:
	class CollidinPairKey
	{
		public:
		CollidinPairKey()
		{
		}

		CollidinPairKey(const ndMesh* const nodeA, const ndMesh* const nodeB)
		{
			m_nodeA = nodeA->GetName() > nodeB->GetName() ? nodeA : nodeB;
			m_nodeB = m_nodeA == nodeA ? nodeB : nodeA;
		}

		bool operator> (const CollidinPairKey& key) const
		{
			if (m_nodeA->GetName() > key.m_nodeA->GetName())
			{
				return true;
			}
			else if (m_nodeA->GetName() < key.m_nodeA->GetName())
			{
				return false;
			}
			else
			{
				if (m_nodeB->GetName() > key.m_nodeB->GetName())
				{
					return true;
				}
				else if (m_nodeB->GetName() < key.m_nodeB->GetName())
				{
					return false;
				}
			}
			return false;
		}

		bool operator< (const CollidinPairKey& key) const
		{
			return key > *this;
		}

		const ndMesh* m_nodeA;
		const ndMesh* m_nodeB;
	};

	ParcelContext(Stage& stage)
		:ndTree<ndSharedPtr<ndMesh>, const PrimSpec*>()
		,m_cordinateRotation(ndGetIdentityMatrix())
		,m_stage(&stage)
		,m_worldRootNode("")
		,m_mesh(nullptr)
		,m_collisionFilter()
		,m_metersPerUnit(ndFloat32(1.0f))
		,m_kilogramPerUnit(ndFloat32(1.0f))
	{
		ReadConfigParameters();
		stage.Traverse(this, ProcessHierarchy);

		BuildComplementCollidingPairs();
		stage.Traverse(this, ProcessCloseLoops);
		stage.Traverse(this, ProcessJoints);

		SaveCollidingPairs();
		ApplyTransforms();
	}

	void ApplyTransforms();
	void SaveCollidingPairs();
	void ReadConfigParameters();
	void BuildComplementCollidingPairs();

	bool ProcessJoints(const UsdPrim& prim);
	bool ProcessHierarchy(const UsdPrim& prim);
	bool ProcessCloseLoops(const UsdPrim& prim);

	static bool ProcessHierarchy(void* context, const UsdPrim& prim)
	{
		ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
		return filter.ProcessHierarchy(prim);
	}

	static bool ProcessJoints(void* context, const UsdPrim& prim)
	{
		ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
		return filter.ProcessJoints(prim);
	}

	static bool ProcessCloseLoops(void* context, const UsdPrim& prim)
	{
		ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
		return filter.ProcessCloseLoops(prim);
	}

	ndFloat32 GetFloat(const PrimSpec* const spec, PropNameId id) const
	{
		const float* const q = spec->property_value(id)->as_float();
		if (q)
		{
			return q[0];
		}
		else
		{
			const double* const qd = spec->property_value(id)->as_double();
			if (qd)
			{
				return ndReal(qd[0]);
			}
		}
		return ndReal(0.0f);
	}

	ndVector GetVector3(const PrimSpec* const spec, PropNameId id) const
	{
		const float* const q = spec->property_value(id)->as_float3();
		if (q)
		{
			return ndVector(q[0], q[1], q[2], ndReal (0.0f));
		}
		else
		{
			const double* const qd = spec->property_value(id)->as_double3();
			if (qd)
			{
				return ndVector(ndReal(qd[0]), ndReal(qd[1]), ndReal(qd[2]), ndReal(0.0f));
			}
		}
		return ndVector::m_zero;
	}

	ndVector GetVector4(const PrimSpec* const spec, PropNameId id) const
	{
		const float* const q = spec->property_value(id)->as_float4();
		if (q)
		{
			return ndVector(q[0], q[1], q[2], q[3]);
		}
		else
		{
			const double* const qd = spec->property_value(id)->as_double4();
			if (qd)
			{
				return ndVector(ndReal(qd[0]), ndReal(qd[1]), ndReal(qd[2]), ndReal(qd[3]));
			}
		}
		return ndVector::m_zero;
	}

	ndMatrix m_cordinateRotation;
	const Stage* m_stage;
	ndString m_worldRootNode;
	ndSharedPtr<ndMesh> m_mesh;
	ndTree<ndInt32, CollidinPairKey> m_collisionFilter;
	ndFloat32 m_metersPerUnit;
	ndFloat32 m_kilogramPerUnit;
};

// nodes handle by the loader
// 
// Xform
// Mesh
// Cube
// Cone
// Sphere
// Capsule
// Cylinder

// PhysicsMassAPI
// PhysicsRigidBodyAPI
// PhysicsCollisionAPI
// PhysicsFilteredPairsAPI


// node not handle at thsi time
// 
// Plane
// Scope
// Cylinder_1
// Capsule_1
// BasisCurves
// NurbsCurves
// Points
// PointInstancer
// GeomSubset
// Camera
// NurbsPatch
// HermiteCurves
// TetMesh
// VisibilityAPI
// GeomModelAPI
// BackPlateAPI
// MotionAPI
// PrimvarsAPI
// XformCommonAPI

// SphereLight | concrete | done | |
// DiskLight | concrete | done | |
// RectLight | concrete | done | |
// CylinderLight | concrete | done | |
// DistantLight | concrete | done | |
// DomeLight | concrete | done | |
// DomeLight_1 | concrete | done | Adds poleAxis for flexible orientation |
// GeometryLight | concrete | done | |
// PortalLight | concrete | done | |
// PluginLight | concrete | done | |
// LightFilter | concrete | done | |
// PluginLightFilter | concrete | done | |
// LightAPI | API(single) | done | |
// MeshLightAPI | API(single) | done | |
// VolumeLightAPI | API(single) | done | |
// LightListAPI | API(single) | done | |
// ListAPI | API(single) | done | |
// ShapingAPI | API(single) | done | |
// ShadowAPI | API(single) | done | |

// Material | concrete | done | |
// Shader | concrete | done | |
// NodeGraph | concrete | done | |
// MaterialBindingAPI | API(single) | done | |
// NodeDefAPI | API(single) | done | |
// ConnectableAPI | API(non - applied) | done | |
// CoordSysAPI | API(multi) | done | |

// UsdPreviewSurface | done |
// UsdUVTexture | done |
// UsdTransform2d | done |
// UsdPrimvarReader_float | done |
// UsdPrimvarReader_float2 | done |
// UsdPrimvarReader_float3 | done |
// UsdPrimvarReader_float4 | done |
// UsdPrimvarReader_int | done |
// UsdPrimvarReader_string | done |
// UsdPrimvarReader_normal | done |
// UsdPrimvarReader_point | done |
// UsdPrimvarReader_vector | done |
// UsdPrimvarReader_matrix | done |
// OpenPBRSurface | done |
// MtlxUsdPreviewSurface | done |
// MtlxAutodeskStandardSurface | done |
// MtlxOpenPBRSurface | done |
// MtlxUniformEdf | done |
// MtlxConicalEdf | done |
// MtlxMeasuredEdf | done |
// MtlxLight | done |

// SkelRoot | concrete | done | |
// Skeleton | concrete | done | |
// SkelAnimation | concrete | done | |
// BlendShape | concrete | done | |
// SkelBindingAPI | API(single) | done | |

// PhysicsScene | concrete | done | |
// PhysicsCollisionGroup | concrete | done | |
// PhysicsJoint | concrete | done | Generic D6 joint(all DOFs free) |
// PhysicsRevoluteJoint | concrete | done | |
// PhysicsPrismaticJoint | concrete | done | |
// PhysicsSphericalJoint | concrete | done | |
// PhysicsDistanceJoint | concrete | done | |
// PhysicsFixedJoint | concrete | done | |
// PhysicsMaterialAPI | API(single) | done | |
// PhysicsMeshCollisionAPI | API(single) | done | |
// PhysicsArticulationRootAPI | API(single) | done | Marker schema, struct + enum registered |
// PhysicsDriveAPI | API(multi) | done | |
// PhysicsLimitAPI | API(multi) | done | |


// Preliminary_PhysicsGravitationalForce | concrete | done | |
// Preliminary_InfiniteColliderPlane | concrete | done | |
// Preliminary_ReferenceImage | concrete | done | |
// Preliminary_Behavior | concrete | done | |
// Preliminary_Trigger | concrete | done | |
// Preliminary_Action | concrete | done | |
// Preliminary_Text | concrete | done | |
// Preliminary_AnchoringAPI | API(single) | done | Via host prim props |
// Preliminary_PhysicsMaterialAPI | API(single) | done | Via host prim props |
// Preliminary_PhysicsRigidBodyAPI | API(single) | done | Via host prim props |
// Preliminary_PhysicsColliderAPI | API(single) | done | Via host prim props |

// FieldAsset | concrete | done | `GPrim`-derived base for field assets; pxr 25.x renamed it to `VolumeFieldAsset` (both names handled, see `src/schema / schema - registry.cc`) |
// OpenVDBAsset | concrete | done | `FieldAsset`-derived |
// Field3DAsset | concrete | done | `FieldAsset`-derived |
// VolumeFieldBase | abstract | -- | pxr 25.x name for the former `FieldBase` abstract base |
// VolumeFieldAsset | abstract | -- | pxr 25.x name for the former `FieldAsset` abstract base |
// ParticleField | concrete | core schema | Registry ancestry and validation; legacy preserves generic data |
// ParticleField3DGaussianSplat | concrete | rendered | Next Vulkan / RT Gaussian carrier plus 26.08 fallbacks and validation |


#if 0
void Debug(const char* const)
{
}
#else

void Debug(const char* const path)
{
	char* names[] =
	{
		"joint.usda",
		"sphere.usda",
		"boxBox.usda",
		"boxQuad.usda",
		"pairFilters.usda",
		"groupFilters.usda",
		"distanceJoint.usda",
	};

	ndString basePath(path);
	for (ndInt32 i = 0; i < sizeof(names) / sizeof(names[0]); ++i)
	{
		const ndString name(basePath + names[i]);

		Stage stage;
		std::string err;
		std::string warn;
		LoadUSDOptions load_opts;
		const std::string filename(name.GetStr());
		bool ok = LoadUSD(filename, &stage, load_opts, &warn, &err);
		if (!ok)
		{
			ndAssert(0);
		}
		if (warn.size())
		{
			printf("warning %s\n", warn.c_str());
		}

		ParcelContext filter(stage);

		// test saving the mesh 
		if (*filter.m_mesh)
		{
			ndString path(name.GetPath() + name.GetName() + ".nd");
			ndMeshLoader loader(filter.m_mesh);
			loader.SaveMesh(path);
		}
	}
}
#endif

int main(int argc, char** argv)
{
	if (argc < 2)
	{
		printf("usage usdToMesh [usd_src_file]\n");
		return 1;
	}

	const ndString src(argv[1]);
	ndString ndExt(src.GetExtension());
	ndExt.ToLower();
	if (ndExt.Find("usd") != 0)
	{
		printf("error: input file invalid extension: %s\n", argv[1]);
		return 1;
	}

	Stage stage;
	std::string err;
	std::string warn;
	LoadUSDOptions load_opts;
	const std::string filename(src.GetStr());
	bool ok = LoadUSD(filename, &stage, load_opts, &warn, &err);
	if (!ok)
	{
		printf("failed to import file %s\n", src.GetStr());
		if (err.size())
		{
			printf("error: %s\n", err.c_str());
		}
		if (warn.size())
		{
			printf("warning %s\n", warn.c_str());
		}
		return 1;
	}
	if (warn.size())
	{
		printf("warning %s\n", warn.c_str());
	}

	ParcelContext filter(stage);

	// test saving the mesh 
	if (*filter.m_mesh)
	{
		ndString path(src.GetPath() + src.GetName() + ".nd");
		ndMeshLoader loader(filter.m_mesh);
		loader.SaveMesh(path);
	}

	Debug(src.GetPath().GetStr());
	return 0;
}

bool ParcelContext::ProcessHierarchy(const UsdPrim& prim)
{
	const PrimSpec* const spec = prim.GetPrimSpec();
	ndAssert(spec);
	ndString nameType(spec->type_name().c_str());
	nameType.ToLower();

	// skip un iteresting nodes
	const char* const keyword = nameType.GetStr();
	bool test = !strcmp(keyword, "xform") ? true : false;
	test = test || !strcmp(keyword, "mesh") ? true : false;
	test = test || !strcmp(keyword, "cube") ? true : false;
	test = test || !strcmp(keyword, "sphere") ? true : false;
	test = test || !strcmp(keyword, "cone") ? true : false;
	test = test || !strcmp(keyword, "capsule") ? true : false;
	test = test || !strcmp(keyword, "cylinder") ? true : false;

	if (test)
	{
		const ParcelContext::ndNode* node = Find(spec);
		if (!node)
		{
			ndSharedPtr<ndMesh> childNode(new ndMesh());
			node = Insert(childNode, spec);
			if (!m_mesh)
			{
				m_mesh = childNode;
			}
		}

		UsdPrim parent(prim.GetParent());
		const PrimSpec* const parentSpec = parent.GetPrimSpec();
		if (parentSpec)
		{
			const ParcelContext::ndNode* const parentNode = Find(parentSpec);
			ndAssert(parentNode);
			parentNode->GetInfo()->AddChild(node->GetInfo());
		}

		const ndString name(spec->name().c_str());
		node->GetInfo()->SetName(name);

		const PrimMetadata& metaData = spec->meta();
		ndMeshBodyDynamic* dynamicBody = nullptr;
		if (metaData.has_ext())
		{
			const PrimMetadataCold* const data = metaData.ext();
			const LazyStringList& list = data->apiSchemas;
			for (ndInt32 i = 0; i < list.size(); ++i)
			{
				const ndString label(list[i].c_str());
				const char* const keyword = label.GetStr();
				if (!strcmp(keyword, "PhysicsMassAPI") ||
					!strcmp(keyword, "PhysicsCollisionAPI") ||
					!strcmp(keyword, "PhysicsRigidBodyAPI") ||
					!strcmp(keyword, "PhysicsFilteredPairsAPI") ||
					!strcmp(keyword, "PhysicsMeshCollisionAPI"))
				{
					// this node has physcis attributes, make a default rigid body
					if (!dynamicBody)
					{
						dynamicBody = new ndMeshBodyDynamic(*node->GetInfo());
						ndSharedPtr<ndMeshBody> rigidBody(dynamicBody);
						node->GetInfo()->SetRigidBody(rigidBody);
					}
				}
				else
				{
					ndAssert(0);
				}
			}
		}

		ndFloat32 size = ndFloat32(1.0f);
		ndVector transfromScale(1.0f);
		ndQuaternion rotation;
		ndVector translation (ndVector::m_wOne);

		ndArray<ndVector> uvArray;
		ndArray<ndVector> pointsArray;
		ndArray<ndVector> normalsArray;
		ndArray<ndInt32> faceVertexArray;
		ndArray<ndInt32> faceVertexIndices;

		bool meshIsConvexHull = false;

		// all nodes must have a transform, 
		// so I assume a node that was no tag as xform will have trabsform names
		const PropIndex& propertyIndex = spec->properties();
		const PropNameTable& propertyNames = GetPropNameTable();
		const std::vector<PropSlot>& slots = propertyIndex.slots();
		for (ndInt32 i = 0; i < slots.size(); ++i)
		{
			const PropSlot& slot = slots[i];
			ndString proName(std::string(propertyNames.get(slot.name_id)).c_str());
			proName.ToLower();
		
			if (proName == "size")
			{
				size = GetFloat(spec, slot.name_id);
			}
			else if (proName == "physics:mass")
			{
				ndFloat32 mass = GetFloat (spec, slot.name_id);
				if (mass > ndFloat32(0.0f))
				{
					dynamicBody->m_invMass = ndFloat32(1.0f) / mass;
				}
			}
			else if (proName == "physics:centerofmass")
			{
				ndAssert(dynamicBody);
				ndVector com(GetVector3(spec, slot.name_id));
				dynamicBody->m_localCentreOfMass = com;
			}
			else if (proName == "physics:approximation")
			{
				const StringView& token = spec->property_value(slot.name_id)->as_token();
				ndString opName(token.c_str());
				opName.ToLower();
				if (opName == "convexhull")
				{
					meshIsConvexHull = true;
				}
				else
				{
					ndAssert(0);
				}
			}
			else if (proName == "xformop:scale")
			{
				transfromScale = GetVector3(spec, slot.name_id);
			}
			else if (proName == "xformop:translate")
			{
				translation = GetVector3(spec, slot.name_id);
				translation.m_w = ndFloat32(1.0f);
			}
			else if (proName == "xformop:orient")
			{
				ndVector q(GetVector4(spec, slot.name_id));
				rotation = ndQuaternion (q[1], q[2], q[3], q[0]);
			}

			else if (proName == "xformoporder")
			{
				const StringArrayView& tokens = spec->property_value(slot.name_id)->as_token_array();
				for (size_t j = 0; j < tokens.size(); ++j)
				{
					ndString opName((*tokens)[j].c_str());
					opName.ToLower();
				
					if ((opName == "xformop:scale") ||
						(opName == "xformop:orient") ||
						(opName == "xformop:translate"))
					{
						// do nothing;
					}
					else
					{
						ndAssert(0);
					}
				}
			}
			else if (proName == "facevertexcounts")
			{
				const ValueArrayView<const int32_t>& tokens = spec->property_value(slot.name_id)->as_int_array();
				for (size_t j = 0; j < tokens.size(); ++j)
				{
					faceVertexArray.PushBack(tokens[j]);
				}
			}
			else if (proName == "facevertexindices")
			{
				const ValueArrayView<const int32_t>& tokens = spec->property_value(slot.name_id)->as_int_array();
				for (size_t j = 0; j < tokens.size(); ++j)
				{
					faceVertexIndices.PushBack(tokens[j]);
				}
			}
			else if (proName == "normals")
			{
				const ValueArrayView<const float> normals = spec->property_value(slot.name_id)->as_float_array();
				for (size_t j = 0; j < normals.size(); j += 3)
				{
					const ndVector normal(ndFloat32(normals[j + 0]), ndFloat32(normals[j + 1]), ndFloat32(normals[j + 2]), ndFloat32(0.0f));
					normalsArray.PushBack(normal);
				}
			}
			else if (proName == "points")
			{
				const ValueArrayView<const float> points = spec->property_value(slot.name_id)->as_float_array();
				for (size_t j = 0; j < points.size(); j += 3)
				{
					const ndVector point(ndFloat32(points[j + 0]), ndFloat32(points[j + 1]), ndFloat32(points[j + 2]), ndFloat32(0.0f));
					pointsArray.PushBack(point);
				}
			}
			else if (proName == "primvars:st")
			{
				const ValueArrayView<const float> points = spec->property_value(slot.name_id)->as_float_array();
				for (size_t j = 0; j < points.size(); j += 2)
				{
					const ndVector point(ndFloat32(points[j + 0]), ndFloat32(points[j + 1]), ndFloat32(0.0f), ndFloat32(0.0f));
					uvArray.PushBack(point);
				}
			}
			else if (
				(proName == "doublesided") ||
				(proName == "subdivisionscheme") ||
				(proName == "physics:velocity") ||
				(proName == "primvars:displaycolor") ||
				(proName == "physics:angularvelocity"))
			{
				// skip these physics properites
			}
			else
			{
				ndAssert(0);
			}
		}

		ndMatrix scaleMatrix(ndGetIdentityMatrix());
		scaleMatrix[0][0] = transfromScale[0];
		scaleMatrix[1][1] = transfromScale[1];
		scaleMatrix[2][2] = transfromScale[2];

		ndMatrix matrix(scaleMatrix * ndCalculateMatrix(rotation, translation));
		matrix.m_posit = translation;
		node->GetInfo()->SetMatrix(matrix);

		// proccess any data collected during the parsing of the node properties.
		ndMesh::ndPrimitveTypeParameters primitiveParamerers;
		if (!strcmp(keyword, "cube"))
		{
			primitiveParamerers.m_box.m_x = size;
			primitiveParamerers.m_box.m_y = size;
			primitiveParamerers.m_box.m_z = size;
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_cube);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeBox* const shapePtr = new ndMeshCollisionShapeBox();
				shapePtr->m_x = size;
				shapePtr->m_y = size;
				shapePtr->m_z = size;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
			}
		}
		else if (!strcmp(keyword, "sphere"))
		{
			primitiveParamerers.m_sphere.m_radius = size;
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_sphere);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeSphere* const shapePtr = new ndMeshCollisionShapeSphere();
				shapePtr->m_radius = size;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
			}
		}
		else if (!strcmp(keyword, "mesh"))
		{
			ndAssert(faceVertexArray.GetCount());

			// we have a visual mesh, build the mesh effect
			auto CreateGeometry = [&]()
			{
				ndInt32 indexStart = 0;
				ndSharedPtr<ndMeshEffect> meshEffect(new ndMeshEffect);
				ndArray<ndMeshEffect::ndMaterial>& materials = meshEffect->GetMaterials();
				materials.PushBack(ndMeshEffect::ndMaterial());
				meshEffect->BeginBuild();
				const ndVector scale(ndVector(size)& ndVector::m_triplexMask);
				for (ndInt32 j = 0; j < faceVertexArray.GetCount(); ++j)
				{
					meshEffect->BeginBuildFace();
					const ndInt32 indexCount = faceVertexArray[j];
					for (ndInt32 i = 0; i < indexCount; ++i)
					{
						ndInt32 vertexIndex = faceVertexIndices[indexStart + i];
						const ndBigVector point(scale * pointsArray[vertexIndex]);
						const ndVector normal((normalsArray.GetCount() == faceVertexIndices.GetCount()) ? normalsArray[indexStart + i] : ndVector::m_zero);
						const ndVector uv((uvArray.GetCount() == faceVertexIndices.GetCount()) ? uvArray[indexStart + i] : ndVector::m_zero);
						meshEffect->AddMaterial(0);
						meshEffect->AddUV0(uv.m_x, uv.m_y);
						meshEffect->AddPoint(point.m_x, point.m_y, point.m_z);
						meshEffect->AddNormal(normal.m_x, normal.m_y, normal.m_z);
					}
					indexStart += indexCount;
					meshEffect->EndBuildFace();
				}
				meshEffect->EndBuild();
				return meshEffect;
			};
			ndSharedPtr<ndMeshEffect> geometry(CreateGeometry());
			node->GetInfo()->SetGeometry(geometry);

			// set the collision 
			if (dynamicBody)
			{
				ndSharedPtr<ndShapeInstance> instance(nullptr);
				bool optimize = true;
				if (meshIsConvexHull)
				{
					// try making a convex hull
					node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_convexHull);
					instance = ndSharedPtr<ndShapeInstance>(geometry->CreateConvexCollision(1.0e-3f));
					if (!instance)
					{
						// this mesh is a flap plane and it could be upside down
						// just duplicate the faces
						optimize = false;
						ndInt32 indexStart = 0;
						bool hasUv = uvArray.GetCount() == faceVertexIndices.GetCount();
						bool hasNormals = normalsArray.GetCount() == faceVertexIndices.GetCount();
						const ndInt32 facesCount = ndInt32 (faceVertexArray.GetCount());
						for (ndInt32 j = 0; j < facesCount; ++j)
						{
							const ndInt32 indexCount = faceVertexArray[j];
							faceVertexArray.PushBack(indexCount);
							for (ndInt32 i = indexCount - 1; i >= 0 ; --i)
							{
								if (hasNormals)
								{
									const ndVector normal(normalsArray[indexStart + i]);
									normalsArray.PushBack(normal.Scale(-1.0f));
								}
								if (hasUv)
								{
									const ndVector uv(uvArray[indexStart + i]);
									uvArray.PushBack(uv);
								}
								ndInt32 vertexIndex = faceVertexIndices[indexStart + i];
								faceVertexIndices.PushBack(vertexIndex);
							}
							indexStart += indexCount;
						}
						ndSharedPtr<ndMeshEffect> overideGeometry(CreateGeometry());
						node->GetInfo()->SetGeometry(overideGeometry);
					}
				}
				if (!instance)
				{
					// if convex hull fails, make a static mesh collision
					node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_polygonalMesh);
					instance = ndSharedPtr<ndShapeInstance>(node->GetInfo()->GetGeometry()->CreateCollisionTree(optimize));
				}
				instance->Serialize(&dynamicBody->m_shapeInstance);
			}
		}
		else if (!strcmp(keyword, "xform"))
		{
			// skip these nodes.
		}
		else
		{
			ndAssert(0);
		}
	}
	return true;
}

bool ParcelContext::ProcessCloseLoops(const UsdPrim& prim)
{
	const PrimSpec* const spec = prim.GetPrimSpec();

	ndString nameType(spec->type_name().c_str());
	nameType.ToLower();

	const char* const keyword = nameType.GetStr();
	bool test = !strcmp(keyword, "physicscollisiongroup") ? true : false;

	ndSharedPtr<ndMesh> rootMesh(m_mesh);
	if (test)
	{
		std::vector<std::string> relationsShipNames(spec->relationship_names());
		for (ndInt32 k = 0; k < relationsShipNames.size(); ++k)
		{
			ndString relName(relationsShipNames[k].c_str());
			relName.ToLower();
			if (relName == "physics:filteredgroups")
			{
				// steps
				// for each group in otherPrim listed
				//     for each node in prepend rel collection:colliders:includes
				//         for each node = othetPime rel collection:colliders:includes
				//            made a pair        

				const std::vector<Path>* const selfIncludes = spec->relationship("collection:colliders:includes");
				const std::vector<Path>* const filteredGroups = spec->relationship(relationsShipNames[k]);
				if (selfIncludes && filteredGroups)
				{
					for (size_t g = 0; g < filteredGroups->size(); ++g)
					{
						const UsdPrim otherPrim = m_stage->GetPrimAtPath((*filteredGroups)[g]);
						const PrimSpec* const otherSpec = otherPrim.GetPrimSpec();
						const std::vector<Path>* const otherIncludes = otherSpec ? otherSpec->relationship("collection:colliders:includes") : nullptr;
						if (otherIncludes)
						{
							for (size_t i = 0; i < selfIncludes->size(); ++i)
							{
								ndString pathName0((*selfIncludes)[i].c_str());
								ndString name0(pathName0.SubString(pathName0.FindReverse("/") + 1));
								const ndMesh* const node0 = rootMesh->FindByName(name0);

								for (size_t j = 0; j < otherIncludes->size(); ++j)
								{
									ndString pathName1((*otherIncludes)[j].c_str());
									ndString name1(pathName1.SubString(pathName1.FindReverse("/") + 1));
									const ndMesh* const node1 = rootMesh->FindByName(name1);
									if (node0 && node1 && (node0 != node1))
									{
										CollidinPairKey pairKey(node0, node1);
										m_collisionFilter.Remove(pairKey);
									}
								}
							}
						}
					}
				}
			}
			else if (relName == "collection:colliders:includes")
			{ 
				// ignore 
			}
			else
			{
				ndAssert(0);
			}
		}
	}
	else if (Find(spec))
	{
		const ParcelContext::ndNode* const node = Find(spec);

		ndSharedPtr<ndMesh> node1(node->GetInfo());
		std::vector<std::string> relationsShipNames(spec->relationship_names());
		for (ndInt32 i = 0; i < relationsShipNames.size(); ++i)
		{
			ndString relName(relationsShipNames[i].c_str());
			relName.ToLower();
			if (relName == "physics:filteredpairs")
			{
				const std::vector<Path>* const path = spec->relationship(relationsShipNames[i]);
				for (ndInt32 j = 0; j < path->size(); ++j)
				{
					ndString pathName((*path)[j].c_str());
					ndString name0(pathName.SubString(pathName.FindReverse("/") + 1));
					ndMesh* const node0(rootMesh->FindByName(name0));
					CollidinPairKey pairKey(node0, *node1);
					m_collisionFilter.Remove(pairKey);
				}
			}
			else if (relName == "material:binding:physics")
			{
				// do nothing
			}
			else
			{
				ndAssert(0);
			}
		}
	}

	return true;
}

void ParcelContext::ReadConfigParameters()
{
	// get the root Layer's LayerMetas struct:
	const LayerMeta& metas = m_stage->GetRootLayer()->meta();

	m_worldRootNode = metas.defaultPrim.c_str();
	m_metersPerUnit = ndFloat32(metas.metersPerUnit);
	m_kilogramPerUnit = ndFloat32(metas.kilogramsPerUnit);

	//m_metersPerUnit = 1.0f;

	ndString upaxis(metas.upAxis.c_str());
	upaxis.ToLower();
	if (upaxis == "z")
	{
		m_cordinateRotation = ndPitchMatrix(ndFloat32(-90.0f) * ndDegreeToRad);
	}
}

void ParcelContext::BuildComplementCollidingPairs()
{
	ndArray<ndMesh*> bodies;
	auto GetBodies = [&](ndMesh* const node)
	{
		if (node->GetRigidBody())
		{
			bodies.PushBack(node);
		}
	};
	if (m_mesh)
	{
		m_mesh->NodeIterator(GetBodies);
	}

	for (ndInt32 i = 0; i < bodies.GetCount(); ++i)
	{
		for (ndInt32 j = i + 1; j < bodies.GetCount(); ++j)
		{
			// for now just register a colliding pair
			CollidinPairKey pairKey(bodies[i], bodies[j]);
			m_collisionFilter.Insert(0, pairKey);
		}
	}
}

void ParcelContext::SaveCollidingPairs()
{
	ndCollidingPairs* const collidingPairs = m_mesh->GetCollingPairs();

	while (m_collisionFilter.GetCount())
	{
		ndTree<ndInt32, CollidinPairKey>::ndNode* const node = m_collisionFilter.GetRoot();
		const CollidinPairKey& key = node->GetKey();
		ndSharedPtr<ndMeshCollidingPair> pair(new ndMeshCollidingPair(key.m_nodeA, key.m_nodeB));
		collidingPairs->m_collidingPairs.Append(pair);
		m_collisionFilter.Remove(node);
	}
}

void ParcelContext::ApplyTransforms()
{
	if (!m_mesh)
	{
		return;
	}

	// scale mesh
	ndMatrix scaleMatrx(ndGetIdentityMatrix());
	scaleMatrx[0][0] = m_metersPerUnit;
	scaleMatrx[1][1] = m_metersPerUnit;
	scaleMatrx[2][2] = m_metersPerUnit;
	m_mesh->ApplyTransform(scaleMatrx * m_cordinateRotation);
}

bool ParcelContext::ProcessJoints(const UsdPrim& prim)
{
	const PrimSpec* const spec = prim.GetPrimSpec();
	ndAssert(spec);

	ndString nameType(spec->type_name().c_str());
	nameType.ToLower();

	// 1. Preset 6-bit DOF lock mask for concrete USD joint types
	//    bits 0..2 = transX, transY, transZ
	//    bits 3..5 = rotX,   rotY,   rotZ
	enum DofBit
	{
		kTransX = 1 << 0,
		kTransY = 1 << 1,
		kTransZ = 1 << 2,
		kRotX = 1 << 3,
		kRotY = 1 << 4,
		kRotZ = 1 << 5,
		kTransAll = kTransX | kTransY | kTransZ,
		kRotAll = kRotX | kRotY | kRotZ,
		kAllDofs = kTransAll | kRotAll
	};

	uint8_t lockMask = 0;
	ndString primaryAxis("x");

	if (nameType == "physicsfixedjoint")
	{
		lockMask = kAllDofs;
	}
	else if (nameType == "physicssphericaljoint")
	{
		lockMask = kTransAll;
	}
	else if (nameType == "physicsrevolutejoint")
	{
		// Default axis in USD is "X"; updated below if physics:axis is authored
		lockMask = kAllDofs & ~kRotX;
	}
	else if (nameType == "physicsprismaticjoint")
	{
		lockMask = kAllDofs & ~kTransX;
	}
	else if (nameType == "physicsdistancejoint")
	{
		// Distance joint leaves rotations free and constrains radial distance
		lockMask = 0;
	}
	else if (nameType == "physicsjoint")
	{
		// Generic D6 joint: starts with all 6 DOFs free; limit:low > limit:high locks each axis
		lockMask = 0;
	}
	else
	{
		return true;
	}

	// 2. Resolve body0 and body1 relationships
	const ndMesh* node0 = nullptr;
	const ndMesh* node1 = nullptr;
	if (spec->has_relationship_data())
	{
		const std::vector<Path>* const body0Targets = spec->relationship("physics:body0");
		if (body0Targets && !body0Targets->empty())
		{
			const UsdPrim body0Prim = m_stage->GetPrimAtPath((*body0Targets)[0]);
			const ParcelContext::ndNode* const n0 = body0Prim.GetPrimSpec() ? Find(body0Prim.GetPrimSpec()) : nullptr;
			node0 = n0 ? *n0->GetInfo() : nullptr;
		}

		const std::vector<Path>* const body1Targets = spec->relationship("physics:body1");
		if (body1Targets && !body1Targets->empty())
		{
			const UsdPrim body1Prim = m_stage->GetPrimAtPath((*body1Targets)[0]);
			const ParcelContext::ndNode* const n1 = body1Prim.GetPrimSpec() ? Find(body1Prim.GetPrimSpec()) : nullptr;
			node1 = n1 ? *n1->GetInfo() : nullptr;
		}
	}
	ndAssert(node0);
	ndAssert(node1);

	// Need at least one valid dynamic child node to attach the joint
	if (!node1 && !node0)
	{
		return true;
	}

	// 3. Parse local frames, axis, limits, and drive attributes
	ndVector localPos0(ndVector::m_wOne);
	ndVector localPos1(ndVector::m_wOne);
	ndQuaternion localRot0;
	ndQuaternion localRot1;

	bool hasLow[6] = { false, false, false, false, false, false };
	bool hasHigh[6] = { false, false, false, false, false, false };
	ndFloat32 limitLow[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
	ndFloat32 limitHigh[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
	bool collisionEnabled = false;

	auto AxisIndex = [](const ndString& axisName) -> ndInt32
	{
		if (axisName == "transx") return 0;
		if (axisName == "transy") return 1;
		if (axisName == "transz") return 2;
		if (axisName == "rotx")   return 3;
		if (axisName == "roty")   return 4;
		if (axisName == "rotz")   return 5;
		return -1;
	};

	const PropIndex& propertyIndex = spec->properties();
	const PropNameTable& propertyNames = GetPropNameTable();
	const std::vector<PropSlot>& slots = propertyIndex.slots();
	for (size_t i = 0; i < slots.size(); ++i)
	{
		const PropSlot& slot = slots[i];
		ndString proName(std::string(propertyNames.get(slot.name_id)).c_str());
		proName.ToLower();

		if (proName == "physics:localpos0")
		{
			localPos0 = GetVector3(spec, slot.name_id) | ndVector::m_wOne;
		}
		else if (proName == "physics:localpos1")
		{
			localPos1 = GetVector3(spec, slot.name_id) | ndVector::m_wOne;
		}
		else if (proName == "physics:localrot0")
		{
			ndVector q(GetVector4(spec, slot.name_id));
			localRot0 = ndQuaternion(ndFloat32(q[1]), ndFloat32(q[2]), ndFloat32(q[3]), ndFloat32(q[0]));
		}
		else if (proName == "physics:localrot1")
		{
			ndVector q(GetVector4(spec, slot.name_id));
			localRot1 = ndQuaternion(ndFloat32(q[1]), ndFloat32(q[2]), ndFloat32(q[3]), ndFloat32(q[0]));
		}
		else if (proName == "physics:axis")
		{
			const StringView& token = spec->property_value(slot.name_id)->as_token();
			primaryAxis = token.c_str();
			primaryAxis.ToLower();
			if (nameType == "physicsrevolutejoint")
			{
				const uint8_t freeBit = (primaryAxis == "y") ? kRotY : ((primaryAxis == "z") ? kRotZ : kRotX);
				lockMask = kAllDofs & ~freeBit;
			}
			else if (nameType == "physicsprismaticjoint")
			{
				const uint8_t freeBit = (primaryAxis == "y") ? kTransY : ((primaryAxis == "z") ? kTransZ : kTransX);
				lockMask = kAllDofs & ~freeBit;
			}
		}
		else if (proName == "physics:collisionenabled")
		{
			collisionEnabled = *spec->property_value(slot.name_id)->as_bool();
		}
		else if (proName.Find("limit:") == 0)
		{
			// Format: "limit:<axis>:physics:low" or "limit:<axis>:physics:high"
			const ndInt32 firstColon = proName.Find(":");
			const ndInt32 secondColon = proName.Find(":", firstColon + 1);
			if (secondColon > firstColon)
			{
				const ndString axisStr = proName.SubString(firstColon + 1, secondColon - firstColon - 1);
				const ndInt32 idx = AxisIndex(axisStr);
				if (idx >= 0)
				{
					const ndFloat32 val = GetFloat(spec, slot.name_id);
					if (proName.Find(":low") > 0)
					{
						hasLow[idx] = true;
						limitLow[idx] = val;
					}
					else if (proName.Find(":high") > 0)
					{
						hasHigh[idx] = true;
						limitHigh[idx] = val;
					}
				}
			}
		}
		else if (proName == "physics:lowerlimit")
		{
			// Concrete Revolute / Prismatic joint single-axis lower limit
			const ndInt32 idx = (nameType == "physicsprismaticjoint")
				? ((primaryAxis == "y") ? 1 : ((primaryAxis == "z") ? 2 : 0))
				: ((primaryAxis == "y") ? 4 : ((primaryAxis == "z") ? 5 : 3));
			hasLow[idx] = true;
			limitLow[idx] = GetFloat(spec, slot.name_id);
		}
		else if (proName == "physics:upperlimit")
		{
			const ndInt32 idx = (nameType == "physicsprismaticjoint")
				? ((primaryAxis == "y") ? 1 : ((primaryAxis == "z") ? 2 : 0))
				: ((primaryAxis == "y") ? 4 : ((primaryAxis == "z") ? 5 : 3));
			hasHigh[idx] = true;
			limitHigh[idx] = GetFloat(spec, slot.name_id);
		}
		else if (proName.Find("drive:") == 0)
		{
			// Optional: parse stiffness / damping / targetVelocity / targetPosition
		}
	}

	// Update lockMask for any D6 axis where low > high (USD locked DOF convention)
	for (ndInt32 axis = 0; axis < 6; ++axis)
	{
		if (hasLow[axis] && hasHigh[axis] && (limitLow[axis] > limitHigh[axis]))
		{
			lockMask |= (1 << axis);
		}
	}

	// Disable collisions between the two joined bodies unless collisionEnabled == true
	if (!collisionEnabled && node0 && node1)
	{
		CollidinPairKey pairKey(node0, node1);
		m_collisionFilter.Remove(pairKey);
	}

	// 4. Build local frames and align Newton's X-pin/slider axis to USD's free axis
	ndMatrix frame0(ndCalculateMatrix(localRot0, localPos0));
	ndMatrix frame1(ndCalculateMatrix(localRot1, localPos1));

	// Helper rotation aligning Newton's local X axis onto USD's free axis (X, Y, or Z)
	auto AlignXToAxis = [](uint8_t freeMask) -> ndMatrix
	{
		if ((freeMask & kRotY) || (freeMask & kTransY))
		{
			// Rotate +X -> +Y (+90 deg around Z)
			return ndRollMatrix(ndFloat32(90.0f) * ndDegreeToRad);
		}
		if ((freeMask & kRotZ) || (freeMask & kTransZ))
		{
			// Rotate +X -> +Z (-90 deg around Y)
			return ndYawMatrix(ndFloat32(-90.0f) * ndDegreeToRad);
		}
		return ndGetIdentityMatrix();
	};

	const uint8_t freeMask = (~lockMask) & kAllDofs;
	ndSharedPtr<ndMeshJoint> meshJoint(nullptr);

	switch (lockMask)
	{
		case kAllDofs: // 0b111111 -> Fixed joint
		{
			ndAssert(0);
			//meshJoint = ndSharedPtr<ndMeshJoint>(new ndMeshJointFix6dof(frame0, frame1));
			break;
		}

		case (kAllDofs & ~kRotX): // 0b110111 -> Hinge around X
		case (kAllDofs & ~kRotY): // 0b101111 -> Hinge around Y
		case (kAllDofs & ~kRotZ): // 0b011111 -> Hinge around Z
		{
			const ndMatrix align(AlignXToAxis(freeMask));
			frame0 = align * frame0;
			frame1 = align * frame1;

			//const ndMesh* const owner = GetOwner(node0, node1);
			//if (owner->GetAsCloseLoopConstraints())
			//{
			//
			//}
			//else
			//{
			//
			//}
			
			//ndJointHinge joint (frame0, frame1, ld, ndBodyKinematic* const parent)
			ndMeshJointHinge* const hinge = new ndMeshJointHinge(node0);
			hinge->m_localFrame0 = frame0;
			hinge->m_localFrame1 = frame1;

			const ndInt32 rotIdx = (freeMask & kRotY) ? 4 : ((freeMask & kRotZ) ? 5 : 3);
			if (hasLow[rotIdx] && hasHigh[rotIdx] && (limitLow[rotIdx] <= limitHigh[rotIdx]))
			{
				ndAssert(0);
				hinge->m_axis.m_minLimit = limitLow[rotIdx] * ndDegreeToRad;
				hinge->m_axis.m_maxLimit = limitHigh[rotIdx] * ndDegreeToRad;
			}
			meshJoint = ndSharedPtr<ndMeshJoint>(hinge);
			break;
		}

		case (kAllDofs & ~kTransX): // 0b111110 -> Slider along X
		case (kAllDofs & ~kTransY): // 0b111101 -> Slider along Y
		case (kAllDofs & ~kTransZ): // 0b111011 -> Slider along Z
		{
			ndAssert(0);
			//const ndMatrix align(AlignXToAxis(freeMask));
			//frame0 = align * frame0;
			//frame1 = align * frame1;
			//
			//ndMeshJointSlider* const slider = new ndMeshJointSlider(frame0, frame1);
			//const ndInt32 transIdx = (freeMask & kTransY) ? 1 : ((freeMask & kTransZ) ? 2 : 0);
			//if (hasLow[transIdx] && hasHigh[transIdx] && (limitLow[transIdx] <= limitHigh[transIdx]))
			//{
			//	// Note: scaled by m_metersPerUnit later if ApplyTransforms scales joint limits, or scale here
			//	slider->m_minDistance = limitLow[transIdx] * m_metersPerUnit;
			//	slider->m_maxDistance = limitHigh[transIdx] * m_metersPerUnit;
			//}
			//meshJoint = ndSharedPtr<ndMeshJoint>(slider);
			break;
		}

		case kTransAll: // 0b000111 -> Spherical (Ball and Socket)
		{
			ndAssert(0);
			//ndMeshJointSpherical* const spherical = new ndMeshJointSpherical(frame0, frame1);
			//meshJoint = ndSharedPtr<ndMeshJoint>(spherical);
			break;
		}
		case (kAllDofs & ~(kRotX | kRotY)): // Double hinge (X & Y free)
		case (kAllDofs & ~(kRotX | kRotZ)): // Double hinge (X & Z free)
		case (kAllDofs & ~(kRotY | kRotZ)): // Double hinge (Y & Z free)
		{
			ndAssert(0);
			// Pin 0 along first free axis in frame0, Pin 1 along second free axis in frame1
			//const uint8_t firstAxis = (freeMask & kRotX) ? kRotX : kRotY;
			//const uint8_t secondAxis = (freeMask & kRotZ) ? kRotZ : kRotY;
			//frame0 = AlignXToAxis(firstAxis) * frame0;
			//frame1 = AlignXToAxis(secondAxis) * frame1;
			//meshJoint = ndSharedPtr(new ndMeshJointDoubleHinge(frame0, frame1));
			break;
		}
		default:
		{
			// General multi-DOF joint fallback
			// ndAssert(0);
			//meshJoint = ndSharedPtr(new ndMeshJointFix6dof(frame0, frame1));
			break;
		}
	}

	auto IsLoopJoint = [&](const ndMesh* const node0, const ndMesh* const node1)
	{
		//return m_mesh->GetLoopJoints();
		return true;
	};

	if (IsLoopJoint(node0, node1))
	{
		ndSharedPtr<ndMeshLoopJoint> loop (new ndMeshLoopJoint (m_mesh->GetLoopJoints(), meshJoint, const_cast<ndMesh*>(node0), const_cast<ndMesh*>(node1)));
		m_mesh->GetLoopJoints()->AddLoopJoint(loop);
	}
	else
	{
		ndAssert(0);
	}

	return true;
}