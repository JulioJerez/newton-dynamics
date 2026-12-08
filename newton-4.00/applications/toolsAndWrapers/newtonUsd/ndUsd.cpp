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
	ParcelContext()
		:ndTree<ndSharedPtr<ndMesh>, const PrimSpec*>()
		,m_mesh(nullptr)
	{
	}

	ndSharedPtr<ndMesh> m_mesh;
};

// nodes handle by the loader
// 
// Xform
// Mesh
// Sphere
// Cube
// Cone
// Cylinder
// Capsule

// PhysicsRigidBodyAPI
// PhysicsCollisionAPI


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
// PhysicsMassAPI | API(single) | done | Struct + enum registered |
// PhysicsFilteredPairsAPI | API(single) | done | Struct + enum registered |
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


bool TraverseNode(void* context, const UsdPrim& prim)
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
		ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);

		const ParcelContext::ndNode* node = filter.Find(spec);
		if (!node)
		{
			ndSharedPtr<ndMesh> childNode(new ndMesh());
			node = filter.Insert(childNode, spec);
			if (!filter.m_mesh)
			{
				filter.m_mesh = childNode;
			}
		}

		UsdPrim parent(prim.GetParent());
		const PrimSpec* const parentSpec = parent.GetPrimSpec();
		if (parentSpec)
		{
			const ParcelContext::ndNode* const parentNode = filter.Find(parentSpec);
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

		ndVector scale(ndVector::m_one);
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
				ndFloat32 size = ndFloat32(*spec->property_value(slot.name_id)->as_double());
				scale = ndVector(size);
			}
			else if (proName == "physics:mass")
			{
				ndFloat32 mass = *spec->property_value(slot.name_id)->as_float();
				if (mass > ndFloat32(0.0f))
				{
					dynamicBody->m_invMass = ndFloat32(1.0f) / mass;
				}
			}
			else if (proName == "physics:centerofmass")
			{
				ndAssert(dynamicBody);
				const float* const values = spec->property_value(slot.name_id)->as_float3();
				ndVector com(ndFloat32(values[0]), ndFloat32(values[1]), ndFloat32(values[2]), ndFloat32(0.0f));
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
				const float* const values = spec->property_value(slot.name_id)->as_float3();
				scale = ndVector(ndFloat32(values[0]), ndFloat32(values[1]), ndFloat32(values[2]), ndFloat32(0.0f));
			}
			else if (proName == "xformop:translate")
			{
				ndMatrix matrix (node->GetInfo()->GetMatrix());
				const double* const values = spec->property_value(slot.name_id)->as_double3();
				matrix.m_posit.m_x = ndFloat32(values[0]);
				matrix.m_posit.m_y = ndFloat32(values[1]);
				matrix.m_posit.m_z = ndFloat32(values[2]);
				node->GetInfo()->SetMatrix(matrix);
			}
			else if (proName == "xformoporder")
			{
				const StringArrayView& tokens = spec->property_value(slot.name_id)->as_token_array();
				for (size_t j = 0; j < tokens.size(); ++j)
				{
					ndString opName((*tokens)[j].c_str());
					opName.ToLower();
				
					if ((opName == "xformop:scale") ||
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

		// proccess any data collected during the parsing of the node properties.
		ndMesh::ndPrimitveTypeParameters primitiveParamerers;
		if (!strcmp(keyword, "cube"))
		{
			primitiveParamerers.m_box.m_x = scale.m_x;
			primitiveParamerers.m_box.m_y = scale.m_y;
			primitiveParamerers.m_box.m_z = scale.m_z;
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_cube);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeBox* const shapePtr = new ndMeshCollisionShapeBox();
				shapePtr->m_x = 0.5f * scale.m_x;
				shapePtr->m_y = 0.5f * scale.m_y;
				shapePtr->m_z = 0.5f * scale.m_z;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
			}
		}
		if (!strcmp(keyword, "sphere"))
		{
			primitiveParamerers.m_sphere.m_radius = scale.m_x;
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_sphere);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeSphere* const shapePtr = new ndMeshCollisionShapeSphere();
				shapePtr->m_radius = 0.5f * scale.m_x;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
			}
		}
		else if (!strcmp(keyword, "mesh"))
		{
			ndAssert(faceVertexArray.GetCount());

			scale.m_w = ndFloat32(0.0f);

			// we have a visual mesh, build the mesh effect
			auto CreateGeometry = [&]()
			{
				ndInt32 indexStart = 0;
				ndSharedPtr<ndMeshEffect> meshEffect(new ndMeshEffect);
				ndArray<ndMeshEffect::ndMaterial>& materials = meshEffect->GetMaterials();
				materials.PushBack(ndMeshEffect::ndMaterial());
				meshEffect->BeginBuild();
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
						meshEffect->AddPoint(point.m_x, point.m_y, point.m_z);
						meshEffect->AddNormal(normal.m_x, normal.m_y, normal.m_z);
						meshEffect->AddUV0(uv.m_x, uv.m_y);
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

int main(int argc, char** argv)
{
	if (argc < 2)
	{
		printf("usage usdToMesh [usd_src_file]\n");
		return 1;
	}

	const ndString src(argv[1]);
	ndString ndExt (src.GetExtension());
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

	ParcelContext filter;
	stage.Traverse(&filter, TraverseNode);

	// test saving the mesh 
	if (*filter.m_mesh)
	{ 
		ndString path(src.GetPath() + src.GetName() + ".nd");
		ndMeshLoader loader(filter.m_mesh);
		loader.SaveMesh(path);
	}

	return 0;
}


