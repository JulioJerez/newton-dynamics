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
		ReadConfiParameters();
		stage.Traverse(this, ProcessHierarchy);
		BuildComplementCollidingPairs();
		stage.Traverse(this, ProcessCloseLoops);
		SaveCollidingPairs();

		ApplyTransforms();
	}

	bool ProcessHierarchy(const UsdPrim& prim);
	bool ProcessCloseLoops(const UsdPrim& prim);

	void ApplyTransforms()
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

	void ReadConfiParameters()
	{
		// get the root Layer's LayerMetas struct:
		const LayerMeta& metas = m_stage->GetRootLayer()->meta();

		m_worldRootNode = metas.defaultPrim.c_str();
		m_metersPerUnit = ndFloat32(metas.metersPerUnit);
		m_kilogramPerUnit = ndFloat32(metas.kilogramsPerUnit);
		ndString upaxis(metas.upAxis.c_str());
		upaxis.ToLower();
		if (upaxis == "z")
		{
			m_cordinateRotation = ndPitchMatrix(ndFloat32(-90.0f) * ndDegreeToRad);
		}
		else if (upaxis == "y")
		{
			ndAssert(0);
		}
		else
		{
			ndAssert(0);
		}
	}

	static bool ProcessHierarchy(void* context, const UsdPrim& prim)
	{
		ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
		return filter.ProcessHierarchy(prim);
	}

	static bool ProcessCloseLoops(void* context, const UsdPrim& prim)
	{
		ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
		return filter.ProcessCloseLoops(prim);
	}

	void BuildComplementCollidingPairs()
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

	void SaveCollidingPairs()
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
				// debug this later
				shapePtr->m_x = scale.m_x;
				shapePtr->m_y = scale.m_y;
				shapePtr->m_z = scale.m_z;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
			}
		}
		else if (!strcmp(keyword, "sphere"))
		{
			primitiveParamerers.m_sphere.m_radius = scale.m_x;
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_sphere);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeSphere* const shapePtr = new ndMeshCollisionShapeSphere();
				// debug this later
				shapePtr->m_radius = scale.m_x;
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
