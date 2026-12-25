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
	ParcelContext(Stage& stage)
		:ndTree<ndSharedPtr<ndMesh>, const PrimSpec*>()
		,m_cordinateRotation(ndGetIdentityMatrix())
		,m_stage(&stage)
		,m_worldRootNode("")
		,m_mesh(new ndMesh())
		,m_collisionOnlyNodes()
		,m_collisionPairsFilter()
		,m_metersPerUnit(ndFloat32(1.0f))
		,m_kilogramPerUnit(ndFloat32(1.0f))
	{
		ReadConfigParameters();
		m_mesh->SetName("dommyRoot");

		stage.Traverse(this, ProcessHierarchy);
		stage.Traverse(this, ProcessJoints);

		ApplyTransforms();
		CollapseCollisionOnlyNodes();

		BuildComplementCollidingPairs();
		stage.Traverse(this, ProcessCloseLoops);
		stage.Traverse(this, ProcessJointCollision);

		SaveCollidingPairs();

		ApplyMassDistribution();
		AcyclicGraphFixup();
	}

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

	void ApplyTransforms();
	void AcyclicGraphFixup();
	void SaveCollidingPairs();
	void ReadConfigParameters();
	void ApplyMassDistribution();
	void CollapseCollisionOnlyNodes();
	void BuildComplementCollidingPairs();

	bool ProcessJoints(const UsdPrim& prim);
	bool ProcessHierarchy(const UsdPrim& prim);
	bool ProcessCloseLoops(const UsdPrim& prim);
	bool ProcessJointCollision(const UsdPrim& prim);

	static bool ProcessJoints(void* context, const UsdPrim& prim);
	static bool ProcessHierarchy(void* context, const UsdPrim& prim);
	static bool ProcessCloseLoops(void* context, const UsdPrim& prim);
	static bool ProcessJointCollision(void* context, const UsdPrim& prim);

	ndFloat32 GetFloat(const PrimSpec* const spec, PropNameId id) const;
	ndMatrix GetMatrix(const PrimSpec* const spec, PropNameId id) const;
	ndVector GetVector3(const PrimSpec* const spec, PropNameId id) const;
	ndVector GetVector4(const PrimSpec* const spec, PropNameId id) const;

	ndMatrix m_cordinateRotation;
	const Stage* m_stage;
	ndString m_worldRootNode;
	ndString m_articulationRootNode;
	ndSharedPtr<ndMesh> m_mesh;
	ndTree<ndFloat32, const ndMesh*> m_explictMass;
	ndTree<ndInt32, const ndMesh*> m_collisionOnlyNodes;
	ndTree<ndInt32, CollidinPairKey> m_collisionPairsFilter;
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

// PhysicsScene
// PhysicsMassAPI
// PhysicsFixedJoint
// PhysicsRevoluteJoint
// PhysicsPrismaticJoint
// PhysicsRigidBodyAPI
// PhysicsCollisionAPI
// PhysicsCollisionGroup
// PhysicsMeshCollisionAPI
// PhysicsFilteredPairsAPI

// node not handle at this time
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

// PhysicsJoint | concrete | done | Generic D6 joint(all DOFs free) |
// PhysicsSphericalJoint | concrete | done | |
// PhysicsDistanceJoint | concrete | done | |
// PhysicsMaterialAPI | API(single) | done | |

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
void Debug(const char* const path)
{
	char* names[] =
	{
		"joint.usda",
		"sphere.usda",
		"capsule.usda",
		"boxBox.usda",
		"boxQuad.usda",
		"pairFilters.usda",
		"nestedJoint.usda",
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
#else
void Debug(const char* const)
{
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
	if (filter.m_mesh->GetChildren().GetCount())
	{
		ndString path(src.GetPath() + src.GetName() + ".nd");
		ndMeshLoader loader(filter.m_mesh);
		loader.SaveMesh(path);
	}

	Debug(src.GetPath().GetStr());
	return 0;
}

bool ParcelContext::ProcessHierarchy(void* context, const UsdPrim& prim)
{
	ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
	return filter.ProcessHierarchy(prim);
}

bool ParcelContext::ProcessJoints(void* context, const UsdPrim& prim)
{
	ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
	return filter.ProcessJoints(prim);
}

bool ParcelContext::ProcessCloseLoops(void* context, const UsdPrim& prim)
{
	ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
	return filter.ProcessCloseLoops(prim);
}

bool ParcelContext::ProcessJointCollision(void* context, const UsdPrim& prim)
{
	ParcelContext& filter = *reinterpret_cast<ParcelContext*>(context);
	return filter.ProcessJointCollision(prim);
}

ndFloat32 ParcelContext::GetFloat(const PrimSpec* const spec, PropNameId id) const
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

ndVector ParcelContext::GetVector3(const PrimSpec* const spec, PropNameId id) const
{
	const float* const q = spec->property_value(id)->as_float3();
	if (q)
	{
		return ndVector(q[0], q[1], q[2], ndReal(0.0f));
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

ndVector ParcelContext::GetVector4(const PrimSpec* const spec, PropNameId id) const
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

ndMatrix ParcelContext::GetMatrix(const PrimSpec* const spec, PropNameId id) const
{
	const float* const q = spec->property_value(id)->as_matrix4f();
	if (q)
	{
		ndMatrix matrix;
		for (ndInt32 i = 0; i < 16; ++i)
		{
			matrix[i / 4][i & 3] = ndFloat32(q[i]);
		}
		return matrix;
	}
	else
	{
		const double* const qd = spec->property_value(id)->as_matrix4d();
		if (qd)
		{
			ndMatrix matrix;
			for (ndInt32 i = 0; i < 16; ++i)
			{
				matrix[i / 4][i & 3] = ndFloat32(qd[i]);
			}
			return matrix;
		}
	}
	return ndGetIdentityMatrix();
}

bool ParcelContext::ProcessHierarchy(const UsdPrim& prim)
{
	const PrimSpec* const spec = prim.GetPrimSpec();
	ndAssert(spec);
	ndString nameType(spec->type_name().c_str());
	nameType.ToLower();

	// skip un iteresting nodes
	const char* const keyword = nameType.GetStr();
	bool test = !strcmp(keyword, "") ? true : false;
	test = test || !strcmp(keyword, "xform") ? true : false;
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
		}

		const ndString name(spec->name().c_str());
		node->GetInfo()->SetName(name);

		UsdPrim parent(prim.GetParent());
		const PrimSpec* const parentSpec = parent.GetPrimSpec();
		if (parentSpec)
		{
			const ParcelContext::ndNode* const parentNode = Find(parentSpec);
			if (!parentNode)
			{
				return true;
			}
			parentNode->GetInfo()->AddChild(node->GetInfo());
		}
		else
		{
			m_mesh->AddChild(node->GetInfo());
		}

		bool m_hasRididBody = false;
		bool m_hasCollission = false;
		bool m_hasExplicitMass = false;

		ndMeshBodyDynamic* dynamicBody = nullptr;
		const PrimMetadata& metaData = spec->meta();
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
					!strcmp(keyword, "PhysicsMeshCollisionAPI") ||
					!strcmp(keyword, "PhysicsArticulationRootAPI"))
				{
					// this node has physcis attributes, make a default rigid body
					if (!dynamicBody)
					{
						dynamicBody = new ndMeshBodyDynamic(*node->GetInfo());
						ndSharedPtr<ndMeshBody> rigidBody(dynamicBody);
						node->GetInfo()->SetRigidBody(rigidBody);

						// add a null collision as place holder
						ndMeshCollisionShapeNull* const shapePtr = new ndMeshCollisionShapeNull();
						ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
						dynamicBody->m_shapeInstance.m_shape = shape;
					}

					if (!strcmp(keyword, "PhysicsRigidBodyAPI"))
					{
						m_hasRididBody = true;
					}

					if (!strcmp(keyword, "PhysicsCollisionAPI") || 
						!strcmp(keyword, "PhysicsMeshCollisionAPI"))
					{
						m_hasCollission = true;
					}

					if (!strcmp(keyword, "PhysicsMassAPI"))
					{
						m_hasExplicitMass = true;
					}

					if (!strcmp(keyword, "PhysicsArticulationRootAPI"))
					{
						m_articulationRootNode = name;
					}
				}
				else if (!strcmp(keyword, "ShadowAPI"))
				{
					// do nothing
				}
				else
				{
					ndAssert(0);
				}
			}
		}

		if (dynamicBody)
		{
			// Default USD density (1000.0 kg/m^3); 
			// overridden below if physics:density or physics:mass is authored
			dynamicBody->m_invMass.m_w = 1000.0f;
		}

		if (m_hasCollission && !m_hasRididBody)
		{
			m_collisionOnlyNodes.Insert(0, *node->GetInfo());
		}

		ndFloat32 meshSize = ndFloat32(1.0f);
		ndFloat32 boxSize = ndFloat32(1.0f);
		ndFloat32 sphereRadius = ndFloat32(0.5f);
		ndFloat32 cylinderHeight = ndFloat32(2.0f);
		ndVector transfromScale(1.0f);
		ndQuaternion rotation;
		ndVector translation (ndVector::m_wOne);
		ndMatrix constructionMatrix (ndYawMatrix(ndFloat32(90.0f) * ndDegreeToRad));

		ndArray<ndVector> uvArray;
		ndArray<ndVector> normalsArray;
		ndArray<ndBigVector> pointsArray;
		ndArray<ndInt32> uvIndices;
		ndArray<ndInt32> normalIndices;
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
			//ndExpandTraceMessage("%s\n", proName.GetStr());
		
			if (proName == "size")
			{
				boxSize = GetFloat(spec, slot.name_id);
			}
			else if (proName == "radius")
			{
				sphereRadius = GetFloat(spec, slot.name_id);
			}
			else if (proName == "axis")
			{
				ndString axixdir (spec->property_value(slot.name_id)->as_token().c_str());
				axixdir.ToLower();
				if (axixdir == "x")
				{
					constructionMatrix = ndGetIdentityMatrix();
				}
				else if (axixdir == "y")
				{
					constructionMatrix = ndRollMatrix(ndFloat32(90.0f)* ndDegreeToRad);
				}
			}
			else if (proName == "height")
			{
				cylinderHeight = GetFloat(spec, slot.name_id);
			}
			else if (proName == "physics:mass")
			{
				ndFloat32 mass = m_kilogramPerUnit * GetFloat (spec, slot.name_id);
				if (mass > ndFloat32(0.0f))
				{
					ndAssert(dynamicBody);
					dynamicBody->m_invMass.m_w = ndFloat32(1.0f) / mass;
					m_explictMass.Insert(0.0f, *node->GetInfo());
				}
			}
			else if (proName == "physics:kinematicenabled")
			{
				const bool* const state = spec->property_value(slot.name_id)->as_bool();
				if (state && *state)
				{
					ndAssert(dynamicBody);
					dynamicBody->m_invMass.m_w = ndFloat32 (0.0f);
					m_explictMass.Insert(0.0f, *node->GetInfo());
				}
			}
			else if (proName == "physics:density")
			{
				// using m_invMass to satore the volume density
				ndFloat32 density = GetFloat(spec, slot.name_id);
				dynamicBody->m_invMass.m_w = density * m_kilogramPerUnit / (m_metersPerUnit * m_metersPerUnit * m_metersPerUnit);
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
			else if (proName == "xformop:rotatexyz")
			{
				ndVector euler(GetVector3(spec, slot.name_id));
				euler = euler.Scale(ndDegreeToRad);
				ndMatrix matrix(ndPitchMatrix(euler.m_x)* ndYawMatrix(euler.m_y)* ndRollMatrix(euler.m_z));
				rotation = matrix;
			}
			else if (proName == "xformop:rotateyxz")
			{
				ndVector euler(GetVector3(spec, slot.name_id));
				euler = euler.Scale(ndDegreeToRad);
				ndMatrix matrix(ndYawMatrix(euler.m_y) * ndPitchMatrix(euler.m_x) * ndRollMatrix(euler.m_z));
				rotation = matrix;
			}
			else if (proName == "xformop:rotatezyx")
			{
				ndVector euler(GetVector3(spec, slot.name_id));
				euler = euler.Scale(ndDegreeToRad);
				ndMatrix matrix(ndRollMatrix(euler.m_z) * ndYawMatrix(euler.m_y)* ndPitchMatrix(euler.m_x));
				rotation = matrix;
			}
			else if (proName == "xformop:transform")
			{
				ndMatrix matrix(GetMatrix(spec, slot.name_id));
				ndAssert (matrix.TestOrthogonal());
				rotation = matrix;
				translation = matrix.m_posit;
			}
			else if (proName == "xformop:pivot")
			{
				ndAssert(0);
			}
			else if (proName == "xformoporder")
			{
				const StringArrayView& tokens = spec->property_value(slot.name_id)->as_token_array();
				for (size_t j = 0; j < tokens.size(); ++j)
				{
					ndString opName((*tokens)[j].c_str());
					opName.ToLower();
				
					if (opName.Find("xformop:") >= 0)
						//(opName == "xformop:scale") ||
						//(opName == "xformop:orient") ||
						//(opName == "xformop:translate") ||
						//(opName == "xformop:rotatexyz") ||
						//(opName == "xformop:rotateyxz") ||
						//(opName == "xformop:translate:pivot") ||
						//(opName == "!invert!xformop:translate:pivot") ||
						//(opName == "xformop:rotatezyx"))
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
					const ndBigVector normal(ndFloat32(normals[j + 0]), ndFloat32(normals[j + 1]), ndFloat32(normals[j + 2]), ndFloat32(0.0f));
					normalsArray.PushBack(normal);
				}
			}
			else if (proName == "primvars:normals")
			{
				ndAssert(0);
			}
			else if (proName == "primvars:normals:indices")
			{
				// read normal indices normalIndices
				ndAssert(0);
			}
			
			else if (proName == "points")
			{
				const ValueArrayView<const double> points = spec->property_value(slot.name_id)->as_double_array();
				if (points)
				{
					for (size_t j = 0; j < points.size(); j += 3)
					{
						const ndBigVector point(points[j + 0], points[j + 1], points[j + 2], ndFloat64(0.0f));
						pointsArray.PushBack(point);
					}
				}
				else
				{
					const ValueArrayView<const float> points = spec->property_value(slot.name_id)->as_float_array();
					ndAssert(points.size());
					for (size_t j = 0; j < points.size(); j += 3)
					{
						const ndVector point(ndFloat32(points[j + 0]), ndFloat32(points[j + 1]), ndFloat32(points[j + 2]), ndFloat32(0.0f));
						pointsArray.PushBack(point);
					}
				}
			}
			else if (proName == "primvars:st")
			{
				const ValueArrayView<const float> array = spec->property_value(slot.name_id)->as_float_array();
				ndAssert(array.size());
				for (size_t j = 0; j < array.size(); j += 2)
				{
					const ndVector point(ndFloat32(array[j + 0]), ndFloat32(array[j + 1]), ndFloat32(0.0f), ndFloat32(0.0f));
					uvArray.PushBack(point);
				}
			}
			else if (proName == "primvars:st:indices")
			{
				ValueArrayView<const int32_t> array = spec->property_value(slot.name_id)->as_int_array();
				ndAssert(array.size());
				for (size_t j = 0; j < array.size(); ++j)
				{
					uvIndices.PushBack(array[j]);
				}

			}
			else if (
				(proName.Find("inputs:") == 0) ||
				(proName.Find("omni:") == 0) ||
				(proName.Find("primvars:") == 0) ||
				(proName.Find("time:") == 0) ||
				(proName.Find("location:") == 0) ||
				(proName.Find("physics:") == 0) ||
				//(proName == "physics:velocity") ||
				//(proName == "physics:angularvelocity"))
				//(proName == "location:north_orientation") ||
				//(proName == "primvars:displaycolor") ||
				//(proName == "primvars:donotcastshadows") ||
				(proName == "year") ||
				(proName == "color") ||
				(proName == "intensity") ||
				(proName == "radius") ||
				(proName == "extent") ||
				(proName == "velocity") ||
				(proName == "endtod") ||
				(proName == "latitude") ||
				(proName == "longitude") ||
				(proName == "starttod") ||
				(proName == "dayofyear") ||
				(proName == "timeofday") ||
				(proName == "visibility") ||
				(proName == "northorientation") ||
				(proName == "doublesided") ||
				(proName == "subdivisionscheme"))
			{
				// skip these physics properites
			}
			else
			{
				ndTrace(("%s\n", proName.GetStr()));
				//ndAssert(0);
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
			primitiveParamerers.m_box.m_x = boxSize;
			primitiveParamerers.m_box.m_y = boxSize;
			primitiveParamerers.m_box.m_z = boxSize;
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_cube);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeBox* const shapePtr = new ndMeshCollisionShapeBox();
				shapePtr->m_x = boxSize;
				shapePtr->m_y = boxSize;
				shapePtr->m_z = boxSize;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
			}
		}
		else if (!strcmp(keyword, "sphere"))
		{
			primitiveParamerers.m_sphere.m_radius = sphereRadius;
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_sphere);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeSphere* const shapePtr = new ndMeshCollisionShapeSphere();
				shapePtr->m_radius = sphereRadius;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
			}
		}
		else if (!strcmp(keyword, "capsule"))
		{
			primitiveParamerers.m_capsule.m_radio0 = sphereRadius;
			primitiveParamerers.m_capsule.m_radio1 = sphereRadius;
			primitiveParamerers.m_capsule.m_height = cylinderHeight;
			node->GetInfo()->SetGeometryMatrix(constructionMatrix);
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_capsule);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeCapsule* const shapePtr = new ndMeshCollisionShapeCapsule();
				shapePtr->m_radius0 = sphereRadius;
				shapePtr->m_radius1 = sphereRadius;
				shapePtr->m_height = cylinderHeight;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
				dynamicBody->m_shapeInstance.m_localMatrix = constructionMatrix;
			}
		}
		else if (!strcmp(keyword, "cylinder"))
		{
			primitiveParamerers.m_capsule.m_radio0 = sphereRadius;
			primitiveParamerers.m_capsule.m_radio1 = sphereRadius;
			primitiveParamerers.m_capsule.m_height = cylinderHeight;
			node->GetInfo()->SetGeometryMatrix(constructionMatrix);
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_cylinder);
			node->GetInfo()->SetPrimitiveTypeParameters(primitiveParamerers);

			if (dynamicBody)
			{
				ndMeshCollisionShapeCylinder* const shapePtr = new ndMeshCollisionShapeCylinder();
				shapePtr->m_radius0 = sphereRadius;
				shapePtr->m_radius1 = sphereRadius;
				shapePtr->m_height = cylinderHeight;
				ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
				dynamicBody->m_shapeInstance.m_shape = shape;
				dynamicBody->m_shapeInstance.m_localMatrix = constructionMatrix;
			}
		}
		else if (!strcmp(keyword, "mesh"))
		{
			ndAssert(faceVertexArray.GetCount());

			// we have a visual mesh, build the mesh effect

			// Helper to resolve the element index into `data` for corner (faceIdx, pointIdx, faceVertexIdx)
			auto ResolveIndex = [](
				ndInt32 dataCount,
				const ndArray<ndInt32>& indices, // pass empty array if no :indices attribute exists
				ndInt32 faceIdx,
				ndInt32 faceCount,
				ndInt32 pointIdx,
				ndInt32 pointCount,
				ndInt32 faceVertexIdx,
				ndInt32 faceVertexCount) -> ndInt32
			{
				if (dataCount == 0)
				{
					return 0;
				}

				auto MapSlot = [&](ndInt32 count) -> ndInt32
				{
					if (count == faceVertexCount) return faceVertexIdx; // faceVarying
					if (count == pointCount)      return pointIdx;      // vertex / varying
					if (count == faceCount)       return faceIdx;       // uniform
					if (count == 1)               return 0;             // constant
					return 0;
				};

				if (indices.GetCount() > 0)
				{
					ndInt32 slot = MapSlot(ndInt32(indices.GetCount()));
					ndInt32 idx = indices[slot];
					return (idx >= 0 && idx < dataCount) ? idx : 0;
				}

				return MapSlot(dataCount);
			};

			const ndBigVector scale(ndVector(meshSize) & ndVector::m_triplexMask);
			for (ndInt32 j = 0; j < pointsArray.GetCount(); ++j)
			{
				pointsArray[j] *= scale;
			}

			ndArray<ndInt32> faceMaterialArray;
			for (ndInt32 j = 0; j < faceVertexArray.GetCount(); ++j)
			{
				faceMaterialArray.PushBack(0);
			}

			const ndInt32 faceCount = ndInt32(faceVertexArray.GetCount());
			const ndInt32 pointCount = ndInt32(pointsArray.GetCount());
			const ndInt32 faceVertexCount = ndInt32(faceVertexIndices.GetCount());

			ndMeshEffect::ndMeshVertexFormat format;
			format.m_faceCount = ndInt32(faceVertexArray.GetCount());
			format.m_faceMaterial = &faceMaterialArray[0];
			format.m_faceIndexCount = &faceVertexArray[0];

			format.m_vertex.m_data = &pointsArray[0].m_x;
			format.m_vertex.m_indexList = &faceVertexIndices[0];
			format.m_vertex.m_strideInBytes = sizeof(ndBigVector);

			// Helper: builds a 0..N-1 sequential index array only when faceVarying has no :indices array
			auto BuildSequentialIndices = [](ndArray<ndInt32>& dst, ndInt32 count)
			{
				dst.SetCount(count);
				for (ndInt32 i = 0; i < count; ++i)
				{
					dst[i] = i;
				}
			};

			// --- Normals ---
			ndArray<ndInt32> faceNormalIndexArray;
			if (normalsArray.GetCount() > 0)
			{
				format.m_normal.m_data = &normalsArray[0].m_x;
				format.m_normal.m_strideInBytes = sizeof(ndVector);

				if (normalIndices.GetCount() == faceVertexCount)
				{
					format.m_normal.m_indexList = &normalIndices[0];
				}
				else if (normalsArray.GetCount() == pointCount)
				{
					format.m_normal.m_indexList = &faceVertexIndices[0];
				}
				else if (normalsArray.GetCount() == faceVertexCount)
				{
					BuildSequentialIndices(faceNormalIndexArray, faceVertexCount);
					format.m_normal.m_indexList = &faceNormalIndexArray[0];
				}
				else
				{
					// uniform (per-face) or constant (1 normal)
					faceNormalIndexArray.SetCount(faceVertexCount);
					ndInt32 start = 0;
					for (ndInt32 j = 0; j < faceCount; ++j)
					{
						const ndInt32 count = faceVertexArray[j];
						const ndInt32 idx = (normalsArray.GetCount() == faceCount) ? j : 0;
						for (ndInt32 i = 0; i < count; ++i)
						{
							faceNormalIndexArray[start + i] = idx;
						}
						start += count;
					}
					format.m_normal.m_indexList = &faceNormalIndexArray[0];
				}
			}

			// --- UVs ---
			ndArray<ndInt32> faceUvIndexArray;
			if (uvArray.GetCount() > 0)
			{
				format.m_uv0.m_data = &uvArray[0].m_x;
				format.m_uv0.m_strideInBytes = sizeof(ndVector);

				if (uvIndices.GetCount() == faceVertexCount)
				{
					format.m_uv0.m_indexList = &uvIndices[0];
				}
				else if (uvArray.GetCount() == pointCount)
				{
					format.m_uv0.m_indexList = &faceVertexIndices[0];
				}
				else if (uvArray.GetCount() == faceVertexCount)
				{
					BuildSequentialIndices(faceUvIndexArray, faceVertexCount);
					format.m_uv0.m_indexList = &faceUvIndexArray[0];
				}
				else
				{
					// uniform or constant
					faceUvIndexArray.SetCount(faceVertexCount);
					ndInt32 start = 0;
					for (ndInt32 j = 0; j < faceCount; ++j)
					{
						const ndInt32 count = faceVertexArray[j];
						const ndInt32 idx = (uvArray.GetCount() == faceCount) ? j : 0;
						for (ndInt32 i = 0; i < count; ++i)
						{
							faceUvIndexArray[start + i] = idx;
						}
						start += count;
					}
					format.m_uv0.m_indexList = &faceUvIndexArray[0];
				}
			}

			ndSharedPtr<ndMeshEffect> geometry(new ndMeshEffect());
			geometry->GetMaterials().PushBack(ndMeshEffect::ndMaterial());
			geometry->BuildFromIndexList(&format);

			node->GetInfo()->SetGeometry(geometry);
			node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_polygonalMesh);

			// set the collision 
			if (dynamicBody)
			{
				if (meshIsConvexHull)
				{
					ndSharedPtr<ndShapeInstance> instance (ndSharedPtr<ndShapeInstance>(geometry->CreateConvexCollision(1.0e-3f)));
					if (instance)
					{
						node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_convexHull);
						instance->Serialize(&dynamicBody->m_shapeInstance);
					}
					else
					{
						node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_polygonalMesh);
						ndSharedPtr<ndShapeInstance> instance(ndSharedPtr<ndShapeInstance>(geometry->CreateCollisionTree(true)));
						instance->Serialize(&dynamicBody->m_shapeInstance);
					}
				}
				else
				{
					node->GetInfo()->SetGeometryPrimitiveType(ndMesh::m_polygonalMesh);
					ndSharedPtr<ndShapeInstance> instance(ndSharedPtr<ndShapeInstance>(geometry->CreateCollisionTree(true)));
					instance->Serialize(&dynamicBody->m_shapeInstance);
				}
			}
		}
		else if (!strcmp(keyword, "") ||
				 !strcmp(keyword, "xform"))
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

	ndSharedPtr<ndMesh> rootMesh(m_mesh);
	const char* const keyword = nameType.GetStr();
	bool test = !strcmp(keyword, "physicscollisiongroup") ? true : false;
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
										m_collisionPairsFilter.Remove(pairKey);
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
		const ParcelContext::ndNode* node = Find(spec);
		ndSharedPtr<ndMesh> node1(node->GetInfo());
		ndString nodeName(node1->GetName());
		ndInt32 childIndex = nodeName.Find("_child");
		if (childIndex >= 0)
		{
			nodeName.Replace(childIndex, ndInt32 (strlen("_child")), "");
			auto FixParent = [&](ndMesh* node)
			{
				if (node->GetName() == nodeName)
				{
					if (!node->GetParent())
					{
						ndAssert(0);
						node1 = m_mesh;
					}
					else
					{
						node1 = node->GetSharedPtr();
						ndAssert(node1);
					}
				}
				return true;
			};
			m_mesh->NodeIterator(FixParent);
		}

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
					m_collisionPairsFilter.Remove(pairKey);
				}
			}
			else if ((relName == "material:binding") ||
					 (relName == "material:binding:physics"))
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
	m_mesh->NodeIterator(GetBodies);

	for (ndInt32 i = 0; i < bodies.GetCount() - 1; ++i)
	{
		for (ndInt32 j = i + 1; j < bodies.GetCount(); ++j)
		{
			// for now just register a colliding pair
			CollidinPairKey pairKey(bodies[i], bodies[j]);
			m_collisionPairsFilter.Insert(0, pairKey);
		}
	}
}

void ParcelContext::SaveCollidingPairs()
{
	ndCollidingPairs* const collidingPairs = m_mesh->GetCollingPairs();

	while (m_collisionPairsFilter.GetCount())
	{
		ndTree<ndInt32, CollidinPairKey>::ndNode* const node = m_collisionPairsFilter.GetRoot();
		const CollidinPairKey& key = node->GetKey();
		ndSharedPtr<ndMeshCollidingPair> pair(new ndMeshCollidingPair(key.m_nodeA, key.m_nodeB));
		collidingPairs->m_collidingPairs.Append(pair);
		m_collisionPairsFilter.Remove(node);
	}
}

void ParcelContext::ApplyTransforms()
{
	// scale mesh
	ndMatrix scaleMatrix(ndGetIdentityMatrix());
	scaleMatrix[0][0] = m_metersPerUnit;
	scaleMatrix[1][1] = m_metersPerUnit;
	scaleMatrix[2][2] = m_metersPerUnit;
	m_mesh->ApplyTransform(scaleMatrix * m_cordinateRotation);

	const ndMatrix rotation(m_cordinateRotation);
	const ndMatrix invRotation(rotation.OrthoInverse());
	auto ApplyCoordinateSystem = [&](ndMesh* node)
	{
		node->SetMatrix(invRotation * node->GetMatrix());
		node->SetBasePoseMatrix(node->GetBasePoseMatrix() * rotation);

		if (node->GetAsCloseLoopConstraints())
		{
			ndCloseLoopConstraints* const loopsJoints = node->GetLoopJoints();
			for (ndList<ndSharedPtr<ndMeshLoopJoint>>::ndNode* loopNode = loopsJoints->m_loopJoints.GetFirst(); loopNode; loopNode = loopNode->GetNext())
			{
				ndMeshLoopJoint* const loop = *loopNode->GetInfo();
				ndMeshJoint* const joint = *loop->m_joint;
				joint->m_localFrame0 = joint->m_localFrame0 * rotation;
				joint->m_localFrame1 = joint->m_localFrame1 * rotation;
			}
		}

		ndMatrix geomTransform(node->GetGeometryMatrix() * rotation);
		if (node->GetGeometry())
		{
			node->SetGeometryMatrix(ndGetIdentityMatrix());
			node->GetGeometry()->ApplyTransform(geomTransform);
		}
		else
		{
			node->SetGeometryMatrix(geomTransform);
		}
		if (node->GetRigidBody())
		{
			ndMeshBodyDynamic* const rigidBody = reinterpret_cast<ndMeshBodyDynamic*>(*node->GetRigidBody());
			rigidBody->m_localCentreOfMass = rotation.RotateVector(rigidBody->m_localCentreOfMass);
			rigidBody->m_shapeInstance.m_localMatrix = rigidBody->m_shapeInstance.m_localMatrix * rotation;
		}

		const ndList<ndSharedPtr<ndMesh>>& children = node->GetChildren();
		for (ndList<ndSharedPtr<ndMesh>>::ndNode* ptr = children.GetFirst(); ptr; ptr = ptr->GetNext())
		{
			ndMesh* const child = *ptr->GetInfo();
			child->SetMatrix(child->GetMatrix() * rotation);
		}
	};
	m_mesh->NodeIterator(ApplyCoordinateSystem);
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

	ndString explicitJoint("");
	if (nameType == "physicsfixedjoint")
	{
		explicitJoint = ndJointFix6dof::StaticClassName();
		lockMask = kAllDofs;
	}
	else if (nameType == "physicssphericaljoint")
	{
		explicitJoint = ndIkJointSpherical::StaticClassName();
		lockMask = kTransAll;
	}
	else if (nameType == "physicsrevolutejoint")
	{
		// Default axis in USD is "X"; updated below if physics:axis is authored
		explicitJoint = ndJointHinge::StaticClassName();
		lockMask = kAllDofs & ~kRotX;
	}
	else if (nameType == "physicsprismaticjoint")
	{
		explicitJoint = ndJointSlider::StaticClassName();
		lockMask = kAllDofs & ~kTransX;
	}
	else if ((nameType == "physicsdistancejoint") || (nameType == "distancephysicsjoint"))
	{
		// Distance joint leaves rotations free and constrains radial distance
		explicitJoint = ndJointFixDistance::StaticClassName();
		lockMask = 0;
	}
	else if (nameType == "physicsjoint")
	{
		explicitJoint = "extractJoint";
		// Generic D6 joint: starts with all 6 DOFs free; limit:low > limit:high locks each axis
		lockMask = 0;
	}
	else if (nameType.Find("joint") > 0)
	{
		ndAssert(0);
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
	ndFloat32 springConst[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
	ndFloat32 damperConst[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
	ndFloat32 maxForce[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };

	ndFloat32 regularizer_x = 1.0e-3f;
	ndFloat32 regularizer_y = 1.0e-3f;

	ndString newtonJoint("");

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
			//ndFloat32 springConst[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
			//ndFloat32 damperConst[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
			const char* labels[] = { "transx", "transy", "transz", "rotx", "roty", "rotz" };
			ndInt32 idx = 0;
			for (ndInt32 i = 0; i < 6; ++i)
			{
				if (proName.Find(labels[i]) != -1)
				{
					idx = i;
				}
			}
			if (proName.Find("physics:damping") != -1)
			{
				damperConst[idx] = GetFloat(spec, slot.name_id);
			}
			else if (proName.Find("physics:stiffness") != -1)
			{
				springConst[idx] = GetFloat(spec, slot.name_id);
			}
			else if (proName.Find("physics:maxforce") != -1)
			{
				maxForce[idx] = GetFloat(spec, slot.name_id);
			}
		}
		else if (proName.Find("newton:jointtype") == 0)
		{
			newtonJoint = ndString(spec->property_value(slot.name_id)->as_string().c_str());
		}
		else if (proName.Find("newton:angularregularizerx") == 0)
		{
			regularizer_x = GetFloat(spec, slot.name_id);
		}
		else if (proName.Find("newton:angularregularizery") == 0)
		{
			regularizer_y = GetFloat(spec, slot.name_id);
		}
		else if (proName.Find("newton:linearregularizer") == 0)
		{
			regularizer_x = GetFloat(spec, slot.name_id);
		}
		else if (proName.Find("newton:angularregularizer") == 0)
		{
			regularizer_y = GetFloat(spec, slot.name_id);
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

	if (explicitJoint == ndJointHinge::StaticClassName())
	{
		const ndMatrix align(AlignXToAxis(freeMask));
		frame0 = align * frame0;
		frame1 = align * frame1;

		ndMeshJointHinge* const joint = new ndMeshJointHinge(node0);
		joint->m_localFrame0 = frame0;
		joint->m_localFrame1 = frame1;

		const ndInt32 rotIdx = (freeMask & kRotY) ? 4 : ((freeMask & kRotZ) ? 5 : 3);
		if (hasLow[rotIdx] && hasHigh[rotIdx] && (limitLow[rotIdx] <= limitHigh[rotIdx]))
		{
			joint->m_axis.m_limitState = true;
			joint->m_axis.m_minLimit = limitLow[rotIdx];
			joint->m_axis.m_maxLimit = limitHigh[rotIdx];
		}
		meshJoint = ndSharedPtr<ndMeshJoint>(joint);
	}
	else if (explicitJoint == ndJointSlider::StaticClassName())
	{
		const ndMatrix align(AlignXToAxis(freeMask));
		frame0 = align * frame0;
		frame1 = align * frame1;

		ndMeshJointSlider* const joint = new ndMeshJointSlider(node0);
		joint->m_localFrame0 = frame0;
		joint->m_localFrame1 = frame1;

		//const ndInt32 rotIdx = (freeMask & kRotY) ? 4 : ((freeMask & kRotZ) ? 5 : 3);
		const ndInt32 transIdx = (freeMask & kTransY) ? 1 : ((freeMask & kTransZ) ? 2 : 0);
		if (hasLow[transIdx] && hasHigh[transIdx] && (limitLow[transIdx] <= limitHigh[transIdx]))
		{
			joint->m_axis.m_limitState = true;
			joint->m_axis.m_minLimit = limitLow[transIdx];
			joint->m_axis.m_maxLimit = limitHigh[transIdx];
		}
		meshJoint = ndSharedPtr<ndMeshJoint>(joint);
	}
	else if (explicitJoint == ndJointFix6dof::StaticClassName())
	{
		const ndMatrix align(AlignXToAxis(freeMask));
		frame0 = align * frame0;
		frame1 = align * frame1;

		ndMeshJointFix6dof* const joint = new ndMeshJointFix6dof(node0);
		joint->m_localFrame0 = frame0;
		joint->m_localFrame1 = frame1;
		meshJoint = ndSharedPtr<ndMeshJoint>(joint);
	}
	else if (explicitJoint == ndJointFixDistance::StaticClassName())
	{
		ndAssert(0);
		const ndMatrix align(AlignXToAxis(freeMask));
		frame0 = align * frame0;
		frame1 = align * frame1;

		// until the asset tool expose the ndJointFixDistance
		//ndJointFixDistance* joint = new ndMeshJointFixDistance(node0);
		ndMeshJointFix6dof* const joint = new ndMeshJointFix6dof(node0);
		joint->m_localFrame0 = frame0;
		joint->m_localFrame1 = frame1;

		//const ndInt32 rotIdx = (freeMask & kRotY) ? 4 : ((freeMask & kRotZ) ? 5 : 3);
		//if (hasLow[rotIdx] && hasHigh[rotIdx] && (limitLow[rotIdx] <= limitHigh[rotIdx]))
		//{
		//	ndAssert(0);
		//	hinge->m_axis.m_minLimit = limitLow[rotIdx];
		//	hinge->m_axis.m_maxLimit = limitHigh[rotIdx];
		//}
		meshJoint = ndSharedPtr<ndMeshJoint>(joint);
	}
	else if (explicitJoint == "extractJoint")
	{
		if (newtonJoint == "")
		{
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

					ndMeshJointHinge* const hinge = new ndMeshJointHinge(node0);
					hinge->m_localFrame0 = frame0;
					hinge->m_localFrame1 = frame1;

					const ndInt32 rotIdx = (freeMask & kRotY) ? 4 : ((freeMask & kRotZ) ? 5 : 3);
					if (hasLow[rotIdx] && hasHigh[rotIdx] && (limitLow[rotIdx] <= limitHigh[rotIdx]))
					{
						ndAssert(0);
						hinge->m_axis.m_minLimit = limitLow[rotIdx];
						hinge->m_axis.m_maxLimit = limitHigh[rotIdx];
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
					meshJoint = ndSharedPtr<ndMeshJoint>(new ndMeshJointFix6dof(node0));
					meshJoint->m_localFrame0 = frame0;
					meshJoint->m_localFrame1 = frame1;
					break;
				}
			}
		}
		else if (newtonJoint == ndIk6DofEffector::StaticClassName())
		{
			ndMeshJointIk6DofEffector* const effector = new ndMeshJointIk6DofEffector(node0);
			meshJoint = ndSharedPtr<ndMeshJoint>(effector);
			meshJoint->m_localFrame0 = frame0;
			meshJoint->m_localFrame1 = frame1;

			for (ndInt32 i = 0; i < 6; ++i)
			{
				effector->m_limits[i].m_min = limitLow[i];
				effector->m_limits[i].m_max = limitHigh[i];
			}

			effector->m_linearSpring = springConst[0];
			effector->m_linearDamper = damperConst[0];
			effector->m_linearMaxForce = maxForce[0];
			effector->m_linearRegularizer = regularizer_x;

			effector->m_rotationEnabled = 1;
			effector->m_angularSpring = springConst[3];
			effector->m_angularDamper = damperConst[3];
			effector->m_angularMaxTorque = maxForce[3];
			effector->m_angularRegularizer = regularizer_y;
		}
		else if (newtonJoint == ndJointDoubleHinge::StaticClassName())
		{
			ndMeshJointDoubleHinge* const hinge = new ndMeshJointDoubleHinge(node0);
			meshJoint = ndSharedPtr<ndMeshJoint>(hinge);
			meshJoint->m_localFrame0 = frame0;
			meshJoint->m_localFrame1 = frame1;

			if (limitLow[3] < limitHigh[3])
			{
				hinge->m_axis0.m_limitState = true;
				hinge->m_axis0.m_minLimit = limitLow[3];
				hinge->m_axis0.m_maxLimit = limitHigh[3];
			}
			if (limitLow[4] < limitHigh[4])
			{
				hinge->m_axis1.m_limitState = true;
				hinge->m_axis1.m_minLimit = limitLow[4];
				hinge->m_axis1.m_maxLimit = limitHigh[4];
			}
			if ((springConst[3] > ndFloat32(0.0f)) || (damperConst[3] > ndFloat32(0.0f)))
			{
				hinge->m_axis0.m_springK = springConst[3];
				hinge->m_axis0.m_damperC = damperConst[3];
				hinge->m_axis0.m_springDamperRegularizer = regularizer_x;
			}
			if ((springConst[4] > ndFloat32(0.0f)) || (damperConst[4] > ndFloat32(0.0f)))
			{
				hinge->m_axis1.m_springK = springConst[4];
				hinge->m_axis1.m_damperC = damperConst[4];
				hinge->m_axis1.m_springDamperRegularizer = regularizer_y;
			}
		}
		else
		{
			ndAssert(0);
		}
	}
	else
	{
		// unknown joints
		ndAssert(0);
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

bool ParcelContext::ProcessJointCollision(const UsdPrim& prim)
{
	const PrimSpec* const spec = prim.GetPrimSpec();
	ndAssert(spec);

	ndString nameType(spec->type_name().c_str());
	nameType.ToLower();

	if (nameType.Find("joint") < 0)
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

	bool collisionEnabled = false;
	const PropIndex& propertyIndex = spec->properties();
	const PropNameTable& propertyNames = GetPropNameTable();
	const std::vector<PropSlot>& slots = propertyIndex.slots();
	for (size_t i = 0; i < slots.size(); ++i)
	{
		const PropSlot& slot = slots[i];
		ndString proName(std::string(propertyNames.get(slot.name_id)).c_str());
		proName.ToLower();
		if (proName == "physics:collisionenabled")
		{
			collisionEnabled = *spec->property_value(slot.name_id)->as_bool();
		}
	}

	// Disable collisions between the two joined bodies unless collisionEnabled == true
	if (!collisionEnabled && node0 && node1)
	{
		CollidinPairKey pairKey(node0, node1);
		m_collisionPairsFilter.Remove(pairKey);
	}
	return true;
}

void ParcelContext::CollapseCollisionOnlyNodes()
{
	ndSharedPtr<ndMesh> duplicade(m_mesh->CreateClone());
	
	ndTree<const ndMesh*, const ndMesh*> map;
	ndFixSizeArray<const ndMesh*, 256> dupStack;
	ndFixSizeArray<const ndMesh*, 256> meshStack;

	meshStack.PushBack(*m_mesh);
	dupStack.PushBack(*duplicade);
	while (dupStack.GetCount())
	{
		const ndMesh* const dupNode = dupStack.Pop();
		const ndMesh* const meshNode = meshStack.Pop();
		map.Insert(meshNode, dupNode);
	
		ndList<ndSharedPtr<ndMesh>>::ndNode* dupPtr = dupNode->GetChildren().GetFirst();
		ndList<ndSharedPtr<ndMesh>>::ndNode* meshPtr = meshNode->GetChildren().GetFirst();
		while (dupPtr)
		{
			dupStack.PushBack(*dupPtr->GetInfo());
			meshStack.PushBack(*meshPtr->GetInfo());
			dupPtr = dupPtr->GetNext();
			meshPtr = meshPtr->GetNext();
		}
	}

	auto CollapseCollisionOnlyNodes = [&](ndMesh* dupNode)
	{
		ndAssert(map.Find(dupNode));
		const ndMesh* const meshNode = map.Find(dupNode)->GetInfo();
		if (dupNode->GetParent() && dupNode->GetParent()->GetRigidBody() && m_collisionOnlyNodes.Find(meshNode))
		{
			// check if this is a compound shape.
			ndInt32 numberOfchildrens = 0;
			const ndList<ndSharedPtr<ndMesh>>& dupChildren = dupNode->GetParent()->GetChildren();
			for (ndList<ndSharedPtr<ndMesh>>::ndNode* dupPtr = dupChildren.GetFirst(); dupPtr; dupPtr = dupPtr->GetNext())
			{
				const ndSharedPtr<ndMesh>& dubChild = dupPtr->GetInfo();
				ndAssert(map.Find(*dubChild));
				const ndMesh* const meshChild = map.Find(*dubChild)->GetInfo();

				ndTree<ndInt32, const ndMesh*>::ndNode* const collsionNode = m_collisionOnlyNodes.Find(meshChild);
				numberOfchildrens += (collsionNode && (collsionNode->GetInfo() == 0)) ? 1 : 0;
			}
			ndAssert(numberOfchildrens >= 1);
			if (numberOfchildrens == 1)
			{
				// apply the conversion here, for now just remove the child
				ndSharedPtr<ndMesh> child(meshNode->GetSharedPtr());
				ndSharedPtr<ndMesh> parent(child->GetParent()->GetSharedPtr());
				ndAssert(parent);

				// transfer rigid body
				ndMeshBodyDynamic* const childRigidBody = reinterpret_cast<ndMeshBodyDynamic*>(*child->GetRigidBody());
				ndMeshBodyDynamic* const parentRigidBody = reinterpret_cast<ndMeshBodyDynamic*>(*parent->GetRigidBody());

				if (m_explictMass.Find(*child) || m_explictMass.Find(*parent))
				{
					if (m_explictMass.Find(*parent))
					{
						childRigidBody->m_invMass = parentRigidBody->m_invMass;
					}
					m_explictMass.Remove(*child);
					m_explictMass.Insert(0.0f, *parent);
				}

				childRigidBody->m_shapeInstance.m_localMatrix = childRigidBody->m_shapeInstance.m_localMatrix * child->GetMatrix();
				parent->SetRigidBody(child->GetRigidBody());

				// Update parent's collision-only flag to 1 ONLY if parent itself was collision-only
				ndTree<ndInt32, const ndMesh*>::ndNode* const parentColNode = m_collisionOnlyNodes.Find(*parent);
				if (parentColNode)
				{
					parentColNode->GetInfo() = 1;
				}
				m_collisionOnlyNodes.Remove(meshNode);

				// transfer geometry
				parent->SetGeometry(child->GetGeometry());
				parent->SetGeometryPrimitiveType(child->GetGeometryPrimitiveType());
				parent->SetPrimitiveTypeParameters(child->GetPrimitiveTypeParameters());
				parent->SetGeometryMatrix(child->GetGeometryMatrix() * child->GetMatrix());

				// remove node from mesh
				child->GetParent()->RemoveChild(child);
			}
			else
			{
				ndAssert(0);
				// set the parent shape to compound 
				// and remove all other collision from the collision only list
				const ndList<ndSharedPtr<ndMesh>>& children = meshNode->GetParent()->GetChildren();
				for (ndList<ndSharedPtr<ndMesh>>::ndNode* ptr = children.GetFirst(); ptr; ptr = ptr->GetNext())
				{
					ndTree<ndInt32, const ndMesh*>::ndNode* shapeNode = m_collisionOnlyNodes.Find(*ptr->GetInfo());
					if (shapeNode)
					{
						m_collisionOnlyNodes.Remove(shapeNode);
					}
				}
			}
		}
	};
	duplicade->NodeIterator(CollapseCollisionOnlyNodes);
}

void ParcelContext::ApplyMassDistribution()
{
	auto ProccessMassProperties = [&](ndMesh* node)
	{
		auto SetMassMatrix = [](ndFloat32 mass, ndMeshBodyKinematic* const body)
		{
			ndSharedPtr<ndShapeInstance> instance(body->m_shapeInstance.CreateObject());
			ndMatrix inertia(instance->CalculateInertia());
			ndMatrix diagMass(ndGetIdentityMatrix());
			for (ndInt32 i = 0; i < 3; ++i)
			{
				diagMass[i][i] = mass;
			}
			inertia = diagMass * inertia;

			ndVector eigenValues(inertia.EigenVectors());
			body->m_invMass.m_w = ndFloat32(1.0f) / mass;
			body->m_invMass.m_x = ndFloat32(1.0f) / eigenValues[0];
			body->m_invMass.m_y = ndFloat32(1.0f) / eigenValues[1];
			body->m_invMass.m_z = ndFloat32(1.0f) / eigenValues[2];

			ndVector tmp;
			ndVector angles(inertia.CalcPitchYawRoll(tmp).Scale(ndRadToDegree));
			angles.m_w = ndFloat32(0.0f);
			body->m_inertiaPrincipalAxis = angles;
		};
		if (m_explictMass.Find(node))
		{
			ndMeshBodyKinematic* const body = reinterpret_cast<ndMeshBodyKinematic*>(*node->GetRigidBody());
			if (body->m_invMass.m_w > ndFloat32(0.0f))
			{
				SetMassMatrix(ndFloat32(1.0f) / body->m_invMass.m_w, body);
			}
		}
		else if (!m_collisionOnlyNodes.Find(node))
		{
			if (node->GetRigidBody())
			{
				ndMeshBodyKinematic* const body = reinterpret_cast<ndMeshBodyKinematic*>(*node->GetRigidBody());

				if (body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeCompound::StaticClassName()))
				{
					ndAssert(0);
				}
				else if (body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeTree::StaticClassName()))
				{
					// static mesh never has mass
					body->m_invMass = ndVector::m_zero;
				}
				else if (body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeNull::StaticClassName()))
				{
					// Dynamic body with no collider geometry defaults to mass = 1.0 * kilogramsPerUnit
					body->m_invMass = ndVector::m_one.Scale(ndFloat32(1.0f) / m_kilogramPerUnit);
					body->m_inertiaPrincipalAxis = ndVector::m_zero;
				}
				else if (
					body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeBox::StaticClassName()) ||
					body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeSphere::StaticClassName()) ||
					body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeCylinder::StaticClassName()) ||
					body->m_shapeInstance.m_shape->IsType(ndMeshCollisionShapeCapsule::StaticClassName()))
				{
					ndSharedPtr<ndShapeInstance> instance(body->m_shapeInstance.CreateObject());

					ndFloat32 volume = instance->GetVolume();
					ndFloat32 mass = volume * body->m_invMass.m_w;
					SetMassMatrix(mass, body);
				}
				else
				{
					ndAssert(0);
				}
			}
		}
		else
		{
			ndAssert(node->GetRigidBody());
			ndMeshBodyKinematic* const body = reinterpret_cast<ndMeshBodyKinematic*>(*node->GetRigidBody());
			body->m_invMass = ndVector::m_zero;
		}
	};
	m_mesh->NodeIterator(ProccessMassProperties);
}

void ParcelContext::AcyclicGraphFixup()
{
	ndCloseLoopConstraints* const loopsJoints = m_mesh->GetLoopJoints();
	ndList<ndSharedPtr<ndMeshLoopJoint>>::ndNode* nextNode;
	for (ndList<ndSharedPtr<ndMeshLoopJoint>>::ndNode* loopNode = loopsJoints->m_loopJoints.GetFirst(); loopNode; loopNode = nextNode)
	{
		nextNode = loopNode->GetNext();
		// find every node reference by a joint that does no ha a rigig body
		ndMeshLoopJoint* const loop = *loopNode->GetInfo();
		ndMesh* const childNode = *loop->m_childNode;
		if (!childNode->GetRigidBody())
		{
			ndMeshBodyDynamic* const dynamicBody = new ndMeshBodyDynamic(childNode);
			ndSharedPtr<ndMeshBody> rigidBody(dynamicBody);
			childNode->SetRigidBody(rigidBody);

			// add a null collision as place holder
			ndMeshCollisionShapeNull* const shapePtr = new ndMeshCollisionShapeNull();
			ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
			dynamicBody->m_shapeInstance.m_shape = shape;
		}
		ndMesh* const parentNode = *loop->m_parentNode;
		if (!parentNode->GetRigidBody())
		{
			ndMeshBodyDynamic* const dynamicBody = new ndMeshBodyDynamic(parentNode);
			ndSharedPtr<ndMeshBody> rigidBody(dynamicBody);
			parentNode->SetRigidBody(rigidBody);

			// add a null collision as place holder
			ndMeshCollisionShapeNull* const shapePtr = new ndMeshCollisionShapeNull();
			ndSharedPtr<ndMeshCollisionShape> shape(shapePtr);
			dynamicBody->m_shapeInstance.m_shape = shape;
		}

		// see if this is a structural joint
		if (childNode->GetParent() == parentNode)
		{
			childNode->SetJoint(loop->m_joint);
			loopsJoints->m_loopJoints.Remove(loopNode);
		}
		else if (parentNode->GetParent() == childNode)
		{
			ndSwap(loop->m_joint->m_localFrame0, loop->m_joint->m_localFrame1);
			parentNode->SetJoint(loop->m_joint);
			loopsJoints->m_loopJoints.Remove(loopNode);
		}
	}

	if (m_mesh->GetChildren().GetCount() == 3)
	{
		ndSharedPtr<ndMesh> mesh(m_mesh);
		ndSharedPtr<ndMesh> loops(m_mesh->GetLoopJoints()->GetSharedPtr());
		ndSharedPtr<ndMesh> pairs(m_mesh->GetCollingPairs()->GetSharedPtr());
		m_mesh->RemoveChild(loops);
		m_mesh->RemoveChild(pairs);

		ndSharedPtr<ndMesh> childMesh(m_mesh->GetChildren().GetFirst()->GetInfo());
		m_mesh->RemoveChild(childMesh);
		m_mesh = childMesh;
		m_mesh->AddChild(loops, true);
		m_mesh->AddChild(pairs, true);
	}
}
