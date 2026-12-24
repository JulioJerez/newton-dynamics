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

#include "ndSandboxStdafx.h"
#include "ndPhysicsUtils.h"
#include "ndPhysicsWorld.h"
#include "ndMakeStaticMap.h"
#include "ndDemoEntityNotify.h"
#include "ndDemoEntityManager.h"

class ndGoughStewartPlatform : public ndModelNotify
{
    public:
    ndGoughStewartPlatform(ndModelArticulation* const platform, ndIk6DofEffector* const effector)
        :ndModelNotify()
        ,m_effector(effector)
    {
        SetModel(platform);

        // using the joint paremeters instead.
        //const ndMesh* const top = rootMesh->FindByName("tableTop");
        //ndAssert(top);
        //const ndMeshCustomPropertyFloat* const x = (ndMeshCustomPropertyFloat*)top->GetCustomPropertyByName("max_x");
        //const ndMeshCustomPropertyFloat* const y = (ndMeshCustomPropertyFloat*)top->GetCustomPropertyByName("max_y");
        //const ndMeshCustomPropertyFloat* const z = (ndMeshCustomPropertyFloat*)top->GetCustomPropertyByName("max_z");
        //const ndMeshCustomPropertyFloat* const pitch = (ndMeshCustomPropertyFloat*)top->GetCustomPropertyByName("max_pitch");
        //const ndMeshCustomPropertyFloat* const yaw = (ndMeshCustomPropertyFloat*)top->GetCustomPropertyByName("max_yaw");
        //const ndMeshCustomPropertyFloat* const roll = (ndMeshCustomPropertyFloat*)top->GetCustomPropertyByName("max_roll");
        //
        //m_x = x->m_value;
        //m_y = y->m_value;
        //m_z = z->m_value;
        //m_pitch = pitch->m_value;
        //m_yaw = yaw->m_value;
        //m_roll = roll->m_value;
    }

    void Update(ndFloat32 timestep, ndInt32 threadId) override
    {
        ndModelNotify::Update(timestep, threadId);
    }

    //ndReal m_x;
    //ndReal m_y;
    //ndReal m_z;
    //ndReal m_pitch;
    //ndReal m_yaw;
    //ndReal m_roll;
    ndWeakPtr<ndIk6DofEffector> m_effector;
};

class ndGoughStewartPlatformUI : public ndDemoEntityManager::ndDemoUIpanel
{
    public:

    class ndKeyFrame
    {
        public:
        ndKeyFrame()
            :m_x(ndReal(0.0f))
            ,m_y(ndReal(0.0f))
            ,m_z(ndReal(0.0f))
            ,m_pitch(ndReal(0.0f))
            ,m_yaw(ndReal(0.0f))
            ,m_roll(ndReal(0.0f))
        {
        }
    
        ndReal m_x;
        ndReal m_y;
        ndReal m_z;
        ndReal m_pitch;
        ndReal m_yaw;
        ndReal m_roll;
    };

    class ndWorkSpaceState : public ndFixSizeArray<ndKeyFrame, 8>
    {
        public:
        ndWorkSpaceState()
            :ndFixSizeArray<ndKeyFrame, 8>(0)
            ,m_index(0)
            ,m_full(false)
        {
        }

        void SelectValidState(ndGoughStewartPlatformUI* const owner, const ndKeyFrame& validState)
        {
            if (m_full)
            {
                if (owner->CheckLimits())
                {
                    m_index = (m_index + 1) % GetCapacity();
                    (*this)[ndInt32(m_index)] = validState;
                }
                else
                {
                    // find the last legal state
                    owner->m_keyFrame = (*this)[ndInt32(m_index)];
                    m_index = (m_index - 1) % GetCapacity();
                }
            }
            else if (owner->CheckLimits())
            {
                m_index++;
                PushBack(validState);
                if (ndInt32(m_index) == GetCapacity())
                {
                    m_full = true;
                    m_index = ndUnsigned32 (GetCapacity() - 1);
                }
            }
        }

        ndUnsigned32 m_index;
        bool m_full;
    };

    ndGoughStewartPlatformUI(ndGoughStewartPlatform* const platform)
        :ndDemoUIpanel()
        ,m_keyFrame()
        ,m_effector(platform->m_effector)
    {
        auto ConfigModel = [this](ndModelArticulation::ndNode* const node)
        {
            if (node->m_joint)
            {
                if (node->m_joint->IsType(ndJointHinge::StaticClassName()))
                {
                    static_cast<ndJointHinge*>(*node->m_joint)->SetLimitState(false);
                } 
                else if (node->m_joint->IsType(ndJointSlider::StaticClassName()))
                {
                    m_limits.Append(static_cast<ndJointSlider*>(*node->m_joint));
                }
                //else if (node->m_joint->IsType(ndIk6DofEffector::StaticClassName()))
                //{
                //    m_effector = static_cast<ndIk6DofEffector*>(*node->m_joint);
                //}
            }
        };
        platform->GetModel()->GetAsModelArticulation()->NodeIterator(ConfigModel);

        m_keyFrame.m_y = 0.1f;
    }

    bool CheckLimits() const
    {
        for (ndList<ndJointSlider*>::ndNode* node = m_limits.GetFirst(); node; node = node->GetNext())
        {
            const ndJointSlider* const hinge = node->GetInfo();
            
            ndFloat32 minLimit;
            ndFloat32 maxLimit;
            hinge->GetLimits(minLimit, maxLimit);
            ndFloat32 posit = hinge->GetPosit();

            minLimit += 0.02f;
            maxLimit -= 0.01f;
            if ((posit > maxLimit) || (posit < minLimit))
            {
                return false;
            }
        }
        return true;
    }

    virtual void Update(ndDemoEntityManager* const) override
    {
        ndVector color(1.0f, 1.0f, 0.0f, 0.0f);

        const ndKeyFrame saveKeyFrame(m_keyFrame);
        
        // save the keyframe
        const ndIk6DofEffector::ndLimits* bounds = m_effector->GetLimits();
        ImGui::SliderFloat("x", &m_keyFrame.m_x, bounds[0].m_min, bounds[0].m_max);
        ImGui::SliderFloat("y", &m_keyFrame.m_y, bounds[1].m_min, bounds[1].m_max);
        ImGui::SliderFloat("z", &m_keyFrame.m_z, bounds[2].m_min, bounds[2].m_max);

        ImGui::SliderFloat("pitch", &m_keyFrame.m_pitch, bounds[3].m_min, bounds[3].m_max);
        ImGui::SliderFloat("yaw", &m_keyFrame.m_yaw, bounds[4].m_min, bounds[4].m_max);
        ImGui::SliderFloat("roll", &m_keyFrame.m_roll, bounds[5].m_min, bounds[5].m_max);

        if (m_effector)
        {
            auto BuildMatrix = [this]()
            {
                ndMatrix matrix(ndPitchMatrix(m_keyFrame.m_pitch * ndDegreeToRad) * ndYawMatrix(m_keyFrame.m_yaw * ndDegreeToRad) * ndRollMatrix(m_keyFrame.m_roll * ndDegreeToRad));
                matrix.m_posit.m_x = m_keyFrame.m_x;
                matrix.m_posit.m_y = m_keyFrame.m_y;
                matrix.m_posit.m_z = m_keyFrame.m_z;
                return matrix;
            };

            const ndMatrix matrix(BuildMatrix());
            const ndMatrix changeTest(matrix * m_effector->GetOffsetMatrix().OrthoInverse());
            if (!changeTest.TestIdentity(5.0e-3f))
            {
                m_effector->SetOffsetMatrix(matrix);
                m_worlkSpace.SelectValidState(this, saveKeyFrame);
            }
        }
    }

    ndKeyFrame m_keyFrame;
    ndList<ndJointSlider*> m_limits;
    ndWeakPtr<ndIk6DofEffector> m_effector;
    ndWorkSpaceState m_worlkSpace;
};

static ndSharedPtr<ndModel> LoadAndBindModel(ndDemoEntityManager* const scene, const ndMatrix& location)
{
	ndMeshLoader loader;
	loader.LoadMesh(ndGetWorkingFileName("stewardPlatformActuated.nd"));

	// make an articulated from the loaded mesh
	ndSharedPtr<ndModel> model(new ndModelArticulation());
	ndModelArticulation* const articulation = model->GetAsModelArticulation();
	articulation->Deserialize(*loader.m_mesh);

	// make a hierarchical render mesh and add to the render scene
	ndRender* const renderer = *scene->GetRenderer();
	const ndString materialPath(ndGetWorkingFileName(""));
	ndSharedPtr<ndRenderSceneNode> sceneMesh(ndRenderMeshLoader::CreateRenderSceneMesh(renderer, *loader.m_mesh, materialPath));
	scene->AddEntity(sceneMesh);

	// set the matrix location to both visual and physic
	const ndModelArticulation::ndNode* const rootNode = articulation->GetRoot();
	const ndMatrix matrix(rootNode ? rootNode->m_body->GetMatrix() * location : location);

    // this override thet frame interpolation transform
	sceneMesh->SetTransform(matrix);
	sceneMesh->SetTransform(matrix);
	model->GetAsModelArticulation()->SetTransform(matrix);

    // bind application data
    const ndMesh* const rootMesh = *loader.m_mesh;

    ndIk6DofEffector* effector = nullptr;
    auto BindApplicationData = [&](ndModelArticulation::ndNode* const node)
    {
        if (node->m_joint && node->m_joint->IsType(ndIk6DofEffector::StaticClassName()))
        {
            effector = static_cast<ndIk6DofEffector*>(*node->m_joint);
        }
    
        if (!articulation->IsCloseLoop(node))
        {
            const ndMesh* const meshNode = rootMesh->FindByClosestMatch(node->m_name);
            ndAssert(meshNode);

            // find the visual node this body control by name. 
            const ndMatrix matrix(node->m_body->GetMatrix());
            ndRenderSceneNode* const visualEntityPtr = sceneMesh->FindByClosestMatch(meshNode->GetName());
            ndAssert(visualEntityPtr);
            ndSharedPtr<ndRenderSceneNode> visualEntity((visualEntityPtr == *sceneMesh) ? sceneMesh : visualEntityPtr->GetSharedPtr());

            // add a rigid body with notification callback
            ndBodyKinematic* const parentBody = node->GetParent() ? node->GetParent()->m_body->GetAsBodyKinematic() : nullptr;
            ndSharedPtr<ndBodyNotify> notify(new ndDemoEntityNotify(scene, visualEntity, parentBody));

            if (node->m_body)
            {
                ndDemoEntityNotify* const fastNotify = (ndDemoEntityNotify*)*notify;
                fastNotify->m_capSpeed = ndFloat32(30.0f);
                node->m_body->GetAsBodyDynamic()->SetMaxLinearAndAngularIntegrationStep(node->m_body->GetAsBodyDynamic()->GetMaxAngularStep(), ndFloat32(10.0f));
                node->m_body->SetNotifyCallback(notify);
            }

            if (node->m_joint)
            {
                if ((strcmp(node->m_joint->ClassName(), ndJointWheel::StaticClassName()) == 0) ||
                    (strcmp(node->m_joint->ClassName(), ndJointDoubleHinge::StaticClassName()) == 0))
                {
                    // fast moving wheel
                    ndDemoEntityNotify* const fastNotify = (ndDemoEntityNotify*)*notify;
                    fastNotify->m_capOmega = ndFloat32(100.0f);
                    node->m_body->GetAsBodyDynamic()->SetMaxLinearAndAngularIntegrationStep(ndFloat32(360.0f) * ndDegreeToRad, node->m_body->GetAsBodyDynamic()->GetMaxLinearStep());
                }
            }
        }
    };
    articulation->NodeIterator(BindApplicationData);
    ndAssert(effector);

    ndSharedPtr<ndModelNotify> controller(new ndGoughStewartPlatform(articulation, effector));
    model->SetNotifyCallback(controller);

	return model;
}

void ndBasicLoopJoints(ndDemoEntityManager* const scene)
{
	// build a floor
	ndSharedPtr<ndBody> bodyFloor(BuildFloorBox(scene, ndGetIdentityMatrix(), "blueCheckerboard.png", 0.1f, true));

	ndMatrix matrix(ndGetIdentityMatrix());

	ndPhysicsWorld* const world = scene->GetWorld();
	ndSharedPtr<ndModel> testModel(LoadAndBindModel(scene, matrix));
	world->AddModel(testModel);

    // add an ui control panel
	ndSharedPtr<ndDemoEntityManager::ndDemoUIpanel> controlPanel(new ndGoughStewartPlatformUI((ndGoughStewartPlatform*)*testModel->GetNotifyCallback()));
	scene->SetDemoUIpanel(controlPanel);

    // add some propes for testiong
    class PlaceMatrix : public ndMatrix
    {
        public:
        PlaceMatrix(ndFloat32 x, ndFloat32 y, ndFloat32 z)
            :ndMatrix(ndGetIdentityMatrix())
        {
            m_posit.m_x = x;
            m_posit.m_y = y;
            m_posit.m_z = z;
        }
    };

    AddBox(scene, PlaceMatrix(0.0f, 0.0f, 1.0f), 1.0f, 0.25f, 0.25f, 0.25f);
    AddBox(scene, PlaceMatrix(0.0f, 0.5f, 2.0f), 2.0f, 0.25f, 0.25f, 0.25f);
    AddBox(scene, PlaceMatrix(0.0f, 1.0f, 3.0f), 4.0f, 0.25f, 0.25f, 0.25f);

	matrix.m_posit.m_x -= 5.0f;
	matrix.m_posit.m_y += 1.0f;
	matrix.m_posit.m_z += 0.0f;
	ndQuaternion rotation(ndVector(0.0f, 1.0f, 0.0f, 0.0f), 0.0f * ndDegreeToRad);
	scene->SetCameraMatrix(rotation, matrix.m_posit);
}
