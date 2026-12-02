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
    ndGoughStewartPlatform(ndModelArticulation* const platform)
        :ndModelNotify()
    {
        SetModel(platform);
    }

    void Update(ndFloat32 timestep, ndInt32 threadId) override
    {
        ndModelNotify::Update(timestep, threadId);

    }

    ndWeakPtr<ndDemoEntityManager> m_scene;
};

class GoughStewartPlatformUI : public ndDemoEntityManager::ndDemoUIpanel
{
    public:

    class ndKeyFrame
    {
        public:
        ndKeyFrame()
            :m_x(ndReal(0.0f))
            ,m_y(ndReal(0.15f))
            ,m_z(ndReal(0.0f))
        {
        }
    
        ndReal m_x;
        ndReal m_y;
        ndReal m_z;
    };

    GoughStewartPlatformUI(ndGoughStewartPlatform* const platform)
        :ndDemoUIpanel()
        ,m_keyFrame()
        ,m_savedKeyFrame()
        ,m_effector(nullptr)
    {
        auto ConfigModel = [this](ndModelArticulation::ndNode* const node)
        {
            if (node->m_joint)
            {
                if (node->m_joint->IsType(ndJointHinge::StaticClassName()))
                {
                    m_limits.Append(static_cast<ndJointHinge*>(*node->m_joint));
                }
                if (node->m_joint->IsType(ndIk6DofEffector::StaticClassName()))
                {
                    m_effector = static_cast<ndIk6DofEffector*>(*node->m_joint);
                }
            }
        };
        platform->GetModel()->GetAsModelArticulation()->NodeIterator(ConfigModel);
    }

    bool CheckLimits() const
    {
        for (ndList<ndJointHinge*>::ndNode* node = m_limits.GetFirst(); node; node = node->GetNext())
        {
            const ndJointHinge* const hinge = node->GetInfo();
            
            ndFloat32 minLimit;
            ndFloat32 maxLimit;
            hinge->GetLimits(minLimit, maxLimit);
            ndFloat32 angle = hinge->GetAngle();

            minLimit += 3.0f * ndDegreeToRad;
            maxLimit -= 3.0f * ndDegreeToRad;
            if ((angle > maxLimit) || (angle < minLimit))
            {
                return false;
            }
        }
        return true;
    }

    virtual void Update(ndDemoEntityManager* const) override
    {
        ndVector color(1.0f, 1.0f, 0.0f, 0.0f);
        
        ImGui::SliderFloat("x", &m_keyFrame.m_x, -0.2f, 0.2f);
        ImGui::SliderFloat("y", &m_keyFrame.m_y,  0.0f, 0.3f);
        ImGui::SliderFloat("z", &m_keyFrame.m_z, -0.2f, 0.2f);

        if (m_effector)
        {
            auto BuildMatrix = [this]()
            {
                ndMatrix matrix(ndGetIdentityMatrix());
                matrix.m_posit.m_x = m_keyFrame.m_x;
                matrix.m_posit.m_y = m_keyFrame.m_y;
                matrix.m_posit.m_z = m_keyFrame.m_z;
                return matrix;
            };

            ndMatrix matrix(BuildMatrix());
            const ndMatrix changeTest(matrix * m_effector->GetOffsetMatrix().OrthoInverse());
            if (!changeTest.TestIdentity(5.0e-3f))
            {
                if (!CheckLimits())
                {
                    m_keyFrame = m_savedKeyFrame;
                    matrix = BuildMatrix();
                }
                m_effector->SetOffsetMatrix(matrix);
                m_savedKeyFrame = m_keyFrame;
            }
        }
    }

    ndKeyFrame m_keyFrame;
    ndKeyFrame m_savedKeyFrame;
    ndList<ndJointHinge*> m_limits;
    ndWeakPtr<ndIk6DofEffector> m_effector;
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
	sceneMesh->SetTransform(matrix);
	sceneMesh->SetTransform(matrix);
	model->GetAsModelArticulation()->SetTransform(matrix);

    // bind application data
    const ndMesh* const rootMesh = *loader.m_mesh;
    auto BindApplicationData = [scene, articulation, rootMesh, &sceneMesh](ndModelArticulation::ndNode* const node)
    {
        if (articulation->IsCloseLoop(node))
        {
            ndTrace(("do somthing\n"));
        }
        else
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
            node->m_body->SetNotifyCallback(notify);
        }
    };
    articulation->NodeIterator(BindApplicationData);

    // add a ui controller 
    ndSharedPtr<ndModelNotify> controller(new ndGoughStewartPlatform(articulation));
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
	ndSharedPtr<ndDemoEntityManager::ndDemoUIpanel> controlPanel(new GoughStewartPlatformUI((ndGoughStewartPlatform*)*testModel->GetNotifyCallback()));
	scene->SetDemoUIpanel(controlPanel);

	matrix.m_posit.m_x -= 8.0f;
	matrix.m_posit.m_y += 2.0f;
	matrix.m_posit.m_z += 2.0f;
	ndQuaternion rotation(ndVector(0.0f, 1.0f, 0.0f, 0.0f), 0.0f * ndDegreeToRad);
	scene->SetCameraMatrix(rotation, matrix.m_posit);
}
