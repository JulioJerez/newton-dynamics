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
#include "ndBipedPlayer.h"
#include "ndPhysicsUtils.h"
#include "ndPhysicsWorld.h"
#include "ndMakeStaticMap.h"
#include "ndDemoEntityNotify.h"
#include "ndDemoEntityManager.h"

namespace ndBipedPlayer
{
	class ndHelpLegend_Sac : public ndDemoEntityManager::ndDemoHelper
	{
		virtual void PresentHelp(ndDemoEntityManager* const scene) override
		{
			ndVector color(1.0f, 1.0f, 0.0f, 0.0f);
			scene->Print(color, "Pre-trained biped.");
			scene->Print(color, "This is a classic reinforcement learning benchmark,");
			scene->Print(color, "commonly used to validate algorithm implementations.");
			scene->Print(color, "The model was trained using the Soft Actor-Critic (SAC) algorithm.");
			scene->Print(color, "The system consists of a heavy box attached to a pole,");
			scene->Print(color, "than can swing freely around a pivot over the box center of mass");
			scene->Print(color, "the pole has a wheel at the end that rolls by applying torque.");
			scene->Print(color, "The objective is to train a neural network to keep");
			scene->Print(color, "the pole balanced in an upright position.");
			scene->Print(color, "You can interact with the simulation");
			scene->Print(color, "and try to knock the pole over using the mouse.");
		}
	};
	
	class ndHelpLegend_Ppo : public ndDemoEntityManager::ndDemoHelper
	{
		virtual void PresentHelp(ndDemoEntityManager* const scene) override
		{
			ndVector color(1.0f, 1.0f, 0.0f, 0.0f);
			scene->Print(color, "unicycle is a typical reinforcement learning");
			scene->Print(color, "It is used to test the correctness of an algorithm implementation.");
			scene->Print(color, "The model is trained using Proximal Policy Gradient (PPO).");
			scene->Print(color, "It consists of a pole attached by a hinge to a sliding cart.");
			scene->Print(color, "The objective goal was to train a neural network to keep");
			scene->Print(color, "the pole balanced in an upright position.");
			scene->Print(color, "You can interact with the simulation and try.");
			scene->Print(color, "to knock the pole over using the mouse.");
		}
	};

	class ndPlaybackController : public ndController
	{
		public:
		ndPlaybackController()
			:ndController()
		{
		}
	};

	char* ndController::m_actuatorNames[]
	{
		// right leg chain
		"Hip_Right",
		"Leg_Right",
		"Tibia_Right",
		"Foot_Right",

		// left leg chain
		"Hip_Left",
		"Leg_Left",
		"Tibia_Left",
		"Foot_Left",

		//// foot soft contact
		//"Ankle_Right",
		//"Ankle_Left",
	};

	ndController::ndController()
		:ndModelNotify()
		,m_agent(nullptr)
		,m_phaseAngle(ndFloat32(0.0f))
		, m_timestep(ndFloat32(0.0f))
		,m_randomImpulseCounter(1)
		,m_currentStep(0)
		,m_isTrainning(false)
	{
	}

	void ndController::Update(ndFloat32 timestep, ndInt32)
	{
		m_timestep = timestep;
		m_agent->Step();

		m_currentStep++;
		m_phaseAngle += ndFloat32(2.0f) * ndPi * ndFloat32(1.54f) * m_timestep;
		m_phaseAngle = ndMod(m_phaseAngle, ndFloat32(2.0f) * ndPi);
	}

	void ndController::PostUpdate(ndFloat32, ndInt32)
	{
		//ndMatrix matrix (m_topBox->GetMatrix());
		//if (ndAbs(matrix.m_posit.m_x) > 399.0f)
		//{
		//	matrix.m_posit.m_x = ndFloat32(0.0f);
		//	GetModel()->GetAsModelArticulation()->SetTransform(matrix);
		//}
		//m_randomImpulseCounter = (m_randomImpulseCounter + 1) % ND_RANDOM_IMPULSE_MOD;
	}

	ndVector ndController::GetRandomPosition()
	{
		ndFloat32 x = ndFloat32(2.0f) * (ndRand() - ndFloat32(0.5f));
		//ndFloat32 z = ndFloat32(40.0f) * (ndRand() - ndFloat32(0.5f));
		ndFloat32 z = ndFloat32(0.0f) * (ndRand() - ndFloat32(0.5f));
		return ndVector(x, ndFloat32(0.0f), z, ndFloat32(0.0f));
	}

	void ndController::ResetModel()
	{
		if (GetModel())
		{
			ndInt32 index = 0;
			auto ResetPose = [&](ndModelArticulation::ndNode* const node)
			{
				ndBodyDynamic* const body = node->m_body->GetAsBodyDynamic();
				if (body)
				{
					body->SetMatrix(m_initialPose[index]);
					body->SetVelocity(ndVector::m_zero);
					body->SetOmega(ndVector::m_zero);
					body->SetSleepState(false);
					index++;
				}
			};
			GetModel()->GetAsModelArticulation()->NodeIterator(ResetPose);

			ndMatrix matrix (m_rootBody->GetMatrix());
			//ndVector posit(GetRandomPosition());
			//matrix.m_posit.m_x = posit.m_x;
			//matrix.m_posit.m_z = posit.m_z;
			GetModel()->GetAsModelArticulation()->SetTransform(matrix);
			GetModel()->GetAsModelArticulation()->ClearMemory();
		}
		m_currentStep = 0;
		m_phaseAngle = ndPi * ndStandardNormalGaussian(ndRand());

		//std::uniform_real_distribution<float> u01(0.0f, 1.0f);
		//m_phase = (u01(m_session->ppo.rng) < 0.5f) ? 0.0f : float(ndPi);
		//std::fill(m_prevAction.begin(), m_prevAction.end(), 0.0f);
		//m_prevX = m_rootBody ? float(m_rootBody->GetMatrix().m_posit.m_x) : 0.0f;
		//m_hasPendingTransition = false;
		//m_localBuffer.clear();
	}

	#pragma optimize( "", off )
	bool ndController::IsTerminal() const
	{
		const bool knee_down = 
			(m_tibiaL && m_tibiaL->GetMatrix().m_posit.m_y < 0.16f) ||
			(m_tibiaR && m_tibiaR->GetMatrix().m_posit.m_y < 0.16f);

		const float yl = m_footL->GetMatrix().m_posit.m_y;
		const float yr = m_footR->GetMatrix().m_posit.m_y;

		const ndMatrix matrix (m_rootBody->GetMatrix());
		//const float rx = float(M.m_posit.m_x);
		const float ry = matrix.m_posit.m_y;
		const float up_y = float(-matrix.m_right.m_y);
		const bool fell = ((ry - (std::min)(yl, yr)) < 0.62f) || knee_down || (up_y < 0.85f);
		return fell;
	}

	ndFixSizeArray<ndBrainFloat, 32> ndController::CalculatePose() const
	{
		ndFixSizeArray<ndBrainFloat, 32> keyFrame;
		const ndFloat32 ramp = ndMin(ndFloat32(1.0f), ndFloat32(m_currentStep) / 25.0f);
		for (int s = 0; s < 2; ++s)
		{
			const ndFloat32 ph = m_phaseAngle + ndFloat32(s) * ndPi;
			const ndFloat32 hip = -6.71f - 22.69f * ndSin(ph) * ramp;
			const ndFloat32 lift = ndMax(ndFloat32(0.0f), ndFloat32(ndCos(ph - 0.92f)));
			const ndFloat32 knee = 19.22f + 68.0f * lift * ramp;
			const ndFloat32 foot = hip + knee + 1.66f - 5.0f * lift * ramp;
			//const int base = s * 3;
			//keyFrame[base + 0] = hip * ndDegreeToRad;
			//keyFrame[base + 1] = knee * ndDegreeToRad;
			//keyFrame[base + 2] = foot * ndDegreeToRad;
			keyFrame.PushBack(hip * ndDegreeToRad); 
			keyFrame.PushBack(0.0f);
			keyFrame.PushBack(0.0f);
			keyFrame.PushBack(knee * ndDegreeToRad);
			keyFrame.PushBack(0);
			keyFrame.PushBack(foot * ndDegreeToRad);
		}
		//keyFrame[6] = 0.0f;
		//keyFrame[7] = 0.0f;
		return keyFrame;
	};

	#pragma optimize( "", off )
	ndBrainFloat ndController::CalculateReward() const
	{
		if (IsTerminal())
		{
			return ndBrainFloat(-1.0f);
		}

		const ndMatrix M (m_rootBody->GetMatrix());
		//const ndFloat32 rx = float(M.m_posit.m_x);
		//const ndFloat32 ry = float(M.m_posit.m_y);
		//const ndFloat32 dz = float(M.m_posit.m_z) - m_startZ;
		//const ndFloat32 dz = float(M.m_posit.m_z);
		//const ndFloat32 yl = float(m_footL->GetMatrix().m_posit.m_y);
		//const ndFloat32 yr = float(m_footR->GetMatrix().m_posit.m_y);
		const ndFloat32 up_y = float(-M.m_right.m_y);
		//const ndFloat32 fwd_x = float(M.m_front.m_x);
		//const ndFloat32 yaw_z = float(M.m_front.m_z);

		//const ndFloat32 vx = (rx - m_prevX) / (std::max)(1e-4f, float(m_timestep));
		ndFloat32 vx = m_rootBody->GetVelocity().m_x;
		 
		const ndFloat32 upright_reward = ndMax(ndFloat32(0.0f), up_y - ndFloat32(0.70f)) / ndFloat32(0.30f);
		 
		ndFloat32 pose_err = 0.0f;
		ndFixSizeArray<ndBrainFloat, 32> ref_deg(CalculatePose());

		//apply pose matching only the leg
		for (ndInt32 i = 0; i < m_actuators.GetCount(); ++i)
		{
			ndJointBilateralConstraint::ndKinematicState state[6];
			ndJointBilateralConstraint* const joint = m_actuators[i];
			const ndInt32 stateCount = joint->GetKinematicState(state);
			for (ndInt32 j = 0; j < stateCount; j += 2)
			{
				const ndFloat32 diff = state[j].m_posit - ref_deg[i];
				pose_err += diff * diff;
			}
		}

		//const ndFloat32 r_pose = std::exp(-5.0f * pose_err);
		//ndFloat32 rew = ndFloat32(1.6f) * ndMin(vx, ndFloat32(1.3f)) * upright
		//	+ 0.50f * upright
		//	+ 0.65f * r_pose
		//	- 0.25f * dz * dz
		//	- 0.30f * yaw_z * yaw_z
		//	- 0.20f * (1.0f - fwd_x);
		const ndFloat32 pose_reward = ndExp(ndFloat32(-5.0f) * pose_err);

		const ndFloat32 speed = ndFloat32(1.3f) - ndMin(vx, ndFloat32(1.3f));
		const ndFloat32 veloc_reward = ndExp(ndFloat32(-5.0f) * speed * speed);
		 
		ndFloat32 reward = 
			ndFloat32(0.4f) * pose_reward +
			ndFloat32(0.4f) * veloc_reward +
			ndFloat32(0.2f) * upright_reward;

		return reward;
	}

	void ndController::ApplyActions(ndBrainFloat* const actions)
	{
		//ndMemSet(actions, ndBrainFloat(0.0f), 24);

		ndInt32 actionIndex = 0;
		ndFixSizeArray<ndBrainFloat, 32> pose(CalculatePose());
		for (ndInt32 i = 0; i < 2; ++i)
		{
			ndInt32 jointIndex = i * 4;
			{
				// set hip angle
				ndFloat32 minLimit;
				ndFloat32 maxLimit;
				ndJointHinge* const joint = static_cast<ndJointHinge*>(m_actuators[jointIndex + 0]);
				ndAssert(joint->IsType(ndJointHinge::StaticClassName()));

				ndInt32 index = i * 6;
				joint->GetLimits(minLimit, maxLimit);
				const ndFloat32 param = pose[index] + actions[actionIndex];
				const ndFloat32 target_rad = ndClamp(param, minLimit, maxLimit);
				joint->SetTargetAngle(target_rad);
				actionIndex++;
			}

			{
				// set hip double hinge
				ndFloat32 minLimit;
				ndFloat32 maxLimit;
				ndJointDoubleHinge* const joint = static_cast<ndJointDoubleHinge*>(m_actuators[jointIndex + 1]);
				ndAssert(joint->IsType(ndJointDoubleHinge::StaticClassName()));
			
				ndInt32 index = i * 6 + 1;
				joint->GetLimits0(minLimit, maxLimit);
				const ndFloat32 param0 = pose[index] + 0.0f;
				const ndFloat32 target_rad0 = ndClamp(param0, minLimit, maxLimit);
				joint->SetTargetAngle0(target_rad0);
				actionIndex++;
			
				joint->GetLimits1(minLimit, maxLimit);
				const ndFloat32 param1 = pose[index + 1] + 0.0f;
				const ndFloat32 target_rad1 = ndClamp(param1, minLimit, maxLimit);
				joint->SetTargetAngle1(target_rad1);
				actionIndex++;
			}
			
			{
				// set knee angle
				ndFloat32 minLimit;
				ndFloat32 maxLimit;
				ndJointHinge* const joint = static_cast<ndJointHinge*>(m_actuators[jointIndex + 2]);
				ndAssert(joint->IsType(ndJointHinge::StaticClassName()));
			
				ndInt32 index = i * 6 + 3;
				joint->GetLimits(minLimit, maxLimit);
				const ndFloat32 param = pose[index] + actions[actionIndex];
				const ndFloat32 target_rad = ndClamp(param, minLimit, maxLimit);
				joint->SetTargetAngle(target_rad);
				actionIndex++;
			}
			
			{
				// set foot double hinge
				ndFloat32 minLimit;
				ndFloat32 maxLimit;
				ndJointDoubleHinge* const joint = static_cast<ndJointDoubleHinge*>(m_actuators[jointIndex + 3]);
				ndAssert(joint->IsType(ndJointDoubleHinge::StaticClassName()));
			
				ndInt32 index = i * 6 + 4;
				joint->GetLimits0(minLimit, maxLimit);
				const ndFloat32 param0 = pose[index] + 0.0f;
				const ndFloat32 target_rad0 = ndClamp(param0, minLimit, maxLimit);
				joint->SetTargetAngle0(target_rad0);
				actionIndex++;
			
				joint->GetLimits1(minLimit, maxLimit);
				const ndFloat32 param1 = pose[index + 1] + actions[actionIndex];
				const ndFloat32 target_rad1 = ndClamp(param1, minLimit, maxLimit);
				joint->SetTargetAngle1(target_rad1);
				actionIndex++;
			}
		}
	}

	#pragma optimize( "", off)
	void ndController::GetObservation(ndBrainFloat* const observation)
	{
		ndBrainMemVector obs(observation, m_stateSpace.m_observations);
		obs.SetCount(0);

		// add main body observations
		const ndMatrix matrix(m_rootBody->GetMatrix());
		const ndVector omega(matrix.UnrotateVector(m_rootBody->GetOmega()));
		const ndVector veloc (matrix.UnrotateVector(m_rootBody->GetVelocity()));
		const ndVector gravityDir (matrix.UnrotateVector (ndVector(ndFloat32 (0.0f), ndFloat32(-1.0f), ndFloat32(0.0f), ndFloat32(0.0f))));
		for (ndInt32 i = 0; i < 3; ++i)
		{
			obs.PushBack(ndBrainFloat(veloc[i]));
			obs.PushBack(ndBrainFloat(omega[i]));
			obs.PushBack(ndBrainFloat(gravityDir[i]));
		}

		// read the phase angle
		obs.PushBack(ndBrainFloat(ndSin(m_phaseAngle)));
		obs.PushBack(ndBrainFloat(ndCos(m_phaseAngle)));

		// add actuator state observations
		for (ndInt32 i = 0; i < m_actuators.GetCount(); ++i)
		{
			ndJointBilateralConstraint::ndKinematicState state[6];
			ndJointBilateralConstraint* const joint = m_actuators[i];
			const ndInt32 stateCount = joint->GetKinematicState(state);
			for (ndInt32 j = 0; j < stateCount; ++j)
			{
				obs.PushBack(state[j].m_posit);
				obs.PushBack(state[j].m_velocity);
			}
		}
	}

	void ndController::CreateArticulatedModel(
		ndDemoEntityManager* const scene,
		ndModelArticulation* const model,
		ndSharedPtr<ndMesh> mesh,
		ndSharedPtr<ndRenderSceneNode> visualMesh)
	{
		model->GetAsModelArticulation()->Deserialize(*mesh);

		auto BindApplicationData = [&](ndModelArticulation::ndNode* const node)
		{
			ndRenderSceneNode* const visualEntityPtr = visualMesh->FindByClosestMatch(node->m_name);
			ndAssert(visualEntityPtr);
			ndSharedPtr<ndRenderSceneNode> visualEntity((visualEntityPtr == *visualMesh) ? visualMesh : visualEntityPtr->GetSharedPtr());
			ndBodyKinematic* const parentBody = node->GetParent() ? node->GetParent()->m_body->GetAsBodyKinematic() : nullptr;
			ndSharedPtr<ndBodyNotify> notify(new ndDemoEntityNotify(scene, visualEntity, parentBody));
			node->m_body->SetNotifyCallback(notify);

			ndShapeMaterial& material = node->m_body->GetAsBodyDynamic()->GetCollisionShape().m_shapeMaterial;
			material.m_userId = ndDemoContactCallback::m_modelPart;
		};
		model->NodeIterator(BindApplicationData);
	}

	void ndController::CalculateModelDof(ndModelArticulation* const ragdoll)
	{
		m_stateSpace.m_actions = 0;
		m_stateSpace.m_intenalDof = 0;
		m_stateSpace.m_observations = 0;

		//m_stateSpace.m_observations += 1; // reference node height
		m_stateSpace.m_observations += 3; // gravity in local spase;
		m_stateSpace.m_observations += 3;  // reference node velocity
		m_stateSpace.m_observations += 3;  // reference node angular velocity
		m_stateSpace.m_observations += 2; // two dof to induce a periodic sequence

		auto GetModelDof = [&](ndModelArticulation::ndNode* const node)
		{
			if (node->m_joint)
			{
				for (ndInt32 i = 0; i < ndInt32(sizeof(m_actuatorNames) / sizeof(m_actuatorNames[0])); ++i)
				{
					if (node->m_name == m_actuatorNames[i])
					{
						ndJointBilateralConstraint::ndKinematicState state[6];
						ndInt32 dof = node->m_joint->GetKinematicState(state);
						m_stateSpace.m_intenalDof += dof;
						break;
					}
				}
			}
		};
		ragdoll->NodeIterator(GetModelDof);
		m_stateSpace.m_actions = m_stateSpace.m_intenalDof;
		m_stateSpace.m_observations += 2 * m_stateSpace.m_intenalDof; // model internal degress of freedon state	
	}

	void ndController::BindArticulation(ndModelArticulation* const ragdoll)
	{
		m_actuators.SetCount(0);
		m_initialPose.SetCount(0);
		auto BindJoints = [this](ndModelArticulation::ndNode* const node)
		{
			ndBodyDynamic* const body = node->m_body->GetAsBodyDynamic();
			if (body)
			{
				m_initialPose.PushBack(body->GetMatrix());
				if (!m_rootBody)
				{
					ndAssert(node->m_name == "Root_Basin");
					m_rootBody = body;
				}
				else if (node->m_name == "Foot_Left")
				{
					m_footL = body;
				}
				else if (node->m_name == "Foot_Right")
				{
					m_footR = body;
				}
				else if (node->m_name == "Tibia_Left")
				{
					m_tibiaL = body;
				}
				else if (node->m_name == "Tibia_Right")
				{
					m_tibiaR = body;
				}
			}
			if (node->m_joint)
			{
				for (ndInt32 i = 0; i < ndInt32 (sizeof(m_actuatorNames) / sizeof (m_actuatorNames[0])); ++i)
				{
					if (node->m_name == m_actuatorNames[i])
					{
						m_actuators.PushBack(*node->m_joint);
						break;
					}
				}

				//if (node->m_name == "Leg_Left" || node->m_name == "Leg_Right")
				//{
				//	ndJointDoubleHinge* const dh = (ndJointDoubleHinge*)j;
				//	dh->SetLimits0(-12.0f * ndDegreeToRad, 12.0f * ndDegreeToRad);
				//	dh->SetAsSpringDamper0(0.001f, 85.0f, 7.0f);
				//	dh->SetTargetAngle0(0.0f);
				//	dh->SetLimits1(-15.0f * ndDegreeToRad, 15.0f * ndDegreeToRad);
				//}
				//else if (node->m_name == "Foot_Left" || node->m_name == "Foot_Right")
				//{
				//	ndJointDoubleHinge* const dh = (ndJointDoubleHinge*)j;
				//	dh->SetLimits0(-8.0f * ndDegreeToRad, 8.0f * ndDegreeToRad);
				//	dh->SetAsSpringDamper0(0.001f, 120.0f, 9.0f);
				//	dh->SetTargetAngle0(0.0f);
				//}
				//else if (node->m_name == "Shoulder_Left" || node->m_name == "Shoulder_Right")
				//{
				//	ndJointHinge* const h = (ndJointHinge*)j;
				//	h->SetLimits(-20.0f * ndDegreeToRad, 20.0f * ndDegreeToRad);
				//	h->SetAsSpringDamper(0.001f, 45.0f, 4.0f);
				//	h->SetTargetAngle(0.0f);
				//}
				//else if (node->m_name == "Arm_Left" || node->m_name == "Arm_Right")
				//{
				//	ndJointDoubleHinge* const dh = (ndJointDoubleHinge*)j;
				//	dh->SetAsSpringDamper0(0.001f, 15.0f, 1.5f);
				//	dh->SetAsSpringDamper1(0.001f, 15.0f, 1.5f);
				//}
			}
		};
		ragdoll->NodeIterator(BindJoints);
	}

	ndModelArticulation* ndController::CreateModel(ndDemoEntityManager* const scene, const ndMatrix& location, const ndRenderMeshLoader& loader, const char* const name)
	{
  		ndMatrix matrix(location);
		matrix.m_posit = FindFloor(*scene->GetWorld(), matrix.m_posit, 200.0f);
		matrix.m_posit.m_y += ndFloat32(0.1f);
		loader.m_mesh->SetMatrix(loader.m_mesh->GetMatrix() * matrix);

		ndSharedPtr<ndRenderSceneNode> visualMesh(loader.m_renderMesh->Clone());
		visualMesh->SetTransform(loader.m_mesh->GetMatrix());
		visualMesh->SetTransform(loader.m_mesh->GetMatrix());

		ndModelArticulation* const model = new ndModelArticulation();
		ndSharedPtr<ndModelNotify> controller(new ndPlaybackController());
		model->SetNotifyCallback(controller);
		ndPlaybackController* const playerController = (ndPlaybackController*)(*controller);
		playerController->CreateArticulatedModel(scene, model, loader.m_mesh, visualMesh);

		char nameExt[256];
		snprintf(nameExt, sizeof(nameExt) - 1, "%s.dnn", name);
		ndString fileName(ndGetWorkingFileName(nameExt));
		ndSharedPtr<ndBrain> policy(ndBrainLoad::Load(fileName.GetStr()));
		playerController->m_agent = ndSharedPtr<ndBrainAgent>(new ndController::ndAgent(policy, playerController));

		// add model a visual mesh to the scene and world
		ndWorld* const world = scene->GetWorld();
		world->AddModel(model);
		scene->AddEntity(visualMesh);
		return model;
	}
}
using namespace ndBipedPlayer;

void ndBipedPlayer_SAC(ndDemoEntityManager* const scene)
{
	ndSharedPtr<ndBody> mapBody(BuildFloorBox(scene, ndGetIdentityMatrix(), "marbleCheckBoard.png", 0.1f, true));

	// add a help message
	ndSharedPtr<ndDemoEntityManager::ndDemoHelper> demoHelper(new ndHelpLegend_Sac());
	scene->SetDemoHelp(demoHelper);

	// oveload the ground friction
	// make sure the ground has enough friction
	ndContactCallback* const callback = (ndContactCallback*)*scene->GetWorld()->GetContactNotify();
	ndMaterial* const defaultMaterial = callback->GetMaterial(ndDemoContactCallback::m_default, ndDemoContactCallback::m_default);
	ndAssert(defaultMaterial);
	defaultMaterial->m_kineticFriction0 = defaultMaterial->m_staticFriction0;
	defaultMaterial->m_kineticFriction1 = defaultMaterial->m_staticFriction1;

	//ndModelMaterial material;
	//callback->RegisterMaterial(material, ndDemoContactCallback::m_modelPart, ndDemoContactCallback::m_modelPart);

	ndMatrix matrix(ndGetIdentityMatrix());
	ndRenderMeshLoader loader(*scene->GetRenderer());
	loader.LoadMesh(ndGetWorkingFileName(ND_MODEL_NAME));
	ndController::CreateModel(scene, matrix, loader, CONTROLLER_NAME_SAC);

	matrix.m_posit.m_x -= 0.0f;
	matrix.m_posit.m_y += 1.5f;
	matrix.m_posit.m_z += -9.0f;
	ndQuaternion rotation(ndVector(0.0f, 1.0f, 0.0f, 0.0f), -90.0f * ndDegreeToRad);
	scene->SetCameraMatrix(rotation, matrix.m_posit);
}

void ndBipedPlayer_PPO(ndDemoEntityManager* const scene)
{
	ndSharedPtr<ndBody> mapBody(BuildFloorBox(scene, ndGetIdentityMatrix(), "marbleCheckBoard.png", 0.1f, true));

	// add a help message
	ndSharedPtr<ndDemoEntityManager::ndDemoHelper> demoHelper(new ndHelpLegend_Ppo());
	scene->SetDemoHelp(demoHelper);
	
	//// oveload the ground friction
	//// make sure the ground has enough friction
	//ndContactCallback* const callback = (ndContactCallback*)scene->GetWorld()->GetContactNotify();
	//ndMaterial* const defaultMaterial = callback->GetMaterial(ndDemoContactCallback::m_default, ndDemoContactCallback::m_default);
	//ndAssert(defaultMaterial);
	//defaultMaterial->m_kineticFriction0 = defaultMaterial->m_staticFriction0;
	//defaultMaterial->m_kineticFriction1 = defaultMaterial->m_staticFriction1;
	
	ndMatrix matrix(ndGetIdentityMatrix());
	ndRenderMeshLoader loader(*scene->GetRenderer());
	loader.LoadMesh(ndGetWorkingFileName(ND_MODEL_NAME));
	ndController::CreateModel(scene, matrix, loader, CONTROLLER_NAME_PPO);

	matrix.m_posit.m_x -= 10.0f;
	matrix.m_posit.m_y += 2.0f;
	matrix.m_posit.m_z += 0.0f;
	ndQuaternion rotation(ndVector(0.0f, 1.0f, 0.0f, 0.0f), 0.0f * ndDegreeToRad);
	scene->SetCameraMatrix(rotation, matrix.m_posit);
}
