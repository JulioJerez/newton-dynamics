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

namespace ndBipedPlayer
{
	//#define ND_MODEL_NAME			"ragdoll.nd"
	#define ND_MODEL_NAME			"daveRagdoll2.nd"
	#define CONTROLLER_NAME_SAC		"bipedSac"
	#define CONTROLLER_NAME_PPO		"bipedPpo"

	#define BOX_MASS				ndFloat32(10.0f)
	#define POLE_MASS				ndFloat32(1.0f)
	#define BALL_MASS				ndFloat32(5.0f)

	#define ND_MAX_LEG_JOINT_ANGLE	(ndFloat32 (45.0f) * ndDegreeToRad)

	#define ND_MAX_WHEEL_ALPHA		(ndFloat32 (100.0f))

	#define ND_TERMINATION_ANGLE	(ndFloat32 (45.0f) * ndDegreeToRad)
	#define ND_TRAJECTORY_STEPS		(1024 * 4)

	#define ND_RANDOM_IMPULSE_MOD		256
	#define ND_RANDOM_IMPULSE_MAGNITUD	ndFloat32 (7.0f)

	enum ndActionSpace
	{
		m_wheelTorque,
		m_actionsSize
	};

	//enum ndStateSpace
	//{
	//	m_boxAngle,
	//	m_boxOmega,
	//	m_hingeOmega,
	//	m_hingeAngle,
	//	m_comSpeed,
	//	m_hasContactSupport,
	//	m_observationsSize
	//};

	class ndModelMaterial : public ndApplicationMaterial
	{
		public:
		ndModelMaterial()
			:ndApplicationMaterial()
		{
		}

		ndModelMaterial(const ndModelMaterial& src)
			:ndApplicationMaterial(src)
		{
		}

		ndApplicationMaterial* Clone() const override
		{
			return new ndModelMaterial(*this);
		}

		virtual bool OnAabbOverlap(const ndBodyKinematic* const, const ndBodyKinematic* const) const override
		{
			return false;
		}
	};

	class ndController : public ndModelNotify
	{
		public:
		class ndModelObsevationsActionSpace
		{
			public:
			ndInt32 m_intenalDof;
			ndInt32 m_actions;
			ndInt32 m_observations;
		};

		class ndAgent : public ndBrainAgentContinuePolicyGradient
		{
			public:
			ndAgent(ndSharedPtr<ndBrain>& brain, ndController* const owner)
				:ndBrainAgentContinuePolicyGradient(brain)
				,m_owner(owner)
			{
			}

			void GetObservation(ndBrainFloat* const observation) override
			{
				m_owner->GetObservation(observation);
			}

			virtual void ApplyActions(ndBrainFloat* const actions) override
			{
				m_owner->ApplyActions(actions);
			}

			bool IsTerminal() const override
			{
				return m_owner->IsTerminal();
			}

			virtual ndFloat32 GetExpectedReward() const override
			{
				return 0.0f;
			}
			ndController* m_owner;
		};

		ndController();
		void Update(ndFloat32 timestep, ndInt32 threadId) override;
		void PostUpdate(ndFloat32 timestep, ndInt32 threadId) override;

		void ResetModel();
		ndBrainFloat IsOnAir() const;

		bool IsTerminal() const;
		ndFloat32 GetBoxAngle() const;
		ndFloat32 GetBoxOmega() const;
		ndFloat32 GetPoleAngle() const;
		ndBrainFloat CalculateReward() const;
		void ApplyActions(ndBrainFloat* const actions);
		void GetObservation(ndBrainFloat* const observation);

		void CreateArticulatedModel(
			ndDemoEntityManager* const scene,
			ndModelArticulation* const model,
			ndSharedPtr<ndMesh> mesh,
			ndSharedPtr<ndRenderSceneNode> visualMesh);

		void BindArticulation(ndModelArticulation* const ragdoll);

		ndFixSizeArray<ndBrainFloat, 32> CalculatePose() const;
		void CalculateModelDof(ndModelArticulation* const ragdoll);

		static ndModelArticulation* CreateModel(ndDemoEntityManager* const scene, const ndMatrix& location, const ndRenderMeshLoader& loader, const char* const name);

		ndWeakPtr<ndBodyDynamic> m_footL;
		ndWeakPtr<ndBodyDynamic> m_footR;
		ndWeakPtr<ndBodyDynamic> m_tibiaL;
		ndWeakPtr<ndBodyDynamic> m_tibiaR;
		ndWeakPtr<ndBodyDynamic> m_rootBody;

		ndSharedPtr<ndIkSolver> m_solver;
		ndSharedPtr<ndBrainAgent> m_agent;

		ndFloat32 m_phaseAngle;
		ndModelObsevationsActionSpace m_stateSpace;

		ndFixSizeArray<ndMatrix, 32> m_initialPose;
		ndFixSizeArray<ndJointBilateralConstraint*, 32> m_actuators;
		ndFloat32 m_timestep;
		ndInt32 m_randomImpulseCounter;

		ndInt32 m_currentStep;
		bool m_isTrainning;

		static char* m_actuatorNames[];
	};
};
