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

namespace ndCarpolePlayer
{
	#define ND_MODEL_NAME				"cartpole.nd"
	#define CONTROLLER_NAME_SAC			"cartpoleSac"
	#define CONTROLLER_NAME_PPO			"cartpolePpo"
	#define TRAJECTORY_STEPS			(1024 * 4)
	#define ND_RANDOM_IMPULSE_MOD		256
	#define ND_RANDOM_IMPULSE_MAGNITUD	ndFloat32 (10.0f)
	#define PUSH_ACCEL					ndBrainFloat (-10.0f * DEMO_GRAVITY)
	#define REWARD_MIN_ANGLE			ndBrainFloat (20.0f * ndDegreeToRad)
	#define REWARD_MAX_SPEED			ndBrainFloat (10.0f)

	enum ndActionSpace
	{
		m_softPush,
		m_actionsSize
	};

	enum ndStateSpace
	{
		m_poleAngle,
		m_poleOmega,
		m_cartSpeed,
		m_observationsSize
	};

	class ndController : public ndModelNotify
	{
		public:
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

			ndController* m_owner;
		};

		ndController();

		void Update(ndFloat32 timestep, ndInt32 threadIndex) override;
		void PostUpdate(ndFloat32 timestep, ndInt32 threadIndex) override;

		void ResetModel();
		bool IsTerminal() const;
		ndBrainFloat CalculateReward() const;
		void ApplyActions(ndBrainFloat* const actions);
		void GetObservation(ndBrainFloat* const observation);

		void CreateArticulatedModel(
			ndDemoEntityManager* const scene,
			ndModelArticulation* const model,
			ndSharedPtr<ndMesh> mesh,
			ndSharedPtr<ndRenderSceneNode> visualMesh);

		static ndModelArticulation* CreateModel(ndDemoEntityManager* const scene, const ndMatrix& location, const ndRenderMeshLoader& loader, const char* const name);

		ndWeakPtr<ndBody> m_cart;
		ndWeakPtr<ndBody> m_pole;
		ndWeakPtr<ndJointBilateralConstraint> m_slider;
		ndWeakPtr<ndJointBilateralConstraint> m_poleHinge;
		ndSharedPtr<ndBrainAgent> m_agent;
		ndFloat32 m_timestep;
		ndInt32 m_randomImpulseCounter;
		bool m_isTrainning;
	};
};

