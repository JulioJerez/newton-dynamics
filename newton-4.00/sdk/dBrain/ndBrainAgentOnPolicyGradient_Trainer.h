/* Copyright (c) <2003-2022> <Julio Jerez, Newton Game Dynamics>
* 
* This software is provided 'as-is', without any express or implied
* warranty. In no event will the authors be held liable for any damages
* arising from the use of this software.
* 
* Permission is granted to anyone to use this software for any purpose,
* including commercial applications, and to alter it and redistribute it
* freely, subject to the following restrictions:
* 
* 1. The origin of this software must not be misrepresented; you must not
* claim that you wrote the original software. If you use this software
* in a product, an acknowledgment in the product documentation would be
* appreciated but is not required.
* 
* 2. Altered source versions must be plainly marked as such, and must not be
* misrepresented as being the original software.
* 
* 3. This notice may not be removed or altered from any source distribution.
*/

#ifndef ND_BRAIN_AGENT_ON_POLICY_TRAINER_H_
#define ND_BRAIN_AGENT_ON_POLICY_TRAINER_H_

#include "ndBrainStdafx.h"

#include "ndBrain.h"
#include "ndBrainAgent.h"
#include "ndBrainAgentContinuePolicyGradient.h"

// Implementation of Proximal Policy Optimization (PPO) as described in:
// The algorithm is stochastic and uses bootstrapped method for advantage estimation.
// It optionally supports entropy regularization to scale the loss of both
// the actor and critic networks.
// original paper
// https://arxiv.org/abs/1707.06347
// for implementation details, see paper
// https://arxiv.org/pdf/2005.12729
// entropy regularization improvement from 
// https://arxiv.org/pdf/1912.01557
// Reference pseudo code:
// https://spinningup.openai.com/en/latest/algorithms/ppo.html


class ndBrainFloatBuffer;
class ndBrainIntegerBuffer;
class ndBrainUniformBuffer;
class ndBrainAgentOnPolicyGradient_Trainer;

class ndBrainAgentOnPolicyGradient_Agent: public ndBrainAgent
{
	public:
	class ndTrajectory
	{
		public:
		ndTrajectory();
		ndTrajectory(ndInt32 actionsSize, ndInt32 obsevationsSize);

		void Init(ndInt32 actionsSize, ndInt32 obsevationsSize);
	
		ndInt32 GetCount() const;
		void SetCount(ndInt32 count);
		ndInt32 GetCapacity() const;

		void Clear(ndInt32 entry);
		void CopyFrom(ndInt32 entry, ndTrajectory& src, ndInt32 srcEntry);

		ndBrainFloat GetExpectedReward(ndInt32 entry) const;
		void SetExpectedReward(ndInt32 entry, ndBrainFloat expectedReward);

		bool GetAliveState(ndInt32 entry) const;
		void SetAliveState(ndInt32 entry, bool alive);

		ndBrainFloat GetReward(ndInt32 entry) const;
		void SetReward(ndInt32 entry, ndBrainFloat reward);

		ndBrainFloat* GetActions(ndInt32 entry);
		const ndBrainFloat* GetActions(ndInt32 entry) const;

		ndBrainFloat* GetObservations(ndInt32 entry);
		const ndBrainFloat* GetObservations(ndInt32 entry) const;

		ndBrainFloat* GetNextObservations(ndInt32 entry);
		const ndBrainFloat* GetNextObservations(ndInt32 entry) const;

		// for GPU 
		ndInt32 GetStride() const;
		ndInt32 GetAliveOffset() const;
		ndInt32 GetRewardOffset() const;
		ndInt32 GetActionOffset() const;
		ndInt32 GetObsevationOffset() const;
		ndInt32 GetExpectedRewardOffset() const;
		ndInt32 GetNextObsevationOffset() const;
		void GetFlatArray(ndInt32 index, ndBrainVector& output) const;

		ndBrainVector m_alive;
		ndBrainVector m_reward;
		ndBrainVector m_expectedReward;
		ndBrainVector m_actions;
		ndBrainVector m_observations;
		ndBrainVector m_nextObservations;
		ndInt32 m_actionsSize;
		ndInt32 m_obsevationsSize;
	};

	public:
	ndBrainAgentOnPolicyGradient_Agent(ndBrainAgentOnPolicyGradient_Trainer* const master);

	virtual void Step() override;
	virtual void InitWeights() override { ndAssert(0); }
	virtual void OptimizeStep() override { ndAssert(0); }
	virtual void Save(ndBrainSave* const) override { ndAssert(0); }
	virtual bool IsTrainer() const override { ndAssert(0); return true; }
	virtual ndInt32 GetEpisodeFrames() const override;
	virtual void SampleActions(ndBrainVector& action);
	virtual ndFloat32 GetExpectedReward() const override;
	
	protected:
	ndTrajectory m_trajectory;
	ndNomalDistribution m_normalDistribution;
	ndWeakPtr<ndBrainAgentOnPolicyGradient_Trainer> m_owner;

	bool m_isDead;
	friend class ndBrainAgentOnPolicyGradient_Trainer;
};

class ndBrainAgentOnPolicyGradient_Trainer : public ndClassAlloc, public ndBrainContextUpdateCallback
{
	public:
	class HyperParameters : public ndContinuePolicyGradientHyperParameters
	{
		public:
		HyperParameters();

		ndInt32 m_numberOfAgents;
		ndInt32 m_numberOfSamplesPerAgents;
		ndInt32 m_divergenceMaxPasses;
		ndBrainFloat m_divergenceStopThreshold;
		bool m_enableSelModifyingLayerPass;
	};

	ndBrainAgentOnPolicyGradient_Trainer(const HyperParameters& parameters);

	const ndString& GetName() const;
	void SetName(const ndString& name);

	ndSharedPtr<ndBrain> GetPolicyNetwork();

	void OptimizeStep();

	bool IsValid() const;
	bool IsSampling() const;
	ndUnsigned32 GetFramesCount() const;
	ndUnsigned32 GetEposideCount() const;

	ndFloat32 GetAverageScore() const;
	ndFloat32 GetAverageFrames() const;

	const HyperParameters& GetHyperParameneters() const;
	void AddAgent(ndSharedPtr<ndBrainAgentOnPolicyGradient_Agent>& agent);

	private:
	virtual void Update() override;

	void Optimize();
	void UpdateScore();
	void OptimizeCritics();
	void OptimizePolicy();
	void BuildPolicyClass();
	void BuildCriticClass();
	void CalculateAdvantage();
	void UpdateSpecialLayers();
	void TrajectoryToGpuBuffers();
	ndBrainFloat CalculateKLdivergence();
	void SaveTrajectory(ndBrainAgentOnPolicyGradient_Agent* const agent);

	class ndScore
	{
		public:
		ndFloat32 m_trajectoryReward;
		ndInt32 m_trajectorySteps;
	};

	ndString m_name;
	HyperParameters m_parameters;
	ndSharedPtr<ndBrainContext> m_context;
	ndSharedPtr<ndBrainTrainer> m_policyTrainer;
	ndSharedPtr<ndBrainTrainer> m_criticTrainer[2];
	ndSharedPtr<ndBrainTrainerInference> m_referenceCriticTrainer[2];

	ndUniformDistribution m_uniformDistribution;
	ndList<ndSharedPtr<ndBrainAgentOnPolicyGradient_Agent>> m_agents;

	ndSharedPtr<ndBrainFloatBuffer> m_meanBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_sigmaBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_zMeanBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_invSigmaBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_invSigma2Buffer;

	ndSharedPtr<ndBrainFloatBuffer> m_criticTemp0;
	ndSharedPtr<ndBrainFloatBuffer> m_criticTemp1;
	ndSharedPtr<ndBrainFloatBuffer> m_criticTemp2;
	ndSharedPtr<ndBrainFloatBuffer> m_criticTemp3;
	ndSharedPtr<ndBrainFloatBuffer> m_criticTemp4;
	ndSharedPtr<ndBrainFloatBuffer> m_criticTemp5;

	ndSharedPtr<ndBrainFloatBuffer> m_meanGradiendBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_sigmaGradiendBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_uniformDistributionBuffer;

	ndSharedPtr<ndBrainFloatBuffer> m_trainingBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_advantageBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_policyActionBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_invLogLikelihoodBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_policyGradientAccumulator;
	
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchAdvantageBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchGaussianDistribution;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchLikelihoodRatioBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchCriticStateValueBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchBrocastAdvantageBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchInvLogLikelihoodBuffer;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchClippedMinimunZeroGradient;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchClippedMaximumZeroGradient;
	ndSharedPtr<ndBrainFloatBuffer> m_minibatchClippedLikelihoodRatioBuffer;

	ndSharedPtr<ndBrainIntegerBuffer> m_valueShuffleBuffer;
	ndSharedPtr<ndBrainIntegerBuffer> m_minibatchValueShuffleBuffer;

	ndBrainVector m_lastPolicy;
	ndBrainVector m_scratchBuffer;
	ndArray<ndInt32> m_shuffleBuffer;
	ndArray<ndInt32> m_criticShuffleBuffer;
	ndMovingAverage<8> m_averageExpectedRewards;
	ndMovingAverage<8> m_averageFramesPerEpisodes;
	ndBrainAgentOnPolicyGradient_Agent::ndTrajectory m_trajectoryAccumulator;

	ndBrainFloat m_learnRate;
	ndUnsigned32 m_frameCount;
	ndUnsigned32 m_horizonSteps;
	ndUnsigned32 m_eposideCount;
	ndUnsigned32 m_trajectiesCount;
	friend class ndBrainAgentOnPolicyGradient_Agent;
};

#endif 
