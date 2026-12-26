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

#ifndef ND_PY_WORLD_H_
#define ND_PY_WORLD_H_

#include <newtonStdafx.h>

#if 0
#define MAX_PHYSICS_FPS			60.0f

class ndDemoEntityManager;

class ndDemoContactCallback : public ndContactCallback
{
	public:
	enum ndMaterialUserIDs
	{
		m_default = 0,
		m_frictionTest = 1,
		m_aiCar = 2,
		m_aiTerrain = 3,
		m_modelPart = 4,
		m_vehicleTirePart = 5,
		m_dedris = 100,
	};

	enum ndMaterialFlags
	{
		//m_playSound = 1 << 0,
		//m_debrisBody = 1 << 1,
	};

	enum ndMaterialShapeUserIDs
	{
		m_density,
		m_friction,
		m_modelPointer,
		m_materialFlags,
		m_soundSpeedThreshold,
	};

	ndDemoContactCallback(ndScene* const scene);
	~ndDemoContactCallback() override;
};
#endif

class pyWorld: public ndWorld
{
	public:
	D_CLASS_REFLECTION(pyWorld, ndWorld)
#if 0
	class ndDefferedBodyList : public ndTree<ndInt32, ndSharedPtr<ndBody>, ndContainersFreeListAlloc<ndBody>>
	{
		public:
		ndDefferedBodyList();
		void RemovePendingItems();
		ndWeakPtr<pyWorld> m_owner;
	};

	class ndDefferedJointList : public ndTree<ndInt32, ndSharedPtr<ndJointBilateralConstraint>, ndContainersFreeListAlloc<ndJointBilateralConstraint>>
	{
		public:
		ndDefferedJointList();
		void RemovePendingItems();
		ndWeakPtr<pyWorld> m_owner;
	};

	class ndDefferedModelList : public ndTree<ndInt32, ndSharedPtr<ndModel>, ndContainersFreeListAlloc<ndModel>>
	{
		public:
		ndDefferedModelList();
		void RemovePendingItems();
		ndWeakPtr<pyWorld> m_owner;
	};

	class ndDefferedEntityList : public ndTree<ndInt32, ndSharedPtr<ndRenderSceneNode>, ndContainersFreeListAlloc<ndRenderSceneNode>>
	{
		public:
		ndDefferedEntityList();
		void RemovePendingItems();
		ndWeakPtr<pyWorld> m_owner;
	};

	pyWorld(ndDemoEntityManager* const manager);
	virtual ~pyWorld() override;

	virtual void CleanUp() override;

	void AdvanceTime(ndFloat32 timestep);
	ndDemoEntityManager* GetManager() const;

	void NormalUpdates();
	void AccelerateUpdates();
	void SetUpdateMode(bool collisionOnly);

	void DefferedRemoveBody(ndSharedPtr<ndBody> body);
	void DefferedRemoveSceneNode(ndSharedPtr<ndRenderSceneNode> entity);

	void SetCamera(ndSharedPtr<ndRenderSceneNode>& camera);

	private:
	void UpdateTransforms() override;
	void PreUpdate(ndFloat32 timestep) override;
	void PostUpdate(ndFloat32 timestep) override;
	void OnSubStepPostUpdate(ndFloat32 timestep) override;

	void OnAddBody(ndBody* const) const override;
	void OnRemoveBody(ndBody* const) const override;
	void OnAddModel(ndModel* const) const override;
	void OnRemoveModel(ndModel* const) const override;
	void OnAddJoint(ndJointBilateralConstraint* const) const override;
	void OnRemoveJoint(ndJointBilateralConstraint* const) const override;

	//void PhysicsUpdate(ndFloat32 timestep) override;
	void PhysicsUpdate(ndFloat32 timestep);
	void CollisionUpdate(ndFloat32 timestep) override;

	ndDemoEntityManager* m_manager;
	ndFloat32 m_timeAccumulator;
	ndSpinLock m_lock;

	ndDefferedBodyList m_deadBodies;
	ndDefferedJointList m_deadJoints;
	ndDefferedModelList m_deadModels;
	ndDefferedEntityList m_deadEntities;
	
	bool m_updateMode;
	bool m_acceleratedUpdate;
#endif

	public:
	pyWorld();

	void Update(ndFloat32 timestep) override;
};

#endif

