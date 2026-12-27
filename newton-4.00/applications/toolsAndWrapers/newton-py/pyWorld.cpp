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

#include <newtonStdafx.h>

#include "pyWorld.h"
#include "pyStockMaterials.h"

pyContactCallback::pyContactCallback(ndScene* const scene)
	:ndContactCallback(scene)
{
}

pyContactCallback::~pyContactCallback()
{
}

pyWorld::pyWorld()
	:ndWorld()
{
	ClearCache();
	SetSubSteps(2);
	//SetThreadsCount(4);
	SetSolverIterations(6);
	SelectSolver(ndWorld::ndSimd8Solver);
	SetContactNotify(ndSharedPtr<ndContactNotify>(new pyContactCallback(GetScene())));

	// Pre-populate the 4 fast C++ material entries
	ndSharedPtr<ndApplicationMaterial> material_0_0(new pyMaterial<0>());
	ndSharedPtr<ndApplicationMaterial> material_0_1(new pyMaterial<1>());
	ndSharedPtr<ndApplicationMaterial> material_0_2(new pyMaterial<2>());
	ndSharedPtr<ndApplicationMaterial> material_1_1(new pyMaterial<3>());
	ndSharedPtr<ndApplicationMaterial> material_1_2(new pyMaterial<4>());
	ndSharedPtr<ndApplicationMaterial> material_2_2(new pyMaterial<5>());

	ndContactCallback* const callback = (ndContactCallback*)*GetContactNotify();
	callback->RegisterMaterial(**material_0_0, m_material0, m_material0);
	callback->RegisterMaterial(**material_0_1, m_material0, m_material1);
	callback->RegisterMaterial(**material_0_2, m_material0, m_material2);
	callback->RegisterMaterial(**material_1_1, m_material1, m_material1);
	callback->RegisterMaterial(**material_1_2, m_material1, m_material2);
	callback->RegisterMaterial(**material_2_2, m_material2, m_material2);
}

void pyWorld::Update(ndFloat32 timestep)
{
	ndWorld::Update(timestep);
	Sync();
}

ndApplicationMaterial* pyWorld::GetMaterial(ndInt32 id0, ndInt32 id1) const
{
	pyContactCallback* const contactNotify = static_cast<pyContactCallback*>(*GetScene()->GetContactNotify());
	ndMaterial* const material = contactNotify->GetMaterial(id0, id1);
	return static_cast<ndApplicationMaterial*>(material);
}

void pyWorld::SetMaterialRestitution(ndInt32 id0, ndInt32 id1, ndFloat32 restitution)
{
	ndApplicationMaterial* const material = GetMaterial(id0, id1);
	material->m_restitution = ndClamp(restitution, ndFloat32(0.0f), ndFloat32(1.0f));
}

void pyWorld::SetMaterialFriction0(ndInt32 id0, ndInt32 id1, ndFloat32 staticFriction, ndFloat32 kineticFriction)
{
	ndApplicationMaterial* const material = GetMaterial(id0, id1);
	staticFriction = ndClamp(staticFriction, ndFloat32(0.0f), ndFloat32(1.0f));
	kineticFriction = ndClamp(kineticFriction, ndFloat32(0.0f), ndFloat32(1.0f));
	staticFriction = ndMin(staticFriction, kineticFriction);
	
	material->m_staticFriction0 = staticFriction;
	material->m_kineticFriction0 = kineticFriction;
}

void pyWorld::SetMaterialFriction1(ndInt32 id0, ndInt32 id1, ndFloat32 staticFriction, ndFloat32 kineticFriction)
{
	ndApplicationMaterial* const material = GetMaterial(id0, id1);
	staticFriction = ndClamp(staticFriction, ndFloat32(0.0f), ndFloat32(1.0f));
	kineticFriction = ndClamp(kineticFriction, ndFloat32(0.0f), ndFloat32(1.0f));
	staticFriction = ndMin(staticFriction, kineticFriction);

	material->m_staticFriction1 = staticFriction;
	material->m_kineticFriction1 = kineticFriction;
}
