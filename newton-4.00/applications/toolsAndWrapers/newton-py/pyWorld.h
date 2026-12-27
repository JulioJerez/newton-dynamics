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

class pyContactCallback : public ndContactCallback
{
	public:
	pyContactCallback(ndScene* const scene);
	virtual ~pyContactCallback() override;
};

class pyWorld: public ndWorld
{
	public:
	enum ndMaterialID
	{
		m_material0 = 0,
		m_material1 = 0,
		m_material2 = 0
	};

	D_CLASS_REFLECTION(pyWorld, ndWorld)

	public:
	pyWorld();

	void Update(ndFloat32 timestep) override;

	void SetMaterialRestitution(ndInt32 id0, ndInt32 id1, ndFloat32 restitution);
	void SetMaterialFriction0(ndInt32 id0, ndInt32 id1, ndFloat32 staticFriction, ndFloat32 kineticFriction);
	void SetMaterialFriction1(ndInt32 id0, ndInt32 id1, ndFloat32 staticFriction, ndFloat32 kineticFriction);

	private:
	ndApplicationMaterial* GetMaterial(ndInt32 id0, ndInt32 id1) const;
};

#endif

