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

#ifndef ND_PY_STOCK_MATERIALS_H_
#define ND_PY_STOCK_MATERIALS_H_

#include <newtonStdafx.h>

template<ndInt32 id>
class pyMaterial : public ndApplicationMaterial
{
	public:
	pyMaterial()
		:ndApplicationMaterial()
	{
	}

	pyMaterial(const pyMaterial& src)
		:ndApplicationMaterial(src)
	{
	}

	virtual pyMaterial* Clone() const
	{
		return new pyMaterial(*this);
	}

	virtual void OnContactCallback(const ndContact* const joint, ndFloat32 timestep) const
	{
		//return true;
	}
	virtual bool OnAabbOverlap(const ndBodyKinematic* const body0, const ndBodyKinematic* const body1) const
	{
		return true;
	}
	virtual bool OnAabbOverlap(const ndContact* const joint, ndFloat32 timestep, const ndShapeInstance& instanceShape0, const ndShapeInstance& instanceShape1) const
	{
		return true;
	}
};

#endif

