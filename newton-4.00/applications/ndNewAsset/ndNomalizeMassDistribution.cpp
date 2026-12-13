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

#include "ndNewAssetStdafx.h"
#include "ndAssetEditor.h"
#include "ndNomalizeMassDistribution.h"

ndNomalizeMassDistribution::ndNomalizeMassDistribution(ndAssetEditor* const owner)
	:ndAssetTool(owner)
	,m_totalMass(100.0f)
	,m_massRatio(0.01f)
	,m_inertialRatio(0.25f)
{
	m_totalMass = ndFloat32 (0.0f);
	auto TotalMass = [this](ndMesh* const node)
	{
		ndSharedPtr<ndMeshBody> body(node->GetRigidBody());
		if (body)
		{
			const ndMeshBodyKinematic* const kinBody = (ndMeshBodyKinematic*)*body;
			const ndVector inertia(kinBody->m_invMass.Reciproc());
			m_totalMass += ndReal(inertia.m_w);
		}
	};
	m_owner->GetMesh()->NodeIterator(TotalMass);
}

void ndNomalizeMassDistribution::Execute()
{
	ImGuiWindowFlags flags = ImGuiWindowFlags_None;
	flags |= ImGuiWindowFlags_NoDocking;
	flags |= ImGuiWindowFlags_AlwaysAutoResize;

	bool toolActive = m_owner->GetActiveTool();
	ImGui::Begin("normalize mass distribution", &toolActive, flags);
	m_owner->SetActiveTool(toolActive);
	
	if (ImGui::InputFloat("total mass", &m_totalMass, 0.0, 0.0, "%.3f", ImGuiInputTextFlags_EnterReturnsTrue))
	{
		m_totalMass = ndMax(m_totalMass, ndReal(1.0f));
	}
	if (ImGui::InputFloat("max mass ratio", &m_massRatio, 0.0, 0.0, "%.3f", ImGuiInputTextFlags_EnterReturnsTrue))
	{
		m_massRatio = ndClamp(m_massRatio, ndReal(0.001f), ndReal(1.0f));
	}
	if (ImGui::InputFloat("principal Inertia ratio", &m_inertialRatio, 0.0, 0.0, "%.3f", ImGuiInputTextFlags_EnterReturnsTrue))
	{
		m_inertialRatio = ndClamp(m_inertialRatio, ndReal(0.1f), ndReal(1.0f));
	}

	if (ImGui::Button("execute"))
	{
		m_owner->m_undoRedo.Push(ndSharedPtr<ndUndoRedoCommand>(new ndUndoRedoMeshNode(*m_owner, *m_owner->m_currentSelection)));

		ndFloat32 volume = ndFloat32(0.0f);
		auto TotalVolume = [this, &volume](ndMesh* const node)
		{
			ndSharedPtr<ndMeshBody> body (node->GetRigidBody());
			if (body)
			{
				ndMeshBodyDynamic* const dynBody = (ndMeshBodyDynamic*)*body;
				ndSharedPtr<ndShapeInstance> instance (dynBody->m_shapeInstance.CreateObject());
				ndFloat32 v = instance->GetVolume() * dynBody->m_massVolumeWeigh;
				volume += v;
			}
		};
		m_owner->GetMesh()->NodeIterator(TotalVolume);

		if (m_totalMass > 0.0f)
		{
			ndFloat32 density = m_totalMass / volume;
			auto SetBodyMass = [this, density](ndMesh* const node)
			{
				ndSharedPtr<ndMeshBody> body(node->GetRigidBody());
				if (body)
				{
					ndMeshBodyKinematic* const kinBody = (ndMeshBodyKinematic*)*body;
					ndVector inertia(kinBody->m_invMass.Reciproc());
					inertia = inertia.Scale(ndFloat32(1.0f) / inertia.m_w);
					ndFloat32 maxInertia = ndMax(inertia.m_x, ndMax(inertia.m_y, inertia.m_z));
					ndFloat32 minInertia = ndMin(inertia.m_x, ndMin(inertia.m_y, inertia.m_z));
					if (maxInertia * m_inertialRatio > minInertia)
					{
						minInertia = maxInertia * m_inertialRatio;
						for (ndInt32 i = 0; i < 3; ++i)
						{
							inertia[i] = ndMax(inertia[i], minInertia);
						}
					}

					ndSharedPtr<ndShapeInstance> instance(kinBody->m_shapeInstance.CreateObject());
					ndFloat32 v = instance->GetVolume() * kinBody->m_massVolumeWeigh;
					ndFloat32 bodyMass = density * v;

					inertia = inertia.Scale(bodyMass);
					inertia = inertia.Reciproc();
					kinBody->m_invMass = inertia;
				}
			};
			m_owner->GetMesh()->NodeIterator(SetBodyMass);

			// update mass Ration
			bool balanced = false;
			while (!balanced)
			{
				balanced = true;
				auto CheckMassRatio = [this, &balanced](ndMesh* const node)
				{
					if (node != *m_owner->GetMesh())
					{
						ndSharedPtr<ndMeshBody> body(node->GetRigidBody());
						if (body)
						{
							auto GetParentBody = [](ndMesh* const node)
							{
								ndMesh* parentNode = node->GetParent();
								while (parentNode)
								{
									ndSharedPtr<ndMeshBody> parentBody(parentNode->GetRigidBody());
									if (parentBody)
									{
										return parentBody;
									}
									parentNode = parentNode->GetParent();
								}
								return ndSharedPtr<ndMeshBody>(nullptr);
							};
							ndSharedPtr<ndMeshBody> parentBody(GetParentBody(node));
							if (parentBody)
							{
								ndMeshBodyKinematic* const childBody = static_cast<ndMeshBodyKinematic*>(*body);
								ndMeshBodyKinematic* const kinBody = static_cast<ndMeshBodyKinematic*>(*parentBody);
								ndVector parentMass(kinBody->m_invMass.Reciproc());
								ndVector massMass(childBody->m_invMass.Reciproc());
								if (massMass.m_w < m_massRatio * parentMass.m_w)
								{
									ndFloat32 scale = m_massRatio * parentMass.m_w / massMass.m_w;
									massMass = massMass.Scale(scale);
									childBody->m_invMass = massMass.Reciproc();
									balanced = false;
								}
							}
						}
					}
				};
				m_owner->GetMesh()->NodeIterator(CheckMassRatio);
			}
			m_owner->m_undoRedo.Push(ndSharedPtr<ndUndoRedoCommand>(new ndUndoRedoMeshNode(*m_owner, *m_owner->m_currentSelection)));
		}
	}

	ImGui::End();
}