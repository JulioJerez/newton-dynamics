/* Copyright (c) <2003-2018> <Newton Game Dynamics>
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
#include "pyBodyNotify.h"

namespace py = pybind11;


// Tell pybind11 that ndSharedPtr<T> is a reference-counted smart pointer
PYBIND11_DECLARE_HOLDER_TYPE(T, ndSharedPtr<T>, true);

// Provide the raw-pointer extraction helper if ndSharedPtr uses .GetPointer() instead of .get()
namespace pybind11 
{
    namespace detail 
    {
        template <typename T>
        struct holder_helper<ndSharedPtr<T>> 
        {
            static const T* get(const ndSharedPtr<T>& p) 
            {
                return *p;
            }
        };
    }
}

PYBIND11_MODULE(newtonPy, m, py::mod_gil_not_used())
{
    m.doc() = "newton game dynamics 4 binding";

    // *****************************
    // collision shape Interface
    //
    py::class_<ndShape, ndSharedPtr<ndShape>>(m, "Shape");

    py::class_<ndShapeSphere, ndShape, ndSharedPtr<ndShapeSphere>>(m, "ShapeSphere")
        .def(py::init<float>(), py::arg("radios"));

    py::class_<ndShapeBox, ndShape, ndSharedPtr<ndShapeBox>>(m, "ShapeBox")
        .def(py::init<float, float, float>(), py::arg("x"), py::arg("y"), py::arg("z"));

    // *****************************
    // shape Instance Interface
    //
    py::class_<ndShapeInstance, ndSharedPtr<ndShapeInstance>>(m, "ShapeInstance")
        .def(py::init<const ndSharedPtr<ndShape>&>(), py::arg("shape"))
        .def(py::init<const ndShapeInstance&>(), py::arg("instance"))
        .def("set_material_id", [](ndShapeInstance& self, ndInt32 material_id)
        {
            ndShapeMaterial material(self.GetMaterial());
            material.m_userId = material_id;
            self.SetMaterial(material);
        }, py::arg("material_id"));

    // *****************************
    // rigid body body interface
    // 
    py::class_<ndBodyNotify, ndSharedPtr<ndBodyNotify>>(m, "BodyNotifyBase");

    py::class_<pyBodyNotify, ndBodyNotify, ndSharedPtr<pyBodyNotify>>(m, "BodyNotify")
        // Default gravity (0.0, -9.8, 0.0)
        .def(py::init([]() 
        {
            return ndSharedPtr<pyBodyNotify>(new pyBodyNotify(ndVector(ndFloat32(0.0f), ndFloat32(-9.8f), ndFloat32(0.0f), ndFloat32(0.0f))));
        }))
        // Custom gravity passed as 3 floats (x, y, z)
        .def(py::init([](ndFloat32 x, ndFloat32 y, ndFloat32 z) 
        {
            return ndSharedPtr<pyBodyNotify>(new pyBodyNotify(ndVector(x, y, z, ndFloat32(0.0f))));
        }), py::arg("x"), py::arg("y"), py::arg("z"));

    // *****************************
    // rigid body body interface
    // 
    py::class_<ndBody, ndSharedPtr<ndBody>>(m, "BodyBase")
        .def("set_notification", &ndBody::SetNotifyCallback, py::arg("body_notification"));

    py::class_<ndBodyKinematic, ndBody, ndSharedPtr<ndBodyKinematic>>(m, "KinematicRigidBody")
        .def(py::init<>())
        .def("get_matrix", &ndBodyKinematic::GetMatrix)
        .def("set_matrix", &ndBodyKinematic::SetMatrix, py::arg("matrix"))
        .def("set_mass_matrix", [](ndBodyKinematic& self, ndFloat32 mass, const ndShapeInstance& shape) 
        {
            self.SetMassMatrix(mass, shape);
        }, py::arg("mass"), py::arg("collision_shape"))
        .def("set_position", [](ndBodyKinematic& self, ndFloat32 x, ndFloat32 y, ndFloat32 z)
        {
            ndMatrix m(self.GetMatrix());
            m.m_posit = ndVector(x, y, z, ndFloat32(1.0f));
            self.SetMatrix(m);
        }, py::arg("x"), py::arg("y"), py::arg("z"))
        .def("get_position", [](const ndBodyKinematic& self)
        {
            const ndVector p(self.GetMatrix().m_posit);
            return py::make_tuple(p.m_x, p.m_y, p.m_z);
        })
        .def("set_rotation", [](ndBodyKinematic& self, ndFloat32 pitch, ndFloat32 yaw, ndFloat32 roll)
        {
            ndMatrix m(ndPitchMatrix(pitch * ndDegreeToRad) * ndYawMatrix(yaw * ndDegreeToRad) * ndRollMatrix(roll * ndDegreeToRad));
            m.m_posit = self.GetMatrix().m_posit;
            self.SetMatrix(m);
        }, py::arg("pitch_in_degrees"), py::arg("yaw_in_degrees"), py::arg("roll_in_degrees"))
        .def("get_rotation", [](const ndBodyKinematic& self)
        {
            ndVector euler0;
            ndVector euler1(self.GetMatrix().CalcPitchYawRoll(euler0).Scale (ndRadToDegree));
            return py::make_tuple(euler1.m_x, euler1.m_y, euler1.m_z);
        })
        .def("set_collision", &ndBodyKinematic::SetCollisionShape, py::arg("shape_instance"));

    // Factory constructor returning ndSharedPtr<ndBodyDynamic>
    py::class_<ndBodyDynamic, ndBodyKinematic, ndSharedPtr<ndBodyDynamic>>(m, "RigidBody")
        .def(py::init([]()
        {
            return ndSharedPtr<ndBodyDynamic>(new ndBodyDynamic());
        }));

    // *****************************
    // work body interface
    //
    py::enum_<ndWorld::ndSolverModes>(m, "SolverModes")
        .value("STANDARD_SOLVER", ndWorld::ndStandardSolver)
        .value("SIMD8_SOLVER", ndWorld::ndSimd8Solver)
        .value("SIMD16_SOLVER", ndWorld::ndSimd16Solver)
        .export_values();

    py::class_<ndWorld>(m, "WorldBase")
        .def("set_sub_steps", &ndWorld::SetSubSteps, py::arg("solver_sub_steps"))
        .def("set_solver_iterations", &ndWorld::SetSolverIterations, py::arg("joints_iterations"))
        .def("set_threads_count", &ndWorld::SetThreadCount, py::arg("number_of_threads"))
        .def("select_solver", &ndWorld::SelectSolver, py::arg("solver_workgroup_size"))
        .def("add_body", [](ndWorld& self, const ndSharedPtr<ndBody>& body) 
        {
            return self.AddBody(body);
        }, py::arg("rigid_body"));

    // 2. Now pybind11 knows about ndWorld when registering pyWorld
    py::class_<pyWorld, ndWorld>(m, "World")
        .def(py::init<>())
        .def("update", &pyWorld::Update, py::arg("timestep_in_seconds"))
        .def("set_material_restitution", &pyWorld::SetMaterialRestitution, py::arg("material_id0"), py::arg("material_id1"), py::arg("restitution"))
        .def("set_material_friction0", &pyWorld::SetMaterialFriction0, py::arg("material_id0"), py::arg("material_id1"), py::arg("static_friction"), py::arg("kinetic_friction"))
        .def("set_material_friction1", &pyWorld::SetMaterialFriction1, py::arg("material_id0"), py::arg("material_id1"), py::arg("static_friction"), py::arg("kinetic_friction"));
}