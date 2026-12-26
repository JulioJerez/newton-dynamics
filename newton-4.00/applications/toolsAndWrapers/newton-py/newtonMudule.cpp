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
        // Optional: also expose the copy constructor if needed
        .def(py::init<const ndShapeInstance&>(), py::arg("instance"));

    // *****************************
    // rigid body body interface
    // 
    py::class_<ndBody, ndSharedPtr<ndBody>>(m, "BodyBase");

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
        .def("set_collision", &ndBodyKinematic::SetCollisionShape, py::arg("shape_instance"));

    // Factory constructor returning ndSharedPtr<ndBodyDynamic>
    py::class_<ndBodyDynamic, ndBodyKinematic, ndSharedPtr<ndBodyDynamic>>(m, "RigidBody")
        .def(py::init([]() 
        {
            return ndSharedPtr<ndBodyDynamic>(new ndBodyDynamic());
        }))
        .def("SetMassMatrix", [](ndBodyDynamic& self, ndFloat32 mass, const ndShapeInstance& shape) 
        {
            self.SetMassMatrix(mass, shape);
        });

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
        .def("update", &ndWorld::Update, py::arg("timestep_in_seconds"));

}