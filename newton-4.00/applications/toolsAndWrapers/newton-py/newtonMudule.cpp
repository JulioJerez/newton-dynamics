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
    py::class_<ndShape, ndSharedPtr<ndShape>>(m, "ndShape");

    py::class_<ndShapeBox, ndShape, ndSharedPtr<ndShapeBox>>(m, "ndShapeBox")
        .def(py::init<float, float, float>(), py::arg("x"), py::arg("y"), py::arg("z"));

    // *****************************
    // shape Instance Interface
    //
    py::class_<ndShapeInstance, ndSharedPtr<ndShapeInstance>>(m, "ndShapeInstance")
        .def(py::init<const ndSharedPtr<ndShape>&>(), py::arg("shape"))
        // Optional: also expose the copy constructor if needed
        .def(py::init<const ndShapeInstance&>(), py::arg("instance"));

    // *****************************
    // rigid body body interface
    // 
    py::class_<ndBody, ndSharedPtr<ndBody>>(m, "ndBody");

    py::class_<ndBodyKinematic, ndBody, ndSharedPtr<ndBodyKinematic>>(m, "ndBodyKinematic")
        .def(py::init<>())
        .def("SetMatrix", &ndBodyKinematic::SetMatrix)
        .def("GetMatrix", &ndBodyKinematic::GetMatrix);

    // Factory constructor returning ndSharedPtr<ndBodyDynamic>
    py::class_<ndBodyDynamic, ndBodyKinematic, ndSharedPtr<ndBodyDynamic>>(m, "ndBodyDynamic")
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

    py::enum_<ndWorld::ndSolverModes>(m, "ndSolverModes")
        .value("ndStandardSolver", ndWorld::ndStandardSolver)
        .value("ndSimd8Solver", ndWorld::ndSimd8Solver)
        .value("ndSimd16Solver", ndWorld::ndSimd16Solver)
        .export_values();

    py::class_<ndWorld>(m, "ndWorld")
        .def("setSubSteps", &ndWorld::SetSubSteps)
        .def("setSolverIterations", &ndWorld::SetSolverIterations)
        .def("setThreadsCount", &ndWorld::SetThreadCount)
        .def("selectSolver", &ndWorld::SelectSolver)
        .def("addBody", [](ndWorld& self, const ndSharedPtr<ndBody>& body) 
        {
            return self.AddBody(body);
        });

    // 2. Now pybind11 knows about ndWorld when registering pyWorld
    py::class_<pyWorld, ndWorld>(m, "pyWorld")
        .def(py::init<>())
        .def("update", &ndWorld::Update);

}