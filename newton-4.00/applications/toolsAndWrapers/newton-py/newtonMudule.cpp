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

PYBIND11_MODULE(newtonPy, m, py::mod_gil_not_used())
{
    m.doc() = "newton game dynamics 4 binding";

    // 1. Register the base class first
    py::class_<ndWorld>(m, "ndWorld")
        .def("setSubSteps", &ndWorld::SetSubSteps);

    // 2. Now pybind11 knows about ndWorld when registering pyWorld
    py::class_<pyWorld, ndWorld>(m, "pyWorld")
        .def(py::init<>());
}