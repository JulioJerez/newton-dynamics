#  Copyright (c) <2003-2018> <Newton Game Dynamics>
# 
# This software is provided 'as-is', without any express or implied
# warranty. In no event will the authors be held liable for any damages
# arising from the use of this software.
# 
# Permission is granted to anyone to use this software for any purpose,
# including commercial applications, and to alter it and redistribute it
# freely

import time
import newtonPy

# Instantiate and initalize the world
world = newtonPy.pyWorld()
#world.setSubSteps (2)
#world.setThreadsCount(4)
#world.setSolverIterations (6)
#world.selectSolver(newtonPy.ndSimd8Solver)


#box = newtonPy.ndShapeBox(1.0, 1.0, 1.0)
#shape_instance = newtonPy.ndShapeInstance(box)


for step in range(500):
    world.update (1.0/60.0)


print("World created:", world)
time.sleep(5)



