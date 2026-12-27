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
world = newtonPy.World()
world.set_sub_steps (2)
world.set_threads_count(4)
world.set_solver_iterations (6)
world.select_solver(newtonPy.SIMD8_SOLVER)
world.set_material_restitution (0, 0, 0.5)
world.set_material_friction0 (0, 0, 0.8, 1.0)
world.set_material_friction1 (0, 0, 0.8, 1.0)
print("World created:", world)

# add a static box to represent the floor
floor = newtonPy.RigidBody()
box = newtonPy.ShapeInstance(newtonPy.ShapeBox(100.0, 1.0, 100.0))
box.set_material_id(0)
floor.set_collision(box)
world.add_body(floor)

# add a dynamics sphere on top to fall on the floor
ball = newtonPy.RigidBody()
sphere = newtonPy.ShapeInstance(newtonPy.ShapeSphere(0.5))
sphere.set_material_id(0)
ball.set_collision(sphere)
ball.set_position(0, 5, 0)
ball.set_mass_matrix(10, sphere)
ball.set_notification(newtonPy.BodyNotify())
world.add_body(ball)

for step in range(500):
    world.update (1.0/60.0)
    x, y, z = ball.get_position()
    print (x, y, z)

time.sleep(5)



