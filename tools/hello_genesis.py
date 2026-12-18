import genesis as gs

# Use your CPU for simulation
gs.init(backend=gs.cpu)

# Create a scene with a visible window
scene = gs.Scene(show_viewer=True)

# Add a ground plane and the bundled Franka robot arm
scene.add_entity(gs.morphs.Plane())
scene.add_entity(
    gs.morphs.MJCF(file="xml/franka_emika_panda/panda.xml")
)

# Prepare the simulation, then advance it
scene.build()

for _ in range(1000):
    scene.step()

