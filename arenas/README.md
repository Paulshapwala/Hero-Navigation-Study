# HeRo arenas

![Starting positions for two robots](arena-layouts.png)

From the development project root, run the following command in a terminal.

```bash
.venv/bin/python testbed/load-robots.py
```

Choose arena 0–7 and 1–8 robots. Press Enter for Arena 3 and two robots. The viewer leaves the robots stationary after settling. Close the window to exit. The first CPU launch can take several minutes.

```bash
# Open Arena 6 with four robots
.venv/bin/python testbed/load-robots.py --arena 6 --robots 4

# Drive two robots for five seconds and check their sensors without a window
.venv/bin/python testbed/load-robots.py --arena 3 --robots 2 --seconds 5 --headless

# Check starting positions only
.venv/bin/python testbed/load-robots.py --arena 7 --robots 8 --check
```

The optional drive uses preset alternating speeds of 50 and 35 mm/s for up to 10 seconds. Each robot has eight IR sensors. There is no autonomous steering. The preview uses enlarged markers for the first two robots only.

The loader reads each local arena.obj, applies the Gazebo orientation and approximates wall footprints on a 1 cm grid with solid blocks 27 cm tall. The Genesis floor replaces the mesh floor. The original Gazebo files retain their upstream package references. The loader runs without Gazebo.

Source: [VERLab HeRo, hero_gazebo/worlds/models](https://github.com/verlab/hero_common/tree/6b4363a24eb426f4fce7b22f532ab44783ab3964/hero_gazebo/worlds/models). The eight arena directories are unchanged local copies. See [third-party notes](../THIRD_PARTY.md) for the upstream licence discrepancy.

## Arena appearance

All eight layouts use a speckled floor with a 50 cm grid, perimeter ticks and striped panel barriers. Add `--plain` for the original materials. The fixed visual mesh has collisions disabled. The original plane and boxes still supply floor contact, wall collisions and IR geometry. Genesis may warn about estimating inertia for the open visual surfaces.

![Arena 3 in Genesis](textures/preview.png)

Save a starting view with `.venv/bin/python testbed/load-robots.py --arena 3 --robots 2 --headless --snapshot arena.png`. If the layout geometry changes, regenerate the visual meshes with `.venv/bin/python arenas/textures/build.py`.
