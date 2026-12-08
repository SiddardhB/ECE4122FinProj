# Physics Sandbox — ECE 4122/6122

Siddardh Budamagunta and Abran Chavez

An interactive 2D rigid-body physics sandbox using C++17, Velocity Verlet, a spatial grid and a persistent `std::thread` pool. OpenGL 3.3, GLFW, GLEW and Dear ImGui are used for the graphical interface.

## Build and test (headless)

From the directory containing `CMakeLists.txt`:

```bash
cmake -S . -B build -DBUILD_SANDBOX_GUI=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
./build/polygon_tests
./build/physics_benchmark 120 | tee benchmark_pace.csv
```

Run benchmarks on an allocated compute node with at least eight CPU cores. The benchmark is the original circle-only, constant-density workload at 1,000, 10,000 and 50,000 bodies, with 1, 2, 4 and 8 configured threads. `results/benchmark_sample.csv` is the original branch's sample; `results/benchmark_merged_container.csv` is a run on the development container, not PACE. Timings from different computers are not directly comparable.

## Build and run GUI

Requires OpenGL development libraries, GLFW >=3.3 and GLEW. Dear ImGui v1.91.9b is fetched by CMake or can be supplied using `-DIMGUI_DIR=/path/to/imgui`. If using the previously configured Conda environment on PACE, activate it and run from an Interactive Desktop terminal:

```bash
conda activate physics_gui
cmake -S . -B build-gui -DBUILD_SANDBOX_GUI=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$CONDA_PREFIX"
cmake --build build-gui --parallel 8
./build-gui/PhysicsSandbox
```

If not using Conda, omit the prefix argument and use your system libraries. A working display and OpenGL 3.3 context are required. The GUI could not be compiled in the development container because its OpenGL development libraries are missing; test the graphical build on PACE.

## Controls

- Select Circle, Rectangle or Regular polygon (3–8 sides). Set dimensions, orientation, mass, initial linear/angular velocity, restitution or static status.
- Spawn tool: left-click in the world. Spawn batch uses the same settings. Overlapping/out-of-bounds placements are rejected.
- Remove tool: left-click a body to remove it. Move tool: left-click a body and then its destination; the body is highlighted while selected. Invalid placements are rejected. Pause to position precisely. Switching tools cancels selection.
- Right drag pans; wheel zooms; Space toggles pause. Single step advances 1/120 s.
- Ballistic paths previews the next second of collision-free motion for up to 100 dynamic bodies. It is not a prediction of collisions.
- Load paused FPS test replaces the scene with a nonoverlapping lattice of up to 50,000 circles. Turn off VSync and trajectory/velocity overlays, wait for the FPS reading to settle, and record FPS at different counts. The cap is a test limit, not a measured 60-FPS capacity. Unpause and repeat separately for combined physics/render performance; the accumulator can discard time when overloaded.

## Physics and verification

Coordinates are meters with +Y upward, angles are radians internally, and the fixed time step is 1/120 s. A mass of zero is static. Convex vertices are recentered around the centroid and ordered counterclockwise; `setMass` updates the moment of inertia. The existing thread pool parallelizes integration and collision detection. The center-cell grid uses enclosing diameters and checks oversized static objects separately. Response is serial and uses one- or two-contact impulses; polygon contacts are detected by SAT and edge clipping. Sandbox boundaries use immovable plane contacts. The three CTest executables cover the existing baseline and new polygon, rotational energy, mixed-grid, thread consistency, wall, placement and stress-scene checks.

The engine is frictionless and uses discrete contact detection and position correction. Energy conservation results apply to tested isolated elastic impacts and uniform gravity; complex simultaneous contacts, resting stacks, high-speed tunneling and position correction can produce errors. Wall impulses exchange momentum with the environment. GUI changes, spawning/removal and moving objects also change system energy/momentum. Optional sand simulation is not implemented.

## Floor friction and sand

Floor friction is a live Coulomb coefficient (0–2, default 0). Only the bottom boundary uses it; ceiling and side walls remain smooth. Ordinary rigid-body pairs remain frictionless. Tangential impulses are capped by the normal impulse times the coefficient and include rotational inertia. Friction dissipates slip energy, but ideal rolling does not stop without rolling resistance. Two-contact friction is solved sequentially after the coupled normal solve, not as a fully coupled friction cone.

Choose the Sand click tool and click in the scene, or use Pour sand at top. Each pour attempts up to 1000 nonoverlapping circular grains, respecting existing bodies, walls and the global body limit. A blocked pour can create fewer grains. The grain radius and friction controls apply to newly spawned grains. Grains have restitution 0.05, area-proportional mass and friction against other grains and ordinary bodies. Ordinary body-body friction is unchanged. Sand is drawn as tan eight-sided disks for reduced rendering cost; physics uses circles. This is a basic discrete-grain model, not a calibrated granular-material solver. Dense piles, rolling, high-speed tunneling and mixed-size grid performance remain limitations.

Run `ctest --test-dir build --output-on-failure` for the original suites and the new `friction_sand_tests` suite. Existing benchmark CSVs predate this revision; rerun benchmarks if reporting this version's performance.
