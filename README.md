# Xovium Sim

Xovium Sim is a Linux flight simulator for a radio-controlled Cessna. Its C++20 core computes flight dynamics, runway contact and sensor readings. PX4 SITL or the built-in demo controller flies the aircraft. You can run Unreal Engine 5.6 in a separate process to watch the flight.

![RC Cessna during a PX4 SITL test flight in Unreal Engine](docs/cessna-px4.png)

## First flight

Run one of these commands from the repository root. The script builds the components needed for that flight.

```bash
# Run 60 seconds of simulation without Unreal Engine or PX4
./run.sh --demo --headless --speed 0 --seconds 60 --csv flight.csv

# Let PX4 take off from the runway and enter a circular hold
./run.sh --px4 --takeoff --headless --seconds 75 --speed 0

# Fly the same scenario in real time in an Unreal Engine window
./run.sh --px4 --takeoff --unreal
```

Without `--seconds`, the flight continues until you press Ctrl+C. To try the viewer without an autopilot, run `./run.sh --demo --unreal`. Press **1** for the chase camera, **2** for a side view or **3** for a forward view. The lower left corner shows simulation time, airspeed, height above the runway and throttle.

`--px4` starts SITL with the motor off. Add `--takeoff` for automatic takeoff. The script waits for a valid global position, requests a standard takeoff and checks that the aircraft climbs. It never forces arming. For a standalone test without a radio or ground station, the script sets `COM_RC_IN_MODE=4` and `NAV_DLL_ACT=0` only on the local SITL instance.

### Dependencies and paths

- The standalone demo requires CMake 3.20 or later, a C++20 compiler, Eigen 3 and Python 3.9 or later. It has been tested on Ubuntu 24.04 with GCC 13.
- For PX4, use a **PX4 v1.16** lockstep build that includes `bin/px4`, `etc/init.d-posix` and the MAVLink headers under `mavlink/common/mavlink.h`.
- For graphics, install **Unreal Engine 5.6** for Linux with its build tools and Vulkan. The first build and shader compilation may take several minutes.

In the Xovium workspace, the scripts resolve paths relative to this repository. For other layouts, set only the variables you need.

```bash
export PX4_BUILD=/path/to/PX4-Autopilot/build/px4_sitl_default
export UE_ROOT=/path/to/UnrealEngine-5.6
```

The default paths are `../xovium/px4/source/build/px4_sitl_default` and `../xovium/simulation/unreal-engine/engine`. Other simulators' source files and settings remain unchanged. Headless mode runs without Unreal Engine.

### Options

| Flag | Purpose |
|---|---|
| `--hz 250\|500\|1000` | Physics integration rate, 500 Hz by default |
| `--speed 1` | Simulation speed relative to wall time. Use 0 to run as fast as possible |
| `--seconds 75` | Flight duration in simulation time, rounded up to the next 4 ms boundary |
| `--instance 42` | Local PX4 instance number. The simulator listens on TCP port 4560 plus this number |
| `--wind -2 1 0` | Constant wind in m/s along the north, east and down axes |
| `--qgc` | Send local PX4 telemetry to QGroundControl on UDP port 14550 |
| `--fps 60` | Limit the Unreal Engine frame rate |
| `--offscreen` | Render with Vulkan without opening a window |
| `--nullrhi` | Run the Unreal client without rendering to debug data exchange |
| `--screenshot flight.png --shot-at 23` | Save the first available frame after 23 seconds of simulation |
| `--csv flight.csv` | Record state at 250 Hz in a new file |

Run `./run.sh --help` for all options. Each session gets its own directory under `runs/cessna-*/` for logs and PX4 state. The script leaves QGroundControl startup to the user. External UDP and DDS connections are off by default.

## Architecture

- The [aircraft model](models/cessna.xovmodel) contains the original RC Cessna geometry. The [converter](tools/model.py) expresses link masses and inertia tensors in a common frame, then computes the centre of mass and ground contact points. It also prepares the geometry for the Unreal build. The supported Cessna v1 model uses fixed link positions for inertia calculations.
- The [physics core](src/physics.cpp) integrates six degrees of freedom using the midpoint method. A unit quaternion maps forward-right-down (FRD) coordinates to north-east-down (NED). State uses SI units and refers to the centre of mass. Aerodynamics and the pitot tube share wind and air density. The landing gear has three sprung contact points with damping and friction.
- [PX4](src/px4.cpp) receives MAVLink `HIL_SENSOR`, `HIL_GPS` and `HIL_STATE_QUATERNION` messages and returns `HIL_ACTUATOR_CONTROLS`. Each 4 ms interval contains one, two or four physics steps. The core averages specific force and angular velocity over that interval and adds reproducible barometer and magnetometer noise. The process exits with an error if the connection drops.
- [Unreal Engine](viewer/Source/XoviumView) reads the latest [pose](include/xovium/view.hpp) from a shared file mapped with `mmap`. If the reader is busy, the core skips that update without waiting. The core supplies the aircraft pose, control surface positions and propeller phase. The viewer can skip frames when the frame rate drops. This version sends no renderer feedback to the autopilot.

## Build and test

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build -j4
ctest --test-dir build --output-on-failure

# Optional checks with PX4 and Unreal Engine installed
python3 tests/system.py --px4
./tools/build-view.sh
python3 tests/system.py --unreal
python3 tests/system.py --px4 --unreal
```

For a separate build without MAVLink headers, use `-DXOVIUM_PX4=OFF` and a different build directory. The default build also supports demo flights when those headers are missing. The physics library is available as the `xovium_core` CMake target. Running `build/xovium-sim --px4` directly waits for an external connection. Use `run.sh` to start both processes automatically.

The [test report](docs/validation.md) describes the checks and their limitations. [Component origins](THIRD_PARTY.md) lists the sources of the model and the code it reuses.

## Prototype limitations

The simulator supports one RC aircraft. Aerodynamic coefficients, thrust, servo response and landing gear characteristics are approximate. The model has yet to be compared with flight measurements. The runway is flat. Hills, trees and buildings are scenery only. This version has no collisions with those objects, airframe damage, dynamic terrain or camera and LiDAR feeds to PX4.
