# Xovium Sim

Xovium Sim is a Linux flight simulator for a radio-controlled Cessna. Its C++20 core computes flight dynamics, ground contact and sensor readings. PX4 SITL or the built-in demo controller flies the aircraft. You can run Unreal Engine 5.6 in a separate process to watch the flight.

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

Without `--seconds`, the flight continues until you press Ctrl+C. To try the viewer without an autopilot, run `./run.sh --demo --unreal`. Press **1** for the chase camera, **2** for a side view or **3** for a forward view. The lower left corner shows simulation time, airspeed, height of the centre of mass above ground level (AGL) and throttle.

`--px4` starts SITL with the motor off. Add `--takeoff` for automatic takeoff. The script waits for a valid global position, requests a standard takeoff and checks that the aircraft climbs. It never forces arming. For a standalone test without a radio or ground station, the script sets `COM_RC_IN_MODE=4` and `NAV_DLL_ACT=0` only on the local SITL instance.

## PX4 reconnection

If TCP closes, a transfer fails or five seconds pass without a valid actuator command, the core logs `PX4 DISCONNECTED` and keeps listening on `127.0.0.1` at TCP port `4560 + instance`. It preserves the aircraft state, Unreal pose, terrain and open CSV file. Simulation time stops until the connection returns. Unreal displays `WAITING`. Press Ctrl+C to stop waiting.

- `./run.sh --px4` automatically restarts only the SITL process it launched. The delay between failed attempts grows from 0.5 to 5 seconds. Each attempt has a separate working directory within the session and appends output to the same `px4.log`.
- If you run `build/xovium-sim --px4` directly, restart the external SITL with the same instance number. Each connection has 30 seconds to establish lockstep. After a timeout, the core waits for another connection.
- On each new connection the core resets its MAVLink parser and sends fresh sensor data. It accepts only commands stamped for the current exchange. After `PX4 LOCKSTEP 250 Hz`, simulation resumes at the next 4 ms step without speeding up to catch up with wall time.
- A SITL restart can change the state estimate and flight mode. If an armed aircraft was airborne and the new PX4 instance is disarmed, the core logs `PX4 HOLD airborne`. It keeps exchanging sensor data and holds the aircraft pose until a command arrives with the `ARMED` flag. The launcher never rearms automatically or repeats a takeoff request. If the pilot cannot regain control, press Ctrl+C to end the session.

A connection without lockstep, invalid actuator values and airframe collisions with terrain remain fatal errors. Reconnecting cannot resolve them.

## Fly over Dynamic Terrain

Place the separate `dynamic-terrain-headless` repository next to `xovium-sim`. CMake builds the library from source alongside the simulator. For a different layout, run `cmake -S . -B build -DDYNAMIC_TERRAIN_ROOT=/path/to/dynamic-terrain-headless`. Use `-DXOVIUM_TERRAIN=OFF` to build with only the flat runway.

```bash
# Check the physics and record height above ground
./run.sh --terrain --demo --headless --speed 0 --seconds 60 --csv hills.csv

# Fly with PX4 over real terrain without a graphics process
./run.sh --terrain --px4 --takeoff --headless --hz 1000 --speed 0 --seconds 75

# View the same terrain in Unreal Engine
./run.sh --terrain --px4 --takeoff --unreal

# Choose a different map region
./run.sh --terrain /path/to/terrain.json --demo --headless --seconds 30
```

With `--terrain`, the simulator downloads missing tiles at startup and during flight. You can fly without preparing a map. Omit the flag for a flat runway. If you omit the path, the script looks for `../xovium/shared/worlds/dynamic_terrain/terrain.json` and falls back to `../dynamic-terrain-headless/examples/terrain.json`. When invoking the binary directly, always supply a path after `--terrain`. The `origin` field sets the starting point, GPS coordinates and altitude above mean sea level. Choose ground that is level enough for takeoff to the north. The simulator neither levels the ground nor steers around hills.

### Maps and collisions

| Mode | Data loaded |
|---|---|
| `--headless` | Only Terrarium elevation PNGs from `elevation_url` |
| `--unreal`, `--offscreen`, `--nullrhi` | Elevations plus imagery from `imagery_url`. Base textures load first, followed by higher resolution textures under the aircraft and near tile boundaries |
| `--terrain-offline` | Only files from local caches and prepared maps |

The core reads its own `.cache/terrain/` and the read-only `cache` directory specified in the JSON file. When a provider is configured, missing tiles download into the core's own cache. Use `--terrain-cache /path/to/tiles` to choose another directory. Use trusted providers because they receive the requested tile coordinates. Look for `TERRAIN` lines in `sim.log` to see the cache path, download counts and errors.

At startup the core waits for the required elevations around the aircraft, usually 3 × 3 tiles. It moves the background download window as the aircraft flies. Elevations needed for collision checks have the highest priority. If a required tile is still loading, the simulation clock pauses. Once the tile arrives, integration resumes at the same time step. If all attempts to obtain a required elevation fail, the flight stops and the log identifies the tile. Imagery can arrive later without affecting force calculations.

In `terrain.json`, `zoom` sets the elevation and base imagery level. The optional `imagery_zoom` limits detail near the aircraft. It defaults to `zoom + 2`, capped at 22. For a provider with one level, set `imagery_zoom` equal to `zoom`. Unreal uses a solid colour where imagery is missing. The engine makes no requests to map providers.

```bash
# Repeat the flight offline after filling the cache
./run.sh --terrain --terrain-offline --headless --demo --speed 0 --seconds 60
```

Use `terrain-prepare` from `dynamic-terrain-headless` to transfer a selected region to another computer. Its offline `terrain.json` files contain no URLs and cover only the prepared region.

The core samples the height and triangle normal separately for each wheel. It computes suspension compression and damping along the normal, with friction and steering in the tangent plane. The parking brake stays on until arming. Each step checks six points on the airframe, including the nose, wingtips and tail. An airframe strike ends the flight with `airframe hit terrain` and the north/east coordinates. The model omits airframe bounce and structural damage.

In the log, `height` is the height of the centre of mass above the starting elevation. The CSV includes `ground_msl_m`, `altitude_msl_m`, `agl_m`, `wheels_on_ground`, `latitude_deg` and `longitude_deg`. AGL is the aircraft altitude minus the surface elevation directly under the centre of mass. The Unreal overlay displays AGL.

### Dependencies and paths

- The standalone demo requires CMake 3.20 or later, a C++20 compiler, Eigen 3 and Python 3.9 or later. It has been tested on Ubuntu 24.04 with GCC 13.
- On Ubuntu, Dynamic Terrain requires `pkg-config`, `libpng-dev`, `libjpeg-dev`, `libjson-c-dev` and `libcurl4-openssl-dev`.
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
| `--terrain [FILE]` | Stream terrain using the default configuration or a custom `terrain.json` |
| `--terrain-cache DIR` | Set a separate directory for downloaded tiles |
| `--terrain-offline` | Disable network requests for map data |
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
- [PX4](src/px4.cpp) receives MAVLink `HIL_SENSOR`, `HIL_GPS` and `HIL_STATE_QUATERNION` messages and returns `HIL_ACTUATOR_CONTROLS`. Each 4 ms interval contains one, two or four physics steps. The core averages specific force and angular velocity over that interval and adds reproducible barometer and magnetometer noise. If TCP disconnects, simulation time stops until [PX4 reconnects](#px4-reconnection).
- [Unreal Engine](viewer/Source/XoviumView) reads the latest [pose](include/xovium/view.hpp) from a shared file mapped with `mmap`. If the reader is busy, the core skips that update without waiting. The core supplies the aircraft pose, control surface positions and propeller phase. The viewer can skip frames when the frame rate drops. This version sends no renderer feedback to the autopilot.

With Dynamic Terrain enabled, a [separate thread](src/terrain_stream.cpp) publishes the mesh and available imagery to `pose.shm.terrain/` in the session directory. [XVT1 packets](include/xovium/terrain_frame.hpp) carry grid axes in metres and an array of local heights. The [UE client](viewer/Source/XoviumView/TerrainView.cpp) converts metres to centimetres, uses the same cell diagonal and loads one patch per frame. It disables collisions on the visual mesh. The display radius is limited to three tiles in each direction. As imagery arrives, the client updates the material on the existing mesh. Headless mode skips the publishing thread. Version 2 of the pose channel occupies 128 bytes. Rebuild the viewer and core together.

## Build and test

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build -j4
ctest --test-dir build --output-on-failure

# Run the CTest HTTP check separately on 127.0.0.1
python3 tests/stream_http.py

# Optional checks with PX4 and Unreal Engine installed
python3 tests/system.py --px4
python3 tests/restart_sitl.py
./tools/build-view.sh
python3 tests/system.py --unreal
python3 tests/system.py --px4 --unreal
python3 tests/system.py --terrain --px4
python3 tests/system.py --px4 --synthetic-terrain
python3 tests/system.py --terrain --px4 --unreal
```

With MAVLink available, `px4_reconnect` tests disconnects, timeouts, preservation of the aircraft pose and resumption of control. Use `-DXOVIUM_LOOPBACK_TESTS=OFF` in build environments without local sockets. A separate test, `tests/restart_sitl.py`, stops its own PX4 SITL process on the ground and in flight to verify recovery.

For a separate build without MAVLink headers, use `-DXOVIUM_PX4=OFF` and a different build directory. The default build also supports demo flights when those headers are missing. The physics library is available as the `xovium_core` CMake target. Running `build/xovium-sim --px4` directly waits for an external connection. Use `run.sh` to start both processes automatically.

The [test report](docs/validation.md) describes the checks and their limitations. [Component origins](THIRD_PARTY.md) lists the sources of the model and the code it reuses.

## Numerical physics checks

The [report](docs/physics/README.md) lists RMSE, bias and peak absolute error for 16 channels. The [plots](docs/physics/residuals.svg) show the difference between simulated and reference values. The flight comparison uses a fixed 1000 Hz run. Bench tests use analytical references. These checks detect model changes and integration errors. Accuracy relative to a real Cessna remains unverified.

With `BUILD_TESTING=ON`, CTest creates the report in `build/validation/`. You can regenerate it separately or compare a simulation CSV with your own measurements.

```bash
python3 tools/validate.py --build-dir build --output build/validation

python3 tools/validate.py --flight simulation.csv --reference measurements.csv \
  --channels agl_m tas_mps --conditions "RC Cessna, mass 1.67 kg, calm air, straight flight" \
  --output build/comparison
```

The [method and CSV format](docs/validation.md#numerical-references-and-csv-import) cover time alignment, units and limitations. The script writes Markdown, SVG and JSON files locally.

## Automated checks

[GitHub Actions](https://github.com/Xovium-Tech/xovium-sim/actions/workflows/ci.yml) runs GCC and Clang in Release mode and with ASan + UBSan on each push and pull request. Each job summary includes CTest results and a table of errors. Artifacts retain the JUnit XML, CTest log and report with plots for 30 days.

The [nightly workflow](https://github.com/Xovium-Tech/xovium-sim/actions/workflows/nightly.yml) runs at 02:23 UTC and also supports manual dispatch. It builds PX4 v1.16.0, tests the terrain library, flies two 75-second scenarios and interrupts its own SITL process on the ground and in flight. The synthetic map test makes no requests to tile providers.

The optional Unreal job on `main` requires a trusted Linux x64 runner labelled `xovium-ue` with Vulkan, UE 5.6, PX4, CMake, Ninja and the build dependencies. Set `UE_ROOT` and `PX4_BUILD` on that runner and `XOVIUM_UNREAL_NIGHTLY=true` in the repository variables. The job is disabled by default. It compares CSVs at 30, 60 and 120 FPS and tests a flight with PX4. Pull request checks run on GitHub-hosted runners.

## Prototype limitations

The simulator supports one RC aircraft. Aerodynamic coefficients, thrust, servo response and landing gear characteristics are approximate. The model has yet to be compared with flight measurements. A height map or a flat runway defines the physical ground surface. Trees and buildings in the imagery have no separate collision geometry. The scenery around the flat runway is visual only. The simulator does not yet send camera or LiDAR data to PX4.

## License

[BSD 3-Clause](LICENSE) covers the original Xovium Sim code. The RC Cessna model and third-party components retain [their own terms](THIRD_PARTY.md), including the [model license](models/LICENSE).
