# Prototype test results

The tests ran on Ubuntu 24.04 with GCC 13.3, PX4 SITL v1.16.0 and Unreal Engine 5.6.1 using Vulkan. All runs used the RC Cessna model in this repository. Heights in the table measure the distance from the flat runway to the centre of mass.

## PX4 flight tests

| Mode | Physics rate | Simulation time | Result |
|---|---:|---:|---|
| Headless | 1000 Hz | 75 s | 31.48–31.81 m over the final 20 s |
| Unreal, offscreen Vulkan | 1000 Hz | 75 s | 31.44–31.76 m over the final 20 s |
| Unreal, windowed | 500 Hz | 50 s | 31.98 m and 16.09 m/s at the end |
| Unreal, NullRHI | 250 Hz | 50 s | 31.97 m and 16.09 m/s at the end |

PX4 used a takeoff altitude setpoint of 30 m. The aircraft was still converging on that height after entering a circular hold. The autopilot confirmed takeoff. The system test checks that the aircraft stays airborne and armed at 20–45 m over the final 20 seconds. A temporary PX4 diagnostic about the airspeed module cleared before arming. No run used forced arming.

In the first experiment, PX4 received the takeoff command before it had a global position. The script now waits for valid altitude and position flags in `vehicle_global_position`. PX4 readiness time can vary between runs.

## Independence from rendering

The test used the built-in controller, 14 seconds of simulation, 500 Hz physics, twice real-time speed and a CSV sample every 4 ms. Frame counts came from the Unreal log. The measured rates were approximately 30.0, 59.7 and 120.0 frames per wall-clock second for caps of 30, 60 and 120 FPS respectively.

At all three frame caps, the header and all 3,501 samples matched the headless CSV byte for byte. The test compares the files directly. The result applies to one build with the deterministic controller. Independent PX4 processes, other compilers and other platforms may produce different results.

## Other checks

- CTest covers the atmosphere, the effect of wind on sensor readings and forces, drag, control directions, actuator limits, rest on the landing gear, a stationary IMU, attitude stability and trajectory convergence at 250, 500 and 1000 Hz.
- The integration test blocks the shared memory reader and compares the trajectory against a flight without a client. It also checks frame size, timestamps, quaternion normalisation and invalid parameters.
- A build without PX4 headers passed CTest with AddressSanitizer and UndefinedBehaviorSanitizer. Leak detection was disabled for that run.
- The [Unreal screenshot](cessna-px4.png) comes from a PX4 flight after 23 seconds of simulation. The camera and renderer had no role in flight control.

These tests check how the software components work together. Assessing the model's fidelity to a specific aircraft requires thrust and aerodynamic measurements and real flight logs.

## Dynamic Terrain

A separate test at `35.7162542, −120.7615102` used `zoom = 15`, `radius = 2` and a starting elevation of 280 m. The raw elevation in the cache at that point was 272.492 m. After applying the datum offset, the surface 50 m to the north was at 280.811 m. The core placed the Cessna on all three wheels with the centre of mass 0.135 m above ground.

| Test | Result |
|---|---|
| PX4 SITL, 1000 Hz, 75 s headless | 28.93–31.40 m AGL over the final 20 s |
| PX4 SITL, 1000 Hz, 75 s with Unreal Vulkan | 28.84–31.31 m AGL over the final 20 s. The window of 25 grids updated as the aircraft crossed from tile 5392/12899 to 5391/12899 |
| Built-in controller, 500 Hz, 14 s | At 30, 60 and 120 FPS the CSV matched the headless run byte for byte |
| Built-in controller, 500 Hz, 60 s | All 15,001 samples matched across the headless run, streaming to Unreal and the offline copy of the map |
| Unreal NullRHI, elevation-only region | The client received the pose and 25 grids without imagery |

The built-in controller supplied deterministic trajectories for comparison. Separate checks for each PX4 instance covered takeoff confirmation, arming state, wheel contact and height above ground.

The [offline tests](../tests/terrain.py) generate a synthetic slope, cross several XYZ tile boundaries, compare the triangle in the viewer packet against the CSV height and check that the simulation stops at a cliff. The [core tests](../tests/core.cpp) also cover rolling downhill below the local zero elevation and striking the surface with a wingtip. A build with terrain enabled and PX4 disabled passed CTest with AddressSanitizer and UndefinedBehaviorSanitizer, with leak detection disabled.

## In-flight tile downloads

The test started with an empty source directory at the default world coordinates, with `zoom = 15` and `radius = 1`. The two modes used separate caches. PX4 SITL controlled each flight for 75 seconds with physics at 1000 Hz.

- In headless mode with an empty cache, the core fetched 9 required PNG files in 1.09 s. It then downloaded 16 PNGs in the background and 5 more when crossing from `5392/12899` to `5391/12899`. The cache contained 30 elevation files. No imagery directory was created.
- With Unreal Vulkan, the two overlapping regions used 30 elevation PNGs and 12 imagery JPEGs at the base level. After testing refinement near tile boundaries, the cache held 64 additional level 17 JPEGs for the four nearest patches. The `XOVIUM_TERRAIN_TEXTURE` log confirmed that the viewer replaced the temporary material and updated the texture to 1024 × 1024 in flight.
- The headless demo produced identical CSVs on a cold start and a repeat run with `--terrain-offline`. A separate comparison with Unreal using the default cache at 30, 60 and 120 FPS also produced byte-for-byte identical CSVs.

The [local HTTP server test](../tests/stream_http.py) simulates an HTTP 503 response, a corrupt PNG with HTTP 200, delayed imagery and a missing required tile. With a warm cache, repeating the tested route generated no requests. Delayed imagery left the trajectory unchanged. When the starting elevation was unavailable, the core exited with an error before publishing any state.

## Numerical references and CSV import

The [table and plots](physics/README.md) cover the RC Cessna in this repository. No coefficients were fitted to the test results. The numerical tolerances in the [validation script](../tools/validate.py) detect software regressions. A small RMSE between two runs of the same model cannot establish accuracy relative to a real aircraft.

### Reference generation

The [reference trajectory](../tests/data/cessna-1000hz.csv) comes from revision [f172f00](https://github.com/Xovium-Tech/xovium-sim/commit/f172f00be70c257d5bec8b3c192928e0f9afe659) built in Release mode on Ubuntu 24.04 with GCC 13. The command `build/xovium-sim --demo --hz 1000 --seconds 60 --speed 0 --csv flight.csv` ran the aircraft on a flat runway with no wind. Starting at sample zero, every 25th row of the 250 Hz CSV was retained with 12 significant digits. This gave 601 samples from 0 to 60 s inclusive. The comparison uses the same timestamps for the current model at 500 Hz. CTest leaves the reference file unchanged.

The [test bench](../tests/bench.cpp) calls the production model code. The force test uses an airspeed of 16 m/s, zero sideslip and angles of attack from −10° to 12°. It compares lift and drag against the specified pre-stall polar. Thrust is the difference in axial force between full and zero throttle. These tests check the implementation of the equations. Calibrating the coefficients requires aerodynamic and thrust measurements.

The reference for the roll servo and throttle uses a continuous rate-limited response followed by exponential settling. For a step to `u = 0.733`, the transition occurs at `t₀ = u/r − τ`. The response is `r·t` before the transition and `u − r·τ·exp(−(t−t₀)/τ)` afterwards. At rest, the test compares the sum of the three spring forces to the aircraft weight. This static check cannot establish the accuracy of landing damping.

### Compare your own recordings

Each CSV needs a `time_us` column in whole microseconds and at least one measurement channel in common. Use the same time origin, axes and units in both files. Distinguish ground speed from airspeed and altitude above mean sea level from height above ground.

| Fields | Meaning and units |
|---|---|
| `n,e,d`, `vn,ve,vd` | Centre of mass position in metres and velocity in m/s in the north-east-down frame |
| `agl_m`, `altitude_msl_m`, `ground_msl_m` | Height above ground, centre of mass altitude above mean sea level and ground elevation above mean sea level, in metres |
| `tas_mps`, `pitot_pa`, `pressure_pa` | True airspeed in m/s, differential pressure and static pressure in Pa |
| `p,q,r`, `gx,gy,gz`, `ax,ay,az` | Angular rates and gyroscope readings in rad/s, and specific force in m/s² in the forward-right-down frame |
| `aileron,elevator,rudder,throttle` | Normalised control surface positions from −1 to 1 and throttle from 0 to 1 |

Each file must have at least two rows with strictly increasing timestamps. The script linearly interpolates model values at the reference timestamps and rejects extrapolation, duplicate timestamps and non-numeric values. Without `--channels`, it compares all supported channels shared by the files. Split recordings at gaps before comparing continuous intervals. Use `--conditions` to describe the data source, mass, wind, control mode and manoeuvre. CSV comparison leaves model parameters unchanged and does not replay pilot inputs.

Each error is the simulated value minus the reference value. All samples have equal weight. The report lists sample count, RMSE, signed mean error and peak absolute error for each channel. External CSV comparisons have no pass or fail verdict. Measurement files stay local.

## Integration results

The local Ubuntu 24.04 run used PX4 v1.16.0 at revision `6ea3539`, Dynamic Terrain Headless `84e37e1` and UE 5.6.1 with Vulkan. Heights in the table are relative to the surface under the centre of mass. The synthetic map rose one metre to the north per tile at zoom level 15. The test used no external map providers.

| Scenario | Observation |
|---|---|
| PX4 on the runway, 1000 Hz, 75 s | 31.48–31.85 m AGL over the final 20 s |
| PX4 over the test terrain, 1000 Hz, 75 s | 31.41–31.59 m AGL over the final 20 s |
| PX4 and Unreal over the same terrain, 1000 Hz, 75 s | 31.36–31.53 m AGL over the final 20 s |
| Demo over the test terrain, 500 Hz, 14 s | At 30, 60 and 120 FPS each CSV matched the headless run byte for byte |
| SITL process stopped on the ground | A second process connected to the same core. The CSV contained 1,251 samples over 5 s at 4 ms intervals |
| SITL stopped in flight | The new SITL connected while disarmed. The simulation stayed paused without another takeoff request |
| Test MAVLink client | After an airborne disconnect, four disarmed packets left the pose unchanged. An armed command resumed integration at the 5.004 s step |

The last scenario verifies the protocol for resuming control. It does not establish that a restarted PX4 can recover navigation and flight control on its own at an arbitrary point in flight.
