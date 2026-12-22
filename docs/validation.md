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
