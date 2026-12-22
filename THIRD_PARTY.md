# Component origins

- [RC Cessna](models/cessna.xovmodel) is a portable Xovium conversion of the PX4 RC Cessna asset. Copyright 2022 PX4 Autopilot for Drones. The bundle retains its source licence in `assets/source/LICENSE`. A copy is available in [models/LICENSE](models/LICENSE).
- The PX4 airframe settings, parts of the fixed-wing force model, sensor calculations and MAVLink conventions are adapted from [Xovium Installer](https://github.com/Xovium-Tech/xovium-installer) under the [Xovium Tech BSD 3-Clause terms](px4/LICENSE). The source components are `backend/assets/unreal/config/px4_airframe.sh`, `backend/assets/unreal/native` and `backend/assets/isaac/Isaac sim/native/src/flight_core.cpp`.
- Eigen, the generated MAVLink headers, PX4 SITL and Unreal Engine are read from local installations. This repository does not include their source trees or executables.
- [M_Terrain.uasset](viewer/Content/M_Terrain.uasset) is the terrain texture material from Xovium Tech's `ue-dynamic-terrain-plugin`, revision `f8892e574448cff8ef131a96fb5c707d0ff9ccba`, under the [Xovium Tech BSD 3-Clause terms](px4/LICENSE). The viewer uses its own copy and loads no terrain plugin.
- `dynamic-terrain-headless` is a separate BSD 3-Clause C++ library. Elevation tiles and aerial photographs come from the user's local map configuration and are excluded from Git.
