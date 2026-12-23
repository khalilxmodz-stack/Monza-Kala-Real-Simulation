# Monza Kala Real Simulation

**Platform:** Xbox 360 RGH/JTAG  
**Executable:** native Xbox 360 `.xex`  
**Current milestone:** 0.4.0 — skinned off-road buggy, Ahvenisto map, imported terrain collision and sky reflections

Monza Kala is a C-based driving simulation for the Xbox 360. The current milestone replaces the prototype BMW and procedural oval with the new off-road buggy and the uploaded Ahvenisto race-circuit scene.

## This milestone

- Replaces the BMW E30 prototype with `models/apocalyptic_off_road_buggy.glb`.
- Bakes the GLB bind-pose skin on the build machine, converts the vehicle axes to X=lateral, Y=up, Z=forward, and splits the four wheel meshes using their wheel-joint weights.
- Keeps the four wheel pivots, front steering and wheel spin connected to the existing suspension/vehicle simulation.
- Uses the buggy dimensions and wheel centres to tune a 1,480 kg vehicle with a 3.28 m wheelbase, 2.55 m track width and 0.40 m tyre radius. The converted visual model is about 5.67 m long.
- Imports `models/ahvenisto_race_circuit_rallycross_track.glb` as eight indexed mesh parts, including its embedded base-colour textures.
- Builds a 128x128 heightfield from upward-facing triangles in the imported track. Suspension queries use bilinear height samples with a small nearest-cell fallback; three swept chassis spheres also collide with the imported map's outer bounds.
- Uses `models/skybox.jpeg` as the 16:9 sky image. It is a JPEG in the repository, even though the request referred to `skybox.png`.
- Samples that sky image as the car's environment reflection, with stronger Fresnel reflections, per-pixel directional sunlight and a reflected sun glint.
- Smooths chase-camera yaw and position with bounded response, teleport/discontinuity recovery and a safe look-at basis to prevent abrupt horizon spins.
- Keeps frame-time-based physics stepping and the on-screen FPS counter.
- Runs host tests for vehicle dynamics, elevated terrain handling, imported map height sampling, map boundary sweeps, and generated KMSH indices before packaging the XEX.

## Controls

| Controller | Action |
|---|---|
| Left stick | Steering |
| Right trigger | Accelerate |
| Left trigger | Brake |
| A | Handbrake |
| Back | Exit to dashboard |

## Runtime asset format: KMSH

The converter writes a compact little-endian format:

- 12-byte header: magic `KMSH`, version, part count and table offset.
- One fixed 60-byte record per part.
- Interleaved 32-byte vertices: position (3 floats), normal (3 floats), UV (2 floats).
- 16-bit triangle indices and a local pivot for each animated wheel.
- Each part is limited to 65,535 vertices; long index streams are submitted in triangle-aligned chunks by the runtime.

The GLB files are converted and embedded into generated C headers during the build. No GLB parser or external asset file is needed at runtime.

## Build

GitHub Actions runs the host-side conversion and physics/collision tests, then builds the native Xbox 360 XEX with the pinned XSDK revision. The asset conversion steps require Python 3 and Pillow (`python3-pil` on Ubuntu).

The generated reports include vehicle dimensions, wheel split triangle counts, track geometry counts and the number of valid heightfield cells. The host validation also checks KMSH part bounds and every 16-bit index.

## Current collision and rendering limits

- The track collision is a heightfield plus a swept-sphere boundary around the imported map bounds. It is not yet a full triangle-mesh collider for every wall, building, barrier, tree or movable object in the scene.
- Sky-based environment reflections now affect the car, but they do not yet reflect the actual track or other vehicles. Screen-space reflections, dynamic shadow maps and multi-bounce lighting are not implemented.
- The current vehicle GLB is baked into its bind pose at build time. The four wheels are separated and animated at runtime; other decorative skeletal parts are not animated.
- The sky asset is used as a 2D sky backdrop/environment source. It is not a six-face cubemap.
- A successful CI build and host tests do not prove console performance or final visual quality. The latest XEX still needs to be tested on a physical RGH/JTAG Xbox 360.

## Next work

1. Test steering, suspension, wheel animation, camera, sky and frame rate on the Xbox 360.
2. Add triangle collision for imported curbs, safety rails and vertical obstacles instead of relying on map-boundary sweeps.
3. Add real scene reflections and dynamic shadows.
4. Tune the buggy handling against the actual in-game surface and add suspension/impact feedback.
5. Continue with menus, audio and world interaction.

The original GLB source files remain in `models/`. Check their original Sketchfab licenses before distributing builds that include their geometry or textures.
