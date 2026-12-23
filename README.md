# Monza Kala Real Simulation

**Platform:** Xbox 360 RGH/JTAG  
**Executable:** native Xbox 360 `.xex`  
**Current milestone:** 0.3.0 — improved rendering, camera and vehicle handling

Monza Kala is a car-only driving simulation project. The first vehicle is the BMW E30 1985 GLB stored in `models/`. The project is built in C around a lightweight vehicle-physics module and the open-source XSDK runtime.

## Implemented in this milestone

- Rear-wheel-drive vehicle dynamics, five-speed automatic gearbox and engine torque curve.
- Four independently simulated spring/damper suspension corners with bump/rebound travel limits, dynamic longitudinal and lateral weight transfer, Ackermann steering, tyre slip and a combined-grip friction ellipse.
- GLB 2.0 scene traversal with node transforms applied before asset conversion.
- Offline GLB-to-KMSH converter. KMSH stores local-space positions, normals, UV coordinates, 16-bit indices and per-part pivots.
- Automatic separation of the supplied merged Tire mesh into `Wheel_FL`, `Wheel_FR`, `Wheel_RL` and `Wheel_RR`.
- Native XSDK indexed-mesh rendering, a directional sun, per-pixel diffuse/specular response, Fresnel-weighted analytic environment reflections, and a damped third-person chase camera.
- On-screen FPS sampling from the Xbox system clock and frame-time-based physics stepping.
- Continuous three-sphere chassis sweeps against track barrier triangles.
- Procedural oval test circuit, generated as a triangle mesh.
- Vertical triangle queries against the same rendered road/ground mesh for each suspension corner, plus a chassis floor guard.
- Triangle-mesh safety rails around both road edges, tested with a swept-sphere time-of-impact query to prevent high-speed tunnelling.
- Host-side vehicle, track-collision and asset-conversion checks.

The current renderer uses a directional sun and an analytic sky/ground reflection environment. Reflections include the sky gradient and a reflected sun highlight, but do not yet sample the actual track or scenery; full cubemap/scene reflections and original GLB texture/PBR map upload remain future visual milestones.

## Controls

| Controller | Action |
|---|---|
| Left stick | Steering |
| Right trigger | Accelerate |
| Left trigger | Brake |
| A | Handbrake |
| Back | Exit to dashboard |

## Runtime asset format: KMSH

The converter writes a compact little-endian file with:

- 12-byte header: magic `KMSH`, version, part count and table offset.
- One fixed 60-byte record per mesh part.
- Interleaved 32-byte vertices: position (3 floats), normal (3 floats), UV (2 floats).
- 16-bit triangle indices and a local pivot for each wheel.
- Vehicle coordinates in metres: X lateral, Y up, Z forward.

The converter embeds the generated KMSH bytes into a C header during the Xbox build, so the title does not need a GLB parser at runtime.

Run the converter locally:

```sh
python3 tools/glb_to_kmesh.py models/low_poly_car_-_bmw_e30_1985_white.glb \
  --output build/bmw_e30.kmesh \
  --header build/generated/bmw_e30_asset.h \
  --report build/bmw_e30_report.json
python3 tools/check_kmesh_report.py build/bmw_e30_report.json build/bmw_e30.kmesh
```

## Build and cache

GitHub Actions builds the host tests and the Xbox 360 title separately. The XEX job caches:

- `~/xsdk-gcc`: the Xenon PowerPC cross-compiler and binutils.
- `~/xsdk-gcc-work`: downloaded sources, intermediate compiler builds and completed-stage stamps.
- `~/.cache/monza-xsdk-build`: compiled XSDK runtime objects, `libxsdk.a` and the host shader compiler `libxsc.so`.

The XSDK revision is pinned in `.github/workflows/build.yml`; changing that revision or intentionally changing the compiler build recipe requires a cache-key version bump. On a cold runner, the toolchain still has to be built once. Later workflow runs restore the compiler and SDK caches and only rebuild project files and changed dependencies.

Build artifacts:
- `Monza-Kala-Xbox360-XEX`: `monza_kala.xex`
- `Monza-Kala-BMW-E30-KMSH`: converted runtime model and validation report

## Split-screen is intentionally last

**Local two-player split-screen is deferred until the final development stage.** I will only begin split-screen after the single-player game is complete and stable: vehicle handling, car rendering, tracks, triangle collisions, camera, controls, UI/audio, and performance work must be finished first. Until then, the project remains a single-player title; no split-screen code is included in this milestone.

## Known limitations

- The current circuit is a procedural oval test track, not a final recreation of Monza.
- Triangle collision covers wheel/ground height sampling and continuous three-sphere chassis sweeps against the oval's inner/outer safety rails. This is not yet a general-purpose arbitrary-scene rigid-body solver; imported scenery and movable vehicles still need triangle colliders.
- The model's forward axis is corrected during GLB conversion. The renderer currently uses analytic environment reflections rather than reflections of the actual track geometry; GLB textures are not yet sampled at runtime.
- The game has not yet been verified on a physical RGH/JTAG console. A successful CI build proves compilation and XEX packaging, not actual console execution or performance.

## Next milestones

1. Verify the corrected forward direction, damped camera and FPS counter on a physical RGH console; tune scale and camera lag.
2. Extend triangle-mesh collision to imported Monza scenery, curbs and independent barriers, then tune impact damage and rollover response.
3. Add model texture conversion/upload and correct GLB material appearance.
4. Tune the four independent suspension corners, weight transfer, combined-slip tyre forces and wheel contact against detailed track geometry.
5. Add audio, menus, settings, and performance profiling.
6. **Only after the single-player game is finished:** add local two-player split-screen.

## License and source asset

The repository retains the original GLB source model unchanged. Check the model's original Sketchfab license before distributing builds that include its geometry or textures.
