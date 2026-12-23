# Monza Kala Real Simulation

**Target:** Xbox 360 RGH/JTAG  
**Executable:** native `.xex` title  
**Project stage:** vehicle-physics bring-up (0.1.0)

Monza Kala is a car-only driving simulation prototype. The first vehicle is the BMW E30 GLB already stored in `models/`. The current milestone establishes the vehicle dynamics core, a controller-driven Xbox 360 title, and an automated asset-validation/build pipeline. The GLB is currently validated as source content; it is **not yet rendered in-game**.

## Current implementation

- Fixed-step vehicle update at 120 Hz (the game loop presents at 60 Hz).
- Rear-wheel-drive power delivery with a five-speed automatic gearbox.
- Engine torque curve, wheel angular velocity, service brakes and handbrake.
- Four independent spring/damper suspension corners.
- Front-wheel Ackermann steering.
- Per-wheel slip ratio and slip angle, longitudinal/cornering tyre forces, and a combined-slip friction ellipse.
- Rolling resistance and aerodynamic drag.
- Host-side regression tests for stability, acceleration, gear changes, steering and braking.
- Xbox 360 RGH build target using the open-source XSDK toolchain and native XEX packaging.
- GLB 2.0 container and scene/mesh/material/image report generated during CI.

## Controls (player 1)

| Input | Action |
|---|---|
| Left stick | Steering |
| Right trigger | Accelerate |
| Left trigger | Brake |
| A | Handbrake |
| Back | Exit to dashboard |

## Build

### Physics tests on Linux

```sh
cc -std=c11 -O2 -Wall -Wextra -Werror -Iinclude \
  src/physics/vehicle.c tests/physics_tests.c -lm -o physics_tests
./physics_tests
```

### Xbox 360 RGH

The GitHub Actions workflow checks out the pinned XSDK revision, builds its PowerPC/Xenon cross toolchain, builds the XSDK runtime, then produces `monza_kala.xex`. The XEX is uploaded as the `Monza-Kala-Xbox360-XEX` workflow artifact.

The XSDK toolchain is an open-source implementation for unsigned Xbox 360 RGH/JTAG titles. It is not Microsoft's leaked XDK and does not require it.

## Next milestones

1. Parse the validated GLB and convert its meshes/materials into a compact runtime format; verify that all four wheels are independently addressable.
2. Render the BMW E30 with a third-person chase camera and wheel/suspension animation.
3. Replace the flat-ground contact assumption with track mesh raycasts and collision response.
4. Add player 2, a shared two-car simulation, and horizontal split-screen rendering.
5. Profile frame time and memory on the actual RGH console.

## Verification status

A successful GitHub Actions build proves that the source and XEX packaging compile. It does **not** prove the title runs on physical hardware. Console verification still requires launching the artifact on an RGH/JTAG Xbox 360 and checking its log and controller response.

## Asset

- `models/low_poly_car_-_bmw_e30_1985_white.glb`: original source model, retained without modification.
