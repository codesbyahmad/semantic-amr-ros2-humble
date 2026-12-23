# CAD Manifest — `mini_bot` 3-Tier Black Waffle-Plate AMR

Generated in one pass with FreeCAD `26.3.0` (`build_waffle_amr.py`).

## Overall Dimensions
- **Plates (×3):** `180 × 176 × 4 mm` chamfered matte-black (`#1A1A1D`) waffle-grid plates
  - Lower plate: `Z = 53.0..57.0 mm`
  - Middle plate: `Z = 97.0..101.0 mm`
  - Upper plate: `Z = 137.0..141.0 mm`
- **Wheel track / radius:** `0.210 m` (`Y = ±0.105 m`), `R = 0.040 m`, width `0.025 m`
- **Casters (×2 symmetric):** low-profile recessed ball transfers (`Ø12 mm`, `R = 0.006 m`) in tapered flanged steel cups tucked flat against `plate_lower` (`Z = 53 mm`) at `X = ±0.070 m`, peeking `4.0 mm` below the rolled cup lip with bottom tangent flush at `Z = 0.000 m` (replaces oversized `Ø40 mm` ball casters)
- **Overall bounding box (mm):** `X [-90.0, 91.0]`, `Y [-119.7, 119.7]`, `Z [-0.0, 184.0]`
- **Standoffs:** 8× brushed-silver M3 hex (`8 mm` AF, 4× 40 mm lower + 4× 36 mm upper) at `(±74, ±72)` mm + 4× M3 socket-cap screws

## ROS 2 Link Origins & Mass / Inertia Summary

| Link | Parent | Origin `(x, y, z)` m | RPY `(r, p, y)` rad | Mass (kg) | Meshes (in link frame, m) |
| --- | --- | --- | --- | --- | --- |
| `base_footprint` | — | `(0.000, 0.000, 0.000)` | `(0, 0, 0)` | 0.00 | — |
| `base_link` | `base_footprint` | `(0.000, 0.000, 0.075)` | `(0, 0, 0)` | 1.20 | `base_link_{plates,metal,battery,pcb_red,pcb_black,led_green,led_red}.stl` |
| `left_wheel_link` | `base_link` | `(0.000, 0.105, -0.035)` | `(0, 0, 0)` | 0.08 | `left_wheel.stl`, `left_wheel_hub.stl` |
| `right_wheel_link` | `base_link` | `(0.000, -0.105, -0.035)` | `(0, 0, 0)` | 0.08 | `right_wheel.stl`, `right_wheel_hub.stl` |
| `caster_link` | `base_link` | `(-0.070, 0.000, -0.069)` | `(0, 0, 0)` | 0.03 | `caster.stl` |
| `front_caster_link` | `base_link` | `(0.070, 0.000, -0.069)` | `(0, 0, 0)` | 0.03 | `front_caster.stl` |
| `imu_link` | `base_link` | `(0.000, 0.000, 0.045)` | `(0, 0, 0)` | 0.01 | `imu.stl` |
| `camera_link` | `base_link` | `(0.079, 0.000, 0.043)` | `(0, 0, 0)` | 0.03 | `camera.stl`, `camera_visor.stl` |
| `camera_optical_frame` | `camera_link` | `(0.000, 0.000, 0.000)` | `(-pi/2, 0, -pi/2)` | 0.001 | — |
| `laser_frame` | `base_link` | `(0.015, 0.000, 0.091)` | `(0, 0, 0)` | 0.08 | `lidar.stl`, `lidar_band.stl` |

## Verification Summary

| Check | Result | Detail |
| --- | --- | --- |
| `Shape.isValid()` on all 24 solids | **PASS** | invalid=[] |
| Ground contact (`Z = 0.0 ± 0.5 mm`) | **PASS** | `{'left_wheel_min_z_mm': -0.0, 'right_wheel_min_z_mm': -0.0, 'rear_caster_min_z_mm': 0.0, 'front_caster_min_z_mm': 0.0}` |
| Unintended overlaps (`> 1.0 mm^3`) | **PASS** | `{}` |
| Clear 360° LiDAR scan plane (`Z = 166 mm`) | **PASS** | blockers=`[]` |
| Binary STL exports (meters 1:1) | **PASS** | 18 meshes exported |

## Exported Artifacts
- `cad/parts/*.FCStd` (20 parts)
- `cad/mini_bot_assembly.FCStd`, `cad/mini_bot_assembly.step`
- `cad/meshes/*.stl` (18 binary STLs, meters 1:1)
- `cad/renders/mini_bot_{isometric,side,exploded}.png`
- `cad/verification/geometry_report.json`
