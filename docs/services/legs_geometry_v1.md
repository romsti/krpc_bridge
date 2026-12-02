# `legs_geometry_v1`: legs geometry

**kRPC service:** `conn.telemetry` · **assembly:** `Plugins/KRPC.Bridge.Telemetry.dll` · **scenes:** flight

Where the feet of the legs are and what they take, one row per wheel module in the order of `contact_v1`.

## At a glance

| | |
|---|---|
| **What it does** | Reads the legs' wheel colliders (centre, radius, suspension) and gives where each foot is from the centre of mass, deployed or not. |
| **Procedures** | The [table](#procedures) below: `legs_geometry_v1(persistent_id)`. |
| **Writes in game** | Nothing. |
| **Layouts** | `legs_geometry_v1`. |
| **Born closed** | Nothing to close: a read. |
| **Refusals** | A vessel not loaded answers `found` 0 and no row. |
| **Python** | No dedicated client in this repository. |
| **Tests** | the maintainer's replay harness (not shipped). |

```python
values = conn.telemetry.legs_geometry_v1("")    # decode with conn.bridge.layout_v1("legs_geometry_v1")
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `legs_geometry_v1(persistent_id)` | `list[float]` | where the feet of the legs are and what they take, one row per wheel module in the order of `contact_v1`, [below](#legs-geometry-legs_geometry_v1). `""`: the active vessel. Read-only. |

## Legs geometry (`legs_geometry_v1`)

The autopilot's datum (the height of the centre of mass above the feet: D's last metres, the contact cut) comes
from a model of the craft, wrong by 0.45-0.88 m on a test booster (autopilot study of 14/10), hence a zone C of
3-5 s. The legs' colliders give it. Read-only; layout `legs_geometry_v1` (protocol 1, schema 1).

KSP (Assembly-CSharp 1.12.5, decompiled): `ModuleWheelBase.Wheel` is a `KSPWheelController` (null before its
setup) whose `wheelCollider` (`VehiclePhysics.VPWheelCollider`) carries `center, radius, suspensionDistance,
suspensionAnchor, springRate, damperRate` and a `cachedTransform`; `ModuleWheelSuspension.OnWheelSetup` copies
its `suspensionDistance x rescaleFactor` and `targetPosition` into the collider's `suspensionDistance` and
`suspensionAnchor`. `VPWheelCollider.GetContactDepth(point, travel)` = `travel + radius - (depth of the point
below the transform's origin + suspensionDistance (1 - suspensionAnchor))` with `travel = suspensionDistance`:
0 for a point `radius + suspensionDistance x suspensionAnchor` below the origin along `-up`, the leg just
touching at full extension. `KSPWheelController.WheelCenter` = `cachedTransform.TransformPoint(center + up
suspensionDistance (1 - suspensionAnchor)) + WheelDown x contactDepth`, `WheelDown` = `-cachedTransform.up`,
`WheelRadius` = the collider's radius. The submodules (`ModuleWheelSuspension`, `ModuleWheelDamage`,
`ModuleWheelDeployment`) name their `ModuleWheelBase` by `baseModuleIndex` (its index among the part's modules).

Header (14): `protocol, schema, persistent_id, found, ut, wheel_count, wheel_stride (42), legs, legs_deployed,
wheels_grounded, foot_extended_below_com_m` (the deepest deployed leg's foot at full extension below the centre
of mass along the nose, `-y` body), `wheel_lowest_below_com_m` (the same with the wheel's lowest point now),
`hit_below_com_m` (the mean live contact point of the grounded wheels), `height_from_terrain_m`.

Wheel row (42), in the order of `contact_v1`: `part_persistent_id, part_flight_id, module_ordinal, wheel_type,
deployed, deploy_position, collider_ready, collider_origin_m_x/y/z` (body, from the centre of mass),
`down_x/y/z, collider_center_local_m_x/y/z, radius_m, suspension_distance_m, suspension_anchor, spring_rate,
damper_rate, foot_extended_m_x/y/z` (origin `- up (radius + suspension_distance x suspension_anchor)`),
`wheel_lowest_now_m_x/y/z` (`WheelCenter + WheelDown x WheelRadius`), `grounded, hit_point_m_x/y/z`
(`WheelState.hit.point`), `contact_depth_m, suspension_distance_config_m, spring_ratio, damper_ratio,
maximum_load, target_position` (the suspension module's KSPFields), `impact_tolerance, stress_tolerance, damaged`
(the damage module's), `part_crash_tolerance_ms, module_radius_m`. NaN for what the part has not (no collider
yet, no suspension or damage module, not grounded).

Which foot a touchdown datum reads is for the ground check (autopilot `tools/sol_d237.py --k1`): standing on its
legs, the live contact point must sit on `wheel_lowest_now`, and `foot_extended` contact depth below it if
`contactDepth` is the compression from full extension.
