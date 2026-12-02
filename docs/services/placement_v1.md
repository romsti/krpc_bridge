# PlacementV1: put the active vessel on a given state

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

A test bench: the active vessel appears directly on the trajectory you want (for instance at 75 km on a re-entry
path), through KSP's own "Set Orbit" path, instead of flying a full lob to get there. One call places at most once.
The trajectory is around the vessel's main body or, with the two `*_body_v1` procedures, around
[another body](#another-body) named by the caller.

## At a glance

| | |
|---|---|
| **What it does** | Converts a surface-relative state (latitude, longitude, altitude, ground speed, flight-path angle, heading) or orbital elements into an orbit and puts the active vessel on it with `FlightGlobals.SetShipOrbit`, the cheat menu's "Set Orbit". |
| **Procedures** | The [table](#procedures) below: `placement_status_v1`, `placement_surface_v1`, `placement_orbit_v1`, and around a named body `placement_surface_body_v1`, `placement_orbit_body_v1`. |
| **Writes in game** | The four placement procedures with `mode` bit 1 only: the vessel is moved. Without bit 1 they are dry runs; `placement_status_v1` reads. |
| **Layouts** | `placement_v1` (protocol 1, schema 1, 28 values, every one named; `kind` 0 status, 1 surface, 2 orbit). |
| **Born closed** | DLL side: nothing moves without bit 1 of `mode` (EXECUTE). Python side: `python/placement_v1.py` sends bit 1 only when `KSP_PLACEMENT_V1=1` AND the caller asks for it. One placement at a time: refused while the last one settles. Another body: closed once more, by bit 4 of `mode` (CHANGE BODY) in the DLL and by `KSP_PLACEMENT_CORPS=1` in the Python client. |
| **Refusals** | The `code` field of the reply, [below](#refusal-codes-code); nothing raises for a refused placement. |
| **Python** | `python/placement_v1.py` (`statut`, `placer_surface`, `placer_orbite`, both with an optional `corps`, decoded by name). |
| **Tests** | `build/tests/PlacementTests.cs` in `build/tests/AttitudeTests.csproj` (the pure part: decision, local frame, velocity, frame rotation, apsides, Kepler, q; the decision with a named body against the older one, the body found by name); `python/test_placement_v1.py` (decoding, the closed flags, the arguments sent, unchanged without `corps`). |

```python
def names(conn, layout):
    """The field names of a layout whose sections are all read once, in order (conn.bridge.layout_v1)."""
    return [r.split("\t")[2] for r in conn.bridge.layout_v1(layout)[1:] if not r.startswith("#section")]

pid = conn.ident.vessel_ids(conn.space_center.active_vessel).split("\t")[0]
# a DRY RUN (mode 0): every check is made, the elements are published, nothing moves
reply = conn.control.placement_surface_v1(pid, 0.0, -80.0, 75000.0, 2070.0, -2.0, 90.0, 0, 0.0)
r = dict(zip(names(conn, "placement_v1"), reply))
print(r["code"], r["periapsis_altitude_m"], r["q_target_pa"])
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `placement_status_v1(persistent_id="")` | `list[float]` | Read-only: what a placement of the active vessel would meet now (warp, settling, q now), layout `placement_v1` kind 0. |
| `placement_surface_v1(persistent_id, latitude, longitude, altitude, speed, flight_path_angle, heading, mode=0, max_q_pa=0)` | `list[float]` | Born closed: puts the ACTIVE vessel on a surface-relative state through KSP's `FlightGlobals.SetShipOrbit` (the cheat menu's "Set Orbit"). `mode` bit 1 executes (without it a dry run), bit 2 refuses when q now or at the target exceeds `max_q_pa`. One placement per call, refused while the last settles. Layout `placement_v1` kind 1. |
| `placement_orbit_v1(persistent_id, semi_major_axis, eccentricity, inclination, longitude_of_ascending_node, argument_of_periapsis, mean_anomaly, mode=0, max_q_pa=0)` | `list[float]` | Born closed: the same from orbital elements around the current main body (elliptic, mean anomaly in rad at the current UT). Layout `placement_v1` kind 2. |
| `placement_surface_body_v1(persistent_id, body, latitude, longitude, altitude, speed, flight_path_angle, heading, mode=0, max_q_pa=0)` | `list[float]` | Born closed: `placement_surface_v1` around the body named `body` (one of the game's bodies, by its name); `mode` bit 4 allows the change of body. See [Another body](#another-body). Layout `placement_v1` kind 1. |
| `placement_orbit_body_v1(persistent_id, body, semi_major_axis, eccentricity, inclination, longitude_of_ascending_node, argument_of_periapsis, mean_anomaly, mode=0, max_q_pa=0)` | `list[float]` | Born closed: `placement_orbit_v1` on an ellipse around the body named `body`; `mode` bit 4 allows the change of body. Layout `placement_v1` kind 2. |

Units: angles in degrees except the mean anomaly (radians, at the current UT); `altitude` above sea level; `speed`
relative to the ground; `flight_path_angle` positive climbing; `heading` 0 north, 90 east.

`mode`: bit 1 **EXECUTE** (without it the call is a dry run: every check made, the elements published, nothing
moves); bit 2 **REFUSE DENSE** (refused when the dynamic pressure now, or at the target, exceeds `max_q_pa`, which
must then be > 0); bit 4 **CHANGE BODY**, known to the two `*_body_v1` procedures only (the two older ones refuse
it with code 12, as they always did): without it a named body that is not the vessel's main body is refused.

The reply (`placement_v1`):

```
protocol schema kind code executed mode ut vessel_persistent_id body_index
sma_m eccentricity inclination_deg lan_deg arg_pe_deg mean_anomaly_rad
periapsis_altitude_m apoapsis_altitude_m altitude_m speed_m_s terrain_altitude_m
q_target_pa q_now_pa max_q_pa placements last_placement_ut settling latitude_deg longitude_deg
```

Source: the five procedures, `src/Plugins/Control/PlacementService.cs:21` (`placement_status_v1`), `:40`
(`placement_surface_v1`), `:55` (`placement_orbit_v1`), `:75` (`placement_surface_body_v1`) and `:90`
(`placement_orbit_body_v1`); the bits, `src/Plugins/Model/Placement.cs:39-49` (`ModeExecute` 1, `ModeRefuseDense` 2,
`ModeChangeBody` 4; `ModeMask` for the two older procedures, `ModeMaskBody` for the two `*_body_v1`); the codes,
`Placement.cs:52-68`.

`executed` is 1 only when the vessel was placed. `body_index` is the index, among the game's bodies, of the body the
placement is around: the vessel's main body, or the named one (-1 when no body has that name). The service returns a
`List<double>`, never an array.

## Refusal codes (`code`)

The checks run in this order; the first that fails gives the code (`Placement.Decide`,
`src/Plugins/Model/Placement.cs:89`, for the two older procedures; `Placement.DecideBody`, `:130`, for the two
`*_body_v1`, which add 14, 15 and 16).

| Code | Reason |
|---|---|
| 0 | Accepted: placed with bit 1, else the dry run would have placed. |
| 12 | Unknown `mode` bits. |
| 1 | Not in the flight scene, or `FlightGlobals` not ready. |
| 2 | The vessel is not the active one, or the call EXECUTES without an explicit id (a dry run accepts `""`). |
| 14 | `*_body_v1`: an empty name, no body of the game has that name, or several have it but for the case. |
| 15 | `*_body_v1`: the named body is not the vessel's main body and bit 4 is absent (dry run or not). |
| 3 | Invalid input: a non-finite value, \|latitude\| > 89°, altitude ≤ 0, speed < 0, \|flight-path angle\| > 90°, e ∉ [0, 1), semi-major axis ≤ 0, inclination ∉ [0, 180]. |
| 4 | Time warp active. |
| 13 | The vessel is easing in to the surface (loading). |
| 5 | The previous placement is still settling: the vessel is on rails, or it was placed less than 3 s of UT ago. One at a time. |
| 6 | Target less than 1 000 m above the terrain (or sea level over the ocean) of the body the placement is around. |
| 16 | `*_body_v1`, the body changes: the target is inside the new body's atmosphere. |
| 10 | Trajectory not elliptic, or apoapsis outside the sphere of influence. |
| 9 | Bit 2 without a finite, positive `max_q_pa`. |
| 7 | Bit 2: the dynamic pressure now exceeds the maximum (dense atmosphere). |
| 8 | Bit 2: the dynamic pressure at the target exceeds the maximum, or is unknown. |
| 11 | KSP threw during the placement: the vessel is left to KSP, the error is in the bridge log. |

## How the vessel is moved

The service does not reimplement the move: it calls `FlightGlobals.SetShipOrbit` (KSP 1.12.5, decompiled).
`PrepForOrbitSet` puts every loaded vessel on rails and clears `Landed`/`Splashed`; `Orbit.SetOrbit` sets the active
vessel's orbit at the current UT; `PostOrbitSet` places the vessel from it, moves the floating origin and holds the
unpack for 10 frames. **KSP takes the vessel off rails itself** at the end of the hold: the service never calls
`GoOffRails` and never loops.

A surface state becomes elements through a scratch `Orbit` (never the vessel's): `Orbit.UpdateFromStateVectors`,
with the vectors built as `OrbitDriver.TrackRigidbody` builds them, the ground's rotation always added to the ground
speed. The local north-east-up frame comes from finite differences of `CelestialBody.GetWorldSurfacePosition`. q =
½ ρ v², ρ from `FlightGlobals.getAtmDensity` (0 above the atmosphere); for orbital elements v is the inertial speed,
so the check errs on the safe side.

## Another body

`placement_surface_body_v1` and `placement_orbit_body_v1` place the active vessel around a body the caller names:
for instance a lander put straight on a low orbit of a moon, without flying the transfer.

- **The body is the game's.** `body` is compared with `CelestialBody.bodyName` of every body of
  `FlightGlobals.fetch.bodies`: the exact name (the first one, should two bodies have it), else the only one that
  differs by case alone (`Placement.FindBody`, `src/Plugins/Model/Placement.cs:175`; the names read in
  `src/Plugins/Control/PlacementV1.cs:103`). Nothing is hard-coded, so the bodies of a planet pack work as the stock
  ones. Empty, unknown, or several by case alone: code 14.
- **The change of sphere of influence is KSP's.** The named body's index is what `FlightGlobals.SetShipOrbit` takes
  (`src/Plugins/Control/PlacementV1.cs:289`).
  KSP itself (1.12.5, decompiled) then sets `currentMainBody`, makes it the dominant body
  (`OrbitPhysicsManager.SetDominantBody` in `PrepForOrbitSet`), sets the orbit with that reference body
  (`Orbit.SetOrbit`, which is what `Vessel.mainBody` reads) and fires `GameEvents.onVesselSOIChanged` in
  `PostOrbitSet` when the main body is no longer the old one. The service touches no `OrbitDriver`.
- **Everything is read of the named body**: latitude, longitude and altitude are its own, and so are the terrain
  under the target (1 000 m clearance), the rotation added to a ground speed, the gravitational parameter, the sphere
  of influence the ellipse must stay in, and the air density of the q at the target. `q now` stays the vessel's.
- **Born closed twice.** Bit 4 of `mode` (CHANGE BODY) must be present for a body that is not the vessel's, dry run
  or not (code 15), and nothing moves without bit 1. The Python client sends bit 4 with `corps`, and bit 1 only with
  `KSP_PLACEMENT_V1=1` and `KSP_PLACEMENT_CORPS=1`.
- **Above the atmosphere.** When the body changes, the target must be above the new body's atmosphere (code 16): a
  vessel does not appear at orbital speed inside air it was not flying in. To go lower, place above it first, then
  use the older procedures.
- **Naming the vessel's own body** is `placement_surface_v1` / `placement_orbit_v1`: same checks, same codes, bit 4
  neither needed nor harmful.

```python
# a DRY RUN (mode 4 = CHANGE BODY without EXECUTE): a circular orbit 12 km above a body named by the game
radius = conn.space_center.bodies["Mun"].equatorial_radius          # read in game
reply = conn.control.placement_orbit_body_v1(pid, "Mun", radius + 12000.0, 0.0, 0.0, 0.0, 0.0, 0.0, 4, 0.0)
```

**Known limits.** The vessel keeps its world orientation (point it after the placement); a placement at high q can
shake the parts (start with one occurrence, high, with bit 2); launch clamps travel with the vessel; propellants are
not touched; `PrepForOrbitSet` puts every loaded vessel on rails; the counters live as long as the DLL is loaded.
`SetShipOrbit` caps the semi-major axis at 0.99 of the sphere of influence: an ellipse accepted with a larger one
is placed on the capped one.

