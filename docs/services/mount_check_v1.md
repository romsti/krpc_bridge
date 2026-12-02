# `mount_check_v1`: mount check of the control surfaces

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

Per control surface, the sign of command → deflection → torque for an axial flow nose first and engines first: a surface mounted for the other flow shows before the flight.

## At a glance

| | |
|---|---|
| **What it does** | Evaluates SurfaceModelV1's replica at zero deflection in both axial flows, per `ModuleControlSurface`, with its `ignore*` flags and the part's `flightID` and `persistentId`. |
| **Procedures** | The [table](#procedures) below: `mount_check_v1(persistent_id, mach=-1)`. |
| **Writes in game** | Nothing. The vessel need not be armed nor active. |
| **Layouts** | `mount_check_v1`. |
| **Born closed** | Nothing to close: a read. |
| **Refusals** | A vessel not loaded answers `found` 0 and no row. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): `MountCheckTests`. |

```python
values = conn.control.mount_check_v1("", -1.0)   # active vessel; negative Mach: each part's own
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `mount_check_v1(persistent_id, mach=-1)` | `list[float]` | per control surface, the sign of command → deflection → torque for an axial flow nose first and engines first, from the geometry and KSP's command law, with `ignore*` and the part's `flightID` and `persistentId`, [below](#mount-check-of-the-control-surfaces). `""`: the active vessel. Read-only. |

## Mount check of the control surfaces

```text
mount_check_v1(persistent_id, mach=-1) -> list[float]     # layout mount_check_v1 (protocol 1, schema 1)
```

Why (a recorded flight): a test booster's grid fins were mounted for the other flow. KSP's
command law (`ModuleControlSurface.FixedCtrlSurfaceUpdate`, KSP 1.12.5 `Assembly-CSharp` sha256 `d9e42483...`,
decompiled through `ksp_knowledge`) is **geometry only**: its velocity argument is never read; the deflection per
unit of ctrlState comes from the hinge, the reference transform, the side of the CoM (`InverseTransformPoint(CoM).y
< 0` turns pitch and yaw) and `ignorePitch/Roll/Yaw`. The force (`ModuleLiftingSurface.GetLiftVector`) follows the
flow: near the vessel's axis the column dM/d(deflection) is odd in the axial flow, so the torque per command changes
sign between nose first and engines first while the gain does not (`surface_model_v1`: gain +0.74 rad per unit kept
while the roll column went from −216 to +406 kN·m/rad). A client reading the boot's capture had to infer the descent
from the sign of v·nose at the boot; the bridge has the geometry and computes both flows. Read-only: nothing is
written, the vessel need not be armed nor active, the protected members are read through `surface_model_v1`'s getters.

Per `ModuleControlSurface`: the replica of `surface_model_v1` (its command law and its forces, the moving part
turned) at **zero deflection**, the module's constants and geometry of now (about the current centre of mass, body
frame = the reference transform), and an **axial flow** `nVel = ± nose` at **one pascal** (`Qlift = Qdrag = 1`: the
forces are linear in them, any pressure scales every number and no sign) and the Mach `mach` (NaN or negative: each
part's `machNumber` now; the lift's Mach curve is positive in stock, the sign does not depend on it). The column by
the replica's central differences (±0.1°); the **linear** gain of the command law at zero command, `deflectionDirection`
taken as 1 (the command term goes as its square: its sign never inverts the response, and option 1's neutralizer,
0 for one physics step, does not hide the geometry); the torque per unit of command on each ctrlState axis's own body
axis, `column[a] × gain[a]` (pitch x, roll y, yaw z); its **sense** against the stock command sign (−1: a positive
command gives a negative body torque, the convention of the RCS and wheel columns): +1 with the command, −1 against
it, 0 below 1e-3 of the largest of the three (the replica's precision).

Header (12): `protocol, schema, persistent_id, found, ut, mach` (asked; NaN: each part's), `pressure_pa` (1),
`command_sign` (−1), `surface_count, row_stride` (38), `against_nose_first, against_engines_first` (surfaces with an
axis against the command in that flow).

Surface row (38): `part_flight_id, part_persistent_id, module_index` (in the part's `Modules`), `status` (0 exact
replica, 3 unmodeled: a subclass, a rotor blade, node lift, missing members; the numbers are then the stock law's
and only indicative), `reasons` (`surface_model_v1`'s static bits), `axes` (answered: bit 0 pitch, 1 roll, 2 yaw;
the module enabled, range and limiter not 0, the axis not ignored), `ignore_pitch, ignore_roll, ignore_yaw, enabled,
deflection_direction` (as stored now), `range_rad, authority_limiter_pct, deploy, shielded, com_below` (the CoM below
the surface in its base frame: pitch and yaw turned), `gain_pitch_rad, gain_roll_rad, gain_yaw_rad` (rad of
deflection per unit of command, linear); then nose first and engines first (`nose_*`, `engines_*`):
`column_nm_rad_pa_x/y/z` (N·m per rad per Pa), `torque_per_command_nm_pa_pitch/roll/yaw` (N·m per unit per Pa),
`sense_pitch/roll/yaw`; then `flips` (bits of the axes whose sense is +1 in one flow and −1 in the other). A
surface without its transforms (members not found): the module fields, then NaN.

**Which identifier to join on.** kRPC's `Part` exposes no identifier; it is built on the part's `flightID`
(`InternalPart` is `FlightGlobals.FindPartByID(flightID)`), which persists in the save and through an FMRS jump.
`part_flight_id` is the safe join from a kRPC `Part` (`conn.ident.part_flight_ids(parts)`); `part_persistent_id`
joins `surface_model_v1`'s rows (`conn.ident.part_persistent_ids(parts)` gives it for kRPC parts). Do not join on an
index into `vessel.parts.all`: its order is kRPC's implementation detail and changes at every staging.

The mount check publishes; it decides nothing. The decision in the law is `attitude_surfaces_v1`'s mode flag 64
(below), born closed.
