# `authority_v1`: control authority per axis and per sense

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

What the vessel can do about each body axis, in each sense, by family (gimbals at full thrust, RCS, reaction wheels, control surfaces, the total), with the torque vectors that realize it.

## At a glance

| | |
|---|---|
| **What it does** | Builds the effector columns AttitudeV1 uses and reports, per body axis and sense, the largest torque each family realizes, plus one row per effector module. |
| **Procedures** | The [table](#procedures) below: `authority_v1(persistent_id="", pressure_atm=-1)`. |
| **Writes in game** | Nothing. The vessel need not be armed nor active. |
| **Layouts** | `authority_v1`. |
| **Born closed** | Nothing to close: a read. |
| **Refusals** | A vessel not loaded answers `found` 0 and no row. |
| **Python** | `python/vehicle_model_v1.py` (`autorite`, decoded by name). |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): `AuthorityTests`; `python/test_vehicle_model_v1.py`. |

```python
import vehicle_model_v1 as V                     # python/ of this repository
a = V.autorite(conn)                             # active vessel, current pressure
a["familles"]["total"]["pos"]                    # [x, y, z] N.m, positive sense
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `authority_v1(persistent_id="", pressure_atm=-1)` | `list[float]` | (B-1): the control authority per body axis AND per sense (N.m), by family (gimbals at full thrust, RCS, reaction wheels, control surfaces as KSP estimates them, the total) with the torque vectors that realize it, and one row per effector module, [below](#control-authority-per-axis-and-per-sense-b-1). `""`: the active vessel. Read-only. |

## Control authority per axis and per sense (B-1)

```text
authority_v1(persistent_id="", pressure_atm=-1) -> list[float]     # layout authority_v1 (protocol 1, schema 1)
```

What the vessel can do about each body axis, nose up AND nose down, published as a capability. The effectors'
columns are the ones AttitudeV1 builds every step, from the same functions; until now their authority came out only
in the frames of an armed vessel, per family and symmetric (the effector registry's half span), and a client summed
kRPC's per-family readings (`available_rcs_torque`, `available_torque`) or regressed frames. An RCS block is not
symmetric, a gimbal box need not be (`gimbalRangeXN != XP`), and the RCS and the wheels answer ONE command.
Read-only; the vessel need not be armed nor active.

Definition. Body frame (`ReferenceTransform`: x pitch, y roll, z yaw), N.m about the CURRENT centre of mass. For a
body axis `a` and a sense `s`, the authority is the largest `s * tau_a` a family realizes at FULL command on that axis
alone; the vector that realizes it is published too (its other two components are the cross-coupling that comes with
it):
- RCS, reaction wheels, control surfaces: the ctrlState command of the axis (pitch drives x, roll y, yaw z) at +1 and
  at -1 (the columns of `AttitudeGeometry.AddRcsColumns`, `AddWheel`, `AddSurface`), the better of the two for each
  sense. RCS: `ModuleRCS.FixedUpdate`'s single-axis firing at full thrust, scaled by `precisionFactor` in precision
  mode without `useLever` (the effector registry's rule) and by `Isp(p) / realISP` at another pressure (thrust is
  proportional to `realISP G ispMult`, `ModuleRCS.CalculateThrust`). Wheels: `PitchTorque/RollTorque/YawTorque x
  authorityLimiter`, only the wheels the autopilot path drives (`actuatorModeCycle` 0). Surfaces: KSP's
  `GetPotentialTorque` at the current q and Mach, a torque times a lever component-wise: unmodeled, kept OUT of the
  total;
- gimbals: per module, the columns of [`gimbal_authority_v1`](gimbal_authority_v1.md#gimbal-authority-per-kn) (per degree and per
  kN, rest pose) over the box `[x_min, x_max] x [y_min, y_max]` (limiter applied), times the part's engines' full
  thrust at the pressure, `ModuleEngines.MaxThrustOutputAtm` (thrust limiter, Isp at the pressure, the flow
  multipliers at the part's density and Mach now): the authority once lit at full throttle, lit or not now. A linear
  function on a box is extreme at a corner. Each module is commanded on its own (AttitudeV1 allocates per module), so
  the family is the sum of the modules' extremes. A module with non-parallel pivots is taken on its linearized
  free columns: status approximate;
- the total: the gimbals plus the RCS and wheels on their SHARED command (their summed columns, not the sum of their
  two maxima, which would count twice a block that pushes against the wheels).

`pressure_atm`: the static pressure (atm) for the RCS Isp and the engines' thrust; negative = each part's own pressure
now. The angular acceleration is the authority over `moi_kg_m2` of the same axis (or over the physical tensor of
`mass_properties_v1`).

Header (22): `protocol, schema, persistent_id, found, ut, pressure_atm` (used; the vessel's static pressure when none
is given), `pressure_given, mach, dynamic_pressure_pa, precision_mode, moi_kg_m2_x/y/z` (`Vessel.MOI`),
`com_from_reference_m_x/y/z, engine_thrust_full_kn` (every engine at the pressure, gimballed or not),
`engine_thrust_now_kn` (their `finalThrust`), `family_count` (5), `family_stride` (28), `module_count,
module_stride` (15).

Family row (28), families 0 gimbal, 1 rcs, 2 wheel, 3 surface, 4 total: `family, modules, usable, status` (-1
absent, 0 exact, 2 approximate, 3 unmodeled: the effector registry's statuses), `authority_pos_x/y/z_nm,
authority_neg_x/y/z_nm` (magnitudes), then `vector_x_pos_x/y/z, vector_x_neg_x/y/z, vector_y_pos_..., vector_z_neg_z`
(the torque realizing each axis and sense).

Module row (15): `family, part_flight_id, part_persistent_id, module_index` (in the part's `Modules`), `usable,
status, authority_pos_x/y/z_nm, authority_neg_x/y/z_nm, extra_0, extra_1, extra_2`: gimbal full thrust (kN), thrust
now (kN), pivots mapped; RCS `realISP`, Isp at the pressure, column scale; wheel authority limiter, actuator mode,
wheel state; surface axes answered (bit 0 pitch, 1 roll, 2 yaw), authority limiter, range.

Limits: one axis at a time (a combined command shares the nozzles); RCS `fullThrust` is published at its
column, status unmodeled; the gimbal columns are those of the rest pose (under a deflection they differ by its
cosine).
