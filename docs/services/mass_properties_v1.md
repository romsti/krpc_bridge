# `mass_properties_v1`: mass properties

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

The centre of mass, the full inertia tensor, their rates under draining, and the two sides of every decoupler.

## At a glance

| | |
|---|---|
| **What it does** | Sums the rigidbodies as the physics has them (not `Vessel.MOI`'s diagonal), gives the rates from the mass flow since the previous read, and the mass on each side of every decoupler; `mode` bit 1 adds one row per part. |
| **Procedures** | The [table](#procedures) below: `mass_properties_v1(persistent_id="", mode=0)`. |
| **Writes in game** | Nothing. It keeps the previous read of each vessel in the DLL, to compute the rates. |
| **Layouts** | `mass_properties_v1`. |
| **Born closed** | Nothing to close: a read. |
| **Refusals** | Other `mode` bits: `[UNSUPPORTED_MODE]`. A vessel not loaded answers `found` 0. |
| **Python** | `python/vehicle_model_v1.py` (`proprietes_masse`, decoded by name). |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): `MassPropertiesTests`; `python/test_vehicle_model_v1.py`. |

```python
import vehicle_model_v1 as V
m = V.proprietes_masse(conn, parties=True)
m["inertie"]                                     # 3x3, kg.m^2, body frame
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `mass_properties_v1(persistent_id="", mode=0)` | `list[float]` | (B-5): the centre of mass, the full inertia tensor, their rates under draining, and the two sides of every decoupler; `mode` bit 1 adds one row per part, [below](#mass-properties-b-5). `""`: the active vessel. Read-only. |

## Mass properties (B-5)

```text
mass_properties_v1(persistent_id="", mode=0) -> list[float]     # layout mass_properties_v1 (protocol 1, schema 1)
```

KSP gives `Vessel.MOI`, the DIAGONAL of `VesselPrecalculate.CalculatePhysicsStats`' sum, with the parallel-axis term
taken at `rb.position` instead of where the physics has the mass (`rb.worldCenterOfMass`), no product of inertia
and no rate. This read gives, body frame, lengths from the reference transform, kg, m, kg.m^2, tensors as `xx, yy,
zz, xy, xz, yz`:
- the mass and centre of mass exactly as KSP sums them (`Part.physicsMass` at `rb.worldCenterOfMass`, the parts with
  a rigidbody), and `Vessel.CoMD` beside it;
- the full tensor about the centre of mass: each rigidbody's own tensor (`inertiaTensor` about
  `inertiaTensorRotation`, turned by `rb.rotation`) plus `m (|d|^2 E - d d^T)` at its centre; `Vessel.MOI` and KSP's
  own sum recomputed (`stock_moi_replica`: `rb.mass` at `rb.position` about `CoMD`), to check the replica in game;
- the rates under draining, from each part's mass rate measured since the PREVIOUS read of the same vessel (kept in
  the DLL, one per vessel, mono-flight, nothing learned): `dM/dt = sum mdot_p`, `dc/dt = sum mdot_p d_p / M`, `dI/dt =
  sum mdot_p (J_p / m_p + |d_p|^2 E - d_p d_p^T)` (first order; a part's own tensor taken proportional to its mass),
  the same per kilogram drained, and the plain finite difference of `c` and `I` between the two reads to check them.
  `rates_status`: 0 none (first read, UT not advanced), 1 valid, 2 parts came or went (rates over the common parts,
  no finite difference);
- per decoupler (`ModuleDecouplerBase`: `ModuleDecouple`, `ModuleAnchoredDecoupler`), KSP's rule (`OnDecouple`,
  decompiled): the part on `explosiveNode` decouples with its subtree, unless it is the decoupler's parent, in which
  case the decoupler and its subtree leave; an omni decoupler cuts its children and itself (the leaving side is their
  union). The leaving and the remaining sides' mass, centre of mass and tensor about their own centre of mass, and
  whether the control point (`GetReferenceTransformPart`) leaves.

Header (66): `protocol, schema, persistent_id, found, ut, mode, part_count, physics_part_count, mass_kg,
vessel_total_mass_kg, dry_mass_kg, resource_mass_kg, com_from_reference_m_x/y/z, stock_com_from_reference_m_x/y/z,
inertia_xx/yy/zz/xy/xz/yz_kg_m2, stock_moi_kg_m2_x/y/z, stock_moi_replica_kg_m2_x/y/z, rates_status, rates_dt_s,
mass_rate_kg_s, com_rate_m_s_x/y/z, inertia_rate_*_kg_m2_s` (6), `com_per_kg_x/y/z_m_kg, inertia_per_kg_*_m2` (6),
`fd_com_rate_m_s_x/y/z, fd_inertia_rate_*_kg_m2_s` (6), `control_part_flight_id, root_part_flight_id,
decoupler_count, decoupler_stride` (29), `part_row_count, part_row_stride` (12).

Decoupler row (29): `part_flight_id, part_persistent_id, module_index, kind` (0 stack, 1 omni, 2 anchored),
`decoupled, inverse_stage, separated_part_flight_id` (NaN: nothing leaves), `leaving_part_count, control_leaves`
(1/0, NaN unknown), `leaving_mass_kg, leaving_com_m_x/y/z, leaving_inertia_*_kg_m2` (6), `remaining_mass_kg,
remaining_com_m_x/y/z, remaining_inertia_*_kg_m2` (6).

Part row (12, `mode` bit 1): `part_flight_id, part_persistent_id, parent_index` (its row in `Vessel.parts` order, -1
for the root), `inverse_stage, physics` (1 with a rigidbody), `mass_kg` (`physicsMass`; 0 for a physicsless part,
whose mass is in its parent's), `dry_mass_kg` (`Part.mass`), `resource_mass_kg, position_m_x/y/z, mass_rate_kg_s`.
Other mode bits: `[UNSUPPORTED_MODE]`.
