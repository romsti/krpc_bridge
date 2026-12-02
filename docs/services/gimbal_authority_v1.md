# `gimbal_authority_v1`: gimbal authority per kN

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

The gimbals' columns and authority per kN of thrust, computed from the geometry before any thrust exists, pivots included.

## At a glance

| | |
|---|---|
| **What it does** | Per gimbal module and pivot, the torque per degree and per kN of thrust about the current centre of mass, from the same geometry AttitudeV1 builds every step. |
| **Procedures** | The [table](#procedures) below: `gimbal_authority_v1(persistent_id)`. |
| **Writes in game** | Nothing. The vessel need not be armed nor active. |
| **Layouts** | `gimbal_authority_v1`. |
| **Born closed** | Nothing to close: a read. |
| **Refusals** | A vessel not loaded answers `found` 0 and no row. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): `GimbalAuthorityTests`; the maintainer's replay harness (not shipped). |

```python
values = conn.control.gimbal_authority_v1("")     # "" = the active vessel
# decode by sections: conn.bridge.layout_v1("gimbal_authority_v1")
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `gimbal_authority_v1(persistent_id)` | `list[float]` | the gimbals' columns and authority per kN of thrust, without thrust, pivots included, [below](#gimbal-authority-per-kn). `""`: the active vessel. Read-only. |

## Gimbal authority per kN

```text
gimbal_authority_v1(persistent_id) -> list[float]     # layout gimbal_authority_v1 (protocol 1, schema 1)
```

Every gimbal column is proportional to `finalThrust`: without thrust kRPC (`ModuleGimbal.GetPotentialTorque`,
`Engine.AvailableTorque`) and the law's own columns read nothing. The autopilot's throttle of calage at the
flip needs the gimbals' authority BEFORE the thrust; it regressed 24 frames of the V3 ring
(25 RPCs per flip) and refused a module with several pivots, so the heavy booster served a profile. This
read gives it in one call, from the geometry AttitudeV1 already computes per pivot. Read-only; the
vessel need not be armed nor active.

Per gimbal module (a `ModuleGimbal` and the `ModuleEngines` of its part, AttitudeV1's discovery):
- one kN split over the part's engines by their `maxThrust` (equal shares when none has one), each engine's
  share over its nozzles by the stock multipliers;
- each nozzle under pivot `i` carried to the pivot's REST pose: from its world rotation now `R` to
  `Q = parent.rotation x initRots[i]` (what `ModuleGimbal` turns by `initRots[i] x` its two rotations), the
  nozzle's direction becomes `(Q R^-1) d` and its position `p + (Q R^-1)(n - p)`, `p` the pivot;
- per pivot, `d(r x F)/d(theta)` about its two rest axes (`xMult` right and `yMult` up or forward, as the lease
  rotates), the nozzle's offset from the pivot included (the formula of the attitude columns);
- a module whose pivots are not parallel (the AR-1 Cluster) is chained through its per-pivot rows, every
  component free: its free columns, what the law's alpha reads under `attitude_gimbal_pivots_v1` mode 1; its
  exact authority is an earlier change's largest realized torque over its box (`GimbalPivots.ExactAuthority`); its pivot rows
  are published. Any other module applies one `(x, y)` to every pivot in the pivot's own frame (the V1 path,
  every booster but the heavy one) and its exact authority is the alpha rule, `|column_x| span_x + |column_y|
  span_y` (a box is realized at its corners).

Header (21): `protocol, schema, persistent_id, found, ut, module_count, module_stride (31), pivot_count,
pivot_stride (12), max_thrust_kn` (summed `maxThrust` of EVERY engine of the vessel: the normalization of the
autopilot's), `gimbal_max_thrust_kn, authority_per_kn_x/y/z, exact_authority_per_kn_x/y/z` (sum over
modules of the module's authority per kN times its part's `maxThrust`, over `max_thrust_kn`: times the vessel's
available thrust in kN, the authority at full thrust), `com_from_reference_m_x/y/z` (the centre of mass from the
reference transform, body), `rest_pose` (1: every nozzle was carried to rest).

Module row (31): `part_flight_id, part_persistent_id, ordinal` (among the part's gimbal modules), `pivot_count,
mapped, usable` (enabled, active, not locked), `limiter` (0..1), `x_min_deg, x_max_deg, y_min_deg, y_max_deg`
(ranges times the limiter: the law's box), `max_thrust_kn` (the part's), `response_speed` (`gimbalResponseSpeed`,
NaN without it), `column_x_per_kn_x/y/z, column_y_per_kn_x/y/z` (N.m per degree per kN of the part, body frame,
about the current centre of mass), `authority_per_kn_x/y/z, exact_authority_per_kn_x/y/z, pivot_centroid_m_x/y/z`
(the pivots' mean position from the centre of mass, body), `rest_pose, engine_count, pivot_rows`.

Pivot row (12, mapped modules only): `module` (its module row), `pivot, map_xx, map_xy, map_yx, map_yy` (pivot
`i` turns by `(xx x + xy y, yx x + yy y)` for the module command `(x, y)`),
`column_x_per_kn_x/y/z, column_y_per_kn_x/y/z` (per degree of the pivot's own rotations, body, per kN of the
part).

The columns are those of the rest pose: under a deflection the law's columns differ by the cosine of it (under
1.7 % at a test booster's 10.5 deg) and turn with the nozzle. To verify in game: autopilot
`tools/sol_d237.py --k4` (against the law's columns at a throttle in the clamps).
