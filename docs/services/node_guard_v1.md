# NodeGuardV1: the watchdog of a node burn

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** flight

Once armed, the bridge cuts the engines and the RCS translation at the physics step, with no Python in the loop,
the moment a burn has delivered its delta-v or something goes wrong: a frozen client cannot overburn.

## At a glance

| | |
|---|---|
| **What it does** | At every physics step, integrates the measured non-gravitational delta-v along the contract's direction and cuts on the first of: dv reached (C1), deadline passed (C2), thrust axis out of the cone (C3), no heartbeat (C4), vessel changed or on rails (C5), v2 authority lost (C6). |
| **Procedures** | The [table](#procedures) below: `arm_node_guard_v1`, `heartbeat_node_guard_v1`, `disarm_node_guard_v1`, `node_guard_state_v1`. |
| **Writes in game** | Only on a cut of an armed contract: the held engines' independent throttle to 0, the main throttle to 0, the token's queued v2 frame dropped (`control_status_v2` result `-6`), the `rcs_axes_mask` translation axes held at 0 until the next arming or `disarm_node_guard_v1`. It never ignites nor points anything. `node_guard_state_v1` reads. |
| **Layouts** | `node_guard_arm_v1` (`armed, tick_arm, reason`), `node_guard_beat_v1` (`ok, tick, dv_integrated`), `node_guard_state_v1` (31 values); the bit set `node_guard_v1.rcs_axes` in `conn.bridge.bits_v1`. |
| **Born closed** | DLL side: without `arm_node_guard_v1` no hook reads or writes anything and no link enters the fly-by-wire chain (the replay is identical, bit for bit). Python side: `python/node_guard_v1.py` arms only when `KSP_NODE_GUARD_V1=1`. |
| **Refusals** | Arming: `[TOKEN_EXPIRED]`, `[TOKEN_INVALID]`, `[NOT_LOADED]` (not the active, loaded, unpacked vessel the token drives), `[UNSUPPORTED_MODE]` (a frame other than 0), `ValueError` for an argument out of range; a sequence not newer answers `[0, tick, 1]` and keeps the contract. |
| **Python** | `python/node_guard_v1.py` (`GardeNoeud`: `armer`, `battre`, `desarmer`, `etat`, decoded by name). |
| **Tests** | `build/tests/NodeGuardTests.cs` in `build/tests/AttitudeTests.csproj` (arming rules, a vacuum burn cut at the step edge, C1-C6 and their order, stale states, gaps, body change); the maintainer's replay harness (not shipped; C1-C6 each at the expected step through the game side and the pump); `python/test_node_guard_v1.py`. |

```python
def names(conn, layout):
    """The field names of a layout whose sections are all read once, in order (conn.bridge.layout_v1)."""
    return [r.split("\t")[2] for r in conn.bridge.layout_v1(layout)[1:] if not r.startswith("#section")]

pid = conn.ident.vessel_ids(conn.space_center.active_vessel).split("\t")[0]
token = conn.control.acquire_control_for_v1("burn", 1.0, pid)
# 20 m/s along a unit direction of the main body's non-rotating frame (frame 0), 5 degree cone,
# a deadline, 25 steps without heartbeat, no RCS axis held, sequence 1
arm = conn.control.arm_node_guard_v1(token, pid, 20.0, dx, dy, dz, 0, 5.0, ut_end, 25, 0, 1)
# ... each tick: an accepted apply_control_frame of the same token, or heartbeat_node_guard_v1(token, 1)
state = dict(zip(names(conn, "node_guard_state_v1"), conn.control.node_guard_state_v1(pid)))
print(state["reason_code"], state["dv_integrated"])
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `arm_node_guard_v1(token, vessel_persistent_id, dv_target, direction_x, direction_y, direction_z, frame, cone_deg, deadline_ut, heartbeat_ticks, rcs_axes_mask, sequence)` | `list[float]` | Born closed: arms the watchdog of a node burn on the vessel the v2 token drives, or replaces the contract (the integral restarts from 0: the target is then the remainder). Layout `node_guard_arm_v1`: `armed, tick_arm, reason` (1: sequence not newer). |
| `heartbeat_node_guard_v1(token, sequence)` | `list[float]` | The client's heartbeat of the armed contract (an accepted v2 frame of the same token counts too). Layout `node_guard_beat_v1`: `ok, tick, dv_integrated`. |
| `disarm_node_guard_v1(token)` | `list[float]` | Disarms without a cut and releases the translation hold a cut left. Layout `node_guard_beat_v1`. |
| `node_guard_state_v1(vessel_persistent_id)` | `list[float]` | Read-only: the contract (layout `node_guard_state_v1`, 31 values): armed, tick_arm, tick_cut, reason_code (0 armed, 1-6 C1-C6, 7 disarmed, -1 none), dv_integrated, dv_target, ut_cut, max_cone_deg, then the contract and the measurement. `""`: the last contract. Streamable. |

Source: the four procedures, `src/Plugins/Control/NodeGuardV1.cs:24` (`arm_node_guard_v1`), `:39`
(`heartbeat_node_guard_v1`), `:50` (`disarm_node_guard_v1`), `:62` (`node_guard_state_v1`); the reason codes
(-1 to 7), `src/Plugins/Model/NodeGuard.cs:227-235`; the arm reply's reason, `:238-239`; the RCS axes, `:242-245`;
frame 0, the unit tolerance, the cone and heartbeat bounds, `:248-254`; the strides (3, 3, 31), `:222-224`.

Arguments of the arming:

| Argument | Meaning | Refusal |
|---|---|---|
| `token` | The v2 token (`acquire_control` or `acquire_control_for_v1`). | `[TOKEN_EXPIRED]`, `[TOKEN_INVALID]` |
| `vessel_persistent_id` | Decimal string: the active, loaded, unpacked vessel the token drives. | `[NOT_LOADED]` |
| `dv_target` | m/s, ≥ 0; 0 cuts at the first step. | `ValueError` |
| `direction_*`, `frame` | Unit to 1e-3, normalized; `frame` 0, the main body's non-rotating frame, the only one served. | `ValueError`, `[UNSUPPORTED_MODE]` |
| `cone_deg` | Allowed half-angle, in ]0, 180]. | `ValueError` |
| `deadline_ut` | Game-time limit. | `ValueError` when NaN |
| `heartbeat_ticks` | 1 to 500: steps without heartbeat before C4, and steps out of the cone before C3. | `ValueError` |
| `rcs_axes_mask` | 0 to 7: 1 forward, 2 right, 4 up (kRPC's `Control.forward/right/up`), the axes held at 0 after a cut. | `ValueError` |
| `sequence` | > 0, strictly increasing per token. Not newer: `[0, tick, 1]`, the contract unchanged. | `ValueError` when ≤ 0 |

The **heartbeat** counts either way: a `heartbeat_node_guard_v1` call, or an accepted v2 frame
(`apply_control_frame`) of the same token. During a burn the loop already sends a frame per tick and adds no call;
an RCS trim without an engine frame calls `heartbeat_node_guard_v1`.

## At every physics step

The guard runs in the actuator pump, after the step's v2 frame and before what observes, so the captures see the
step's cut. In this order: **C5** (the active vessel is not the contract's, not loaded, on rails, or its main body
changed), **C6** (the token no longer holds the v2 authority: a release, an expiry or a topology change cuts inside
the very call that removes it), then the **integration** on a NEW state only, `dv += ((v(t) − v(t−dt)) − (g(r(t)) +
g(r(t−dt)))/2 · dt) · direction` with `g = −μ r/|r|³` (kRPC's non-rotating frame; a gap over 1 s or a change of μ
restarts the base), **C1** (`dv ≥ dv_target − a·dt/2`: the cut at the nearest step edge), **C2**, **C3** (the thrust
axis of the held engines out of the cone for more than `heartbeat_ticks` steps, engines lit), **C4**. When several
hold at one step, the first in that order names the cut.

**The cut** disarms the contract and publishes `node_guard.cut` on the V2 event bus (`value` = `dv_integrated`,
`detail` = `reason=<n> tick=<t> seq=<s>`). The RCS axes are HELD at 0 by a fly-by-wire link right after kRPC's
(kRPC re-adds its remembered translation at every step), AttitudeV1's link staying the last of the chain. Leaving the
flight scene ends an armed contract on C5 without writing anything.

**The state** (`node_guard_state_v1`, protocol 1, schema 1):

```
armed tick_arm tick_cut reason_code dv_integrated dv_target ut_cut max_cone_deg
sequence vessel_persistent_id tick last_heartbeat_tick heartbeat_ticks cone_deg deadline_ut rcs_axes_mask
accel_along cone_now_deg out_of_cone_ticks dv_abs steps_integrated stale_steps state_age
engines_cut rcs_hold_mask hold_writes main_throttle_zeroed ut_arm direction_x direction_y direction_z
```

`state_age` (the UT of the step minus the state's `lastTrackUT`) measures in game whether the state read at the pump
is the step's or the previous one.

