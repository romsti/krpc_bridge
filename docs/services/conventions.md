# Conventions

What holds for every service of the bridge: the `available` guard, exceptions and typed refusal codes, the
service names since refactor R3, the clock section of every frame, packed rows, dictionaries and streaming.
The service pages are indexed in the [API reference](../API.md).

**Check `available` first.** Every plugin exposes it. When it is `False`, almost every
other member of that service raises `RuntimeError`, and `diagnostics` says which
reflective lookup came back empty. This is the difference between a clear "FMRS is not
installed" and a mystery twenty minutes into a flight.

The exceptions are the ones that are meant to answer rather than fail: `ping()` always
returns `"pong"`, and `fmrs.active` and `fmrs.jump_in_progress` return `False`. The last
two are worth remembering — a script that expected an exception gets a quiet `False` instead.

```python
if not conn.fmrs.available:
    raise SystemExit(conn.fmrs.diagnostics)
```

**`available` is not enough on its own, and this catches people.** It says the mod is
installed and resolved. It does not say the mod is reachable *here*.

- **FMRS** lives only in flight, the space centre, the tracking station and the main menu.
  In the VAB or SPH, `available` is still `True` and everything except `available`,
  `diagnostics`, `ping()`, `jump_in_progress` and the seven session settings raises
  `RuntimeError: FMRS is not active in this scene`. `fmrs.active` is the guard.
- **OCISLY** needs a flight scene: without one, `rearm()` raises because the mod's GUI
  object does not exist.

So the full guard is two lines, not one:

```python
if not conn.fmrs.available:
    raise SystemExit(conn.fmrs.diagnostics)
if not conn.fmrs.active:
    raise SystemExit("FMRS is not reachable in this scene — are you in the editor?")
```

**Exceptions.** A C# `InvalidOperationException` arrives in Python as `RuntimeError`;
`ArgumentException` arrives as `ValueError`. The message is always preserved. Note that
kRPC's own `RPCError` will *not* catch these — use `RuntimeError`.

**Typed errors** (refactor R1, `conn.control` and `conn.telemetry`). A refusal says why in a code at the start of its
message, `"[CODE] text"`: branch on the code, never on the text. The exception type and the text
after the code are unchanged (a client that matched the text still does). A message without a
code is an invalid argument (a value outside its documented range, a malformed list).

| Code | Meaning | What the client does |
|---|---|---|
| `UNSUPPORTED_MODE` | a mode, option or bit this build does not support (refused, never degraded) | fall back to a mode the build has (read the capabilities first) |
| `TOKEN_EXPIRED` | the token was valid and its lease ran out (wall clock) | re-arm / re-acquire |
| `TOKEN_INVALID` | the token was never valid, was released, or was replaced by a newer arming | use the current token |
| `NOT_LOADED` | no loaded vessel to act on (no active vessel, unloaded, packed) | wait for the vessel |
| `TRANSIENT` | a state that clears by itself (topology changing, gimbal transforms not ready) | retry next tick |
| `BUSY` | another owner holds it (v2 control, another arming, the vessel limit) | release the other owner, or wait |
| `NOT_FOUND` | the named part, module, vessel or layout does not exist, or the vessel is not tracked | re-read the vessel |

```python
import re
def bridge_error(exc):
    m = re.match(r"\[([A-Z_]+)\] ", str(exc))
    return m.group(1) if m else ""
```

## Service names (refactor R3)

R3 split the `Actuators` DLL by what it does and named every service in English. Procedure
names, arguments and returns did not change; only the service a procedure belongs to did:

| Before R3 | Since R3 | What moved |
|---|---|---|
| `conn.actuators` | `conn.control` | leases, `protocol_version`, `control_*`, `acquire_control`, `renew_control`, `apply_control_frame`, `release_control`, every `attitude_*` member |
| `conn.actuators` | `conn.telemetry` | `dynamics_*`, `tracked_*`, `track_vessel_v3`, `untrack_vessel_v3`, `aero_actuator_*`, `simulate_aerodynamic_wrench_batch_v1`, the four `*_sample()` |
| `conn.stock_delta_v` | `conn.stock` | every member (R3, second step) |

`available` and `ping()` exist on both new services. A client written for both generations
resolves a member through an alias table (the autopilot's `bridge_client/noms.py`): the old
name first, the new one when the loaded DLL has it. The DLLs answer only to the new names.

## One tick in every frame (refactor R3)

Every frame now ends with a **clock** section (appended, so every field before it keeps its
offset): `master_tick`, the Core game clock's tick of the physics step the frame is of
(`conn.bridge.clock_v1`, one tick per step, the same in every DLL). The counters the frames
always published (`physics_tick`, the pump tick; `attitude_tick`; `pump_physics_tick`) are
unchanged, byte for byte; join frames of different transports on `master_tick`.

| Layout | Schema before | Schema since R3 | Clock section |
|---|---:|---:|---|
| `dynamics_v3` (V3, tracked V3) | 2 | 3 | `master_tick` |
| `dynamics_ext_v1` (Ext, tracked Ext) | 1 | 2 | `master_tick` |
| `aero_actuator_v1` | 1 | 2 | `master_tick`, `vessel_persistent_id` (the vessel of the rows, which the header never named) |
| `attitude_v1` | 3 | 4 | `master_tick` |
| `attitude_translation_frames_v1` | 1 | 2 | `master_tick` |

The history wrappers (`*_frames_*`) carry the frame's schema in their header, so they say the new
one. The **status** replies did not change and keep their schema (`dynamics_status_v3` 2,
`dynamics_ext_status_v1` 1, `aero_actuator_status_v1` 1, `attitude_status_v1` 3). A decoder reads
the clock section by name (`layout_v1(name)`, section `clock`); a decoder written for the older
schema refuses the new one, as it should.

**Packed rows.** Some members return a list of tab-separated strings rather than a list
of objects. That is deliberate, not laziness: a kRPC object handle costs one extra round
trip per property you then read, so forty records with six fields each would be 240 RPCs
as objects and one as packed strings. Split on `\t`.

**Dictionaries are string-to-string.** kRPC requires every value in a dictionary to be
one type. Where a value is really a number it is returned as a decimal string; parse it
with `float()`.

**Streaming.** Any member with a return value can be streamed, including a procedure
with arguments — they are bound once at stream creation. A streamed member then re-runs
**every physics tick, forever**, so two categories are worth avoiding.

*Side effects.* `bridge.hide_ui()`, `bridge.show_ui()`, `ocisly.name_cameras()`,
and `fmrs.set_vessel_state()` all return a value and all
change something. Streaming one means doing that thing sixty times a second.

*Expensive reads.* Three tiers, and the middle one is larger than it looks.

- **Never stream.** `fmrs.recovery_report()` and `fmrs.recovered_funds()` re-read a file
  from disk with their default argument; `bridge.describe_type()` reflects over a whole
  type.
- **Prefer not to stream.** Every FMRS property does a live-object lookup on *each* read — a
  scene-wide `FindObjectOfType`. On top of that,
  `fmrs.dropped_persistent_ids` walks every vessel in the game state and builds a dict,
  `fmrs.separation_times` does one reflective call per distinct save file, and
  `ocisly.hullcams` walks every loaded vessel's parts looking for camera modules. Poll
  these at the rate you actually need instead.
- **Cheap.** Everything on `conn.bridge` except `describe_type()`.
