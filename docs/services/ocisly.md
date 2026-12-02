# `conn.ocisly`: camera streams across a scene reload

**kRPC service:** `conn.ocisly` · **assembly:** `Plugins/KRPC.Bridge.Ocisly.dll` · **scenes:** all (cameras: flight)

Brings OCISLY's Hullcam streams back after a flight-scene reload (an FMRS jump, a quickload, a revert).

## At a glance

| | |
|---|---|
| **What it does** | Remembers which cameras were on air and re-arms them after a reload, automatically by default. |
| **Procedures** | The member table below. |
| **Writes in game** | `rearm()`, `name_cameras()`, the settings (`window_open`, `auto_rearm`, ...). |
| **Layouts** | None: strings and dictionaries. |
| **Born closed** | No: `auto_rearm` and `disambiguate_names` are on by default (the reason the service exists). |
| **Refusals** | `rearm()` raises without a flight scene. |
| **Python** | No dedicated client; `python/test_inflight.py` exercises it. |
| **Tests** | `python/test_inflight.py` in game. |

```python
print(conn.ocisly.streaming, conn.ocisly.last_restore)
```

OCISLY streams Hullcam VDS cameras out of the game. It subscribes to no scene GameEvent
and uses no `DontDestroyOnLoad`, so any flight scene reload — an FMRS jump, a quickload, a
revert — silently drops every camera it was tracking. This service brings them back.

**By default it is automatic.** `auto_rearm` and `disambiguate_names` are on, so it works
even when the jump was made by hand from FMRS's window with no script connected. Most
scripts never need to call `rearm()` at all.

| Member | Type | Notes |
|---|---|---|
| `available` | `bool` | |
| `diagnostics` | `str` | The mod with the least stable symbol names of the three — quote this line in a bug report. |
| `ping()` | `str` | |
| `window_open` | `bool` r/w | OCISLY's in-game window. Necessary for opening a camera, but **not sufficient**: the mod also gates on the game HUD being up, which this does not report. `rearm()` handles that itself. |
| `hullcams` | `list[str]` | Every Hullcam on every loaded vessel, as `vessel.camera`. Includes a dropped booster still in physics range. Walks every loaded vessel's parts — do not stream it. |
| `cameras` | `dict[str,str]` | OCISLY's internal id → camera name. The ids change on every reload; key on the name. A camera OCISLY has not painted yet appears as the literal `"(not painted yet)"`. |
| `streaming` | `list[str]` | Names currently on air. |
| `remembered` | `list[str]` | What will be restored on the next scene load: the `@flightID` identity tokens of the cameras last seen on air, refreshed every 30 physics ticks (0.6 s at the default timestep). |
| `last_restore` | `str` | What the last automatic restore did. |
| `auto_rearm` | `bool` r/w | Default on. |
| `restore_delay` | `float` r/w | Seconds to let a reloaded scene settle. Default 2. Dominates how long the HUD stays up after a jump. |
| `hide_ui_on_scene_load` | `bool` r/w | Default off. |
| `hide_ui_delay` | `float` r/w | Default 1. |
| `disambiguate_names` | `bool` r/w | Default on. |
| `name_cameras()` | `int` | Apply the naming now; returns how many were renamed. 0 means either nothing needed it, or Hullcam's `cameraName` field did not resolve so nothing *could* be renamed — `diagnostics` tells you which. |
| `rearm(filter="")` | — | Re-open and re-enable matching cameras. Blocks ~0.5 s. **Raises the HUD for the duration and puts it back**, because OCISLY refuses to open a camera while the game UI is hidden and refuses silently. Expect a half-second HUD flash on the recording. Also forces `window_open` on, and leaves it on. |

These five settings — `auto_rearm`, `disambiguate_names`, `hide_ui_on_scene_load`,
`restore_delay`, `hide_ui_delay` — are session-scoped and reset when KSP restarts, like
FMRS's. The two delays raise `ValueError` on NaN, infinity or a negative, and are **silently
clamped to 60** above that.

**Filter on the `@flightID` token, not on the name.** `rearm` matches comma-separated
substrings case-insensitively against `vessel.camera`, and *neither half of that name is
stable across a separation*. The vessel half obviously changes. The camera half changes
too: the ordinal in `Aerocam DN 2` is only added when several cameras share a name **on
the same vessel**, so separating the stack leaves each one alone and the next naming pass
drops it back to `Aerocam DN`. Only the `@1898164639` suffix survives, because
`part.flightID` is persistent — which is the entire reason it is appended. The automatic
restore filters on exactly that.

**Why `hide_ui_on_scene_load` lives here and not on `bridge`.** Order is the whole
difficulty: OCISLY refuses to open a camera while its UI is hidden, and only fills in a
camera's name during a repaint. The cameras must be renamed, opened and repainted *before*
the HUD goes away. Hiding first silently produces cameras that never stream, with no error
anywhere. That sequencing is one coroutine, and this is the service that owns it.

**Why `name_cameras()` exists.** A Hullcam's `cameraName` is a `KSPField` with
`isPersistant = false`, so it comes from the part config, not the instance: two cameras of
the same part type on one vessel report an identical name. Anything downstream then has to
invent a tie-break from frame arrival order, which can swap between flights and exchange
two feeds mid-broadcast. This appends an ordinal derived from `part.flightID` — persistent,
and it survives an FMRS jump — plus the flightID itself after an `@` so a returning camera
is recognisable with certainty. Idempotent, and it never touches a save file.
