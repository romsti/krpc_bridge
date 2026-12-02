# `conn.fmrs`: FMRS

**kRPC service:** `conn.fmrs` · **assembly:** `Plugins/KRPC.Bridge.Fmrs.dll` · **scenes:** all (FMRS: flight, space centre, tracking station, main menu)

FMRS's dropped stages, its jumps between the main mission and a stage, and its recovery ledger, made drivable from Python.

## At a glance

| | |
|---|---|
| **What it does** | Reads FMRS's state and settings, the dropped stages and their saves, jumps to a stage and back, recovers and cleans up. |
| **Procedures** | The member tables below. |
| **Writes in game** | The settings, `jump_to_vessel`, `jump_to_main`, `kick_to_main`, `revert_to_launch`, `recover_current`, `delete_dropped`, `delete_all_dropped`, `reset`, `set_vessel_state`. A jump reloads the flight scene. |
| **Layouts** | `dropped_stages_v1` (text). |
| **Born closed** | Nothing to close: every write is one explicit call. |
| **Refusals** | `RuntimeError` when FMRS is not active in the scene (`fmrs.active` is the guard). |
| **Python** | No dedicated client in this repository; `python/test_inflight.py` exercises it. |
| **Tests** | `build/tests/fmrs` (`FmrsTests`: the dropped-stage table); the maintainer's replay harness (not shipped; against a fake FMRS mod: `dropped_stages_v1` and `ready_v1` through a launch, a decouple, an undock, a row FMRS alone knows, decoded with the published layouts); `python/test_inflight.py` in game. |

```python
if conn.fmrs.available and conn.fmrs.active:
    for row in conn.fmrs.dropped_vessels:
        print(row)
```

Verified against **FMRS Continued 1.2.9.6**.

FMRS records a save file at every staging event and lets you fly a dropped stage
afterwards, then return to the main mission where you left it.

## Three things to know first

1. **A jump reloads the flight scene.** `jump_to_vessel` blocks 5 to 20 seconds and every
   kRPC handle you held beforehand — vessels, parts, modules — is dead afterwards. Remove
   your streams first, then rebuild everything from a fresh `space_center.active_vessel`.

2. **`switched_to_dropped` is the guard rail.** FMRS hooks `onGameSceneLoadRequested`, and
   if a scene change is requested while that flag is true it force-loads the main mission
   a few dozen frames later — dragging the game back into flight in the middle of whatever
   your script was doing. Always `jump_to_main()` before reverting, recovering or
   launching anything else.

3. **`armed` must be true before launch.** FMRS reads it exactly once, at the top of its
   launch routine. Set it between the craft arriving on the pad and the first staging.

## State

| Member | Type | Notes |
|---|---|---|
| `available` | `bool` | Installed and the jump API resolved. |
| `diagnostics` | `str` | Member-by-member resolution report. |
| `active` | `bool` | An FMRS object exists in this scene. Briefly false during a jump, and **always false in the VAB and SPH** — where every member below raises. Never raises itself. |
| `ping()` | `str` | `"pong"`. |
| `armed` | `bool` r/w | Will FMRS capture this flight's stages. Sticky — FMRS persists it. Writing also writes FMRS's save file. |
| `enabled` | `bool` r/w | The plugin is live for this flight. **Setting it true does not start FMRS**: it writes a field and attaches no handlers, so nothing is captured. Useful for turning FMRS *off* mid-flight. Prefer `armed`. |
| `switched_to_dropped` | `bool` | Currently flying a dropped stage rather than the main mission. |
| `has_launched` | `bool` | FMRS saw this flight launch, which closes the arming window. |
| `kick_to_main` | `bool` r/w | FMRS has queued a forced return to the main mission. Finding this true in the space centre means you are about to be interrupted. Writing it also writes FMRS's save file, like `armed`. |
| `launched_at` | `float` | UT of the main mission's launch, or 0. Subtract from `space_center.ut` for FMRS's mission clock. |
| `jump_in_progress` | `bool` | True for about a second after a jump is requested. **False does not mean the jump finished.** |

## Settings

All session-scoped statics: FMRS copies its difficulty settings into them once, from the
space-centre scene, so changing the difficulty setting mid-flight does nothing while
writing these takes effect immediately. They do not persist — set them each session.

| Member | Type | Notes |
|---|---|---|
| `auto_recover` | `bool` r/w | FMRS banks a landed stage when you *leave* it — see below. Not needed for replays. |
| `track_parachutes` | `bool` r/w | Track a stage that has parachutes but no probe core. |
| `control_uncontrollable` | `bool` r/w | Let you fly a stage FMRS considers uncontrollable. |
| `auto_cut_off` | `bool` r/w | Cut the engines of a stage FMRS stops simulating. |
| `screen_messages` | `bool` r/w | FMRS's screen messages. Turn off for a recording. |
| `window_hidden` | `bool` r/w | Hide FMRS's own window only, unlike `bridge.hide_ui()`. Flight only, and **any stock UI event overwrites it** — F2, `bridge.hide_ui()`, or any mod firing those events. Set it last. |

The first two are the answer to "why is my booster not in the list" — **unless you also
have StageRecovery installed**, in which case FMRS defers parachute-only stages to it by
default and `track_parachutes` alone will not bring them back. That setting is not exposed
here yet; the symptom is an empty `dropped_vessels` with every knob apparently correct.

One more case `track_parachutes` does not explain: a **crewed** stage is tracked whatever
the setting says.

**When auto-recovery actually fires**, because the obvious guess is wrong. FMRS has no
landing handler and never simulates an unloaded stage, so a booster can sit landed
indefinitely with `auto_recover` on and nothing happens. Recovery is triggered only at the
four moments you *leave* a dropped stage:

- `jump_to_vessel(other, save_landed=True)` — jumping away to a different stage
- `jump_to_main()`
- the stock **Recover Vessel** button
- a scene change while `switched_to_dropped` is true

and only on Kerbin, and only if the stage is landed or splashed.

**So it does not block a replay.** Re-jumping to the stage you are already flying passes
`save_landed=False`, which never reaches that path. And a `RECOVERED` stage is still
jumpable: `jump_to_vessel` does not read the state and the separation save is never
deleted. What recovery costs you is FMRS's own jump button for that stage, and a second
payout. `delete_dropped()` is the only thing that genuinely makes a stage unreachable.

## Tracked stages

| Member | Type | Notes |
|---|---|---|
| `dropped_vessels` | `dict[str,str]` | vessel id → vessel name. The keys are what `jump_to_vessel` takes. |
| `dropped_saves` | `dict[str,str]` | vessel id → FMRS save name. **The batch key** — see below. |
| `separation_times` | `dict[str,str]` | save name → UT, as a decimal string. Join on the save name for a separation time per stage. **A save may be missing** — FMRS drops unreadable entries — so absence means unknown, not t=0. Use `.get(name)` and handle `None`. |
| `dropped_persistent_ids` | `dict[str,str]` | vessel id → KSP `persistentId`. **The bridge to kRPC's own Vessel objects.** Absent means KSP no longer has that vessel at all — destroyed or recovered — not that it is out of physics range, so retrying will not help. Walks every vessel in the game state: the most expensive member here. |
| `kerbals_aboard` | `dict[str,str]` | kerbal name → vessel id. Is anyone on that booster. |
| `main_vessel_id` | `str` | Empty string when FMRS has not armed a flight. |
| `vessel_state(vessel_id)` | `str` | `NONE`, `FLY`, `LANDED`, `DESTROYED`, `RECOVERED`. An **untracked id also returns `NONE`**, indistinguishable from a real one — check `dropped_vessels` first if the difference matters. |
| `set_vessel_state(vessel_id, state)` | `bool` | Overwrite it. `False` if FMRS is not tracking that id; `ValueError` if the state name is not one of the five. Un-banks a stage so FMRS will pay for it again, and restores its jump button in FMRS's own window. |

**Why `dropped_saves` is the batch key.** FMRS writes one save per *staging event*, not one
per vessel. Two stages that came off together carry the same value here; stages from
different events carry different ones. Several ids being present at once does *not* mean
they were dropped together — a launcher that sheds side boosters and then a core has both
sets listed simultaneously. Grouping on when a poll first noticed an id is a guess about
timing; grouping on this is what FMRS actually recorded.

**What `dropped_persistent_ids` is, and is not.** It is KSP's real `persistentId` for each
dropped stage, which survives a scene reload and lines up with `KSP.log` and the `.sfs`.

It is **not** a way to find the matching kRPC `Vessel`. `SpaceCenter.Vessel` exposes no
identifier at all — no `id`, no `uid`, no `persistent_id` — so there is nothing on that side
to compare it against. Reach a dropped stage by passing its FMRS id to `jump_to_vessel`
instead; the Guid *is* the handle. Its real uses are presence (an absent entry means KSP no
longer has that vessel at all — destroyed or recovered — not that it is out of physics
range) and correlation with the game's own records.

## Dropped-stage table and readiness (`dropped_stages_v1`, `ready_v1`)

FMRS keeps four loose facts per dropped vessel (id, save, name, state). It does not keep
which staging dropped it, which vessel it came off, or when. The bridge sees the separation
itself, records those facts at the moment they happen, and joins them to FMRS's table when
asked. Both members are read-only.

| Member | Type | Notes |
|---|---|---|
| `dropped_stages_v1()` | `list[str]` | The table, protocol 1, schema 1: line 0 is a header of `key=value` pairs (tab-separated), line 1 the column names, then one tab-separated row per vessel FMRS has registered. **Raises** like the other members when FMRS is not usable in this scene, so an empty table always means "nothing registered". |
| `ready_v1()` | `dict[str,str]` | Can FMRS be used right now, and why not. **Never raises**: the probe to call first, after a scene change or a jump. |

**Header** (line 0): always starts with `protocol`, `schema`, `n` (the number of rows), then
`ut`, `scene`, `main_guid`, `main_pid`, `launched_at` (FMRS's), `has_launched`, `switched`,
`craft` and `launch_ut` (the launch the bridge saw), `stagings` (since that launch),
`pending` (separations FMRS has not registered yet), `tracker` (`1` when the bridge's
separation capture is hooked). Check `protocol` before reading anything else.

**Columns** (line 1; only ever appended, so map them by name). An unknown value is an
empty string, never a zero.

| Column | Meaning |
|---|---|
| `guid` | FMRS's id: what `jump_to_vessel` takes. |
| `persistent_id` | KSP's `persistentId` of the vessel. |
| `save` | The FMRS save the vessel belongs to. Rows with the same save came off together. |
| `stage` | The stage **activated** by the staging that released the vessel: the vessel's `currentStage` just **after** the staging, the number FMRS puts in `FMRS_save_N`, the `istg` of its decoupler in the `.craft`. |
| `stage_before` | The active vessel's `currentStage` just **before** that staging (usually `stage + 1`: what a pilot's staging log notes). |
| `stage_source` | `staging` (the bridge saw the staging and the separation), `save_name` (it did not; read from an `FMRS_save_N` name), or empty: a separation outside any staging has no stage, even when FMRS names its save `FMRS_save_N`. |
| `separation_ut` | UT of the separation, as the bridge saw it. |
| `save_ut` | UT at which FMRS registered the vessel and wrote its save (the bridge's observation, else the time FMRS recorded for the save). A row exists only once FMRS has registered the vessel, and FMRS writes the save in the same call. |
| `parent_persistent_id`, `parent_guid`, `parent_name` | The other vessel of the separation: the one that carried on. |
| `name` | The vessel's name as FMRS recorded it. |
| `craft` | The vessel's name at the launch of the mission the separation belongs to. |
| `state` | FMRS's state now: `FLY` (registered), `LANDED`, `DESTROYED`, `RECOVERED` or `NONE`. |
| `capture` | `event`: the bridge saw the separation and the registration. `fmrs`: FMRS's table alone (FMRS persists its table across sessions; a KSP restart loses the bridge's facts). |
| `kind` | `decouple` or `undock`, for an `event` row. |

Rows are ordered by separation, then save write, then `guid`. FMRS's table decides which
vessels appear: a revert empties it, and the rows go with it.

**`ready_v1()` keys**: `protocol`, `schema`, `ready` (`"1"`/`"0"`), `reason` (empty when
ready), `resolved`, `active`, `scene`, `scene_ok`, `jump_in_progress`, `armed`, `enabled`,
`has_launched`, `switched_to_dropped`, `main_known` (FMRS recorded a main vessel: an armed
launch), `main_guid`, `main_pid`, `launched_at`, `dropped` (registered vessels), `pending`,
`tracker`. `ready` = FMRS resolved, an FMRS object in this scene, a scene where FMRS runs and
kRPC answers (flight, space centre, tracking station), no jump starting.

**How the bridge captures it**, at no per-tick cost when nothing happens: static hooks on
`onStageActivate` (the activated stage; the active vessel's `currentStage` is still the one
before), `onPartDeCoupleNewVesselComplete` (original, new) and `onVesselsUndocking` (both
sides: id, `persistentId`, name), `onGameStateSaved` (FMRS's save write) and `onLaunch`. A
separation belongs to the latest staging at most 0.5 s of game time before it (the same
frame in stock KSP). From a separation, for at most 10 s of game time, a watch diffs FMRS's
table the tick after each save write (FMRS registers, saves, then may swap the main vessel,
all in one Update) and every fifth tick as a backstop, and binds each new entry to the
separation that created it, or to the one it was the original side of (FMRS's "main vessel
changed": the dropped side kept the root part). Entries FMRS held before the separation are
never bound to it. Each binding publishes a bus event `fmrs.stage_registered` (vessel id;
detail `stage=… | stage_before=… | save=… | pid=… | parent_pid=… | sep_ut=… | save_ut=… |
name=…`). The existing `fmrs.dropped` event is unchanged.

```python
lines = conn.fmrs.dropped_stages_v1()
head = dict(kv.split("=", 1) for kv in lines[0].split("\t"))
assert head["protocol"] == "1"
cols = lines[1].split("\t")
rows = [dict(zip(cols, l.split("\t"))) for l in lines[2:]]
core = [r["guid"] for r in rows if r["stage"] == "4"]
```

## Jumping

| Member | Notes |
|---|---|
| `jump_to_vessel(vessel_id, save_landed=True)` | Fly a dropped stage. Blocks until the target is active and unpacked. `ValueError` on an id FMRS is not tracking or a malformed GUID; `RuntimeError` if a jump is already running, or after a 90-second real-time timeout. |
| `jump_to_main()` | Back to the main mission, resumed where it was left. **Returns immediately and does nothing** when you are already on the main mission, so it is safe to call defensively. `RuntimeError` if FMRS never recorded a main vessel — that is, the flight was not armed at launch. |
| `revert_to_launch()` | FMRS's own Revert To Launch. Works after a jump, when KSP's revert is gone. Discards the flight's tracked stages. `RuntimeError` if `has_launched` is false. Does **not** check the career's no-revert rule, unlike FMRS's own button. |

`save_landed=True` writes the current state into the main-mission save before leaving. Keep
it true when leaving the main mission; with `False` you would later resume the main mission
from an older state.

**Re-jumping to the stage you are already flying is valid** — that is FMRS's "return to
separation", and it reloads the save frozen at the moment of separation. A landing can be
replayed from bit-identical initial conditions without re-flying the ascent. Pass
`save_landed=False` there: there is no main mission to preserve.

```python
vid = next(iter(conn.fmrs.dropped_vessels))
conn.fmrs.jump_to_vessel(vid)          # blocks 5-20 s
vessel = conn.space_center.active_vessel   # everything from before is dead
```

## Recovery and cleanup

| Member | Notes |
|---|---|
| `recover_current(force=True)` | Recover the dropped stage you are flying: refunds parts, credits science, completes contracts, records it in the ledger. `RuntimeError` unless `switched_to_dropped`. **Does not return you to the main mission** — call `jump_to_main()` yourself. Settles *every* loaded stage of the current sub-save, not just the one you are on. Freezes the game for a save-write plus two save-reads. |
| `delete_dropped(vessel_id)` | Stop tracking one stage, making it unjumpable. The red X in FMRS's window. The `.sfs` file is **not** deleted — the index entry is, and that is what makes it unreachable. `ValueError` on an untracked id. Not undoable from here. |
| `delete_all_dropped()` | All of them, leaving FMRS running. Same caveat: the files stay, the index empties. |
| `reset()` | FMRS's own close routine — forget everything and close the plugin for this flight. FMRS's bookkeeping is shared by every savegame of the install, so this is how you clean up after an interrupted run. **Flight scene only**: elsewhere it throws part-applied, having already disabled FMRS and dropped the tracked stages. |
| `recovery_report(reread=True)` | Rows `category⇥key⇥value`. `RuntimeError` if the ledger cannot be read. |
| `recovered_funds(reread=True)` | `float` — the `fund` rows summed, which is the number most campaigns want. |

The recovery ledger is the only place the outcome of a booster recovery is stated as a
number rather than inferred by diffing the funds counter. FMRS keeps it on disk so the main
mission — resumed from a save written *before* the recovery happened — can have it applied
on return. Read it after a recovery and before going back.

**It is cumulative for the mission, not per recovery.** FMRS never clears it on settlement,
only at prelaunch, so the third booster's report contains all three. What you want per
booster is the difference between two reads. And because the ledger is re-applied a couple
of seconds into every flight-scene start where you are not on a dropped stage, returning to
the main mission twice in one flight credits everything a second time. That is FMRS's
behaviour, not the bridge's, but it changes what the number means.

| category | key | value |
|---|---|---|
| `fund` | `add` | funds refunded |
| `science` | subject id | data amount recovered |
| `science_sent` | subject id | science credited |
| `contract` | `complete` | contract id |
| `kerbal` | `kill` | reputation lost |
| `building` | `destroyed` | building name |
| `message` | a heading | text FMRS would have shown |
| `warning` | `FMRS Info:` | a scene-change warning |
