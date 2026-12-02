# `conn.bridge`: the Core

**kRPC service:** `conn.bridge` · **assembly:** `KRPC.Bridge.Core.dll` · **scenes:** all

What is loaded and which build, the game clock and the vessel registry, the schema descriptors of every layout, the event logs, the HUD switch, a reflection probe and background jobs.

## At a glance

| | |
|---|---|
| **What it does** | Answers for the whole mod: plugins and their target mods, the build stamp (`manifest_v1`), the master tick every frame carries (`clock_v1`), the vessels (`vessels_v1`), the bit registry, the layouts (`layouts_v1`, `layout_v1`), events (`poll_events`, `poll_events_v2`), jobs. |
| **Procedures** | The member tables below, one per section. |
| **Writes in game** | `hide_ui()` and `show_ui()` (the HUD). `mark()` writes only into the bridge's own event log; everything else reads. |
| **Layouts** | `manifest_v1`, `clock_v1`, `vessels_v1`, `bits_v1`, `bit_sets_v1`, `layout_v1`, `layouts_v1`, `events_v2`. |
| **Born closed** | Nothing to close: no member acts on a vessel. |
| **Refusals** | `layout_v1` of an unknown name: `ValueError` listing the known ones. See [Conventions](conventions.md#conventions) for the typed codes. |
| **Python** | No dedicated client: the raw calls below. `python/check_bridge.py` prints what is loaded. |
| **Tests** | `build/tests/manifest` (manifest), `build/tests/core` (recorder, lease, clock, bits, frames), the maintainer's replay harness (not shipped) (events, every answer decoded with the published layouts), `python/test_inflight.py` in game. |

```python
import krpc
conn = krpc.connect()
print(conn.bridge.version, conn.bridge.available_plugins)
manifest = conn.bridge.manifest_v1()          # rows: key=value header, columns, one row per assembly / layout
print(manifest[0])                            # ... consistent=1 when one clean build is loaded
```

The Core service. Available whenever the mod is installed, in every game scene, whether
or not any other mod is present.

## What is loaded

| Member | Type | Notes |
|---|---|---|
| `ping()` | `str` | `"pong"` once the Core is up, `"loading"` before that. |
| `version` | `str` | Version of `KRPC.Bridge.Core.dll`. |
| `plugins` | `list[str]` | One row per plugin: `name⇥available⇥plugin_version⇥mod_version⇥report`. `available` is `"1"` or `"0"`. |
| `available_plugins` | `list[str]` | Just the names of the plugins whose target mod resolved. |
| `has_plugin(name)` | `bool` | Registered *and* resolved. |
| `ticks` | `int` | Physics ticks since the Core started. Frozen means the game is paused or loading, not that your script is slow. |
| `pending_main_thread_work` | `int` | Should sit at 0. A rising number means a plugin is posting faster than one tick can drain. |

```python
for row in conn.bridge.plugins:
    name, ok, version, mod_version, report = row.split("\t")
    print(f"{name:8} {'ok' if ok == '1' else 'MISSING':8} {report}")
```

## Which build is loaded (`manifest_v1`)

| Member | Type | Notes |
|---|---|---|
| `manifest_v1()` | `list[str]` | Every loaded `KRPC.Bridge*` assembly, its kRPC services and the versioned layouts this build knows, with the commit it was built from. Read once per session (cached: assemblies never unload). Protocol 1, schema 1. |

Every DLL carries a build stamp written by `build.cmd` (`tools/build_stamp.py`): the git commit,
whether the tree was clean, and the commit's date (`AssemblyInformationalVersion`
`"<mod version>+<sha>"`, `AssemblyMetadata` `KRPC.Bridge.GitSha`, `GitDirty`, `SourceDate`).
The date is the commit's, not the build's, so two builds of one commit are identical bit for
bit. `manifest_v1()` reads those stamps back from the assemblies the game actually loaded.

Row 0 is a header of tab-separated `key=value` pairs:

| Key | Meaning |
|---|---|
| `protocol`, `schema` | 1 and 1. Columns are only ever appended: map them by name, from row 1. |
| `n` | Number of rows after the column row. |
| `assemblies` | Number of `KRPC.Bridge*` assemblies loaded. |
| `git_sha` | The one commit every assembly was built from; `mixed` when they differ (an old DLL among new ones); empty when none carries a stamp. |
| `git_dirty` | `1` when any assembly was built from a dirty tree or carries no stamp. |
| `consistent` | `1` when one clean build is loaded: same commit everywhere, nothing dirty. |

Row 1 names the columns; then one row per entry:

| Column | Meaning |
|---|---|
| `assembly` | Assembly name, e.g. `KRPC.Bridge.Actuators`. |
| `service` | kRPC service name, e.g. `Actuators`. |
| `layout` | Empty on a service row. On a layout row, the name of a versioned wire layout, e.g. `attitude_v1`, `dynamics_v3`, `dropped_stages_v1`. |
| `protocol`, `schema` | The protocol and schema numbers this build knows for that layout, read from the constants that define them; `?` when the constant is missing, empty when the layout has no schema number. `attitude_translation_v1` gives the newest return layout (1, 2 or 3 depending on the mode). |
| `git_sha`, `git_dirty`, `source_date` | The stamp of that assembly (`git_dirty` `"0"` or `"1"`, empty without a stamp). |
| `informational_version`, `assembly_version` | As in the assembly. |

The layouts known in this build: `control_v2`, `inactive_status_v1`, `dynamics_v3`,
`dynamics_tracked_v3`, `dynamics_ext_v1`, `aero_actuator_v1`, `aero_wrench_batch_v1`,
`attitude_v1`, `attitude_translation_frames_v1`, `attitude_translation_v1`,
`translation_evidence`, `translation_free`, `attitude_options_v1`, `attitude_capabilities_v1`,
`attitude_gimbal_pivots_v1`, `attitude_effectors_v1`, `attitude_translation_v2`, `surface_model_v1` (Actuators; lot 3, 3.1), `surface_kappa_v1` (Actuators), `attitude_surfaces_roll_v1` (Actuators), `contact_v1` (Telemetry, lot 3), `dropped_stages_v1` (FMRS) and `manifest_v1`,
`clock_v1`, `vessels_v1`, `bits_v1`, `layout_v1`, `events_v2` (Bridge). `build.cmd` runs this same code on the built DLLs right after the signature scan,
and fails when a layout names a constant that does not exist.

```python
rows = conn.bridge.manifest_v1()
header = dict(p.split("=", 1) for p in rows[0].split("\t"))
columns = rows[1].split("\t")
entries = [dict(zip(columns, r.split("\t"))) for r in rows[2:]]
if header["consistent"] != "1":
    print("mixed or dirty bridge build:", header["git_sha"])
```

The same commit is in `GameData/KRPC.Bridge/manifest.json`, written by the build next to the
DLLs (sha256 of every file): comparing the two proves that what runs is what was deployed.
`python/check_bridge.py` prints both.

## Game clock, vessel registry, bit registry (Core v2: `clock_v1`, `vessels_v1`, `bits_v1`)

Read-only, every scene. All three are text in the `manifest_v1` style: row 0 is tab-separated
`key=value` pairs (always `protocol` first), row 1 names the columns (appended only: map them by
name), then one tab-separated row per entry.

| Member | Type | Notes |
|---|---|---|
| `clock_v1()` | `list[str]` | The game clock. Header: `protocol` (1), `tick`, `fixed_time`, `ut`, `dt`, `warp_rate`, `real_time`, `hooked`, `early_opens`, `core_opens`, `n`. Columns: `name`, `value`, `last_tick`. |
| `vessels_v1()` | `list[str]` | The vessel registry. Header: `protocol` (1), `tick`, `active`, `n`. Columns below. |
| `bit_sets_v1()` | `list[str]` | One row per declared bit set: `name⇥owner⇥bits`, sorted. |
| `bits_v1(set)` | `list[str]` | The bits of one set. Header: `protocol` (1), `set`, `owner`, `n`. Columns: `bit`, `name`, `kind`, `note`. Unknown set: `ValueError` naming the known ones. |

**The clock.** One master `tick` per physics step. A step opens at the first of: a
`TimingManager` callback at stage `ObscenelyEarly` (before Precalc, Earlyish and every part's
FixedUpdate), or the Core's own `FixedUpdate`. `fixed_time`, `ut` (NaN where there is no
Planetarium: main menu, editors), `dt` (`TimeWarp.fixedDeltaTime`), `warp_rate` and `real_time`
(`Time.realtimeSinceStartup`) are the values frozen when the step opened. `hooked` is 1 while the
`ObscenelyEarly` callback is registered; `early_opens` and `core_opens` count the steps each path
opened. The rows are the tick counters the frames have always carried, hosted by the clock
with exactly their old increments: `core.fixed_updates` (= `ticks`), `actuators.pump_tick`
(the `physics_tick` of the V3, Ext, AeroActuator and control frames) and `attitude.tick` (the
AttitudeV1 and translation frames); `last_tick` is the master tick of their last increment.
That is the table that maps the old counters onto the one tick; the frames themselves are
unchanged.

**The vessel registry.** One row per vessel the mod has fingerprinted or seen in a topology
GameEvent (at most 64; cleared at a scene change):

| Column | Meaning |
|---|---|
| `persistent_id`, `active`, `loaded`, `packed`, `name` | Identity and state, refreshed at the call. |
| `event_generation`, `last_event_tick` | +1 at every topology or packing GameEvent naming the vessel (`onVesselWasModified`, `onVesselPartCountChanged`, `onVesselCreate`, `onVesselGoOnRails`/`OffRails`, `onVesselChange`, `onPartDie`, `onPartDeCoupleNewVesselComplete`, `onVesselsUndocking`), and the master tick of the last one. |
| `fingerprint`, `fingerprint_tick` | The topology fingerprint (hex) every Actuators transport compares to decide that its actuator rows still mean the same modules, and when it was last computed. |
| `walks`, `memo_hits` | Fingerprints computed, and served from the memo. The memo lives within one WINDOW of the bridge's own code (the Actuators pump, the AttitudeV1 Earlyish tick), where no game code runs between two reads: it returns exactly what a new walk would. |
| `cross_window_checks`, `unevented_changes`, `evented_changes` | Walks that another window of the same step had already done, and how often the value had changed since, with or without a topology event in between. `unevented_changes` stays at 0 if and only if the events are enough to keep one fingerprint per vessel per STEP: the evidence to collect before arming that. |

**The bit registry.** Every mask a layout publishes, with the meaning of each bit, declared by the
plugin that owns it from its own constants. `kind` is `blocking` (forbids every channel it
applies to), `blocking_roll`, `blocking_pitch_yaw`, `informational`, `capability`, `reason` or
`option`. `bit_sets_v1()` lists the sets the loaded plugins declare.

```python
rows = conn.bridge.bits_v1("attitude_v1.motifs")
names = {int(r.split("\t")[0]): r.split("\t")[1] for r in rows[2:]}
```

## Schema descriptors (`layouts_v1`, `layout_v1`)

Every frame, return, status reply and text table the bridge publishes is described here, so a
client GENERATES its decoders instead of copying offsets (refactor R1). The plugin that owns a
layout declares it at load from the constants that version it; the maintainer's replay harness
(not shipped) decodes every answer of a 2300-step scenario with
these descriptors and fails on a single value that does not fit.

| Member | Type | Notes |
|---|---|---|
| `layouts_v1()` | `list[str]` | One row per layout: `name⇥service⇥protocol⇥schema⇥kind⇥fields`, sorted. `kind`: `frame` (one physics step, in a ring), `history` (the six-value header + length-prefixed frames of every `*_frames_*` RPC), `return`, `status`, `block` (appended to another layout), `text` (tab-separated, `key=value` header, column row). |
| `layout_v1(name)` | `list[str]` | The descriptor of one layout (format below). Unknown name: `ValueError` listing the known ones. |

Row 0 is `key=value` pairs: `protocol` (1, this format), `layout`, `service`, `layout_protocol`,
`layout_schema` (the numbers the layout's own header carries), `kind`, `sections`, `fields`,
`note`. Then, per section, one line `#section⇥name⇥count⇥stride⇥prefixed⇥frame`, followed by
its fields, one line each: `section⇥offset⇥name⇥unit`.

| Section column | Meaning |
|---|---|
| `count` | `1` (read once), an integer, `*` (rows until the end of the list), or `@field`: the value of that field of an earlier section |
| `stride` | values per row: an integer or `@field`. A stride larger than the declared fields means a newer build appended fields: decode the declared ones, skip the rest |
| `prefixed`, `frame` | `1`: each repetition is `length, values...` of the layout named in `frame` (empty in `history_v1`: the RPC says which) |
| `unit` | the SI unit (`N`, `N.m`, `m/s2`, `rad/s`, `kg.m2`, `Pa`, `s`...), the native unit a legacy field keeps (`kN`, `t`, `kPa`, `deg`), or empty (a code, a count, a flag, a direction cosine) |

**Rules** (enforced by review, the layout check and the manifest): fields are only ever
appended (`layout_schema` + 1); removing, renaming or moving one is a new layout or
`layout_protocol` + 1; a layout never depends on a mode (a field the mode does not fill is NaN);
every new layout is SI.

The layouts of this build: `dynamics_v3`, `dynamics_status_v3`, `dynamics_tracked_v3`,
`dynamics_reflection_check_v1`, `history_v1`, `control_snapshot_v2`, `control_v2`,
`inactive_status_v1`, `dynamics_ext_v1`, `dynamics_ext_status_v1`, `aero_actuator_v1`,
`aero_actuator_status_v1`, `aero_wrench_batch_v1`, `attitude_v1`, `attitude_status_v1`,
`attitude_order_probe_v1`, `attitude_options_v1`, `attitude_capabilities_v1`,
`attitude_gimbal_pivots_v1`, `attitude_effectors_v1`, `attitude_effectors_config_v1`,
`surface_model_v1`, `attitude_surfaces_v1` (lot 3, 3.1), `surface_kappa_v1`, `attitude_surfaces_roll_v1`, `attitude_translation_frames_v1`, `attitude_translation_v1` (legacy, mode-dependent),
`attitude_translation_v2`, `translation_evidence`, `translation_free`, `attitude_translation_config_v1`,
`engine_sample`, `gimbal_sample`, `thrust_direction_sample`, `thrust_position_sample`
(Actuators); `contact_v1` (Telemetry, lot 3); `dropped_stages_v1` (FMRS); `manifest_v1`,
`clock_v1`, `vessels_v1`, `bits_v1`, `bit_sets_v1`, `layout_v1`, `layouts_v1`, `events_v2`
(Bridge, lot 3).

```python
def decoder(conn, name):
    rows = conn.bridge.layout_v1(name)
    sections, current = [], None
    for row in rows[1:]:
        cells = row.split("\t")
        if cells[0] == "#section":
            current = {"name": cells[1], "count": cells[2], "stride": cells[3],
                       "prefixed": cells[4] == "1", "frame": cells[5], "fields": []}
            sections.append(current)
        else:
            current["fields"].append(cells[2])
    return sections
```

## Events

kRPC streams sample a value once per update: they report what something *is*, never that
something *happened*. A part destroyed between two samples leaves no trace. The event log
fixes that by recording on the C# side, in order, with ids.

| Member | Type | Notes |
|---|---|---|
| `poll_events(since_id)` | `list[str]` | Rows `id⇥kind⇥ut⇥realtime⇥vessel_id⇥detail`, oldest first. Pass 0 first, then the last id you saw. |
| `on_event(kinds="")` | *event* | A kRPC event that fires when a matching record is written. Comma-separated substrings; empty or `"*"` matches everything. |
| `events_recorded` | `int` | Total this session, including records aged out of the 512-entry ring. Compare against your last id to detect that you polled too slowly. |
| `mark(kind, detail)` | — | Publish your own marker, to align a flight log with your script's phases. |

**The two timestamps.** `ut` is absolute in-game universal time in seconds — *not* mission
elapsed time, so subtract `fmrs.launched_at` if you want T+. `realtime` is seconds since
the KSP **process** started: useful for measuring how long something took in the real
world, meaningless across a restart and not a wall clock. Both are decimal strings with
three digits after the point; parse with `float()`.

**Event kinds, and what `detail` and `vessel_id` hold in each.** `detail` is free text
whose format depends on the kind, so a parser needs this table.

| Kind | `vessel_id` | `detail` |
|---|---|---|
| `vessel.destroy` | the vessel | its name |
| `vessel.change` | the new vessel | its name |
| `vessel.recovered` | the vessel | its name |
| `vessel.situation` | the vessel | `"<from> -> <to>"`, e.g. `"FLYING -> LANDED"` |
| `vessel.soi` | the vessel | `"<from> -> <to>"` body names |
| `stage.activate` | the vessel | the stage number |
| `part.die` | the vessel | the part's **internal** name (`probeCoreOcto`), not its title |
| `part.crash` | the vessel | same, internal name |
| `part.splashdown` | the vessel | the part's internal name |
| `scene.load` | *empty* | the `GameScenes` name, e.g. `"FLIGHT"` |
| `fmrs.dropped` | the dropped stage | `"<vessel name> \| save=<save name>"` |
| `fmrs.forgotten` | the stage | *empty* |
| `fmrs.on_dropped` | *empty* | which stage was switched to |
| `fmrs.on_main` | *empty* | |
| `ocisly.rearmed` | *empty* | `"opened=N streaming=M"` |
| whatever you pass to `mark()` | *empty* | whatever you pass |

So pulling the save name out of a separation — the obvious thing to want — is
`detail.split(" | save=")[1]`.

Block rather than poll:

```python
last = 0
evt = conn.bridge.on_event("fmrs.dropped")
with evt.condition:
    evt.wait()                       # returns the instant a stage separates
for row in conn.bridge.poll_events(last):
    eid, kind, ut, rt, vessel_id, detail = row.split("\t")
    last = int(eid)
```

The event carries no payload and two occurrences inside one tick collapse into one — read
`poll_events` afterwards for what actually happened. That pairing is the point: the signal
gives you latency, the log gives you completeness.

## Event bus V2 (`poll_events_v2`, refactor lot 3)

The same log, built for a flight loop that reads it in **one call per tick**: every record is
stamped with the **master tick** of the game clock and the UT, names its vessels and part by
**persistentId**, and the bus adds the events the first log never had (audit C, R6).

| Member | Type | Notes |
|---|---|---|
| `poll_events_v2(since_seq, max_rows)` | `list[str]` | Every record with `seq > since_seq`, oldest first, at most `max_rows` (0 or less: all). Text table, layout `events_v2` (protocol 1, schema 1). Read-only. |

Row 0 is tab-separated `key=value` pairs, row 1 names the columns (appended only: map them by
name), then one row per record.

| Header key | Meaning |
|---|---|
| `protocol`, `schema` | 1 and 1. |
| `since` | The `since_seq` asked (a negative one reads as 0). |
| `first_seq`, `last_seq` | What the ring holds now (1024 records; `first_seq` = `last_seq` + 1 when empty). |
| `lost` | Records after `since` already overwritten: you polled too slowly, they are gone. |
| `truncated` | 1 when `max_rows` cut the answer: poll again from the last `seq`. |
| `tick`, `ut` | The master tick and the UT when the call ran. |
| `capacity`, `n` | 1024, and the number of rows after the column row. |

| Column | Meaning |
|---|---|
| `seq` | Sequence number: from 1, never repeated within a game session. A `since_seq` greater than `last_seq` means the game restarted: start again from 0. |
| `tick` | The master tick of the last physics step opened when the event fired (`clock_v1`; the `master_tick` of the frames). An event fired between two steps (in `Update` or `LateUpdate`, a scene load) carries the step before it; the contact transitions carry the step whose pump saw them. |
| `ut` | Universal time when the event was recorded (s; 0 before the Planetarium exists). |
| `kind` | The event (tables below). |
| `vessel_pid`, `vessel_id` | The vessel's persistentId (0 when none); its Guid where the first log gave one (the first log's kinds and the plugins' records), empty otherwise. |
| `other_pid`, `part_pid` | A second persistentId the kind names, and the part concerned (0 when none). |
| `value` | A number the kind documents, SI, `NaN` when none. |
| `detail` | Free text, the same as the first log's for its kinds. |

**Every record of `poll_events` is here too**, same `kind` and `detail`, with `vessel_pid`,
`part_pid` and a `value` the first log has no column for: `vessel.situation` (`value`: the new
situation code, `Vessel.Situations`, flags: 1 LANDED, 2 SPLASHED, 4 PRELAUNCH, 8 FLYING, 16 SUB_ORBITAL,
32 ORBITING, 64 ESCAPING, 128 DOCKED), `stage.activate` (the stage number, `vessel_pid` the active
vessel), `part.die`, `part.crash` and `part.splashdown` (`part_pid`), `scene.load` (the
`GameScenes` code), and `fmrs.*`, `ocisly.*` and `mark()` records (`vessel_pid` 0: they name their
vessel by Guid). The first log itself is unchanged, byte for byte, and its ids are its own.

The kinds only V2 has:

| Kind | `vessel_pid` | `other_pid` | `part_pid` | `value` | From |
|---|---|---|---|---|---|
| `vessel.decouple` | the original vessel | the new vessel | — | — | `onPartDeCoupleNewVesselComplete` (end of `Part.decouple`): the record that binds a separated booster's persistentId to its tick |
| `vessel.undock` | the old vessel | the new vessel | — | — | `onVesselsUndocking` |
| `part.joint_break` | the child part's vessel | the parent PART | the child part | break force, N | `onPartJointBreak` (`PartJoint.OnJointBreak`; KSP's kN × 1000) |
| `vessel.part_count` | the vessel | — | — | its part count | `onVesselPartCountChanged` |
| `vessel.ease_start`, `vessel.ease_stop` | the vessel | — | — | — | `onPhysicsEaseStart`/`Stop`: unpacking, gravity ramped from 0, the active vessel's commands LOCKED in between |
| `vessel.off_rails`, `vessel.on_rails` | the vessel | — | — | — | `onVesselGoOffRails`/`OnRails` |
| `vessel.create`, `vessel.load`, `vessel.unload` | the vessel | — | — | — | `onVesselCreate`, `onVesselLoaded`, `onVesselUnloaded` (physics range) |
| `warp.rate` | the active vessel | — | — | `TimeWarp.CurrentRate` | `onTimeWarpRateChanged` |
| `contact.first` | the vessel | — | the first part in contact | `verticalSpeed` (m/s, up +) | `contact_v1`'s watcher: the vessel's first contact (an episode starts); `detail` `source=<bits> episode=<n>` |
| `contact.leg` | the vessel | — | the leg's part | `verticalSpeed` | a wheel's first ground in the episode; `detail` `ordinal=<k> leg` or `wheel` |
| `contact.all_legs` | the vessel | — | — | `verticalSpeed` | every deployed leg grounded |
| `contact.landed` | the vessel | — | — | `verticalSpeed` | `Vessel.Landed` rises |
| `contact.situation_landed` | the vessel | — | — | `verticalSpeed` | the situation becomes LANDED or SPLASHED; `detail` the situation |
| `contact.collision` | the vessel | — | — | `verticalSpeed` | a part starts colliding with something (another vessel: a tower's arms, debris) |
| `contact.lost` | the vessel | — | — | `verticalSpeed` | no more contact (a bounce, a liftoff) |

The V2-only kinds fire no `on_event` signal (the signals stay the first log's). The hooks are
lambdas (a static method group throws inside KSP's `EventData.Add`), each in its own
`try`, and are removed when the Core is destroyed.

```python
since = 0
def poll(conn):
    global since
    rows = conn.bridge.poll_events_v2(since, 0)
    head = dict(p.split("=", 1) for p in rows[0].split("\t"))
    if int(head["last_seq"]) < since:         # the game restarted
        since = 0
    columns = rows[1].split("\t")
    records = [dict(zip(columns, r.split("\t"))) for r in rows[2:]]
    if records:
        since = int(records[-1]["seq"])
    return head, records                        # head["lost"] > 0: some were overwritten
```

## HUD

| Member | Type | Notes |
|---|---|---|
| `hide_ui()` | `bool` | As if F2 had been pressed. `False` if already hidden. Flight only. |
| `show_ui()` | `bool` | `False` if already visible. Flight only. |
| `ui_visible` | `bool` | |

These fire `GameEvents.onHideUI` / `onShowUI` rather than blanking the stock canvases, so
mod windows disappear too — FMRS's, OCISLY's, the toolbar. For a recorded
flight that is the whole difference.

## Reflection probe

| Member | Type | Notes |
|---|---|---|
| `describe_type(assembly_fragment, type_name)` | `list[str]` | Rows `kind⇥name⇥signature` for every member, public or not. The **first** row is always `assembly⇥<name>⇥<version>`. On failure the whole result is a single `error⇥…` row rather than an exception — test for it, or you will treat `error` as a member. |

The tool for writing a new plugin, and for diagnosing an old one after a mod update.

```python
for line in conn.bridge.describe_type("FMRSContinued", "FMRS.FMRS_Core"):
    print(line)
```

## Background jobs

For work too expensive to do inside a single RPC. An RPC body runs inside Unity's
`FixedUpdate`, so an RPC that spends 300 ms computing drops the game to 3 FPS for that
frame. A job moves the work to a worker thread operating on a plain-data snapshot.

| Member | Type | Notes |
|---|---|---|
| `get_job_state(id)` | `str` | `pending`, `running`, `done`, `failed`, `cancelled`. An **unknown id also reports `failed`**, with an empty `get_job_error()` — so does one whose result has been swept. |
| `get_job_progress(id)` | `float` | 0 to 1, as last reported by the worker. |
| `get_job_result(id)` | `list[float]` | Raises while still running. |
| `get_job_error(id)` | `str` | Empty when the job did not throw — including when there is no such job. |
| `await_job(id, timeout_seconds=60)` | `list[float]` | Blocks via a kRPC continuation, so the game keeps full framerate. The timeout is **real** time, and it is clamped: 0, a negative, NaN or infinity all become 1 second, and anything above 3600 becomes 3600. There is no "wait forever". |
| `cancel_job(id)` | — | Cooperative; the worker decides when to notice. |

Finished jobs are kept for **300 seconds** and then discarded, so collect a result before
then. After that the id is indistinguishable from one that never existed.

No shipped plugin starts a job — this is scaffolding for ones you write.
`src/Plugins/Template/` shows the pattern, and is deliberately not built into the release:
it declares a kRPC service of its own, so shipping it would put a fifth service in every
user's install.
