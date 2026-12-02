# `conn.tower_site`: the catch towers of a game

**kRPC service:** `conn.tower_site` · **assembly:** `TowerCatch/Plugins/KRPC.Bridge.Tower.dll` · **scenes:** space centre, flight, tracking station

List the towers, read their state, put one on the ground from a craft, take one away, fly to one; in flight, a tower's bubble and its ground joints.

## At a glance

| | |
|---|---|
| **What it does** | Manages catch towers as vessels whose root part is `TG.TowerBase`, named by `persistentId`. |
| **Procedures** | The member table below. |
| **Writes in game** | `tower_spawn_v1`, `tower_remove_v1` (and save the game), `tower_focus_v1` (scene change), `tower_bubble_v1`, `tower_ground_v1` and their `_release_v1`. The others read. |
| **Layouts** | `towers_v1`, `tower_status_v1`, `tower_bubble_v1`, `tower_ground_v1`, `tower_ground_parts_v1`. |
| **Born closed** | Nothing posed in a scene until a `tower_bubble_v1` or `tower_ground_v1` call. |
| **Refusals** | The table below: `WRONG_SCENE`, `NOT_FOUND`, `NOT_A_TOWER`, `OCCUPIED`, `SAVE_DISABLED`, `SAVE_FAILED`, `REFUSED`, `UNSUPPORTED`, `TRANSIENT`. |
| **Python** | No dedicated client in this repository. |
| **Tests** | `build/tests/tower` (`TowerSiteTests`, `TowerBubbleTests`, `TowerGroundTests`, `TowerPackageTests`); the maintainer's replay harness (not shipped; the pure half, `towers_v1`, `tower_status_v1`, `tower_bubble_v1`, `tower_ground_v1`, `tower_ground_parts_v1` decoded with the published layouts). |

```python
for row in conn.tower_site.towers_v1():         # text layout towers_v1
    print(row.split("\t"))
```

The catch towers of a game, from the Space Center: list them, read their state, put one on the
ground from a craft of the game, take one away, fly to one — with no Kerbal Konstructs and no
restart of KSP. A second service of `KRPC.Bridge.Tower.dll` (in the `TowerCatch` package; no compile
reference to the Core, like `conn.tower`), in the Space Center, Flight and Tracking Station scenes. A tower is a vessel whose
ROOT part is `TG.TowerBase` (the anchor's rule). Vessels are named by their `persistentId` as a
decimal string (the first field of `conn.ident.vessel_ids`); no kRPC `SpaceCenter` type appears in
any signature of this service.

| Member | Returns | Notes |
|---|---|---|
| `save_folder_v1()` | `str` | The folder of the game being played under `saves/` (`HighLogic.SaveFolder`). |
| `towers_v1()` | `list[str]` | Every tower of the game, loaded or not (layout `towers_v1`, below). Read only. |
| `tower_status_v1(persistent_id)` | `list[str]` | One tower's state (layout `tower_status_v1`, below): read in the game when it is loaded (`source` `loaded`), in its saved state otherwise (`saved`). Read only. |
| `tower_spawn_v1(craft_name, latitude, longitude, heading_deg, vessel_name)` | `str` | **Space Center only.** Puts a tower on the ground from the craft `saves/<game>/Ships/VAB/<craft_name>.craft` (then `SPH`, then the `TowerCatch` package's `GameData/TowerCatch/Crafts`, then the bridge's old `GameData/KRPC.Bridge/Crafts`: see `craft_part_names_v1`), whose root must be `TG.TowerBase`, and saves the game. Returns the new tower's persistentId. `vessel_name` empty: the craft's ship name. Conventions and method below. |
| `tower_remove_v1(persistent_id)` | `bool` | **Space Center only.** Takes a tower (only a tower) out of the game the way the Tracking Station deletes a vessel, and saves the game. |
| `tower_focus_v1(persistent_id)` | `bool` | **Space Center or Tracking Station.** Saves the game and asks for the flight scene on that tower, as the Tracking Station's Fly button does. True when the scene change is requested; the scene loads afterwards. Only a tower. |
| `tower_bubble_v1(persistent_id, range_m)` | `list[float]` | **Flight only.** The tower's BUBBLE: loaded out to `range_m` while it stays packed, unpacked by KSP once its load has finished (below). One call: the game does both steps. A bubble already held keeps the larger range. Returns the status (layout `tower_bubble_v1`). |
| `tower_bubble_status_v1(persistent_id)` | `list[float]` | **Flight only.** The status of the tower's bubble (state 0 when none was posed in this flight scene). Read only. |
| `tower_bubble_release_v1(persistent_id)` | `list[float]` | **Flight only.** Releases the bubble, whoever posed it: the ranges the tower had before the pose written back. Nothing held: nothing done. Returns the status. |
| `tower_ground_v1(persistent_id)` | `list[float]` | **Flight only.** The tower's GROUND JOINTS: what Kerbal Joint Reinforcement fixes to the world only within 500 m of the floating origin, fixed at any distance and made again at every origin shift; never an arm (below). Made now if the tower is loaded, unpacked and landed, at its first such physics step otherwise. Already posed: nothing changes. Returns the status (layout `tower_ground_v1`). |
| `tower_ground_status_v1(persistent_id)` | `list[float]` | **Flight only.** The status of the tower's ground joints (state 0 when none were posed in this flight scene). Read only. |
| `tower_ground_release_v1(persistent_id)` | `list[float]` | **Flight only.** Releases the ground joints, whoever posed them: every joint destroyed. Nothing posed: nothing done. Returns the status. |
| `tower_ground_parts_v1(persistent_id)` | `list[str]` | **Flight only.** The parts of the last selection (layout `tower_ground_parts_v1`, below): every part KJR's rule picks and every hinge, with its physics mass and whether a joint holds it. Read only. |
| `craft_part_names_v1(craft_name)` | `list[str]` | The distinct part names of a craft, in the order of its PART nodes: Ships/VAB, then Ships/SPH of the game, then the crafts of the `TowerCatch` package (`GameData/TowerCatch/Crafts`), then the ones the bridge shipped before the package existed (`GameData/KRPC.Bridge/Crafts`, kept as a fallback for the transition). The game's own copy wins. What an installation must have loaded to spawn it. Read only. `NOT_FOUND`: no such craft. |
| `tower_package_v1(craft_name)` | `list[str]` | Where the tower's patch and craft are in `GameData`: four rows, a path relative to `GameData`, a tab, then 1 when the file is there, else 0, always in this order: `TowerCatch/Patches/TowerCatch.cfg`, `KRPC.Bridge/Patches/TowerCatch.cfg` (the patch the bridge carried before the package), `TowerCatch/Crafts/<craft_name>.craft`, `KRPC.Bridge/Crafts/<craft_name>.craft`. Exactly one patch is right: none and the parts do not exist (KSP removes the towers of a save at load), both and every part is made twice. The game's `Ships` folders are not looked at. Read only, any scene. `ValueError`: a craft name that is not a bare file name. |
| `parts_loaded_v1(part_names)` | `list[str]` | Which of these parts KSP has loaded (`PartLoader.getPartInfoByName`): one row per name, in order, the name, a tab, then 1 or 0. Read only. |
| `expansions_v1(names)` | `list[str]` | Which of these expansions are installed (`ExpansionsLoader.IsExpansionInstalled`): one row per name, the name, a tab, then 1 or 0 (`MakingHistory`, `Serenity`). Read only. |
| `ping()` | `str` | Returns `"pong"`. |

**Refusals.** A refusal starts with a code (`RuntimeError` in Python); a malformed argument is a
`ValueError` without a code.

| Code | Meaning |
|---|---|
| `WRONG_SCENE` | the procedure does not run in this scene (spawn and remove: Space Center; focus: Space Center or Tracking Station; the three bubble procedures and the four ground joint procedures: Flight) |
| `NOT_FOUND` | no vessel of that persistentId; no such craft (every path tried is named); a craft KSP could not load |
| `NOT_A_TOWER` | the vessel's or the craft's root part is not `TG.TowerBase` |
| `OCCUPIED` | a landed, splashed or pre-launch vessel of the body stands closer to the point than the two extents (below) |
| `SAVE_DISABLED` | the game's FLIGHT parameter `CanAutoSave` is off: `GamePersistence.SaveGame` would not write `persistent.sfs`; nothing is done |
| `SAVE_FAILED` | the save returned nothing: the change is in the game, not in `persistent.sfs` (spawn, remove), or no flight was started (focus) |
| `REFUSED` | terrain under the footprint below sea level; a root part whose origin would be under the terrain (KSP lifts such a landed vessel when it loads it, `Vessel.getCorrectedLandedAltitude`) |
| `UNSUPPORTED` | the home body does not rotate (no surface orbit to save) |
| `TRANSIENT` | no game, no `FlightGlobals` or no terrain yet (a scene loading) |

**The crafts the package ships (TowerCatch 1.2.0).** `GameData/TowerCatch/Crafts` holds two towers, both rooted on
`TG.TowerBase`: `Tour Catch v5` and `Tour Catch G`, the tower of the 7.5 m core. Since 1.2.0 the Tour Catch G uses
its own copies of the four parts of the arm's load path, `TG_TowerHingeG`, `TG_TowerArmG`, `TG_TowerTrussG` and
`TG_TowerRailG` (in a craft and in `craft_part_names_v1`, `TG.TowerHingeG`...), made from the ORIGINAL parts at
`breakingForce` / `breakingTorque` 1000 (the v5's `TG_TowerArm` and `TG_TowerTruss` are at 200, `:158-159`, `:426-427`),
everything else (mass, nodes, variants, motor, crash tolerance) that of the part copied (`distribution/TowerCatch/Patches/TowerCatch.cfg:462-466`,
the four parts `:481`, `:497`, `:516`, `:559`). The v5 craft and its parts do not change. No procedure of this service
or of `conn.tower` names these parts: a tower is found by its root part (`src/Plugins/Tower/TowerAnchor.cs:47`), a
hinge by its `ModuleRoboticServoHinge` (`src/Plugins/Tower/TowerGround.cs:424`,
`src/Plugins/Tower/HingeRestLocks.cs:121`), so `tower_spawn_v1("Tour Catch G", ...)` places either tower the same way.
A Tour Catch G already in a save keeps its old parts until it is placed again.

**The list of vessels.** `FlightGlobals.Vessels`, in every scene: `Game.Start` loads every saved
vessel as a `Vessel` object in a scene with a planetarium (Flight, Space Center, Tracking Station:
`flightState.Load()`), and `GamePersistence.SaveGame` rebuilds the game's `flightState` from
`FlightGlobals.Vessels` there (`Game.Updated`: `flightState = new FlightState()`, one
`BackupVessel` per vessel; KSP 1.12.5, decompiled). `FlightGlobals.Vessels` is what the next save
writes; `flightState.protoVessels` is only what the last one read. The root part is
`rootPart.partInfo.name` when the vessel's parts exist,
`protoVessel.protoPartSnapshots[rootIndex].partName` otherwise.

**Status, loaded or saved.** Loaded: every `ModuleRoboticServoHinge` of the vessel, its angle as
kRPC's `RoboticHinge.current_angle` (`modelInitialAngle + currentTransformAngle()`, the same
reflective read as `hinge_lock_status_v1`), `targetAngle`, `servoIsLocked`, `servoMotorIsEngaged`;
the `ElectricCharge` of every part; the tilt TowerAnchor logs (the root's `up` against the radial
of its position); `anchored` from TowerAnchor (Flight only). Saved: the same fields from the
`ProtoPartModuleSnapshot` (`targetAngle`, `servoIsLocked`, `servoMotorIsEngaged` as written), the
angle from what `BaseServo.OnSave` wrote of its moving transform (`servoTransformRotation` =
`movingPartObject.transform.localRotation`): its Euler angle about the module's `mainAxis`, wrapped
to (-180, 180] as `currentTransformAngle` does, plus the prefab module's `modelInitialAngle`; the
`ElectricCharge` of the `ProtoPartResourceSnapshot`s; the tilt from the saved `rot` and the vertical
of the saved latitude and longitude.

**Spawn: the two conventions.** `latitude` and `longitude` are those of the ROOT part, the mast's
foot, where Kerbal Konstructs puts the spawn point (`tools/site_tour_catch.py kk` takes the capture
point and puts the spawn point `d_axe` metres opposite the cap): the client computes the foot.
`heading_deg` is the azimuth of the craft's +X axis (0 north, 90 east, clockwise seen from above),
for the towers of `tools/craft_tour_catch.py` the direction of the arms, mast to booster, the
`--cap` of `site_tour_catch.py` and `cap_bras_deg` of the autopilot's `config/sites.json`. At 90
the tower has exactly the orientation of the two towers Kerbal Konstructs launched from a spawn
point of yaw 0; any other heading turns that orientation about the local vertical by
(`heading_deg` − 90) clockwise. Proof, in the pure tests: the `rot` this computes at heading 90 for
the latitude and longitude of `Tour Catch Sud` and `Tour Catch Nord` is within 0.00126 and 0.00123
degrees of the `rot` KSP saved for them, which is their own tilt (0.0013 deg); their saved root +X
points west and +Z south, i.e. the craft's +X east (the root is turned 180 deg about +Y in the
craft).

**Spawn: the rotation.** `rot` is the root part's rotation relative to the body
(`Vessel.srfRelRotation = Inverse(bodyTransform.rotation) * vesselTransform.rotation`;
`ProtoVessel.Load` sets `transform.rotation = bodyTransform.rotation * rot`), in the body's local
frame, the one of `CelestialBody.GetRelSurfaceNVector` (the vertical of (lat, lon) is
`(cos lat cos lon, sin lat, cos lat sin lon)`). The craft frame's +X goes to the horizontal of
azimuth `heading_deg`, +Y to the vertical, +Z to the horizontal of azimuth `heading_deg` − 90; the
root's `rot` is that rotation times the root's rotation in the craft. Computed from latitude,
longitude and heading only (`TowerSiteGeometry`, pure): no floating origin, no rotating frame, no
time.

**Spawn: the altitude.** Nothing arbitrary. The craft is loaded (`ShipConstruct.LoadShip`, at the
craft file's positions, +Y up) and each collider gives a footprint by KSP's own rule for a launch
(`ShipConstruction.PutShipToGround`: every enabled collider not on layer 21): its world bounds in
the craft frame, relative to the root's origin. Then the same `OnPutToGround` message KSP sends at a
launch: a launch clamp sizes its tower to the craft's lowest point (its saved `height`) and may
raise that lowest point to its own level, which then counts as the bottom of every collider under
it. The root's altitude is the largest, over the footprints, of max(terrain under the footprint) −
the footprint's bottom − ρ²/2(R + terrain): every collider at or above the HIGHEST terrain under its
own footprint, the one that sets the altitude exactly on it, no margin (ρ²/2R, 0.3 mm at 20 m on
Kerbin, is how much higher a point ρ metres from the root axis stands above the sphere than the
root's tangent plane). The terrain is the PQS's analytic height (`pqsController.GetSurfaceHeight` −
`Radius`, the height `Vessel.getCorrectedLandedAltitude` checks a landed vessel against), sampled on
one grid over the union of the footprints with a spacing of at most 0.5 m (a resolution, never added
to the altitude), plus the four corners of every footprint and the root's own point. The error the
spacing leaves between samples is computed from the samples (the largest second difference of the
grid, κh²/8 per axis) and logged.

**Spawn: occupancy.** The craft's extent is its farthest footprint corner from the root,
horizontally. Every landed, splashed or pre-launch vessel of the body has its own: the farthest of
its parts' saved origins from its root, across the local vertical (part origins: a lower bound of
its colliders). Refused (`OCCUPIED`) when the surface distance between the two roots is smaller
than the sum. Kerbal Konstructs statics and KSC buildings are not vessels and are not checked.

**Spawn: the vessel node.** It reproduces the VESSEL nodes KSP saved for the two towers Kerbal
Konstructs launched (`persistent.sfs`, compared field by field), and KSP itself writes it to the
save (`Game.AddVessel` builds the `ProtoVessel` and its `Vessel` the way `Game.Start` does for every
saved vessel of the scene; `GamePersistence.SaveGame` then writes it like any unloaded vessel:
`BackupVessel` keeps the `ProtoVessel` and refreshes its orbit and discovery).

| Field | Spawned tower | Why |
|---|---|---|
| `sit`, `landed`, `splashed` | `LANDED`, `True`, `False` | As both towers. `PRELAUNCH` would not change the clamps (both give `StartState.Landed`, which is what `LaunchClamp.OnStart` tests before setting its ground joint) but it skips the test below and forces a ground positioning at the first unpack (`Vessel.GoOffRails`). |
| `PQSMin`, `PQSMax` | the home body's `pqsController.minLevel`, `maxLevel` (the terrain preset: 2, 10 on the lighter test install) | As both towers. A landed vessel whose saved levels equal the body's is NOT ground-positioned when it unpacks (`skipGroundPositioning` set true in `GoOffRails`): no vertical move, no rotation onto the ground normal (`Vessel.CheckGroundCollision` turns a vessel more than 1 deg off it). The computed pose is the one that loads. |
| `skipGroundPositioning`, `skipGroundPositioningForDroppedPart`, `vesselSpawning` | `False` | As both towers (`vesselSpawning` true would force the ground positioning). |
| `lat`, `lon`, `alt` | the arguments (longitude in (−180, 180]) and the computed altitude, of the root part | `Vessel.latitude/longitude/altitude` are those of `vesselTransform`, the root part. |
| `rot` | computed (above) | |
| `hgt` | altitude − terrain at the root | `heightFromTerrain`, used only by the ground positioning, which is skipped. |
| `nrm` | the local vertical in the root's frame | `terrainNormal`, idem (the towers have the measured normal, 0.05 deg from it). |
| `CoM` | Σ (mass + resources) × (part origin + `CoMOffset`), root frame | `Vessel.localCoM`; recomputed when the tower unpacks. |
| `type` | the craft's `vesselType` (`Base`) | As both towers; `Base` when the craft has none. |
| `landedAt`, `displaylandedAt`, `launchedFrom` | empty | The towers say `Tour_Catch` / `Tour_Nord`, their Kerbal Konstructs site. KSP recovers at every launch any vessel whose `landedAt` CONTAINS the launch site's name (`ShipConstruction.FindVesselsLandedAt`): an empty one contains none. |
| `persistentId` | `FlightGlobals.GetUniquepersistentId()` | Checked again by `ProtoVessel`'s constructor. |
| `pid` | a new Guid | |
| `ref`, `ctrl` | the probe core's `flightID`, `True` | As `AssembleForLaunch` picks it: the root when it commands, else the first crewable part, else the first command part (the towers: `probeCoreOcto.v2`). |
| `stg`, `prst`, `met`, `lct`, `lastUT`, `distanceTraveled`, `GroupOverride`, `Override*` | 0 (no staged part), `False`, 0, now, now, 0, 0, the craft's | |
| `ORBIT` | the orbit of the CoM held on the rotating surface now (`Cross(zUpAngularVelocity, −pos)`, KSP's rotating-frame velocity) | KSP recomputes a landed vessel's orbit from its position when its `OrbitDriver` starts (`TrackRigidbody`, mode `IDLE`). |
| `DISCOVERY`, `ACTIONGROUPS` | owned, size C, infinite lifetime; empty | As both towers (`state = -1`, `size = 2`). |
| parts: `uid`, `mid`, `launchID`, `flag` | one `ShipConstruction.GetUniqueFlightID` each, one mission and one `launchID` (the game's, incremented) for all, the craft's flag | As `AssembleForLaunch`. |
| parts: `persistentId`, `cid`, `position`, `rotation`, modules, resources | as `ShipConstruct.LoadShip` and `ProtoPartSnapshot` write them | `orgPos`/`orgRot` about the root; the launch clamps' `height` from `OnPutToGround` as at a launch (the towers: 0.0150088 m). |
| parts: `mass`, `temp`, `tempExt`, `tempExtUnexp` | `UpdateMass()` (prefab + modules); the air's temperature at the altitude (`FlightGlobals.getExternalTemperature`) | What a part would get in flight; `Part` sets that temperature itself for a part saved without one. |

The construct's part objects are destroyed after the snapshot (`DestroyImmediate`, as KSP disposes
of a loaded construct), the part persistentIds its load registered released first. The log line
`[KRPC.Bridge.Tower] spawned <name> persistentId <id> from <craft>: ...` gives every computed number:
latitude, longitude, heading, altitude, terrain at the root, `hgt`, terrain range under the
footprint, samples, step, sampling error bound, governing collider and point, lowest point before
and after `OnPutToGround`, extent, nearest landed vessel, `rot` and its tilt, `nrm`, `CoM`, mass,
parts, colliders, root, type, `ref`, mission, launch, PQS levels, and the save.

**Remove** fires `onVesselTerminated`, sends any crew back to the roster, destroys the vessel's
object (`Vessel.OnDestroy` takes it out of `FlightGlobals`) and saves: the path of
`SpaceTracking.OnVesselDeleteConfirm`. Log: `[KRPC.Bridge.Tower] removed ...`.

**Focus** saves `persistent`, then `FlightDriver.StartAndFocusVessel("persistent", index)`, the
path of `SpaceTracking.FlyVessel`. The index is the tower's in the `flightState` the save just
wrote (the order of `FlightGlobals.Vessels`, which the Fly button passes); both are logged
(`[KRPC.Bridge.Tower] focus ...`).

**Layout `towers_v1`** (kind `text`): row 0 the header, row 1 the columns, then one row per tower.

| Header key | Meaning |
|---|---|
| `protocol`, `schema` | 1, 1 (`TowerSiteFormat.Protocol`, `Schema`) |
| `n` | towers |
| `scene` | `HighLogic.LoadedScene` |

| Column | Meaning |
|---|---|
| `persistent_id` | decimal |
| `name` | the vessel's name (tabs and line breaks replaced by spaces) |
| `body` | the body's name |
| `lat_deg`, `lon_deg`, `alt_m` | the root part's position: the live one when loaded, the saved one otherwise |
| `situation` | `Vessel.Situations` (`LANDED` ...) |
| `loaded` | 1 or 0 |
| `packed` | 1 or 0; empty when not loaded |

**Layout `tower_status_v1`** (kind `text`): row 0 the header (the tower), row 1 the columns, then
one row per hinge, in part order.

| Header key | Meaning |
|---|---|
| `protocol`, `schema` | 1, 1 |
| `persistent_id`, `name` | the tower |
| `source` | `loaded` (read in the game) or `saved` (read in its `ProtoVessel`) |
| `situation`, `loaded` | |
| `packed`, `anchored` | 1 or 0; empty when not loaded; `anchored` only in flight (TowerAnchor's ground joint) |
| `tilt_deg` | the root's +Y against the local vertical |
| `ec_amount`, `ec_max` | `ElectricCharge` of every part; empty when the tower has none |
| `n` | hinges |

| Column | Meaning |
|---|---|
| `part_persistent_id`, `part_flight_id` | the hinge's part |
| `angle_deg` | as `RoboticHinge.current_angle` (above); empty when unreadable |
| `target_angle_deg` | `targetAngle` |
| `locked` | `servoIsLocked`, 1 or 0 |
| `motor_engaged` | `servoMotorIsEngaged`, 1 or 0 |

Unknown values are empty, never zeros. Both layouts are versioned by `TowerSiteFormat.Protocol` and
`Schema`, declared at load into the Core's layout registry by reflection with the hinge lock's
(`conn.bridge.layout_v1("towers_v1")`), and have their rows in `BridgeManifest.Known`. Pure tests:
`build/tests/tower` (`TowerSiteTests.cs`: the rotation against the two saved towers, the heading
convention, the altitude over flat, sloped and uneven terrain, the clamps' floor, the curvature
term, the sampling bound, the extents, the refusals, both tables and their descriptors).

**The bubble: load first, unpack once loaded.** kRPC's `Vessel.physics_range = R` sets, in
every situation, load = unpack = 0.9 R and pack = unload = R (`VesselPhysicsRangeAddon.Apply`,
kRPC 0.6.0 decompiled): a tower beyond its stock load range (2.25 km landed) is LOADED AND UNPACKED
in the same frame (`Vessel.Update` loads it, `OrbitPhysicsManager.LateUpdate` unpacks it right
after). The ground test of 13/10/2026 (a lighter test install, without KJR, 22 unpacks out of 22) found that such a
tower sags: rails 0.22 m lower over its foot than a good tower (38.59 m against 38.81 m), 2.5 cm
further from the mast, its locked hinges scattered by 1.4 deg either way, arms swinging up to 0.31 m
sideways in 3 s; a tower loaded earlier (packed) and unpacked later is good. What KSP 1.12.5 does
(decompiled): `Vessel.Load` instantiates the parts and only logs `landed - waiting for ground
contact to resume physics...`; `Vessel.GoOffRails` unpacks a loaded vessel once its physics hold is
over (75 frames after `Vessel.Awake`: long over for a vessel of the scene) and, landed, once
`CheckGroundCollision` has found the ground (skipped for a tower saved with the body's PQS levels):
it never asks whether the parts have started. A part builds itself over three frames (`Part.Start`,
a coroutine): its modules' `OnStart` (a servo's moving rigid body, its joint not yet connected), its
rigid body (`isKinematic = packed`), then `ModulesBeforePartAttachJoint` (the servo joint connected,
its lock angle read from the current angle) and `CreateAttachJoint`, then `started = true`. Unpacked
before that, every body is dynamic from its creation and the `FlightIntegrator` pulls it down (it
integrates every rigid body of an unpacked vessel from the root) before its joints exist; loaded
first, every joint is made between kinematic bodies at the saved pose.

`tower_bubble_v1` does the two steps, from `TowerAddon.FixedUpdate` (`TowerBubbles`,
`TowerBubbleWatch`):

1. **Loading** (state 1): in every situation load = max(0.9 R, the vessel's own) and unload =
   max(R, own); pack and unpack the vessel's own (landed: 350 / 200 m): KSP loads the tower and
   keeps it packed.
2. **Settling** (state 2, loaded and packed): ready when every part has `Part.started`, every
   `BaseServo` has `ServoInitComplete`, and the position of every rigid body (a part's own, a
   servo's moving one) against the root, in the root's frame, has not moved by more than the
   tolerance over **3 consecutive physics steps** with all of that true: three is the longest joint
   work KSP still defers once a part has started (`Part.SetJoints`: three `WaitForFixedUpdate`, then
   `ResetJoints`; the autostruts are secured one `WaitForFixedUpdate` after `UpdateAutoStrut`). The
   tolerance is 4 x eps32 x (the largest absolute world coordinate of the two looks + the tower's
   extent), eps32 = 2^-23: a root-relative position is the difference of two float32 world
   positions, so two looks at a still tower differ by at most 2 sqrt(3) ulps (1.6 mm 3.3 km from the
   origin). One look per physics step (`Time.fixedTime`): the RPC and the `FixedUpdate` of the same
   step count once.
3. **Unpacking** (state 3): pack = max(R, own) and unpack = max(0.9 R, own) as well (the values of
   `physics_range`), and KSP unpacks the tower on its own path (`GoOffRails`, its ground check
   included); then **unpacked** (state 4), held so: an active vessel switch packs every vessel and
   KSP unpacks it again (its parts stay built); an unload (beyond R) goes back to step 1.

A tower found unpacked BEFORE its load was finished (KSP's own 200 m, another writer) is held anyway
and flagged `early_unpack`; one already unpacked when the bubble is posed is held, not flagged. The
ranges are written again at every physics step; a range changed by someone else since the last
write (kRPC's `physics_range` on the same tower, which its addon re-applies at every `FixedUpdate`)
is flagged `overwritten` and logged once: do not combine the two. No range is ever made shorter than
the vessel's own. A bubble is not owned by the client that posed it (as `physics_range`): any client
releases it by persistentId, and the end of the flight scene forgets every bubble and writes the
original ranges back on the vessels still there (the next scene rebuilds them with the stock ranges).

Log, every step with the game time: `[KRPC.Bridge.Tower] bubble posed on <tower> (<id>): range ...`,
`... loaded, packed: n parts ...`, `... load finished: n/n parts started, k/k servos ready, pose still
for 3 physics steps (shift, tolerance, largest); unpack ranges written ...`, `... unpacked by KSP ...`,
`... released on ...: original ranges written back ...`; warnings `UNPACKED BEFORE ITS LOAD WAS
FINISHED`, `ranges ... changed by another writer`, `lost`.

**Layout `tower_bubble_v1`** (kind `status`, one section `status`, 23 values, protocol 1, schema 1,
`TowerBubbleWatch.Protocol`, `Schema`):

| Offset | Field | Meaning |
|---|---|---|
| 0 | `protocol` | 1 |
| 1 | `state` | 0 none, 1 loading, 2 settling, 3 unpacking, 4 unpacked, 5 released, 6 lost |
| 2 | `range_m` | R held |
| 3 | `elapsed_s` | game time since the pose, frozen at the end |
| 4, 5 | `loaded`, `packed` | now: 1 or 0, NaN when unknown (`packed` when not loaded) |
| 6, 7 | `parts`, `parts_started` | at the last step |
| 8, 9 | `servos`, `servos_ready` | `BaseServo` modules, with `ServoInitComplete` |
| 10, 11 | `still_ticks`, `settle_ticks` | consecutive still steps; 3 |
| 12, 13 | `shift_m`, `tolerance_m` | the largest move of a rigid body against the root since the step before; its tolerance |
| 14 | `settle_shift_max_m` | the largest such move with every part started |
| 15, 16, 17 | `loaded_after_s`, `ready_after_s`, `unpacked_after_s` | since the pose (first time), NaN until then |
| 18 | `early_unpack` | 1: unpacked before its load was finished |
| 19 | `overwritten` | 1: another writer changed its ranges |
| 20, 21 | `loads`, `unpacks` | counts |
| 22 | `distance_m` | to the active vessel (transforms, as `OrbitPhysicsManager`) |

Declared at load into the Core's layout registry with the others, row in `BridgeManifest.Known`.
Pure tests: `build/tests/tower/TowerBubbleTests.cs` (the order of the steps, every part and servo
needed, a move above the tolerance resets the count, float32 noise of a tower 3.2 km from the
origin under it, one look per physics step, the case flagged early, a repack, an unload, a
loss, the release, the status, the descriptor).

**The ground joints: the tower fixed to the world at any distance from the floating origin.**
Ground tests of 16/10 and 19/10/2026 (a lighter test install, the north tower NOT active, unpacked by the bubble,
its arms opened, locked, closed): 3.2 km from the active vessel the hinges slip while the arm's tip
stays still - at `maxMotorOutput` 20000 a sustained vibration of 0.13-0.21 deg (period 1.2 s) and a
failed close, at 80000 the hinge runs against its own motor to its stop in 0.38 s; 400 m from the
active vessel the same tower closes in 4.8-5.0 s (20000) and 3.00 s (80000), no second move, no
vibration. The difference is Kerbal Joint Reinforcement (KJR Continued, decompiled:
`KJRManager.HandleWorldSpaceJoints`, `KJRGroundJointModule`). For a landed vessel with launch clamps
it adds one `FixedJoint` to the world (`connectedBody` null, `breakForce` and `breakTorque` infinite,
on the part's own game object) to each of its 3 heaviest parts (`Part.physicsMass`, not a clamp,
`physicalSignificance` not `NONE`; a pick's symmetry counterparts added) - only if the vessel is
within 500 m of the floating origin when its physics starts (`Vessel ... is N m from origin, skipping
ground joint creation` otherwise), and it destroys them at the first floating origin shift for good.
On the v5 tower those three parts are the root `TG.TowerBase` (160 t, which `TowerAnchor` fixes
anyway) and the two arm hinges `TG.TowerHinge`: 8.4 t each at 20000 (0.4 t of part plus the motor,
`BaseServo.GetModuleMass` = `motorizedMassPerKN` 0.0004 x `driveUnit`), 32.4 t at 80000, above the
8.0-8.04 t of the mast sections. (`FlightIntegrator.UpdateMassStats` gives half of a servo part's
`physicsMass` to each of its two rigid bodies, and kRPC's `Part.mass` reads `rb.mass` alone: the
4.2 t read in game at 20000 is half of the 8.4 t KJR sorts by.) The joint holds `Part.rb`, a
hinge's FIXED half; the arm hangs on its moving half (`Part.servoRb`). Near the origin the hinges'
fixed halves are held to the world; far away the hinge's reaction torque goes down the arm mount, the
carriage and the mast, and the hinge's angle (fixed half against moving half) moves while the arm
stays.

`tower_ground_v1` fixes, at any distance (`TowerGround`, `TowerGroundWatch`, from
`TowerAddon.FixedUpdate` and its `onFloatingOriginShift` handler):

* the parts KJR's rule picks, in its order (stable sort by `physicsMass`, ties in part order; no
  clamp, no physicsless part; symmetry counterparts added);
* the fixed half (`Part.rb`) of every hinge (`ModuleRoboticServoHinge`) whose parent is attached to
  one of its fixed nodes (not one of `BaseServo.servoAttachNodes`): with a light motor (the stock 1200:
  0.88 t) KJR's rule would pick two mast sections instead, and the hinges are still held;
* NEVER a "mobile" part: one attached to a servo node of any robotic servo, or below one; a servo whose
  parent holds it by a servo node; anything attached by a surface node to or from a servo (its side is
  not known). A KJR pick that is mobile is dropped (KJR would fix it). A part without a rigid body gets
  no joint.

On the v5 tower: the root and the two hinges, at 20000 as at 80000 - what KJR fixes at 400 m. One joint
per part, KJR's own (`FixedJoint` on `Part.rb`, world, anchor zero, axis up, unbreakable), made on the
first physics step where the tower is loaded, unpacked and landed (now if it is): the pose it keeps is
the pose it was unpacked in, as `TowerAnchor`.

**At a floating origin shift.** A joint to the world keeps its world anchor, and the shift moves every
body: `FloatingOrigin.setOffset` (decompiled) moves the celestial bodies, then every vessel
(`Vessel.SetPosition`; a landed vessel by the offset plus the Krakensbane frame offset, as its body and
terrain), then other objects, and only then fires `onFloatingOriginShift`. A joint left as it was would
pull its part back by the whole offset at the next physics step. In that event every joint is destroyed
at once (`DestroyImmediate`: `Object.Destroy` waits for the end of the frame, after the physics step)
and made again at once from the moved bodies (`Physics.SyncTransforms` first): every body and the
terrain moved by the same offset, so the new anchor is the old one relative to the ground. No physics
step runs without the joints, none with a stale anchor: no jolt, no ratchet.

**Life cycle.** Nothing is fixed while no client poses it. Posed, the joints are made at every unpack,
made again at every shift, and made again whenever one is found destroyed by someone else or the part
count changed; destroyed when the tower packs (an active vessel switch packs every vessel), unloads or
leaves the ground (made again at its next unpack), at `tower_ground_release_v1` (any client, by
persistentId) and at the end of the flight scene. They live next to `TowerAnchor`'s ground joint on the
root (two world joints on the root, as at 400 m with KJR). A make that fixes nothing is not tried again
until the part count changes or the tower unpacks again.

Log, with the game time: `[KRPC.Bridge.Tower] ground joints posed on <tower> (<id>): ... m from the
floating origin`, `... of <tower> made (unpacked): 3 joint(s), 176.80 t: TG.TowerBase 160.00 t (KJR),
TG.TowerHinge 8.40 t (KJR, hinge), ...; KJR's rule picks 3 (excluded 0), hinges 2/2 fixed (0 skipped);
3244 m from the floating origin (beyond KJR's 500 m)`, `... made again after k floating origin shift(s)
(the last of N m): 3 joint(s), n remade in all` (at the first shift, then at most one line per 10 s of game
time: with Krakensbane active the origin shifts at every physics step; the joints are made again on the
same parts without selecting again while the vessel keeps them), `... released (packed): n joint(s)
destroyed`, `... released on ...`; warnings `lost`, `destroyed at a floating origin shift and NOT made
again`.

**Layout `tower_ground_v1`** (kind `status`, one section `status`, 23 values, protocol 1, schema 1,
`TowerGroundWatch.Protocol`, `Schema`):

| Offset | Field | Meaning |
|---|---|---|
| 0 | `protocol` | 1 |
| 1 | `state` | 0 none, 1 waiting (not loaded, packed or not landed: nothing fixed now), 2 held, 3 released, 4 lost |
| 2 | `joints` | joints alive now |
| 3 | `parts_fixed` | parts of the last selection that are fixed (NaN before the first make) |
| 4, 5 | `kjr_parts`, `kjr_excluded` | parts KJR's rule picks (counterparts included); of those, not fixed (mobile, or no body) |
| 6, 7, 8 | `hinges`, `hinges_fixed`, `hinges_skipped` | hinges of the tower; fixed; skipped (mobile, side not known) |
| 9 | `mass_fixed_tonnes` | sum of the physics masses of the parts fixed |
| 10 | `makes` | makes: unpacks, after a destroyed joint or a part count change (not the shifts) |
| 11 | `remade_after_shift` | joints made again in a floating origin shift |
| 12 | `shifts` | floating origin shifts seen while posed |
| 13 | `broken` | joints found destroyed by someone else |
| 14 | `releases` | joints destroyed by the tower's state: packed, unloaded, off the ground |
| 15 | `elapsed_s` | game time since the pose, frozen at the end |
| 16 | `held_after_s` | since the pose, first time held; NaN until then |
| 17, 18 | `loaded`, `packed` | now: 1 or 0, NaN when unknown (`packed` when not loaded) |
| 19 | `origin_distance_m` | the vessel's distance to the floating origin now (the norm of `vessel.transform.position`, KJR's measure), NaN unloaded |
| 20, 21 | `frame_rotating`, `frame_speed_ms` | now: the frame rotates with the body (1 or 0); the Krakensbane frame speed. The world is the ground only when the frame rotates and does not move |
| 22 | `last_shift_m` | the move of the last shift seen |

**Layout `tower_ground_parts_v1`** (kind `text`, as `towers_v1`, protocol 1, schema 1,
`TowerGroundWatch.PartsProtocol`, `PartsSchema`): row 0 the header `protocol`, `schema`,
`persistent_id` (the tower), `name`, `state` (as the status), `n`; row 1 the columns
`part_persistent_id`, `part_flight_id`, `part_name`, `physics_mass_tonnes` (`Part.physicsMass`, what KJR
sorts by), `kjr` (1: picked by KJR's rule), `hinge` (1: a hinge), `mobile` (1: on a moving side, never
fixed), `held` (1: a joint holds it now); then one row per part KJR's rule picks and per hinge, the
fixed ones first. No row before the first make.

Both declared at load into the Core's layout registry with the others, rows in `BridgeManifest.Known`.
Pure tests: `build/tests/tower/TowerGroundTests.cs` (the v5 tower in the craft's part order with the
masses above: the root and the two hinges at 20000, 40000 and 80000; the hinge rule with a light motor;
a heavy part on an arm, an inverted hinge, a surface-attached hinge or part, a clamp, a physicsless part,
symmetry, a parent loop; made, packed, unloaded, off the ground, shifted while held and while waiting,
dropped, broken, a part count change, an empty make, released, lost; the status, the table, both
descriptors).

**Limits.** The analytic terrain is the one KSP checks a landed vessel against, not the terrain's
collider: the collider is the PQS mesh, flat between vertices tens of metres apart; on flat ground
(the tower sites, the KSC) the two agree within a millimetre (`Tour Catch Sud`: 64.743 m analytic 13 m
from its foot, 64.7425 m under its foot from its saved `alt` and `hgt`), on
uneven ground the tower may stand a little above or into the mesh (TowerAnchor holds it either way).
Statics (Kerbal Konstructs, KSC buildings) are neither terrain nor vessels: a tower put on one is
not placed on it. The modules of the craft's parts save themselves outside the flight scene and
without a vessel, as in the editor; a module that cannot fails the spawn (the construct is destroyed,
nothing is added).
