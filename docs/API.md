# API reference

Every remote procedure KRPC.Bridge adds, one page per service. Names are given in their Python
form; kRPC converts C# `PascalCase` to `snake_case` on the wire, so `DroppedVessels`
becomes `conn.fmrs.dropped_vessels`.

`help(conn.fmrs)` in a Python REPL gives you the text of the XML shipped next to each DLL. These
pages exist so you can read it without launching the game, with the reasoning behind the members
that are not obvious.

**Read first:** [Conventions](services/conventions.md) — the `available` guard, exceptions and typed
refusal codes (`[UNSUPPORTED_MODE]`, `[TOKEN_EXPIRED]`...), the service names since refactor R3, the clock
section of every frame, packed rows, streaming.

Every service page opens with the same card: what it does, its procedures, whether it **writes in the game**,
its layouts, its born-closed flags, its refusals, a Python example and the tests that cover it. Decode a
`list[float]` by the names its layout declares (`conn.bridge.layout_v1(name)`), never by its length.

## Services

| Service | kRPC service | Writes in game | Born closed | Python client (`python/`) |
|---|---|---|---|---|
| [Core: plugins, build, clock, layouts, events](services/bridge.md) | `conn.bridge` | the HUD only | — | — |
| [Discovery: read-only introspection](services/discovery.md) | `conn.discovery` | no | — | — |
| [Ident: part and vessel identities](services/ident.md) | `conn.ident` | no | — | — |
| [Leases and the atomic protocol v2](services/control.md) | `conn.control` | yes (leased, self-restoring) | leases expire | — |
| [AttitudeV1: the physics-rate attitude loop](services/attitude_v1.md) | `conn.control` | armed only | arming, `mode`, options | — |
| [Lateral force (translation)](services/translation.md) | `conn.control` | armed only | `mode` | — |
| [SurfaceModelV1: control surfaces](services/surface_model_v1.md) | `conn.control` | mode 2 only | `mode`, roll window | — |
| [AttitudeV1 gains](services/attitude_gains_v1.md) | `conn.control` | no | — | — |
| [Gimbal authority per kN](services/gimbal_authority_v1.md) | `conn.control` | no | — | — |
| [Mount check of the control surfaces](services/mount_check_v1.md) | `conn.control` | no | — | — |
| [Control authority per axis and sense](services/authority_v1.md) | `conn.control` | no | — | `vehicle_model_v1.py` |
| [Mass properties](services/mass_properties_v1.md) | `conn.control` | no | — | `vehicle_model_v1.py` |
| [PlacementV1: put the active vessel on a state](services/placement_v1.md) | `conn.control` | `mode` bit 1 only | `mode` bit 1; `KSP_PLACEMENT_V1`; another body: bit 4 and `KSP_PLACEMENT_CORPS` | `placement_v1.py` |
| [NodeGuardV1: the watchdog of a node burn](services/node_guard_v1.md) | `conn.control` | on a cut only | arming; `KSP_NODE_GUARD_V1` | `node_guard_v1.py` |
| [Telemetry: samples, aero, tracked vessels](services/telemetry.md) | `conn.telemetry` | no | tracking leases | — |
| [DynamicsV3: physics-step frames](services/dynamics_v3.md) | `conn.telemetry` | no | — | `dynamics_v3.py` |
| [DynamicsExtV1: same-tick supplement](services/dynamics_ext_v1.md) | `conn.telemetry` | no | `dynamics_ext_enable_v1` | — |
| [ContactV1: contact by leg](services/contact_v1.md) | `conn.telemetry` | no | — | — |
| [Legs geometry](services/legs_geometry_v1.md) | `conn.telemetry` | no | — | — |
| [Stock utilities](services/stock.md) | `conn.stock` | staging, part events | — | — |
| [Catch tower ground tests](services/tower.md) | `conn.tower` | yes (test tools) | hinge watcher | — |
| [Catch towers of a game](services/tower_site.md) | `conn.tower_site` | yes (spawn, remove, bubble, ground) | bubble, ground joints | — |
| [FMRS: dropped stages, jumps, recovery](services/fmrs.md) | `conn.fmrs` | yes (jumps, settings, recovery) | — | — |
| [OCISLY: camera streams across a reload](services/ocisly.md) | `conn.ocisly` | yes (re-arm, settings) | no: automatic by default | — |

`conn.tower` and `conn.tower_site` exist only with the optional `TowerCatch` package.

`tools/check_docs.py` (`build.cmd verify`, CI) holds these pages to the code: every kRPC member declared in C# is
catalogued in a member table of a page of its service, every catalogued member exists, every page carries its card
and is listed here and in the site's navigation, and every link of the reference resolves.
