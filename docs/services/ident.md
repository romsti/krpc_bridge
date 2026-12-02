# `conn.ident`: stable KSP identities

**kRPC service:** `conn.ident` · **assembly:** `Plugins/KRPC.Bridge.Ident.dll` · **scenes:** flight

The part `flightID` and `persistentId` and the vessel `persistentId` kRPC holds but does not expose: the keys every other service names a part or a vessel by.

## At a glance

| | |
|---|---|
| **What it does** | Translates kRPC `Part` and `Vessel` handles into KSP's own identifiers. |
| **Procedures** | The member table below. |
| **Writes in game** | Nothing. |
| **Layouts** | None: decimal strings. |
| **Born closed** | Nothing to close. |
| **Refusals** | `available` is `False` when kRPC's SpaceCenter did not resolve. |
| **Python** | No dedicated client. |
| **Tests** | Signatures only (`tools/check_docs.py`, the scan); used by `python/check_bridge.py`. |

```python
vessel = conn.space_center.active_vessel
persistent_id = conn.ident.vessel_ids(vessel).split("\t")[0]   # the key of conn.control / telemetry / tower
flight_ids = conn.ident.part_flight_ids(vessel.parts.all)
```

Stable KSP identities that kRPC's public `Vessel` and `Part` objects hold internally but
do not expose. The service is available in flight scenes when SpaceCenter resolved.

| Member | Returns | Meaning |
|---|---|---|
| `available` | `bool` | Whether the kRPC SpaceCenter service resolved. |
| `ping()` | `str` | Returns `"pong"`. |
| `part_flight_id(part)` | `str` | The part's KSP `flightID` as an exact decimal string. |
| `part_flight_ids(parts)` | `list[str]` | One `flightID` per input part, preserving input order. |
| `part_persistent_ids(parts)` | `list[str]` | One part `persistentId` per input part, preserving input order: what `control.surface_model_v1`, `control.mount_check_v1` and `control.gimbal_authority_v1` name a part by. |
| `vessel_flight_ids(vessel)` | `list[str]` | All `flightID` values on a loaded vessel; an unloaded vessel returns an empty list. |
| `vessel_ids(vessel)` | `str` | Tab-separated KSP `persistentId` and kRPC vessel Guid. |

Use part `flightID` to address `conn.control`, to disambiguate otherwise identical side
boosters, or to join OCISLY camera names. A part's `persistentId` (`part_persistent_ids`) joins the
bridge's per-part tables that carry only it (`surface_model_v1`); `mount_check_v1` carries both. Use `persistentId` to join FMRS records to live
kRPC vessel objects.
