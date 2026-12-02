# `conn.discovery`: read-only introspection

**kRPC service:** `conn.discovery` · **assembly:** `KRPC.Bridge.Core.dll` · **scenes:** all

What assemblies, types and part modules the running game has, without invoking anything.

## At a glance

| | |
|---|---|
| **What it does** | Lists assemblies, searches and describes types and members, lists the part modules of the active vessel, fingerprints a type to compare it with an offline index. |
| **Procedures** | The member table below. |
| **Writes in game** | Nothing. It never invokes a method nor writes a field or property. |
| **Layouts** | None: packed tab-separated strings. |
| **Born closed** | Nothing to close. |
| **Refusals** | None raised: an unknown assembly, type or member answers an empty list; `runtime_type_fingerprint` answers `"error\t<message>"` instead. |
| **Python** | No dedicated client. |
| **Tests** | Signatures only: `tools/check_docs.py` and the signature scan of `build.cmd`. |

```python
for row in conn.discovery.search_types("Assembly-CSharp", "ModuleGimbal", 10):
    print(row)
```

Read-only introspection of the assemblies and types loaded by KSP. This service never
invokes arbitrary methods and never writes fields or properties. Bulk records are packed
as tab-separated strings and returned as real `List` instances, not arrays.

| Member | Returns | Meaning |
|---|---|---|
| `list_assemblies(filter)` | `list[str]` | Loaded assemblies matching comma-separated name fragments (case-insensitive), one row `name\tversion\tfullname` each, sorted. Empty or `"*"` matches all. |
| `search_types(assembly_fragment, query, limit)` | `list[str]` | Full type names whose simple or full name contains the query (case-insensitive), sorted. The limit becomes 50 when non-positive and is capped at 500. |
| `describe_member(assembly_fragment, type_name, member_name)` | `list[str]` | Exact members or overloads as nine tab-separated fields: kind, declaring type, visibility, static/instance, value type, parameters, accessors, metadata token (decimal) and attributes. `".ctor"` names the constructors. |
| `type_hierarchy(assembly_fragment, type_name)` | `list[str]` | `base\t<full name>` rows from the type itself up to `System.Object`, then `interface\t<full name>` rows, sorted. Unknown types return an empty list. |
| `find_part_modules(query)` | `list[str]` | Module types instantiated on the active vessel, one row `fullTypeName\tassembly\tinstanceCount\tsamplePartTitles` each (at most three titles), sorted. Empty without an active vessel. |
| `runtime_type_fingerprint(assembly_fragment, type_name)` | `str` | `count=N;sha=<hex>`: the member count and the SHA-256 of the sorted `kind:name:signature` lines of the public and non-public members, to compare the loaded type with an offline index. An unknown type: `error\ttype not found`. |

Source: `src/Core/DiscoveryService.cs`, `list_assemblies` `:81`, `search_types` `:115` (the limit `:119-122`),
`describe_member` `:174`, `type_hierarchy` `:213`, `find_part_modules` `:257`, `runtime_type_fingerprint` `:335`
(`error\ttype not found` `:339`, the hash `:356-366`). The service is declared for every scene
(`DiscoveryService.cs:49`).

These calls establish that a member exists and what is loaded. They do not establish that
the member is on the active behavior path or that using it improves a flight.
