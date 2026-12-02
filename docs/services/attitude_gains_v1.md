# `attitude_gains_v1`: the gains of the AttitudeV1 law

**kRPC service:** `conn.control` · **assembly:** `Plugins/KRPC.Bridge.Control.dll` · **scenes:** any (flight for a tracked vessel)

The gains the [AttitudeV1](attitude_v1.md) law flies with for a vessel, read from the DLL instead of copied into
the client.

## At a glance

| | |
|---|---|
| **What it does** | Publishes the 22 gains of `AttitudeGains` (`Model/AttitudeMath.cs`) of a vessel's loop: K_lin, K_omega, eta, the filter, the allocation's weights, the guards. |
| **Procedures** | The [table](#procedures) below: `attitude_gains_v1(persistent_id)`. |
| **Writes in game** | Nothing. No token; the vessel need not be loaded, armed nor active. |
| **Layouts** | `attitude_gains_v1`. |
| **Born closed** | Nothing to close: a read. The client that uses it (the autopilot's) is born closed on its side. |
| **Refusals** | A malformed `persistent_id` is refused (`ValueError`, as every `persistent_id` of the bridge). A DLL before this one has no such procedure: a client reads it only when `conn.control` lists it, and keeps its own value otherwise. |
| **Python** | No dedicated client in this repository; the autopilot reads it at boot (`bridge_client`). |
| **Tests** | `build/tests/AttitudeTests.csproj` (`build.cmd verify`, step 2): `AttitudeGainsTests`; the maintainer's replay harness (not shipped), decoded with the published layouts. |

```python
values = conn.control.attitude_gains_v1("")      # "" = the active vessel
# decode by sections: conn.bridge.layout_v1("attitude_gains_v1")
k_lin = values[7 + 4]                            # gains section, field k_lin_1_s (decode by name in a client)
```

## Procedures

| Member | Returns | Meaning |
|---|---|---|
| `attitude_gains_v1(persistent_id)` | `list[float]` | the gains of the AttitudeV1 law for that vessel, [below](#the-gains). `""`: the active vessel. Read-only, no token. |

## The gains

```text
attitude_gains_v1(persistent_id) -> list[float]     # layout attitude_gains_v1 (protocol 1, schema 1)
```

Why: the reference of the law is `w_r = sat(sign(e) min(K_lin |e|, sqrt(2 eta alpha |e|)))`; where the linear
zone rules (every booster's descent), the nose answers a step in `1/K_lin`. The
autopilot measured 1.24 to 1.52 s on fifteen flights for `1/K_lin` = 1.333 s, but `K_lin` lived only inside the
DLL (`AttitudeGains.KLin`, internal): the client copied 0.75. This read publishes it, with every other gain, so a
client computes its time constant from the law that flies.

Header (7): `protocol, schema, persistent_id, tracked` (1: the loop has an entry for that vessel, armed or in
shadow, and the gains are that entry's own; 0: no entry, the gains are the born values an arming would give it),
`mode, axes_mask` (of the entry; -1 untracked), `gain_count` (22).

Gains (22), in order: `filter_omega_c_rad_s, filter_zeta` (the second-order low-pass of H(z)),
`k_omega_pitch_yaw_1_s, k_omega_roll_1_s, k_lin_1_s, eta, tau_pch_s, gamma, effect_floor_rad_s2, wv_pitch_yaw,
wv_roll, alpha_floor_rad_s2, omega_max_default_rad_s, tau_residual_s, max_iterations, guard_residual_ratio,
guard_residual_s, guard_omega_ratio, guard_omega_s, guard_omega_peak_s, guard_saturation_ratio,
guard_saturation_s`. The meaning of each is the comment of its field in `AttitudeGains`.

No procedure of the bridge writes a gain today: every entry keeps the born values (K_lin 0.75 1/s). The read
publishes what the law really uses, so a gain changed later (a typed write service, under its own born-closed
flag) is seen by the same read. The packing is pure (`Model/AttitudeGainsLayout.cs`); `Control/AttitudeV1Gains.cs`
only finds the entry.
