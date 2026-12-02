using System;
using System.Collections.Generic;

namespace KRPC.Bridge.Model
{
    // -----------------------------------------------------------------------------------
    // NodeGuardV1, the
    // watchdog of a node burn, the PURE part (System only, compiled as is by build/tests: NodeGuardTests.cs).
    // The game side (what it reads in KSP, what it writes when it cuts) is Control/NodeGuardV1.cs.
    //
    // WHY. A node burn was protected by the v2 engine lease (1 s of wall time) and by a cut the client schedules
    // from a state one tick old. Three holes: a frozen client burns up to a x 1 s; the RCS translation of kRPC
    // (Control.forward/right/up) has no lease at all and persists; the client's cut time comes from a stale state.
    //
    // WHAT. A CONTRACT armed by the client (one per active vessel, re-armed at every replanning) and run by the
    // bridge at every physics step, without the client once armed. At each step the contract integrates the
    // MEASURED non-gravitational delta-v of the vessel along the burn direction,
    //     dv += ((v(t) - v(t-dt)) - (g(r(t)) + g(r(t-dt))) / 2 dt) . direction,   g(r) = -mu r / |r|^3,
    // v and r in the body's non-rotating frame (kRPC's Vessel.velocity/position in
    // CelestialBody.non_rotating_reference_frame), dt the game time between the two states, mu the CURRENT
    // body's (read in game, never coded); and it decides a CUT at the FIRST step where one condition holds:
    //   C5 vessel  the vessel is not the contract's (persistentId), is not loaded, is packed (on rails), or its
    //              main body changed (SOI);
    //   C6 lease   the v2 authority the contract was armed with is gone (released, expired, topology changed);
    //   C1 dv      dv >= dv_target - a dt / 2, a the along-direction acceleration of the last step (the cut at
    //              the nearest step edge: ticks_fin_de_pas of an earlier change);
    //   C2 time    the game time is past deadline_ut;
    //   C3 cone    the thrust axis of the held engines has been out of the cone (half angle cone_deg around the
    //              direction) for MORE than heartbeat_ticks steps in a row, engines burning only;
    //   C4 beat    MORE than heartbeat_ticks steps without a heartbeat of the client.
    // C5 and C6 are tested before the integration (the measurement means nothing then), C1 to C4 after it, in that
    // order: the first that holds names the cut. A cut DISARMS the contract (it never re-arms nor re-ignites).
    // -----------------------------------------------------------------------------------

    /// <summary>One physics step as the game side read it for <see cref="NodeGuardContract.Step"/>.</summary>
    internal sealed class NodeGuardSample
    {
        internal long Tick;                // the pump tick of this step
        internal double Ut;                // the game time of this step (Planetarium)
        internal double NominalDt;         // TimeWarp.fixedDeltaTime (the C1 half step before any measured step)
        internal bool VesselOk;            // the contract's vessel, loaded, unpacked, same main body
        internal bool LeaseOk;             // the v2 authority of the contract's token still held
        internal bool StateValid;          // V, R, Mu and StateUt are readable
        internal double StateUt;           // the game time of the measured state (OrbitDriver.lastTrackUT)
        internal readonly double[] V = new double[3];   // velocity, body non-rotating frame (m/s)
        internal readonly double[] R = new double[3];   // position from the body's centre, same frame (m)
        internal double Mu;                // the body's gravitational parameter (m^3/s^2)
        internal bool EngineOn;            // the held engines produce thrust this step
        internal double ConeNowDeg;        // angle thrust axis / direction (deg), NaN when EngineOn is false
    }

    /// <summary>The contract: what the client armed, what the bridge measured, how it ended.</summary>
    internal sealed class NodeGuardContract
    {
        // Armed by the client.
        internal int Sequence;
        internal uint VesselPid;
        internal double DvTarget;
        internal readonly double[] Direction = new double[3];   // unit, body non-rotating frame
        internal double ConeDeg;
        internal double DeadlineUt;
        internal int HeartbeatTicks;
        internal int RcsAxesMask;
        internal long TickArm;
        internal double UtArm;

        // Run by the bridge.
        internal bool Armed;
        internal long LastBeatTick;
        internal double DvIntegrated;
        internal double DvAbs;                 // sum of |dv_step| (every direction), m/s
        internal double AccelAlong = double.NaN;   // along the direction, last integrated step (m/s^2)
        internal double LastDt = double.NaN;   // game time of the last integrated step (s)
        internal double ConeNowDeg = double.NaN;
        internal double MaxConeDeg = double.NaN;
        internal int OutOfConeTicks;
        internal long StepsIntegrated;
        internal long StaleSteps;              // steps without a new measured state
        internal double StateAge = double.NaN; // Ut - StateUt at the last step (s)

        // The baseline: the last measured state.
        internal bool HaveBaseline;
        internal double BaseUt;
        internal readonly double[] BaseV = new double[3];
        internal readonly double[] BaseR = new double[3];
        internal double BaseMu;

        // How it ended.
        internal long TickCut = -1;
        internal double UtCut = double.NaN;
        internal int Reason = NodeGuard.ReasonArmed;

        // What the game side did when it cut (published by the state).
        internal int EnginesCut;
        internal bool MainThrottleZeroed;

        /// <summary>
        /// One physics step: the cut reason (<see cref="NodeGuard.ReasonDv"/> ... <see cref="NodeGuard.ReasonLease"/>),
        /// or 0 when the contract stays armed. Does nothing (0) on a contract that is not armed. The caller cuts and
        /// then calls <see cref="MarkCut"/>.
        /// </summary>
        internal int Step (NodeGuardSample s)
        {
            if (!Armed || s == null)
                return 0;
            if (!s.VesselOk)
                return NodeGuard.ReasonVessel;
            if (!s.LeaseOk)
                return NodeGuard.ReasonLease;

            Integrate (s);

            // C1: the cut at the nearest step edge. Before any measured step, the nominal step and no acceleration.
            double a = NodeGuard.Finite (AccelAlong) ? Math.Max (0.0, AccelAlong) : 0.0;
            double dt = NodeGuard.Finite (LastDt) ? LastDt : (NodeGuard.Finite (s.NominalDt) ? s.NominalDt : 0.0);
            if (DvIntegrated >= DvTarget - a * dt * 0.5)
                return NodeGuard.ReasonDv;
            // C2: the deadline (game time).
            if (NodeGuard.Finite (s.Ut) && s.Ut > DeadlineUt)
                return NodeGuard.ReasonDeadline;
            // C3: out of the cone for more than HeartbeatTicks steps in a row, engines burning.
            if (s.EngineOn && NodeGuard.Finite (s.ConeNowDeg)) {
                ConeNowDeg = s.ConeNowDeg;
                MaxConeDeg = NodeGuard.Finite (MaxConeDeg) ? Math.Max (MaxConeDeg, s.ConeNowDeg) : s.ConeNowDeg;
                if (s.ConeNowDeg > ConeDeg)
                    OutOfConeTicks++;
                else
                    OutOfConeTicks = 0;
            } else {
                ConeNowDeg = double.NaN;
                OutOfConeTicks = 0;
            }
            if (OutOfConeTicks > HeartbeatTicks)
                return NodeGuard.ReasonCone;
            // C4: the client's heartbeat.
            if (s.Tick - LastBeatTick > HeartbeatTicks)
                return NodeGuard.ReasonHeartbeat;
            return 0;
        }

        /// <summary>
        /// The integration of one step: only on a NEW measured state (its game time later than the baseline's),
        /// over the game time between the two states; a gap of more than <see cref="NodeGuard.MaxStateGap"/>
        /// (a pause of the physics) or a body change re-baselines without integrating.
        /// </summary>
        internal void Integrate (NodeGuardSample s)
        {
            if (!s.StateValid || !NodeGuard.Finite (s.StateUt) || !(s.Mu > 0.0)) {
                StaleSteps++;
                return;
            }
            StateAge = NodeGuard.Finite (s.Ut) ? s.Ut - s.StateUt : double.NaN;
            if (!HaveBaseline) {
                Rebase (s);
                return;
            }
            double dt = s.StateUt - BaseUt;
            if (!(dt > 0.0)) {
                StaleSteps++;
                return;
            }
            if (dt > NodeGuard.MaxStateGap || s.Mu != BaseMu) {
                Rebase (s);
                return;
            }
            double gx, gy, gz, hx, hy, hz;
            NodeGuard.Gravity (BaseR, BaseMu, out gx, out gy, out gz);
            NodeGuard.Gravity (s.R, s.Mu, out hx, out hy, out hz);
            double dx = (s.V [0] - BaseV [0]) - 0.5 * (gx + hx) * dt;
            double dy = (s.V [1] - BaseV [1]) - 0.5 * (gy + hy) * dt;
            double dz = (s.V [2] - BaseV [2]) - 0.5 * (gz + hz) * dt;
            if (!NodeGuard.Finite (dx) || !NodeGuard.Finite (dy) || !NodeGuard.Finite (dz)) {
                Rebase (s);
                return;
            }
            double along = dx * Direction [0] + dy * Direction [1] + dz * Direction [2];
            DvIntegrated += along;
            DvAbs += Math.Sqrt (dx * dx + dy * dy + dz * dz);
            AccelAlong = along / dt;
            LastDt = dt;
            StepsIntegrated++;
            Rebase (s);
        }

        void Rebase (NodeGuardSample s)
        {
            HaveBaseline = true;
            BaseUt = s.StateUt;
            BaseMu = s.Mu;
            for (int i = 0; i < 3; i++) {
                BaseV [i] = s.V [i];
                BaseR [i] = s.R [i];
            }
        }

        /// <summary>The contract is cut: disarmed, with its tick, game time and reason.</summary>
        internal void MarkCut (int reason, long tick, double ut)
        {
            Armed = false;
            Reason = reason;
            TickCut = tick;
            UtCut = ut;
        }

        /// <summary>A heartbeat at this tick: true when it feeds this armed contract (same sequence).</summary>
        internal bool Beat (int sequence, long tick)
        {
            if (!Armed || sequence != Sequence)
                return false;
            LastBeatTick = tick;
            return true;
        }
    }

    /// <summary>NodeGuardV1's constants, argument rules and wire rows (pure).</summary>
    internal static class NodeGuard
    {
        /// <summary>Protocol and schema of the three layouts (node_guard_arm_v1, node_guard_beat_v1, node_guard_state_v1).</summary>
        internal const int Protocol = 1;
        internal const int Schema = 1;

        internal const int ArmStride = 3;
        internal const int BeatStride = 3;
        internal const int StateStride = 31;

        // Reason codes of node_guard_state_v1 (reason_code), declared into bits_v1 as node_guard_v1.reasons.
        internal const int ReasonNever = -1;       // no contract for that vessel
        internal const int ReasonArmed = 0;
        internal const int ReasonDv = 1;           // C1
        internal const int ReasonDeadline = 2;     // C2
        internal const int ReasonCone = 3;         // C3
        internal const int ReasonHeartbeat = 4;    // C4
        internal const int ReasonVessel = 5;       // C5
        internal const int ReasonLease = 6;        // C6
        internal const int ReasonDisarmed = 7;     // the client disarmed it (DisarmNodeGuardV1): no cut

        /// <summary>Reason of the arm reply: 0 armed, 1 refused (sequence not newer: the contract in place is unchanged).</summary>
        internal const int ArmAccepted = 0;
        internal const int ArmSequenceNotNewer = 1;

        // rcs_axes_mask: kRPC's Control.forward / right / up (ctrlState -Z, -X, Y).
        internal const int RcsForward = 1;
        internal const int RcsRight = 2;
        internal const int RcsUp = 4;
        internal const int RcsAll = RcsForward | RcsRight | RcsUp;

        /// <summary>frame: the body's non-rotating frame (kRPC CelestialBody.non_rotating_reference_frame), the only one.</summary>
        internal const int FrameBodyNonRotating = 0;

        internal const double UnitTolerance = 1e-3;
        internal const double ConeMinDeg = 0.0;      // exclusive
        internal const double ConeMaxDeg = 180.0;
        internal const int HeartbeatMin = 1;
        internal const int HeartbeatMax = 500;
        /// <summary>Game time between two measured states past which the step is not integrated (s).</summary>
        internal const double MaxStateGap = 1.0;

        internal static bool Finite (double x)
        {
            return !double.IsNaN (x) && !double.IsInfinity (x);
        }

        /// <summary>g(r) = -mu r / |r|^3; zero at r = 0.</summary>
        internal static void Gravity (double[] r, double mu, out double gx, out double gy, out double gz)
        {
            double n2 = r [0] * r [0] + r [1] * r [1] + r [2] * r [2];
            if (!(n2 > 0.0)) {
                gx = gy = gz = 0.0;
                return;
            }
            double k = -mu / (n2 * Math.Sqrt (n2));
            gx = k * r [0];
            gy = k * r [1];
            gz = k * r [2];
        }

        /// <summary>
        /// The argument rules of ArmNodeGuardV1, frame aside (UNSUPPORTED_MODE on the game side): null when every
        /// argument is valid, else the message of the ArgumentException.
        /// </summary>
        internal static string ValidateArm (double dvTarget, double dx, double dy, double dz, double coneDeg,
            double deadlineUt, int heartbeatTicks, int rcsAxesMask, int sequence)
        {
            if (!Finite (dvTarget) || dvTarget < 0.0)
                return "dv_target attendu fini et >= 0 (m/s)";
            if (!Finite (dx) || !Finite (dy) || !Finite (dz))
                return "direction non finie";
            double n = Math.Sqrt (dx * dx + dy * dy + dz * dz);
            if (Math.Abs (n - 1.0) > UnitTolerance)
                return "direction attendue unitaire a 1e-3 pres (norme " + n.ToString ("R",
                    System.Globalization.CultureInfo.InvariantCulture) + ")";
            if (!Finite (coneDeg) || coneDeg <= ConeMinDeg || coneDeg > ConeMaxDeg)
                return "cone_deg attendu dans ]0, 180]";
            if (double.IsNaN (deadlineUt))
                return "deadline_ut attendue (heure de jeu, s)";
            if (heartbeatTicks < HeartbeatMin || heartbeatTicks > HeartbeatMax)
                return "heartbeat_ticks attendu entre 1 et 500";
            if (rcsAxesMask < 0 || (rcsAxesMask & ~RcsAll) != 0)
                return "rcs_axes_mask attendu dans 0..7 (1 avant, 2 droite, 4 haut)";
            if (sequence <= 0)
                return "sequence attendue > 0";
            return null;
        }

        /// <summary>A new armed contract (the arguments already validated); the direction normalized.</summary>
        internal static NodeGuardContract NewContract (int sequence, uint vesselPid, double dvTarget,
            double dx, double dy, double dz, double coneDeg, double deadlineUt, int heartbeatTicks,
            int rcsAxesMask, long tick, double ut)
        {
            double n = Math.Sqrt (dx * dx + dy * dy + dz * dz);
            var c = new NodeGuardContract {
                Sequence = sequence,
                VesselPid = vesselPid,
                DvTarget = dvTarget,
                ConeDeg = coneDeg,
                DeadlineUt = deadlineUt,
                HeartbeatTicks = heartbeatTicks,
                RcsAxesMask = rcsAxesMask,
                TickArm = tick,
                UtArm = ut,
                Armed = true,
                LastBeatTick = tick,
                Reason = ReasonArmed
            };
            c.Direction [0] = dx / n;
            c.Direction [1] = dy / n;
            c.Direction [2] = dz / n;
            return c;
        }

        /// <summary>Angle (deg) between two vectors; NaN when one has no finite positive norm.</summary>
        internal static double AngleDeg (double ax, double ay, double az, double bx, double by, double bz)
        {
            double na = Math.Sqrt (ax * ax + ay * ay + az * az);
            double nb = Math.Sqrt (bx * bx + by * by + bz * bz);
            if (!(na > 0.0) || !(nb > 0.0) || !Finite (na) || !Finite (nb))
                return double.NaN;
            double c = (ax * bx + ay * by + az * bz) / (na * nb);
            if (c > 1.0)
                c = 1.0;
            else if (c < -1.0)
                c = -1.0;
            return Math.Acos (c) * 180.0 / Math.PI;
        }

        /// <summary>node_guard_arm_v1: [armed, tick_arm, reason].</summary>
        internal static List<double> ArmReply (bool armed, long tick, int reason)
        {
            return new List<double> (ArmStride) { armed ? 1.0 : 0.0, tick, reason };
        }

        /// <summary>node_guard_beat_v1: [ok, tick, dv_integrated] (NaN without a contract).</summary>
        internal static List<double> BeatReply (bool ok, long tick, NodeGuardContract c)
        {
            return new List<double> (BeatStride) { ok ? 1.0 : 0.0, tick, c == null ? double.NaN : c.DvIntegrated };
        }

        /// <summary>
        /// node_guard_state_v1 (StateStride values): the eight fields of the specification first, then the
        /// contract and the measurement. Without a contract: armed 0, reason -1, every other field NaN but the tick.
        /// </summary>
        internal static List<double> StateRow (NodeGuardContract c, long tickNow, int holdMask, long holdWrites)
        {
            var row = new List<double> (StateStride);
            if (c == null) {
                row.Add (0.0);
                for (int i = 1; i < StateStride; i++)
                    row.Add (double.NaN);
                row [3] = ReasonNever;
                row [10] = tickNow;
                row [24] = holdMask;
                row [25] = holdWrites;
                return row;
            }
            row.Add (c.Armed ? 1.0 : 0.0);                         // 0 armed
            row.Add (c.TickArm);                                    // 1 tick_arm
            row.Add (c.TickCut < 0 ? double.NaN : c.TickCut);       // 2 tick_cut
            row.Add (c.Reason);                                     // 3 reason_code
            row.Add (c.DvIntegrated);                               // 4 dv_integrated
            row.Add (c.DvTarget);                                   // 5 dv_target
            row.Add (c.UtCut);                                      // 6 ut_cut
            row.Add (c.MaxConeDeg);                                 // 7 max_cone_deg
            row.Add (c.Sequence);                                   // 8 sequence
            row.Add (c.VesselPid);                                  // 9 vessel_persistent_id
            row.Add (tickNow);                                      // 10 tick
            row.Add (c.LastBeatTick);                               // 11 last_heartbeat_tick
            row.Add (c.HeartbeatTicks);                             // 12 heartbeat_ticks
            row.Add (c.ConeDeg);                                    // 13 cone_deg
            row.Add (c.DeadlineUt);                                 // 14 deadline_ut
            row.Add (c.RcsAxesMask);                                // 15 rcs_axes_mask
            row.Add (c.AccelAlong);                                 // 16 accel_along
            row.Add (c.ConeNowDeg);                                 // 17 cone_now_deg
            row.Add (c.OutOfConeTicks);                             // 18 out_of_cone_ticks
            row.Add (c.DvAbs);                                      // 19 dv_abs
            row.Add (c.StepsIntegrated);                            // 20 steps_integrated
            row.Add (c.StaleSteps);                                 // 21 stale_steps
            row.Add (c.StateAge);                                   // 22 state_age
            row.Add (c.EnginesCut);                                 // 23 engines_cut
            row.Add (holdMask);                                     // 24 rcs_hold_mask
            row.Add (holdWrites);                                   // 25 hold_writes
            row.Add (c.MainThrottleZeroed ? 1.0 : 0.0);             // 26 main_throttle_zeroed
            row.Add (c.UtArm);                                      // 27 ut_arm
            row.Add (c.Direction [0]);                              // 28 direction_x
            row.Add (c.Direction [1]);                              // 29 direction_y
            row.Add (c.Direction [2]);                              // 30 direction_z
            return row;
        }

        /// <summary>The field names of node_guard_state_v1, in order (the layout and the tests).</summary>
        internal static readonly string[] StateFields = {
            "armed", "tick_arm", "tick_cut", "reason_code", "dv_integrated", "dv_target", "ut_cut", "max_cone_deg",
            "sequence", "vessel_persistent_id", "tick", "last_heartbeat_tick", "heartbeat_ticks", "cone_deg",
            "deadline_ut", "rcs_axes_mask", "accel_along", "cone_now_deg", "out_of_cone_ticks", "dv_abs",
            "steps_integrated", "stale_steps", "state_age", "engines_cut", "rcs_hold_mask", "hold_writes",
            "main_throttle_zeroed", "ut_arm", "direction_x", "direction_y", "direction_z"
        };
    }
}
