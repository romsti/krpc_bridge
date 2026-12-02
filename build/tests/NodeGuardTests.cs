// -----------------------------------------------------------------------------------
// tests of NodeGuardV1's pure contract (src/Plugins/Model/NodeGuard.cs). What they pin down:
//   * the argument rules of the arming (dv, unit direction to 1e-3, cone, heartbeat, mask, sequence);
//   * the measured delta-v of a vacuum burn on a Kerbin orbit, gravity removed: the integral equals the thrust's
//     delta-v, and the C1 cut lands at the nearest step edge (|delivered - target| <= a dt / 2);
//   * C2 at the first step past the deadline, C3 after MORE than heartbeat_ticks steps out of the cone with the
//     engines burning (engines off or back in the cone resets the count), C4 after MORE than heartbeat_ticks
//     steps without a heartbeat (a heartbeat of another sequence feeds nothing), C5 and C6 before any
//     integration, the order C1 C2 C3 C4 when several hold;
//   * a stale state (same game time) is not integrated, a gap or a body change re-baselines;
//   * a cut is final (the contract never re-arms), the wire rows have their declared strides.
// Writes nothing into the golden vectors.
// -----------------------------------------------------------------------------------

using System;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    public static class NodeGuardTests
    {
        static int checks;
        static int failures;

        const double MuKerbin = 3.5316e12;
        const double RKerbin = 600000.0;
        const double Dt = 0.02;

        public static int Run (out int checkCount)
        {
            checks = 0;
            failures = 0;
            TestValidation ();
            TestRows ();
            TestGravityAndAngle ();
            TestVacuumBurnCutsAtStepEdge ();
            TestZeroTargetCutsAtOnce ();
            TestDeadline ();
            TestCone ();
            TestHeartbeat ();
            TestVesselAndLeaseFirst ();
            TestOrderWhenSeveralHold ();
            TestStaleAndGap ();
            TestCutIsFinal ();
            checkCount = checks;
            Console.WriteLine ("node guard checks: " + checks + ", failures: " + failures);
            return failures;
        }

        static void Check (bool condition, string what)
        {
            checks++;
            if (!condition) {
                failures++;
                Console.Error.WriteLine ("FAIL (node guard): " + what);
            }
        }

        // ------------------------------------------------------------------ a small vacuum world

        /// <summary>A vessel on a circular orbit of Kerbin at 700 km, integrated as KSP does (semi-implicit Euler).</summary>
        sealed class World
        {
            internal readonly double[] R = { RKerbin + 100000.0, 0.0, 0.0 };
            internal readonly double[] V = new double[3];
            internal double Ut = 1000.0;
            internal double ThrustDv;          // delta-v given by the thrust (m/s, along the direction)

            internal World ()
            {
                V [1] = Math.Sqrt (MuKerbin / R [0]);
            }

            internal void Step (double[] accel)
            {
                double gx, gy, gz;
                NodeGuard.Gravity (R, MuKerbin, out gx, out gy, out gz);
                V [0] += (gx + accel [0]) * Dt;
                V [1] += (gy + accel [1]) * Dt;
                V [2] += (gz + accel [2]) * Dt;
                for (int i = 0; i < 3; i++)
                    R [i] += V [i] * Dt;
                Ut += Dt;
            }

            internal void Fill (NodeGuardSample s, long tick)
            {
                s.Tick = tick;
                s.Ut = Ut;
                s.NominalDt = Dt;
                s.VesselOk = true;
                s.LeaseOk = true;
                s.StateValid = true;
                s.StateUt = Ut;
                s.Mu = MuKerbin;
                for (int i = 0; i < 3; i++) {
                    s.V [i] = V [i];
                    s.R [i] = R [i];
                }
                s.EngineOn = false;
                s.ConeNowDeg = double.NaN;
            }
        }

        static double GravityAlong (double[] r, double[] dir)
        {
            double gx, gy, gz;
            NodeGuard.Gravity (r, MuKerbin, out gx, out gy, out gz);
            return gx * dir [0] + gy * dir [1] + gz * dir [2];
        }

        static NodeGuardContract Contract (double dv, double[] dir, double cone = 10.0, double deadline = 1e9,
            int hb = 25, int mask = 0, long tick = 0, double ut = 1000.0)
        {
            return NodeGuard.NewContract (1, 42u, dv, dir [0], dir [1], dir [2], cone, deadline, hb, mask, tick, ut);
        }

        // ------------------------------------------------------------------ tests

        static void TestValidation ()
        {
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 10, 2000, 25, 7, 1) == null, "valid arguments accepted");
            Check (NodeGuard.ValidateArm (0, 0, 1, 0, 10, 2000, 25, 0, 1) == null, "dv_target 0 accepted");
            Check (NodeGuard.ValidateArm (20, 0, 1.0009, 0, 10, 2000, 25, 0, 1) == null, "norm 1.0009 accepted (1e-3)");
            Check (NodeGuard.ValidateArm (20, 0, 1.0011, 0, 10, 2000, 25, 0, 1) != null, "norm 1.0011 refused");
            Check (NodeGuard.ValidateArm (-0.1, 0, 1, 0, 10, 2000, 25, 0, 1) != null, "negative dv refused");
            Check (NodeGuard.ValidateArm (double.NaN, 0, 1, 0, 10, 2000, 25, 0, 1) != null, "NaN dv refused");
            Check (NodeGuard.ValidateArm (20, double.NaN, 1, 0, 10, 2000, 25, 0, 1) != null, "NaN direction refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 0, 2000, 25, 0, 1) != null, "cone 0 refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 180, 2000, 25, 0, 1) == null, "cone 180 accepted");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 180.5, 2000, 25, 0, 1) != null, "cone 180.5 refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 10, double.NaN, 25, 0, 1) != null, "NaN deadline refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 10, 2000, 0, 0, 1) != null, "heartbeat 0 refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 10, 2000, 501, 0, 1) != null, "heartbeat 501 refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 10, 2000, 25, 8, 1) != null, "mask 8 refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 10, 2000, 25, -1, 1) != null, "mask -1 refused");
            Check (NodeGuard.ValidateArm (20, 0, 1, 0, 10, 2000, 25, 0, 0) != null, "sequence 0 refused");
            var c = NodeGuard.NewContract (3, 7u, 20, 0, 1.0009, 0, 10, 2000, 25, 5, 100, 1000);
            Check (c.Armed && c.Reason == NodeGuard.ReasonArmed && c.LastBeatTick == 100 && c.TickArm == 100,
                "a new contract is armed, its heartbeat at the arming tick");
            Check (Math.Abs (c.Direction [1] - 1.0) < 1e-15, "the direction is normalized");
            Check (NodeGuard.RcsForward == 1 && NodeGuard.RcsRight == 2 && NodeGuard.RcsUp == 4 && NodeGuard.RcsAll == 7,
                "rcs_axes_mask bits: 1 forward, 2 right, 4 up (mirrored by python/node_guard_v1.py)");
        }

        static void TestRows ()
        {
            Check (NodeGuard.StateFields.Length == NodeGuard.StateStride, "the state fields are StateStride");
            var none = NodeGuard.StateRow (null, 55, 0, 0);
            Check (none.Count == NodeGuard.StateStride && none [0] == 0.0 && none [3] == NodeGuard.ReasonNever &&
                none [10] == 55 && double.IsNaN (none [4]), "no contract: armed 0, reason -1, the tick, NaN");
            var c = Contract (20, new [] { 0.0, 1.0, 0.0 }, tick: 10);
            var row = NodeGuard.StateRow (c, 12, 5, 3);
            Check (row.Count == NodeGuard.StateStride, "state row of StateStride values");
            Check (row [0] == 1.0 && row [1] == 10 && double.IsNaN (row [2]) && row [3] == 0 && row [5] == 20 &&
                double.IsNaN (row [6]) && row [10] == 12 && row [24] == 5 && row [25] == 3,
                "state row: the specification's eight fields first, then the contract");
            Check (NodeGuard.ArmReply (true, 9, 0).Count == NodeGuard.ArmStride, "arm reply stride");
            Check (NodeGuard.BeatReply (false, 9, null).Count == NodeGuard.BeatStride &&
                double.IsNaN (NodeGuard.BeatReply (false, 9, null) [2]), "beat reply stride, NaN without a contract");
            Check (NodeGuard.StateFields [0] == "armed" && NodeGuard.StateFields [7] == "max_cone_deg",
                "the first eight names are the specification's");
        }

        static void TestGravityAndAngle ()
        {
            double gx, gy, gz;
            var r = new [] { 0.0, 700000.0, 0.0 };
            NodeGuard.Gravity (r, MuKerbin, out gx, out gy, out gz);
            Check (Math.Abs (gy + MuKerbin / (700000.0 * 700000.0)) < 1e-12 && gx == 0.0 && gz == 0.0,
                "g = -mu r / |r|^3");
            NodeGuard.Gravity (new [] { 0.0, 0.0, 0.0 }, MuKerbin, out gx, out gy, out gz);
            Check (gx == 0.0 && gy == 0.0 && gz == 0.0, "g at r = 0 is 0");
            Check (Math.Abs (NodeGuard.AngleDeg (1, 0, 0, 0, 1, 0) - 90.0) < 1e-12, "angle 90");
            Check (NodeGuard.AngleDeg (1, 0, 0, 2, 0, 0) == 0.0, "angle 0");
            Check (double.IsNaN (NodeGuard.AngleDeg (0, 0, 0, 1, 0, 0)), "angle of a zero vector: NaN");
        }

        /// <summary>A 20 m/s burn at 10 m/s^2 along the velocity: the cut is at the nearest step edge.</summary>
        static void TestVacuumBurnCutsAtStepEdge ()
        {
            foreach (double accel in new [] { 10.0, 2.0, 0.15 }) {
                var w = new World ();
                double vn = Math.Sqrt (w.V [0] * w.V [0] + w.V [1] * w.V [1] + w.V [2] * w.V [2]);
                var dir = new [] { w.V [0] / vn, w.V [1] / vn, w.V [2] / vn };
                double target = accel < 1.0 ? 0.5 : 20.0;
                var c = Contract (target, dir);
                var s = new NodeGuardSample ();
                w.Fill (s, 0);
                c.Integrate (s);       // the baseline at the arming
                double g0 = GravityAlong (w.R, dir);
                var thrust = new [] { accel * dir [0], accel * dir [1], accel * dir [2] };
                bool burning = true;
                int reason = 0;
                long tick = 0;
                double maxStepError = 0.0;
                while (tick < 100000) {
                    tick++;
                    double before = c.DvIntegrated;
                    w.Step (burning ? thrust : new [] { 0.0, 0.0, 0.0 });
                    if (burning)
                        w.ThrustDv += accel * Dt;
                    w.Fill (s, tick);
                    s.EngineOn = burning;
                    s.ConeNowDeg = burning ? 0.0 : double.NaN;
                    c.LastBeatTick = tick;       // the client is alive
                    reason = c.Step (s);
                    if (burning)
                        maxStepError = Math.Max (maxStepError, Math.Abs ((c.DvIntegrated - before) - accel * Dt));
                    if (reason != 0) {
                        // The cut is written at this step: the engines give nothing from the next one.
                        burning = false;
                        break;
                    }
                }
                Check (reason == NodeGuard.ReasonDv, "a = " + accel + ": cut on C1 (" + reason + ")");
                // Exactly: sum over the steps of (g(r_n) - g(r_n+1)) . dir dt / 2 = (g(r_0) - g(r_N)) . dir dt / 2.
                double telescoped = (g0 - GravityAlong (w.R, dir)) * Dt / 2;
                // The world takes g at the start of the step, the guard the mean of both ends: the difference is
                // (g(r_n) - g(r_n+1)) dt / 2 per step (5e-6 m/s at 700 km) and TELESCOPES over the burn.
                Check (maxStepError < 1e-5, "a = " + accel + ": the step's delta-v is the thrust's, gravity removed (" +
                    maxStepError.ToString ("E2") + ")");
                Check (Math.Abs (c.DvIntegrated - w.ThrustDv - telescoped) < 1e-8, "a = " + accel +
                    ": integral = thrust delta-v + the telescoped gravity term (" +
                    (c.DvIntegrated - w.ThrustDv - telescoped).ToString ("E2") + ")");
                Check (Math.Abs (c.DvIntegrated - w.ThrustDv) < 5e-3, "a = " + accel + ": integral = thrust delta-v (" +
                    (c.DvIntegrated - w.ThrustDv).ToString ("E2") + ")");
                Check (Math.Abs (w.ThrustDv - target) <= accel * Dt / 2 + Math.Abs (telescoped) + 1e-8, "a = " + accel +
                    ": delivered within a dt / 2 of the target (" + (w.ThrustDv - target).ToString ("F5") + ")");
                Check (c.StepsIntegrated == tick && c.StaleSteps == 0, "a = " + accel + ": every step integrated");
                Check (c.DvAbs >= c.DvIntegrated - 1e-9 && c.DvAbs - c.DvIntegrated < 1e-4, "a = " + accel +
                    ": |dv| sum equals the along sum (" + (c.DvAbs - c.DvIntegrated).ToString ("E2") + ")");
            }
        }

        static void TestZeroTargetCutsAtOnce ()
        {
            var w = new World ();
            var c = Contract (0.0, new [] { 0.0, 1.0, 0.0 });
            var s = new NodeGuardSample ();
            w.Fill (s, 0);
            c.Integrate (s);
            w.Step (new [] { 0.0, 0.0, 0.0 });
            w.Fill (s, 1);
            Check (c.Step (s) == NodeGuard.ReasonDv, "dv_target 0: C1 at the first step");
        }

        static void TestDeadline ()
        {
            var w = new World ();
            var c = Contract (1e6, new [] { 0.0, 1.0, 0.0 }, deadline: w.Ut + 10 * Dt + 1e-9);
            var s = new NodeGuardSample ();
            int cutAt = -1;
            for (int t = 1; t < 100; t++) {
                w.Step (new [] { 0.0, 0.0, 0.0 });
                w.Fill (s, t);
                c.LastBeatTick = t;
                int reason = c.Step (s);
                if (reason != 0) {
                    Check (reason == NodeGuard.ReasonDeadline, "C2 names the cut");
                    cutAt = t;
                    break;
                }
            }
            Check (cutAt == 11, "C2 at the first step past the deadline (" + cutAt + ")");
        }

        static NodeGuardSample Quiet (long tick, double ut)
        {
            var s = new NodeGuardSample ();
            s.Tick = tick;
            s.Ut = ut;
            s.NominalDt = Dt;
            s.VesselOk = true;
            s.LeaseOk = true;
            s.StateValid = false;
            s.ConeNowDeg = double.NaN;
            return s;
        }

        static void TestCone ()
        {
            int hb = 5;
            var c = Contract (1e6, new [] { 0.0, 1.0, 0.0 }, cone: 10.0, hb: hb);
            // Out of the cone hb steps, back in (reset), engines off out of the cone (not counted), then out.
            int t = 0;
            for (int i = 0; i < hb; i++) {
                var s = Quiet (++t, 1000 + t * Dt);
                s.EngineOn = true;
                s.ConeNowDeg = 12.0 + i;
                c.LastBeatTick = t;
                Check (c.Step (s) == 0, "out of the cone " + (i + 1) + " steps: no cut yet");
            }
            {
                var s = Quiet (++t, 1000 + t * Dt);
                s.EngineOn = true;
                s.ConeNowDeg = 3.0;
                c.LastBeatTick = t;
                Check (c.Step (s) == 0 && c.OutOfConeTicks == 0, "back in the cone: the count resets");
            }
            for (int i = 0; i < 3 * hb; i++) {
                var s = Quiet (++t, 1000 + t * Dt);
                s.EngineOn = false;
                c.LastBeatTick = t;
                Check (c.Step (s) == 0, "engines off: no cone test");
            }
            int cutAfter = 0;
            for (int i = 0; i < 3 * hb; i++) {
                var s = Quiet (++t, 1000 + t * Dt);
                s.EngineOn = true;
                s.ConeNowDeg = 30.0;
                c.LastBeatTick = t;
                int reason = c.Step (s);
                if (reason != 0) {
                    Check (reason == NodeGuard.ReasonCone, "C3 names the cut");
                    cutAfter = i + 1;
                    break;
                }
            }
            Check (cutAfter == hb + 1, "C3 after MORE than heartbeat_ticks steps out of the cone (" + cutAfter + ")");
            Check (c.MaxConeDeg == 30.0, "max_cone_deg is the largest angle seen with the engines burning");
        }

        static void TestHeartbeat ()
        {
            int hb = 25;
            var c = Contract (1e6, new [] { 0.0, 1.0, 0.0 }, hb: hb, tick: 100);
            Check (!c.Beat (2, 101), "a heartbeat of another sequence feeds nothing");
            int cutAt = -1;
            for (long t = 101; t < 200; t++) {
                if (t == 110)
                    Check (c.Beat (1, t), "a heartbeat of the contract's sequence");
                int reason = c.Step (Quiet (t, 1000 + t * Dt));
                if (reason != 0) {
                    Check (reason == NodeGuard.ReasonHeartbeat, "C4 names the cut");
                    c.MarkCut (reason, t, 1000 + t * Dt);
                    cutAt = (int)t;
                    break;
                }
            }
            Check (cutAt == 110 + hb + 1, "C4 after MORE than heartbeat_ticks steps without a beat (" + cutAt + ")");
            Check (!c.Beat (1, 140), "no heartbeat feeds a cut contract");
        }

        static void TestVesselAndLeaseFirst ()
        {
            var w = new World ();
            var c = Contract (0.0, new [] { 0.0, 1.0, 0.0 });     // C1 would hold at once
            var s = new NodeGuardSample ();
            w.Fill (s, 1);
            s.VesselOk = false;
            s.LeaseOk = false;
            Check (c.Step (s) == NodeGuard.ReasonVessel, "C5 first, before C6 and C1");
            Check (c.StepsIntegrated == 0 && !c.HaveBaseline, "no integration on C5");
            var d = Contract (0.0, new [] { 0.0, 1.0, 0.0 });
            w.Fill (s, 1);
            s.LeaseOk = false;
            Check (d.Step (s) == NodeGuard.ReasonLease, "C6 before C1");
            Check (!d.HaveBaseline, "no integration on C6");
        }

        static void TestOrderWhenSeveralHold ()
        {
            var c = Contract (0.0, new [] { 0.0, 1.0, 0.0 }, deadline: 0.0, hb: 1, tick: 0);
            var s = Quiet (10, 1000);
            s.EngineOn = true;
            s.ConeNowDeg = 90.0;
            c.OutOfConeTicks = 5;
            Check (c.Step (s) == NodeGuard.ReasonDv, "C1 named first when C1 to C4 hold");
            var d = Contract (1e6, new [] { 0.0, 1.0, 0.0 }, deadline: 0.0, hb: 1, tick: 0);
            Check (d.Step (Quiet (10, 1000)) == NodeGuard.ReasonDeadline, "then C2");
            var e = Contract (1e6, new [] { 0.0, 1.0, 0.0 }, hb: 1, tick: 0);
            e.OutOfConeTicks = 1;
            var se = Quiet (10, 1000);
            se.EngineOn = true;
            se.ConeNowDeg = 90.0;
            Check (e.Step (se) == NodeGuard.ReasonCone, "then C3, before C4");
        }

        static void TestStaleAndGap ()
        {
            var w = new World ();
            var c = Contract (1e6, new [] { 0.0, 1.0, 0.0 });
            var s = new NodeGuardSample ();
            w.Fill (s, 0);
            c.Integrate (s);
            w.Fill (s, 1);             // the same state again (the orbit not tracked since)
            c.LastBeatTick = 1;
            c.Step (s);
            Check (c.StepsIntegrated == 0 && c.StaleSteps == 1, "a state of the same game time is not integrated");
            w.Step (new [] { 0.0, 1.0, 0.0 });
            w.Fill (s, 2);
            c.LastBeatTick = 2;
            c.Step (s);
            Check (c.StepsIntegrated == 1 && Math.Abs (c.DvIntegrated - Dt) < 1e-4, "the next new state is");
            for (int i = 0; i < 60; i++)
                w.Step (new [] { 0.0, 1.0, 0.0 });    // 1.2 s unseen: a pause of the physics
            w.Fill (s, 3);
            c.LastBeatTick = 3;
            c.Step (s);
            Check (c.StepsIntegrated == 1 && Math.Abs (c.DvIntegrated - Dt) < 1e-4, "a gap of more than 1 s re-baselines");
            w.Step (new [] { 0.0, 0.0, 0.0 });
            w.Fill (s, 4);
            s.Mu = MuKerbin / 2;
            c.LastBeatTick = 4;
            c.Step (s);
            Check (c.StepsIntegrated == 1, "a body change (mu) re-baselines");
            s.StateValid = false;
            c.Step (s);
            Check (c.StaleSteps == 2, "an unreadable state counts as stale");
        }

        static void TestCutIsFinal ()
        {
            var c = Contract (0.0, new [] { 0.0, 1.0, 0.0 });
            int reason = c.Step (Quiet (1, 1000));
            c.MarkCut (reason, 1, 1000.02);
            Check (!c.Armed && c.Reason == NodeGuard.ReasonDv && c.TickCut == 1 && c.UtCut == 1000.02,
                "MarkCut disarms with its tick, time and reason");
            Check (c.Step (Quiet (2, 1000.04)) == 0, "a cut contract never cuts again");
            var row = NodeGuard.StateRow (c, 3, 0, 0);
            Check (row [0] == 0.0 && row [2] == 1 && row [3] == NodeGuard.ReasonDv && row [6] == 1000.02,
                "the state publishes the cut");
        }
    }
}
