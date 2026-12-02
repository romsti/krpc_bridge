// PlacementV1 (the Ship's re-entry bench): the pure part, Model/Placement.cs. The decision (born closed, one at a time),
// the settling, the inputs, the local frame by finite differences, the surface velocity, the frame's rotation term, the
// apsides, Kepler on the ellipse, the dynamic pressure. Kerbin's numbers (KSP 1.12.5 stock): mu 3.5316e12 m^3/s^2, radius
// 600 km, sidereal day 21 549.425 s, SOI 84 159 286 m; circular at 75 km: 2 287.4 m/s.
// Writes nothing into the golden vectors.
// another body: the decision with a named body (the older decision code for code when the body does not change),
// the body found by name among the game's, the arrival above the atmosphere, and the trial's low orbit of the Mun
// (KSP 1.12.5 stock, an oracle of this test only: mu 6.5138398e10 m^3/s^2, radius 200 km, SOI 2 429 559 m).

using System;
using System.Collections.Generic;

using KRPC.Bridge.Model;

namespace KRPC.Bridge.Model.Tests
{
    internal static class PlacementTests
    {
        static int checks;
        static int failures;

        const double Mu = 3.5316e12;
        const double R = 600000.0;
        const double Soi = 84159286.0;
        const double Day = 21549.425;

        static void Check (bool condition, string what)
        {
            checks++;
            if (!condition) {
                failures++;
                Console.WriteLine ("FAIL (placement): " + what);
            }
        }

        internal static int Run (out int checkCount)
        {
            Constants ();
            Decision ();
            Settling ();
            Inputs ();
            Frame ();
            Velocity ();
            Apsides ();
            Ellipse ();
            Pressure ();
            Bench ();
            BodyDecision ();
            BodyNames ();
            BodyBench ();
            checkCount = checks;
            return failures;
        }

        static void Constants ()
        {
            Check (Placement.Protocol == 1 && Placement.Schema == 1 && Placement.HeaderStride == 28, "protocol 1, schema 1, 28");
            Check (Placement.ModeExecute == 1 && Placement.ModeRefuseDense == 2 && Placement.ModeMask == 3, "mode bits 1, 2");
            int[] codes = { Placement.CodeOk, Placement.CodeNotFlight, Placement.CodeNotActive, Placement.CodeInvalid,
                Placement.CodeWarp, Placement.CodeSettling, Placement.CodeBelowTerrain, Placement.CodeDenseNow,
                Placement.CodeDenseTarget, Placement.CodeBadMaxQ, Placement.CodeOutsideSoi, Placement.CodeFailed,
                Placement.CodeBadMode, Placement.CodeEaseIn };
            bool distinct = true;
            for (int i = 0; i < codes.Length; i++)
                for (int j = i + 1; j < codes.Length; j++)
                    distinct &= codes [i] != codes [j];
            Check (distinct && codes [0] == 0, "codes distinct, 0 accepted");
            // the bit and the codes of a named body, apart from the older ones.
            Check (Placement.ModeChangeBody == 4 && Placement.ModeMaskBody == 7, "mode bit 4, mask 7 with a body");
            int[] added = { Placement.CodeUnknownBody, Placement.CodeBodyClosed, Placement.CodeInAtmosphere };
            bool apart = added [0] == 14 && added [1] == 15 && added [2] == 16;
            foreach (int a in added)
                foreach (int c in codes)
                    apart &= a != c;
            Check (apart, "codes 14, 15, 16, none of the older ones");
        }

        static int D (int mode, bool explicitId = true, bool valid = true, bool warp = false, bool easing = false,
            bool settling = false, double clearance = 75000.0, bool elliptic = true, double qNow = 0.0,
            double qTarget = 80.0, double maxQ = 500.0, bool ready = true, bool active = true)
        {
            return Placement.Decide (mode, ready, active, explicitId, valid, warp, easing, settling, clearance, elliptic,
                qNow, qTarget, maxQ);
        }

        static void Decision ()
        {
            Check (D (0) == Placement.CodeOk && D (1) == Placement.CodeOk && D (3) == Placement.CodeOk, "all clear");
            Check (D (4) == Placement.CodeBadMode && D (1 | 8) == Placement.CodeBadMode, "unknown bits refused first");
            Check (D (1, ready: false) == Placement.CodeNotFlight, "not flight");
            Check (D (1, active: false) == Placement.CodeNotActive, "not the active vessel");
            Check (D (1, explicitId: false) == Placement.CodeNotActive, "execute without an explicit id: refused");
            Check (D (0, explicitId: false) == Placement.CodeOk, "a dry run may name no vessel");
            Check (D (1, valid: false) == Placement.CodeInvalid, "invalid inputs");
            Check (D (1, warp: true) == Placement.CodeWarp, "warp");
            Check (D (1, easing: true) == Placement.CodeEaseIn, "easing in");
            Check (D (1, settling: true) == Placement.CodeSettling, "one at a time: the last placement settles");
            Check (D (1, clearance: 999.0) == Placement.CodeBelowTerrain && D (1, clearance: double.NaN) ==
                Placement.CodeBelowTerrain && D (1, clearance: 1000.0) == Placement.CodeOk, "1000 m above the terrain");
            Check (D (1, elliptic: false) == Placement.CodeOutsideSoi, "not elliptic inside the SOI");
            // Dense flow: only with bit 2.
            Check (D (1, qNow: 2e4, qTarget: 3e4) == Placement.CodeOk, "without bit 2 q is not judged");
            Check (D (3, maxQ: 0.0) == Placement.CodeBadMaxQ && D (3, maxQ: double.NaN) == Placement.CodeBadMaxQ &&
                D (3, maxQ: double.PositiveInfinity) == Placement.CodeBadMaxQ, "bit 2 needs a finite max q > 0");
            Check (D (3, qNow: 600.0) == Placement.CodeDenseNow, "dense now");
            Check (D (3, qTarget: 600.0) == Placement.CodeDenseTarget, "dense at the target");
            Check (D (3, qTarget: double.NaN) == Placement.CodeDenseTarget, "q at the target unknown: refused under bit 2");
            Check (D (3, qNow: 500.0, qTarget: 500.0) == Placement.CodeOk, "q equal to max q passes");
        }

        static void Settling ()
        {
            Check (!Placement.Settling (0, double.NaN, 100.0, true), "never placed: never settling, packed or not");
            Check (Placement.Settling (1, 100.0, 100.0, false) && Placement.Settling (1, 100.0, 102.9, false),
                "settles 3 s");
            Check (!Placement.Settling (1, 100.0, 103.0, false), "settled after 3 s");
            Check (Placement.Settling (1, 100.0, 500.0, true), "settling while packed");
            Check (!Placement.Settling (1, 100.0, 50.0, false), "a UT before the last placement (revert): not settling");
        }

        static void Inputs ()
        {
            Check (Placement.SurfaceInputsValid (-0.1, -74.5, 75000.0, 2200.0, -2.0, 90.0), "the bench's state");
            Check (!Placement.SurfaceInputsValid (89.5, 0.0, 75000.0, 2200.0, 0.0, 90.0), "|lat| > 89");
            Check (!Placement.SurfaceInputsValid (0.0, 0.0, 0.0, 2200.0, 0.0, 90.0), "altitude 0");
            Check (!Placement.SurfaceInputsValid (0.0, 0.0, 75000.0, -1.0, 0.0, 90.0), "negative speed");
            Check (!Placement.SurfaceInputsValid (0.0, 0.0, 75000.0, 1.0, 91.0, 90.0), "|gamma| > 90");
            Check (!Placement.SurfaceInputsValid (0.0, double.NaN, 75000.0, 1.0, 0.0, 90.0), "NaN");
            Check (Placement.OrbitInputsValid (675000.0, 0.01, 0.0, 0.0, 0.0, 1.0), "an ellipse");
            Check (!Placement.OrbitInputsValid (675000.0, 1.0, 0.0, 0.0, 0.0, 1.0) &&
                !Placement.OrbitInputsValid (-675000.0, 0.1, 0.0, 0.0, 0.0, 1.0) &&
                !Placement.OrbitInputsValid (675000.0, 0.1, 181.0, 0.0, 0.0, 1.0) &&
                !Placement.OrbitInputsValid (675000.0, 0.1, 0.0, double.PositiveInfinity, 0.0, 1.0),
                "e >= 1, sma <= 0, inclination > 180, infinite: refused");
        }

        // A sphere in a y-up world (Unity's: x and z equatorial, y the pole), longitude toward +z.
        static double[] P (double latDeg, double lonDeg, double alt)
        {
            double la = latDeg * Math.PI / 180.0, lo = lonDeg * Math.PI / 180.0, r = R + alt;
            return new[] { r * Math.Cos (la) * Math.Cos (lo), r * Math.Sin (la), r * Math.Cos (la) * Math.Sin (lo) };
        }

        static double[] Sub (double[] a, double[] b)
        {
            return new[] { a [0] - b [0], a [1] - b [1], a [2] - b [2] };
        }

        static void FrameAt (double lat, double lon, double alt, double[] up, double[] north, double[] east, out bool ok)
        {
            var p = P (lat, lon, alt);
            for (int i = 0; i < 3; i++)
                up [i] = p [i];
            var dLat = Sub (P (lat + Placement.FrameStepDeg, lon, alt), p);
            var dLon = Sub (P (lat, lon + Placement.FrameStepDeg, alt), p);
            ok = Placement.LocalFrame (up, dLat, dLon, north, east);
        }

        static void Frame ()
        {
            double[] up = new double[3], north = new double[3], east = new double[3];
            bool ok;
            FrameAt (30.0, 40.0, 75000.0, up, north, east, out ok);
            Check (ok, "frame built");
            Check (Math.Abs (Placement.Norm (up) - 1.0) < 1e-12 && Math.Abs (Placement.Norm (north) - 1.0) < 1e-12 &&
                Math.Abs (Placement.Norm (east) - 1.0) < 1e-12, "unit vectors");
            Check (Math.Abs (Placement.Dot (up, north)) < 1e-12 && Math.Abs (Placement.Dot (up, east)) < 1e-12 &&
                Math.Abs (Placement.Dot (north, east)) < 1e-12, "orthogonal");
            // North: toward the pole (+y) and exactly the analytic one.
            double la = 30.0 * Math.PI / 180.0, lo = 40.0 * Math.PI / 180.0;
            double[] nA = { -Math.Sin (la) * Math.Cos (lo), Math.Cos (la), -Math.Sin (la) * Math.Sin (lo) };
            double[] eA = { -Math.Sin (lo), 0.0, Math.Cos (lo) };
            Check (Placement.Dot (north, nA) > 1.0 - 1e-9 && Placement.Dot (east, eA) > 1.0 - 1e-9,
                "north and east are the analytic ones (by differences, whatever the handedness)");
            FrameAt (89.0, 10.0, 75000.0, up, north, east, out ok);
            Check (ok, "built up to 89 deg");
            Check (!Placement.LocalFrame (new double[3], new[] { 1.0, 0, 0 }, new[] { 0, 0, 1.0 }, north, east),
                "no up: refused");
            Check (!Placement.LocalFrame (new[] { 0, 1.0, 0 }, new[] { 0, 1.0, 0 }, new[] { 0, 0, 1.0 }, north, east),
                "dLat along up: refused");
        }

        static void Velocity ()
        {
            double[] up = new double[3], north = new double[3], east = new double[3], v = new double[3];
            bool ok;
            FrameAt (0.0, 0.0, 75000.0, up, north, east, out ok);
            Placement.SurfaceVelocity (north, east, up, 2200.0, 0.0, 90.0, v);
            Check (Math.Abs (Placement.Dot (v, east) - 2200.0) < 1e-9 && Math.Abs (Placement.Dot (v, up)) < 1e-9,
                "heading 90, gamma 0: east");
            Placement.SurfaceVelocity (north, east, up, 100.0, 90.0, 37.0, v);
            Check (Math.Abs (Placement.Dot (v, up) - 100.0) < 1e-9, "gamma 90: straight up");
            Placement.SurfaceVelocity (north, east, up, 100.0, -30.0, 0.0, v);
            Check (Math.Abs (Placement.Dot (v, north) - 100.0 * Math.Cos (Math.PI / 6)) < 1e-9 &&
                Math.Abs (Placement.Dot (v, up) + 50.0) < 1e-9, "gamma -30, heading 0: north and down");
            // The frame's rotation: at the equator, an eastward surface speed gains omega x r.
            double omega = 2.0 * Math.PI / Day;
            double[] pos = { R + 75000.0, 0.0, 0.0 }, vs = { 0.0, 0.0, 0.0 }, vi = new double[3];
            double[] w = { 0.0, 0.0, -omega };      // a zUp angular velocity along -z: Cross(w, -pos) along +y
            Placement.InertialVelocity (pos, vs, w, vi);
            Check (Math.Abs (Placement.Norm (vi) - omega * (R + 75000.0)) < 1e-6, "|omega x r| added (Kerbin: 196.8 m/s at 75 km)");
            double[] expected = new double[3];
            Placement.Cross (w, new[] { -pos [0], -pos [1], -pos [2] }, expected);
            Check (Math.Abs (vi [0] - expected [0]) + Math.Abs (vi [1] - expected [1]) + Math.Abs (vi [2] - expected [2]) < 1e-9,
                "exactly Orbit.GetRotFrameVelAtPos's term");
            double[] a = { 1.0, 2.0, 3.0 }, b = new double[3];
            Placement.Xzy (a, b);
            Check (b [0] == 1.0 && b [1] == 3.0 && b [2] == 2.0, "xzy");
        }

        static void Apsides ()
        {
            double r0 = R + 75000.0, vc = Math.Sqrt (Mu / r0);
            Check (Math.Abs (vc - 2287.4) < 0.1, "circular at 75 km: 2 287.4 m/s");
            double sma, ecc, rPe, rAp;
            Placement.Apsides (new[] { r0, 0.0, 0.0 }, new[] { 0.0, vc, 0.0 }, Mu, out sma, out ecc, out rPe, out rAp);
            Check (ecc < 1e-9 && Math.Abs (sma - r0) < 1e-3 && Math.Abs (rPe - r0) < 1e-3 && Math.Abs (rAp - r0) < 1e-3,
                "circular: e 0, rPe = rAp = r");
            // The bench: 75 km, 2 200 m/s inertial, 2 deg down: periapsis below the ground, apoapsis near 75 km.
            double g = -2.0 * Math.PI / 180.0;
            double[] v = { 2200.0 * Math.Sin (g), 2200.0 * Math.Cos (g), 0.0 };
            Placement.Apsides (new[] { r0, 0.0, 0.0 }, v, Mu, out sma, out ecc, out rPe, out rAp);
            Check (rPe < R && rAp > r0 - 1.0 && rAp < r0 + 5000.0 && ecc < 1.0, "suborbital: Pe below the ground, Ap ~75 km");
            // Escape: e >= 1, rAp infinite.
            Placement.Apsides (new[] { r0, 0.0, 0.0 }, new[] { 0.0, 1.5 * vc * Math.Sqrt (2.0), 0.0 }, Mu, out sma, out ecc,
                out rPe, out rAp);
            Check (ecc > 1.0 && double.IsPositiveInfinity (rAp), "hyperbolic: no apoapsis");
            // Rotation invariance (the xzy swap does not move the apsides).
            double[] r1 = { 3e5, 5e5, 2e5 }, v1 = { -1500.0, 800.0, 1200.0 }, r2 = new double[3], v2 = new double[3];
            Placement.Xzy (r1, r2);
            Placement.Xzy (v1, v2);
            double s1, e1, p1, a1, s2, e2, p2, a2;
            Placement.Apsides (r1, v1, Mu, out s1, out e1, out p1, out a1);
            Placement.Apsides (r2, v2, Mu, out s2, out e2, out p2, out a2);
            Check (Math.Abs (s1 - s2) < 1e-6 && Math.Abs (e1 - e2) < 1e-12 && Math.Abs (p1 - p2) < 1e-6, "xzy-invariant");
            Check (Soi > 1e7, "Kerbin's SOI");
        }

        static void Ellipse ()
        {
            double a = 700000.0, e = 0.1, r, v;
            Placement.EllipseState (a, e, 0.0, Mu, out r, out v);
            Check (Math.Abs (r - a * (1 - e)) < 1e-6, "M 0: periapsis");
            Check (Math.Abs (v - Math.Sqrt (Mu * (2.0 / r - 1.0 / a))) < 1e-9, "vis-viva");
            Placement.EllipseState (a, e, Math.PI, Mu, out r, out v);
            Check (Math.Abs (r - a * (1 + e)) < 1e-6, "M pi: apoapsis");
            Placement.EllipseState (a, 0.95, 0.3, Mu, out r, out v);
            Check (r > a * 0.05 - 1e-6 && r < a * 1.95 + 1e-6, "e 0.95 converges inside the ellipse");
            double r2, v2;
            Placement.EllipseState (a, e, -0.5 + 4.0 * Math.PI, Mu, out r, out v2);
            Placement.EllipseState (a, e, -0.5, Mu, out r2, out v);
            Check (Math.Abs (r - r2) < 1e-6, "M modulo 2 pi, negative too");
        }

        static void Pressure ()
        {
            Check (Math.Abs (Placement.DynamicPressure (1.225, 100.0) - 6125.0) < 1e-9, "0.5 rho v^2");
            Check (Placement.DynamicPressure (0.0, 2200.0) == 0.0 && Placement.DynamicPressure (double.NaN, 2200.0) == 0.0,
                "no air: 0");
        }

        // ------------------------------------------------------------------ another body

        static int B (int mode, bool known = true, bool changes = true, bool above = true, bool explicitId = true,
            bool valid = true, bool warp = false, bool easing = false, bool settling = false, double clearance = 12000.0,
            bool elliptic = true, double qNow = 0.0, double qTarget = 0.0, double maxQ = 500.0, bool ready = true,
            bool active = true)
        {
            return Placement.DecideBody (mode, ready, active, explicitId, known, changes, valid, warp, easing, settling,
                clearance, above, elliptic, qNow, qTarget, maxQ);
        }

        static void BodyDecision ()
        {
            // The vessel's own body, named: the older decision, code for code, over every combination; bit 4 changes
            // nothing there, and the atmosphere is not judged.
            bool[] tf = { false, true };
            double[] clearances = { double.NaN, 999.0, 1000.0, 75000.0 };
            double[] qs = { 0.0, 500.0, 600.0, double.NaN };
            double[] maxQs = { 0.0, 500.0, double.NaN, double.PositiveInfinity };
            int compared = 0, different = 0;
            for (int mode = 0; mode < 16; mode++)
                foreach (bool ready in tf)
                    foreach (bool active in tf)
                        foreach (bool explicitId in tf)
                            foreach (bool valid in tf)
                                foreach (bool warp in tf)
                                    foreach (bool easing in tf)
                                        foreach (bool settling in tf)
                                            foreach (double clearance in clearances)
                                                foreach (bool elliptic in tf)
                                                    foreach (double qNow in qs)
                                                        foreach (double qTarget in qs)
                                                            foreach (double maxQ in maxQs)
                                                                foreach (bool above in tf) {
                                                                    int old = Placement.Decide (mode & ~4, ready, active,
                                                                        explicitId, valid, warp, easing, settling,
                                                                        clearance, elliptic, qNow, qTarget, maxQ);
                                                                    int now = Placement.DecideBody (mode, ready, active,
                                                                        explicitId, true, false, valid, warp, easing,
                                                                        settling, clearance, above, elliptic, qNow,
                                                                        qTarget, maxQ);
                                                                    compared++;
                                                                    if (old != now)
                                                                        different++;
                                                                }
            Check (different == 0 && compared > 100000, "the vessel's own body named = the older decision (" +
                compared + " cases, " + different + " different)");
            Check (D (4) == Placement.CodeBadMode && D (5) == Placement.CodeBadMode,
                "the older procedures still refuse bit 4");

            // Another body.
            Check (B (4) == Placement.CodeOk && B (5) == Placement.CodeOk && B (7) == Placement.CodeOk,
                "another body with bit 4: accepted, dry run or executed");
            Check (B (0) == Placement.CodeBodyClosed && B (1) == Placement.CodeBodyClosed && B (3) ==
                Placement.CodeBodyClosed, "another body without bit 4: closed, dry run or not");
            Check (B (8) == Placement.CodeBadMode && B (4 | 16) == Placement.CodeBadMode, "unknown bits");
            Check (B (5, known: false) == Placement.CodeUnknownBody && B (0, known: false) == Placement.CodeUnknownBody &&
                B (0, known: false, changes: false) == Placement.CodeUnknownBody, "unknown body");
            Check (B (5, above: false) == Placement.CodeInAtmosphere, "a change of body into an atmosphere");
            Check (B (5, above: false, changes: false) == Placement.CodeOk, "the same body: the atmosphere is not judged");
            // The order: scene and vessel before the body, the body before the inputs, the terrain before the
            // atmosphere, the atmosphere before the orbit and the dense flow.
            Check (B (5, known: false, ready: false) == Placement.CodeNotFlight && B (5, known: false, active: false) ==
                Placement.CodeNotActive && B (5, known: false, explicitId: false) == Placement.CodeNotActive,
                "scene and vessel first");
            Check (B (1, known: false) == Placement.CodeUnknownBody && B (1, valid: false) == Placement.CodeBodyClosed &&
                B (5, valid: false) == Placement.CodeInvalid, "unknown, then closed, then the inputs");
            Check (B (5, warp: true) == Placement.CodeWarp && B (5, easing: true) == Placement.CodeEaseIn &&
                B (5, settling: true) == Placement.CodeSettling, "warp, easing in, settling as before");
            Check (B (5, clearance: 999.0, above: false) == Placement.CodeBelowTerrain &&
                B (5, clearance: double.NaN) == Placement.CodeBelowTerrain, "the terrain of the named body");
            Check (B (5, above: false, elliptic: false) == Placement.CodeInAtmosphere &&
                B (5, elliptic: false) == Placement.CodeOutsideSoi, "the atmosphere, then the SOI");
            Check (B (7, qNow: 600.0) == Placement.CodeDenseNow && B (7, qTarget: 600.0) == Placement.CodeDenseTarget &&
                B (7, maxQ: 0.0) == Placement.CodeBadMaxQ, "bit 2 as before");

            Check (Placement.AboveAtmosphere (false, 0.0, 12000.0) && Placement.AboveAtmosphere (false, double.NaN, 1.0),
                "no atmosphere: any altitude is above");
            Check (!Placement.AboveAtmosphere (false, 0.0, double.NaN), "an altitude NaN is not above");
            Check (Placement.AboveAtmosphere (true, 70000.0, 70000.0) && Placement.AboveAtmosphere (true, 70000.0, 75000.0),
                "at or above the depth");
            Check (!Placement.AboveAtmosphere (true, 70000.0, 69999.0) && !Placement.AboveAtmosphere (true, double.NaN,
                1e9) && !Placement.AboveAtmosphere (true, double.PositiveInfinity, 1e9) &&
                !Placement.AboveAtmosphere (true, 70000.0, double.NaN), "inside, or a depth unknown: not above");
        }

        static void BodyNames ()
        {
            // Toy names: the real ones are the game's (FlightGlobals.fetch.bodies), never written in the DLL.
            var names = new List<string> { "Star", "Home", "Moon", null, "moon", "Far", "Farther" };
            Check (Placement.FindBody (names, "Star") == 0 && Placement.FindBody (names, "Home") == 1 &&
                Placement.FindBody (names, "Far") == 5, "the exact name gives the game's index");
            Check (Placement.FindBody (names, "Moon") == 2 && Placement.FindBody (names, "moon") == 4,
                "two names that differ by case: each by its exact name");
            Check (Placement.FindBody (names, "MOON") == -1, "several by case alone: unknown");
            Check (Placement.FindBody (names, "home") == 1 && Placement.FindBody (names, "STAR") == 0,
                "the only one by case alone");
            Check (Placement.FindBody (names, "") == -1 && Placement.FindBody (names, null) == -1 &&
                Placement.FindBody (names, "Nowhere") == -1 && Placement.FindBody (names, "Far ") == -1 &&
                Placement.FindBody (names, " Home") == -1, "empty, absent, padded: unknown");
            Check (Placement.FindBody (null, "Home") == -1 && Placement.FindBody (new List<string> (), "Home") == -1,
                "no bodies: unknown");
            var twice = new List<string> { "A", "Twin", "Twin" };
            Check (Placement.FindBody (twice, "Twin") == 1, "two bodies of one name: the first, as the game lists them");
        }

        /// <summary>
        /// the trial: a lander put on a circular orbit 12 km above the Mun, from Kerbin. 554.3 m/s, inside the SOI,
        /// no atmosphere, above the Mun's highest ground (about 7 km): accepted with bits 1 and 4 (and 2), closed without
        /// bit 4, and the older decision refuses that mode.
        /// </summary>
        static void BodyBench ()
        {
            const double muMun = 6.5138398e10, rMun = 200000.0, soiMun = 2429559.1;
            double sma = rMun + 12000.0, radius, speed;
            Placement.EllipseState (sma, 0.0, 1.0, muMun, out radius, out speed);
            Check (Math.Abs (radius - sma) < 1e-6 && Math.Abs (speed - 554.3) < 0.1, "circular 12 km above the Mun: 554.3 m/s");
            Check (Placement.OrbitInputsValid (sma, 0.0, 0.0, 0.0, 0.0, 1.0), "the trial's elements");
            bool elliptic = sma * (1.0 + 0.0) < soiMun;
            bool above = Placement.AboveAtmosphere (false, 0.0, radius - rMun);
            double clearance = (radius - rMun) - 7100.0;
            int mode = Placement.ModeExecute | Placement.ModeRefuseDense | Placement.ModeChangeBody;
            Check (Placement.DecideBody (mode, true, true, true, true, true, true, false, false, false, clearance, above,
                elliptic, 0.0, Placement.DynamicPressure (0.0, speed), 500.0) == Placement.CodeOk,
                "the trial passes (bits 1, 2 and 4)");
            Check (Placement.DecideBody (mode & ~Placement.ModeExecute, true, true, false, true, true, true, false, false,
                false, clearance, above, elliptic, 0.0, 0.0, 500.0) == Placement.CodeOk, "its dry run names no vessel");
            Check (Placement.DecideBody (mode & ~Placement.ModeChangeBody, true, true, true, true, true, true, false,
                false, false, clearance, above, elliptic, 0.0, 0.0, 500.0) == Placement.CodeBodyClosed,
                "without bit 4 the Mun is closed");
            Check (Placement.DecideBody (mode, true, true, true, true, true, true, false, false, false,
                (rMun + 7500.0 - rMun) - 7100.0, above, elliptic, 0.0, 0.0, 500.0) == Placement.CodeBelowTerrain,
                "7.5 km over a 7.1 km summit: below the 1000 m clearance");
            Check (Placement.Decide (mode, true, true, true, true, false, false, false, clearance, elliptic, 0.0, 0.0,
                500.0) == Placement.CodeBadMode, "the older decision refuses the mode");
            // From the Mun back to a body with an atmosphere: above it or refused.
            Check (Placement.DecideBody (mode, true, true, true, true, true, true, false, false, false, 25000.0,
                Placement.AboveAtmosphere (true, 70000.0, 25000.0), true, 0.0, 0.0, 500.0) ==
                Placement.CodeInAtmosphere, "back to an atmosphere at 25 km: refused");
            Check (Placement.DecideBody (mode, true, true, true, true, true, true, false, false, false, 75000.0,
                Placement.AboveAtmosphere (true, 70000.0, 75000.0), true, 0.0, 0.0, 500.0) == Placement.CodeOk,
                "back above it at 75 km: accepted");
        }

        /// <summary>
        /// The trial the script runs: Ship A2 at 75 km, 2 070 m/s surface, 2 deg down, heading 90 (east). Whichever way the
        /// toy body turns, the periapsis is inside the atmosphere (70 km): eastward with Kerbin's rotation, inertial
        /// ~2 265 m/s, periapsis ~39 km (a re-entry from low orbit); against it, far below the ground.
        /// </summary>
        static void Bench ()
        {
            double[] up = new double[3], north = new double[3], east = new double[3], vSrf = new double[3];
            bool ok;
            FrameAt (-0.1, -60.0, 75000.0, up, north, east, out ok);
            Placement.SurfaceVelocity (north, east, up, 2070.0, -2.0, 90.0, vSrf);
            var pos = P (-0.1, -60.0, 75000.0);
            double[] posX = new double[3], vX = new double[3], vI = new double[3];
            Placement.Xzy (pos, posX);
            Placement.Xzy (vSrf, vX);
            // Kerbin turns toward +lon: in this y-up toy world omega is along +y, xzy puts it on z.
            double omega = 2.0 * Math.PI / Day;
            double sma = 0.0, ecc = 2.0, rPe = 0.0, rAp = 0.0, peHigh = double.NegativeInfinity;
            foreach (double sign in new[] { 1.0, -1.0 }) {
                double[] wWorld = { 0.0, sign * omega, 0.0 }, w = new double[3];
                Placement.Xzy (wWorld, w);
                Placement.InertialVelocity (posX, vX, w, vI);
                Placement.Apsides (posX, vI, Mu, out sma, out ecc, out rPe, out rAp);
                Check (ok && ecc < 1.0 && rAp < Soi && rPe < R + 70000.0,
                    "the bench (rotation " + sign + "): elliptic in the SOI, periapsis inside the atmosphere");
                peHigh = Math.Max (peHigh, rPe - R);
            }
            Check (peHigh > 20000.0 && peHigh < 45000.0, "with the rotation: periapsis 20-45 km (" + peHigh + ")");
            int code = Placement.Decide (Placement.ModeExecute | Placement.ModeRefuseDense, true, true, true, true, false,
                false, false, 75000.0, ecc < 1.0 && rAp < Soi, 0.0, Placement.DynamicPressure (3.0e-5, 2200.0), 500.0);
            Check (code == Placement.CodeOk, "the bench passes under max q 500 Pa (q ~73 Pa at 75 km)");
        }
    }
}
