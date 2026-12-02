using System;
using System.Collections.Generic;

namespace KRPC.Bridge.Model
{
    /// <summary>
    /// conn.control.placement_v1 (a re-entry bench: put a vessel on a suborbital state), the PURE part
    /// (System only, compiled into build/tests): the decision, the local frame, the inertial state of a surface-relative
    /// state, the apsides and the dynamic pressure. The KSP side (Control/PlacementV1.cs) reads the game, asks this file,
    /// and moves the active vessel through KSP's own FlightGlobals.SetShipOrbit (the cheat menu's "Set Orbit", KSP 1.12.5
    /// Assembly-CSharp sha256 d9e42483..., decompiled through ksp_knowledge: PrepForOrbitSet puts every unpacked vessel on
    /// rails and clears the landed state, Orbit.SetOrbit at the current UT, PostOrbitSet places the vessel from its orbit,
    /// moves the floating origin and holds the unpack for 10 frames; the vessel goes off rails by itself).
    ///
    /// BORN CLOSED: without ModeExecute nothing moves (a dry run: the same checks, the same elements, published). With it,
    /// one placement per call, refused while the last one settles; no loop.
    ///
    /// ANOTHER BODY (placement_surface_body_v1, placement_orbit_body_v1): the body is named, found among the game's
    /// own bodies (FindBody: no name is written here), and SetShipOrbit is given its index -- KSP's own change of sphere
    /// of influence (currentMainBody and the dominant body set, Orbit.SetOrbit on the new reference body,
    /// GameEvents.onVesselSOIChanged fired by PostOrbitSet). Born closed twice: a placement that CHANGES the body is
    /// refused without ModeChangeBody, a bit the two older procedures do not know (they refuse it as before), and it
    /// moves nothing without ModeExecute. The arrival must be above the new body's atmosphere. The older procedures
    /// keep Decide, untouched.
    /// </summary>
    internal static class Placement
    {
        internal const int Protocol = 1;
        internal const int Schema = 1;
        internal const int HeaderStride = 28;

        // Kinds (header offset 2).
        internal const int KindStatus = 0;
        internal const int KindSurface = 1;
        internal const int KindOrbit = 2;

        // Mode bits.
        /// <summary>Without it: a dry run, nothing written. With it: the placement, if every check passes.</summary>
        internal const int ModeExecute = 1;
        /// <summary>Refuse when the dynamic pressure now, or at the target, exceeds max_q_pa (which must be &gt; 0).</summary>
        internal const int ModeRefuseDense = 2;
        internal const int ModeMask = ModeExecute | ModeRefuseDense;
        /// <summary>
        /// the *_body_v1 procedures only: the placement may CHANGE the vessel's main body. Without it a named body
        /// that is not the vessel's is refused (CodeBodyClosed), dry run or not. Born closed.
        /// </summary>
        internal const int ModeChangeBody = 4;
        /// <summary>The mode bits of the *_body_v1 procedures (the older ones keep ModeMask).</summary>
        internal const int ModeMaskBody = ModeMask | ModeChangeBody;

        // Codes (header offset 3): 0 accepted (placed when executed, else a dry run that would place), else refused.
        internal const int CodeOk = 0;
        internal const int CodeNotFlight = 1;          // not the flight scene, FlightGlobals not ready
        internal const int CodeNotActive = 2;          // no active vessel, or the id is not the active vessel's
        internal const int CodeInvalid = 3;            // an input not finite or out of its range
        internal const int CodeWarp = 4;               // time warp on
        internal const int CodeSettling = 5;           // the last placement is still settling
        internal const int CodeBelowTerrain = 6;       // target below the terrain + MinClearanceM
        internal const int CodeDenseNow = 7;           // ModeRefuseDense: q now above max_q_pa
        internal const int CodeDenseTarget = 8;        // ModeRefuseDense: q at the target above max_q_pa
        internal const int CodeBadMaxQ = 9;            // ModeRefuseDense with max_q_pa not > 0
        internal const int CodeOutsideSoi = 10;        // apoapsis beyond the sphere of influence, or not elliptic
        internal const int CodeFailed = 11;            // KSP threw while placing (the vessel is left to KSP)
        internal const int CodeBadMode = 12;           // unknown mode bits
        internal const int CodeEaseIn = 13;            // the vessel is easing in to the surface (loading)
        internal const int CodeUnknownBody = 14;       // *_body_v1: no body of the game has this name (or several do)
        internal const int CodeBodyClosed = 15;        // *_body_v1: not the vessel's body, and ModeChangeBody absent
        internal const int CodeInAtmosphere = 16;      // *_body_v1: a change of body into the new body's atmosphere

        /// <summary>A target is at least this far above the terrain under it (m).</summary>
        internal const double MinClearanceM = 1000.0;
        /// <summary>The placement settles this long (UT, s) and while the vessel is packed.</summary>
        internal const double SettleSeconds = 3.0;
        /// <summary>|latitude| above this: the local frame is not built (the longitude derivative degenerates).</summary>
        internal const double MaxLatitudeDeg = 89.0;
        /// <summary>The finite-difference step of the local frame (deg).</summary>
        internal const double FrameStepDeg = 1e-3;

        const double Deg = Math.PI / 180.0;

        // ------------------------------------------------------------------ the decision

        /// <summary>
        /// The refusal code, in this order: mode bits, scene, vessel (`execute` needs an explicit id), inputs, warp,
        /// easing in, settling, terrain, orbit, dense flow. `qNow`, `qTarget` and `maxQ` in Pa; `clearance` = target
        /// altitude - terrain altitude (m); `ellipticInSoi` false when the trajectory is not an ellipse inside the SOI.
        /// Pure.
        /// </summary>
        internal static int Decide (int mode, bool flightReady, bool vesselActive, bool explicitId, bool inputsValid,
            bool warp, bool easingIn, bool settling, double clearance, bool ellipticInSoi, double qNow, double qTarget,
            double maxQ)
        {
            if ((mode & ~ModeMask) != 0)
                return CodeBadMode;
            if (!flightReady)
                return CodeNotFlight;
            if (!vesselActive || ((mode & ModeExecute) != 0 && !explicitId))
                return CodeNotActive;
            if (!inputsValid)
                return CodeInvalid;
            if (warp)
                return CodeWarp;
            if (easingIn)
                return CodeEaseIn;
            if (settling)
                return CodeSettling;
            if (!(clearance >= MinClearanceM))
                return CodeBelowTerrain;
            if (!ellipticInSoi)
                return CodeOutsideSoi;
            if ((mode & ModeRefuseDense) != 0) {
                if (!(maxQ > 0.0) || double.IsInfinity (maxQ))
                    return CodeBadMaxQ;
                if (!(qNow <= maxQ))
                    return CodeDenseNow;
                if (!(qTarget <= maxQ))
                    return CodeDenseTarget;
            }
            return CodeOk;
        }

        /// <summary>
        /// the refusal code of a placement around a NAMED body, in this order: mode bits (ModeMaskBody), scene,
        /// vessel, body unknown, body changed without ModeChangeBody, inputs, warp, easing in, settling, terrain (the
        /// named body's), arrival inside the atmosphere of a body the vessel is not around, orbit (the named body's
        /// SOI), dense flow. `bodyChanges`: the named body is not the vessel's main body; `aboveAtmosphere`: the target
        /// point is above the named body's atmosphere (AboveAtmosphere), judged only when the body changes. A known
        /// body that does not change, without ModeChangeBody: Decide, code for code (PlacementTests). Pure.
        /// </summary>
        internal static int DecideBody (int mode, bool flightReady, bool vesselActive, bool explicitId, bool bodyKnown,
            bool bodyChanges, bool inputsValid, bool warp, bool easingIn, bool settling, double clearance,
            bool aboveAtmosphere, bool ellipticInSoi, double qNow, double qTarget, double maxQ)
        {
            if ((mode & ~ModeMaskBody) != 0)
                return CodeBadMode;
            if (!flightReady)
                return CodeNotFlight;
            if (!vesselActive || ((mode & ModeExecute) != 0 && !explicitId))
                return CodeNotActive;
            if (!bodyKnown)
                return CodeUnknownBody;
            if (bodyChanges && (mode & ModeChangeBody) == 0)
                return CodeBodyClosed;
            if (!inputsValid)
                return CodeInvalid;
            if (warp)
                return CodeWarp;
            if (easingIn)
                return CodeEaseIn;
            if (settling)
                return CodeSettling;
            if (!(clearance >= MinClearanceM))
                return CodeBelowTerrain;
            if (bodyChanges && !aboveAtmosphere)
                return CodeInAtmosphere;
            if (!ellipticInSoi)
                return CodeOutsideSoi;
            if ((mode & ModeRefuseDense) != 0) {
                if (!(maxQ > 0.0) || double.IsInfinity (maxQ))
                    return CodeBadMaxQ;
                if (!(qNow <= maxQ))
                    return CodeDenseNow;
                if (!(qTarget <= maxQ))
                    return CodeDenseTarget;
            }
            return CodeOk;
        }

        /// <summary>
        /// the index of the body named `asked` among the game's body names (FlightGlobals.fetch.bodies, in its
        /// order: the index SetShipOrbit takes). The exact name first (ordinal; the first one when a planet pack names
        /// two bodies alike); otherwise the only one that differs by case alone. -1: no name given, no such body, or
        /// several that differ by case alone. No name is written in this file: they are the game's. Pure.
        /// </summary>
        internal static int FindBody (IList<string> names, string asked)
        {
            if (names == null || string.IsNullOrEmpty (asked))
                return -1;
            for (int i = 0; i < names.Count; i++)
                if (string.Equals (names [i], asked, StringComparison.Ordinal))
                    return i;
            int found = -1;
            for (int i = 0; i < names.Count; i++)
                if (string.Equals (names [i], asked, StringComparison.OrdinalIgnoreCase)) {
                    if (found >= 0)
                        return -1;
                    found = i;
                }
            return found;
        }

        /// <summary>
        /// the altitude is above the body's atmosphere (any finite altitude, without one). A depth not finite or
        /// an altitude NaN: not above. Pure.
        /// </summary>
        internal static bool AboveAtmosphere (bool atmosphere, double atmosphereDepth, double altitude)
        {
            if (!atmosphere)
                return Finite (altitude);
            return Finite (atmosphereDepth) && altitude >= atmosphereDepth;
        }

        /// <summary>The last placement settles: executed, packed now or less than SettleSeconds of UT ago. Pure.</summary>
        internal static bool Settling (int placements, double lastUt, double ut, bool packed)
        {
            if (placements <= 0)
                return false;
            if (packed)
                return true;
            double since = ut - lastUt;
            return since >= 0.0 && since < SettleSeconds;
        }

        /// <summary>The surface inputs: finite, latitude within MaxLatitudeDeg, altitude and speed &gt;= 0, |gamma| &lt;= 90.</summary>
        internal static bool SurfaceInputsValid (double latDeg, double lonDeg, double altitude, double speed,
            double gammaDeg, double headingDeg)
        {
            return Finite (latDeg) && Finite (lonDeg) && Finite (altitude) && Finite (speed) && Finite (gammaDeg) &&
                Finite (headingDeg) && Math.Abs (latDeg) <= MaxLatitudeDeg && altitude > 0.0 && speed >= 0.0 &&
                Math.Abs (gammaDeg) <= 90.0;
        }

        /// <summary>The element inputs: finite, sma &gt; 0, 0 &lt;= e &lt; 1, inclination in [0, 180].</summary>
        internal static bool OrbitInputsValid (double sma, double ecc, double incDeg, double lanDeg, double argPeDeg,
            double meanAnomalyRad)
        {
            return Finite (sma) && Finite (ecc) && Finite (incDeg) && Finite (lanDeg) && Finite (argPeDeg) &&
                Finite (meanAnomalyRad) && sma > 0.0 && ecc >= 0.0 && ecc < 1.0 && incDeg >= 0.0 && incDeg <= 180.0;
        }

        internal static bool Finite (double x)
        {
            return !double.IsNaN (x) && !double.IsInfinity (x);
        }

        // ------------------------------------------------------------------ vectors (double[3])

        internal static double Dot (double[] a, double[] b)
        {
            return a [0] * b [0] + a [1] * b [1] + a [2] * b [2];
        }

        internal static double Norm (double[] a)
        {
            return Math.Sqrt (Dot (a, a));
        }

        internal static void Cross (double[] a, double[] b, double[] o)
        {
            double x = a [1] * b [2] - a [2] * b [1], y = a [2] * b [0] - a [0] * b [2], z = a [0] * b [1] - a [1] * b [0];
            o [0] = x;
            o [1] = y;
            o [2] = z;
        }

        /// <summary>KSP's Vector3d.xzy: (x, z, y). In place allowed.</summary>
        internal static void Xzy (double[] a, double[] o)
        {
            double x = a [0], y = a [1], z = a [2];
            o [0] = x;
            o [1] = z;
            o [2] = y;
        }

        // ------------------------------------------------------------------ the local frame and the surface state

        /// <summary>
        /// The local frame at a point: `up` (unit, from the body's centre), and the directions of increasing latitude
        /// `dLat` and longitude `dLon` (any length: finite differences of the surface position) -- north and east by
        /// Gram-Schmidt, so the frame's handedness is the game's whatever it is. False when degenerate.
        /// </summary>
        internal static bool LocalFrame (double[] up, double[] dLat, double[] dLon, double[] north, double[] east)
        {
            double nu = Norm (up);
            if (!(nu > 0.0) || double.IsInfinity (nu))
                return false;
            double[] u = { up [0] / nu, up [1] / nu, up [2] / nu };
            double k = Dot (dLat, u);
            for (int i = 0; i < 3; i++)
                north [i] = dLat [i] - k * u [i];
            double nn = Norm (north);
            if (!(nn > 0.0) || double.IsInfinity (nn))
                return false;
            for (int i = 0; i < 3; i++)
                north [i] /= nn;
            double ku = Dot (dLon, u), kn = Dot (dLon, north);
            for (int i = 0; i < 3; i++)
                east [i] = dLon [i] - ku * u [i] - kn * north [i];
            double ne = Norm (east);
            if (!(ne > 1e-9 * Norm (dLon)) || double.IsInfinity (ne))
                return false;
            for (int i = 0; i < 3; i++)
                east [i] /= ne;
            for (int i = 0; i < 3; i++)
                up [i] = u [i];
            return true;
        }

        /// <summary>
        /// The surface-relative velocity: `speed` along the heading (0 north, 90 east, deg) at the flight path angle
        /// `gamma` (deg, positive climbing). Pure.
        /// </summary>
        internal static void SurfaceVelocity (double[] north, double[] east, double[] up, double speed, double gammaDeg,
            double headingDeg, double[] v)
        {
            double cg = Math.Cos (gammaDeg * Deg), sg = Math.Sin (gammaDeg * Deg);
            double ch = Math.Cos (headingDeg * Deg), sh = Math.Sin (headingDeg * Deg);
            for (int i = 0; i < 3; i++)
                v [i] = speed * (cg * (ch * north [i] + sh * east [i]) + sg * up [i]);
        }

        /// <summary>
        /// The inertial velocity in KSP's orbit coordinates (the xzy of the world-relative vectors, as
        /// OrbitDriver.TrackRigidbody builds them): the surface velocity plus the frame's rotation at the position,
        /// Orbit.GetRotFrameVelAtPos's term Cross(zUpAngularVelocity, -pos), always added (the surface velocity is
        /// relative to the rotating body whatever the frame the world runs in). Pure.
        /// </summary>
        internal static void InertialVelocity (double[] posXzy, double[] vSurfaceXzy, double[] zUpOmega, double[] vXzy)
        {
            double[] minus = { -posXzy [0], -posXzy [1], -posXzy [2] };
            double[] rot = new double[3];
            Cross (zUpOmega, minus, rot);
            for (int i = 0; i < 3; i++)
                vXzy [i] = vSurfaceXzy [i] + rot [i];
        }

        // ------------------------------------------------------------------ two-body

        /// <summary>
        /// Semi-major axis, eccentricity, periapsis and apoapsis radii of the state (r, v) around mu (any coordinates:
        /// rotation invariant). Elliptic: rAp finite; otherwise rAp = +inf and sma &lt;= 0 or infinite. Pure.
        /// </summary>
        internal static void Apsides (double[] r, double[] v, double mu, out double sma, out double ecc,
            out double rPe, out double rAp)
        {
            double rn = Norm (r), v2 = Dot (v, v);
            double energy = v2 / 2.0 - mu / rn;
            double[] h = new double[3];
            Cross (r, v, h);
            double h2 = Dot (h, h);
            double e2 = 1.0 + 2.0 * energy * h2 / (mu * mu);
            ecc = Math.Sqrt (Math.Max (0.0, e2));
            double p = h2 / mu;
            rPe = p / (1.0 + ecc);
            if (energy < 0.0 && ecc < 1.0) {
                sma = -mu / (2.0 * energy);
                rAp = sma * (1.0 + ecc);
            } else {
                sma = energy == 0.0 ? double.PositiveInfinity : -mu / (2.0 * energy);
                rAp = double.PositiveInfinity;
            }
        }

        /// <summary>The radius and inertial speed at mean anomaly M of an ellipse (Kepler, Newton). Pure.</summary>
        internal static void EllipseState (double sma, double ecc, double meanAnomaly, double mu, out double radius,
            out double speed)
        {
            double m = meanAnomaly % (2.0 * Math.PI);
            double e = ecc < 0.8 ? m : Math.PI;
            for (int k = 0; k < 50; k++) {
                double f = e - ecc * Math.Sin (e) - m;
                double d = f / (1.0 - ecc * Math.Cos (e));
                e -= d;
                if (Math.Abs (d) < 1e-14)
                    break;
            }
            radius = sma * (1.0 - ecc * Math.Cos (e));
            speed = Math.Sqrt (Math.Max (0.0, mu * (2.0 / radius - 1.0 / sma)));
        }

        /// <summary>The dynamic pressure 0.5 rho v^2 (Pa); 0 without an atmosphere (rho NaN or &lt;= 0). Pure.</summary>
        internal static double DynamicPressure (double rho, double speed)
        {
            if (!(rho > 0.0) || double.IsInfinity (rho))
                return 0.0;
            return 0.5 * rho * speed * speed;
        }
    }
}
