using System;
using System.Collections.Generic;
using System.Globalization;
using KRPC.Bridge.Core;
using KRPC.Bridge.Model;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// conn.control.placement_*_v1, the KSP side (the pure part is Model/Placement.cs): put the ACTIVE vessel on a given
    /// state -- a surface state (latitude, longitude, altitude, surface speed, flight path angle, heading) or orbital
    /// elements around its current main body -- through KSP's own FlightGlobals.SetShipOrbit, the path of the cheat
    /// menu's "Set Orbit" (KSP 1.12.5 Assembly-CSharp sha256 d9e42483..., ksp_knowledge decompile_member):
    ///   * PrepForOrbitSet: overrideOrbit for 2 s, Landed/Splashed cleared, ground contact killed, EVERY unpacked vessel
    ///     GoOnRails, the inverse rotation cleared, the dominant body set;
    ///   * Orbit.SetOrbit(inc, e, sma, LAN, argPe, mna, now, body) on the active vessel's orbit;
    ///   * PostOrbitSet: OrbitDriver.updateFromParameters (the vessel placed from its orbit), the floating origin moved
    ///     to it, the reference frame checked, OrbitPhysicsManager.HoldVesselUnpack(10), g-forces and speed ignored for
    ///     20 frames. The vessel goes off rails by itself once the hold ends (on-rails / off-rails: KSP's own path, no
    ///     GoOffRails of ours).
    /// A surface state is turned into elements by a scratch Orbit.UpdateFromStateVectors fed exactly as
    /// OrbitDriver.TrackRigidbody feeds it: pos = (world position - body.position).xzy, vel = (surface velocity).xzy +
    /// Cross(zUpAngularVelocity, -pos) (Orbit.GetRotFrameVelAtPos's term, always added: the given speed is relative to
    /// the rotating surface). The vessel's orientation in the world is kept (KSP does not turn it).
    ///
    /// BORN CLOSED, ONE AT A TIME: without Placement.ModeExecute every check runs and the elements are published, nothing
    /// moves. With it, the vessel's persistentId must be given and be the active vessel's; one placement per call,
    /// refused while the last one settles (packed, or less than Placement.SettleSeconds of UT ago). No loop, no retry, no
    /// state kept beyond the count and the UT of the last placement.
    ///
    /// ANOTHER BODY (SurfaceBody, ElementsBody: placement_surface_body_v1, placement_orbit_body_v1): the same two
    /// placements around a body NAMED by the caller and found among FlightGlobals.fetch.bodies by its bodyName (the
    /// game's names, none written here). Its index is what SetShipOrbit takes, and SetShipOrbit is the change of sphere
    /// of influence itself (same decompiled source): currentMainBody = bodies[selBodyIndex], PrepForOrbitSet's
    /// OrbitPhysicsManager.SetDominantBody, Orbit.SetOrbit(..., body) which sets the orbit's referenceBody (so
    /// Vessel.mainBody), and PostOrbitSet firing GameEvents.onVesselSOIChanged when the main body is no longer the old
    /// one. Nothing of ours touches the OrbitDriver. Everything read of the body (position, surface frame, rotation,
    /// terrain, atmosphere, SOI, mu) is read of the NAMED body. Born closed twice: without Placement.ModeChangeBody a
    /// body that is not the vessel's is refused, and without ModeExecute nothing moves. The two older procedures do not
    /// pass through any of it (Read, Placement.Decide: as before).
    /// </summary>
    internal static class PlacementV1
    {
        static int placements;
        static double lastUt = double.NaN;

        sealed class Context
        {
            internal bool FlightReady, VesselActive, ExplicitId, Warp, EasingIn, Settling;
            internal Vessel Vessel;
            /// <summary>The body the placement is around: the vessel's main body, or the named one.</summary>
            internal CelestialBody Body;
            internal int BodyIndex = -1;
            /// <summary>a *_body_v1 call; then: the name was found; it is not the vessel's main body.</summary>
            internal bool Named, BodyKnown, BodyChanges;
            internal int VesselBodyIndex = -1;
            internal double Ut = double.NaN, QNow = double.NaN;
            internal uint Pid;
        }

        static Context Read (string persistentId)
        {
            var c = new Context ();
            c.FlightReady = HighLogic.LoadedSceneIsFlight && FlightGlobals.ready && FlightGlobals.fetch != null;
            if (!c.FlightReady)
                return c;
            c.Ut = Planetarium.GetUniversalTime ();
            var v = FlightGlobals.ActiveVessel;
            c.Vessel = v;
            if (v == null)
                return c;
            c.Pid = v.persistentId;
            bool given = !string.IsNullOrEmpty (persistentId);
            uint asked = given ? VesselLookup.ParsePersistentId (persistentId) : v.persistentId;
            c.VesselActive = asked == v.persistentId;
            c.ExplicitId = given && c.VesselActive;
            c.Warp = TimeWarp.CurrentRate != 1f;
            c.EasingIn = v.easingInToSurface;
            c.Settling = Placement.Settling (placements, lastUt, c.Ut, v.packed);
            c.Body = v.mainBody;
            if (c.Body != null && FlightGlobals.fetch.bodies != null)
                c.BodyIndex = FlightGlobals.fetch.bodies.IndexOf (c.Body);
            c.QNow = v.dynamicPressurekPa * 1000.0;
            return c;
        }

        /// <summary>
        /// the context of a placement around the body named `body`: Read, then the body found by name among the
        /// game's bodies (Placement.FindBody over their bodyName). Unknown: no body, index -1.
        /// </summary>
        static Context ReadBody (string persistentId, string body)
        {
            var c = Read (persistentId);
            c.Named = true;
            c.VesselBodyIndex = c.BodyIndex;
            c.Body = null;
            c.BodyIndex = -1;
            if (!c.FlightReady || FlightGlobals.fetch.bodies == null)
                return c;
            var bodies = FlightGlobals.fetch.bodies;
            var names = new List<string> (bodies.Count);
            for (int i = 0; i < bodies.Count; i++)
                names.Add (bodies [i] != null ? bodies [i].bodyName : null);
            int index = Placement.FindBody (names, body);
            if (index < 0)
                return c;
            c.Body = bodies [index];
            c.BodyIndex = index;
            c.BodyKnown = true;
            c.BodyChanges = index != c.VesselBodyIndex;
            return c;
        }

        /// <summary>The refusal code: Placement.Decide as before, Placement.DecideBody for a named body.</summary>
        static int Code (Context c, int mode, bool valid, double clearance, bool aboveAtmosphere, bool elliptic,
            double qTarget, double maxQ)
        {
            if (!c.Named)
                return Placement.Decide (mode, c.FlightReady, c.VesselActive, c.ExplicitId, valid, c.Warp, c.EasingIn,
                    c.Settling, clearance, elliptic, c.QNow, qTarget, maxQ);
            return Placement.DecideBody (mode, c.FlightReady, c.VesselActive, c.ExplicitId, c.BodyKnown, c.BodyChanges,
                valid, c.Warp, c.EasingIn, c.Settling, clearance, aboveAtmosphere, elliptic, c.QNow, qTarget, maxQ);
        }

        /// <summary>Air density at an altitude of the body (kg/m^3; 0 above the atmosphere or without one).</summary>
        static double Density (CelestialBody body, double altitude)
        {
            if (body == null || !body.atmosphere || !(altitude < body.atmosphereDepth))
                return 0.0;
            double pressure = FlightGlobals.getStaticPressure (altitude, body);
            return FlightGlobals.getAtmDensity (pressure, body.GetTemperature (altitude), body);
        }

        static double[] A (Vector3d v)
        {
            return new[] { v.x, v.y, v.z };
        }

        static Vector3d V (double[] a)
        {
            return new Vector3d (a [0], a [1], a [2]);
        }

        // ------------------------------------------------------------------ the RPC bodies

        internal static IList<double> Status (string persistentId)
        {
            var c = Read (persistentId);
            int code = Placement.Decide (0, c.FlightReady, c.VesselActive, c.ExplicitId, true, c.Warp, c.EasingIn,
                c.Settling, Placement.MinClearanceM, true, c.QNow, 0.0, 0.0);
            var h = new Header (Placement.KindStatus, code, 0, c);
            if (c.Vessel != null) {
                h.Altitude = c.Vessel.altitude;
                h.Lat = c.Vessel.latitude;
                h.Lon = c.Vessel.longitude;
            }
            return h.List ();
        }

        internal static IList<double> Surface (string persistentId, double latitude, double longitude, double altitude,
            double speed, double flightPathAngle, double heading, int mode, double maxQ)
        {
            return Surface (Read (persistentId), latitude, longitude, altitude, speed, flightPathAngle, heading, mode,
                maxQ);
        }

        /// <summary>the surface state around the body named `body` (latitude, longitude, altitude: its own).</summary>
        internal static IList<double> SurfaceBody (string persistentId, string body, double latitude, double longitude,
            double altitude, double speed, double flightPathAngle, double heading, int mode, double maxQ)
        {
            return Surface (ReadBody (persistentId, body), latitude, longitude, altitude, speed, flightPathAngle,
                heading, mode, maxQ);
        }

        static IList<double> Surface (Context c, double latitude, double longitude, double altitude, double speed,
            double flightPathAngle, double heading, int mode, double maxQ)
        {
            var h = new Header (Placement.KindSurface, Placement.CodeInvalid, mode, c);
            h.Lat = latitude;
            h.Lon = longitude;
            h.Altitude = altitude;
            h.Speed = speed;
            h.MaxQ = maxQ;
            bool valid = Placement.SurfaceInputsValid (latitude, longitude, altitude, speed, flightPathAngle, heading);
            Orbit scratch = null;
            bool elliptic = false, above = false;
            double clearance = double.NaN;
            if (c.FlightReady && c.Body != null && valid) {
                var body = c.Body;
                above = Placement.AboveAtmosphere (body.atmosphere, body.atmosphereDepth, altitude);
                Vector3d p = body.GetWorldSurfacePosition (latitude, longitude, altitude);
                Vector3d pLat = body.GetWorldSurfacePosition (latitude + Placement.FrameStepDeg, longitude, altitude);
                Vector3d pLon = body.GetWorldSurfacePosition (latitude, longitude + Placement.FrameStepDeg, altitude);
                double[] rel = A (p - body.position), up = A (p - body.position);
                double[] dLat = A (pLat - p), dLon = A (pLon - p);
                double[] north = new double[3], east = new double[3], vSrf = new double[3];
                valid = Placement.LocalFrame (up, dLat, dLon, north, east);
                if (valid) {
                    Placement.SurfaceVelocity (north, east, up, speed, flightPathAngle, heading, vSrf);
                    double[] posXzy = new double[3], vSrfXzy = new double[3], velXzy = new double[3];
                    Placement.Xzy (rel, posXzy);
                    Placement.Xzy (vSrf, vSrfXzy);
                    double[] omega = body.rotates ? A (body.zUpAngularVelocity) : new double[3];
                    Placement.InertialVelocity (posXzy, vSrfXzy, omega, velXzy);
                    double sma, ecc, rPe, rAp;
                    Placement.Apsides (posXzy, velXzy, body.gravParameter, out sma, out ecc, out rPe, out rAp);
                    h.PeAlt = rPe - body.Radius;
                    h.ApAlt = rAp - body.Radius;
                    elliptic = ecc < 1.0 && rAp < body.sphereOfInfluence;
                    h.Terrain = body.TerrainAltitude (latitude, longitude, false);
                    clearance = altitude - Math.Max (0.0, h.Terrain);
                    h.QTarget = Placement.DynamicPressure (Density (body, altitude), speed);
                    scratch = new Orbit ();
                    scratch.UpdateFromStateVectors (V (posXzy), V (velXzy), body, c.Ut);
                    h.Elements (scratch);
                }
            }
            h.Code = Code (c, mode, valid, clearance, above, elliptic, h.QTarget, maxQ);
            if (h.Code == Placement.CodeOk && (mode & Placement.ModeExecute) != 0 && scratch != null)
                Execute (c, h, scratch.eccentricity, scratch.semiMajorAxis, scratch.inclination, scratch.LAN,
                    scratch.meanAnomalyAtEpoch, scratch.argumentOfPeriapsis, "surface");
            return h.List ();
        }

        internal static IList<double> Elements (string persistentId, double sma, double ecc, double inclination,
            double lan, double argumentOfPeriapsis, double meanAnomaly, int mode, double maxQ)
        {
            return Elements (Read (persistentId), sma, ecc, inclination, lan, argumentOfPeriapsis, meanAnomaly, mode,
                maxQ);
        }

        /// <summary>the ellipse around the body named `body` (its mu, its radius, its SOI, its terrain).</summary>
        internal static IList<double> ElementsBody (string persistentId, string body, double sma, double ecc,
            double inclination, double lan, double argumentOfPeriapsis, double meanAnomaly, int mode, double maxQ)
        {
            return Elements (ReadBody (persistentId, body), sma, ecc, inclination, lan, argumentOfPeriapsis,
                meanAnomaly, mode, maxQ);
        }

        static IList<double> Elements (Context c, double sma, double ecc, double inclination, double lan,
            double argumentOfPeriapsis, double meanAnomaly, int mode, double maxQ)
        {
            var h = new Header (Placement.KindOrbit, Placement.CodeInvalid, mode, c);
            h.MaxQ = maxQ;
            h.Sma = sma;
            h.Ecc = ecc;
            h.Inc = inclination;
            h.Lan = lan;
            h.ArgPe = argumentOfPeriapsis;
            h.Mean = meanAnomaly;
            bool valid = Placement.OrbitInputsValid (sma, ecc, inclination, lan, argumentOfPeriapsis, meanAnomaly);
            bool elliptic = false, above = false;
            double clearance = double.NaN;
            if (c.FlightReady && c.Body != null && valid) {
                var body = c.Body;
                double radius, inertial;
                Placement.EllipseState (sma, ecc, meanAnomaly, body.gravParameter, out radius, out inertial);
                h.Altitude = radius - body.Radius;
                above = Placement.AboveAtmosphere (body.atmosphere, body.atmosphereDepth, h.Altitude);
                h.Speed = inertial;
                h.PeAlt = sma * (1.0 - ecc) - body.Radius;
                h.ApAlt = sma * (1.0 + ecc) - body.Radius;
                elliptic = sma * (1.0 + ecc) < body.sphereOfInfluence;
                // Where it would be now: a scratch orbit (never the vessel's), for the terrain under it.
                var scratch = new Orbit ();
                scratch.SetOrbit (inclination, ecc, sma, lan, argumentOfPeriapsis, meanAnomaly, c.Ut, body);
                Vector3d p = scratch.getPositionAtUT (c.Ut);
                h.Lat = body.GetLatitude (p);
                h.Lon = body.GetLongitude (p);
                h.Terrain = body.TerrainAltitude (h.Lat, h.Lon, false);
                clearance = h.Altitude - Math.Max (0.0, h.Terrain);
                // The inertial speed: above the surface-relative one by up to the rotation's speed there (documented).
                h.QTarget = Placement.DynamicPressure (Density (body, h.Altitude), inertial);
            }
            h.Code = Code (c, mode, valid, clearance, above, elliptic, h.QTarget, maxQ);
            if (h.Code == Placement.CodeOk && (mode & Placement.ModeExecute) != 0)
                Execute (c, h, ecc, sma, inclination, lan, meanAnomaly, argumentOfPeriapsis, "elements");
            return h.List ();
        }

        /// <summary>
        /// The one placement: SetShipOrbit at this UT, around the context's body (the vessel's, or the named one: KSP's
        /// own change of sphere of influence); any exception leaves the vessel to KSP and says so.
        /// </summary>
        static void Execute (Context c, Header h, double ecc, double sma, double inc, double lan, double mna,
            double argPe, string kind)
        {
            try {
                FlightGlobals.fetch.SetShipOrbit (c.BodyIndex, ecc, sma, inc, lan, mna, argPe, 0.0);
                placements++;
                lastUt = c.Ut;
                h.Executed = 1;
                h.Placements = placements;
                h.LastUt = lastUt;
                BridgeLog.Info ("Control", "PlacementV1 (" + kind + ") : vaisseau " +
                    c.Pid.ToString (CultureInfo.InvariantCulture) + " place, sma " +
                    sma.ToString ("R", CultureInfo.InvariantCulture) + " m, e " +
                    ecc.ToString ("R", CultureInfo.InvariantCulture) + ", UT " +
                    c.Ut.ToString ("R", CultureInfo.InvariantCulture) + (c.BodyChanges ? ", corps " +
                    c.VesselBodyIndex.ToString (CultureInfo.InvariantCulture) + " -> " +
                    c.BodyIndex.ToString (CultureInfo.InvariantCulture) : ""));
            } catch (Exception exc) {
                h.Code = Placement.CodeFailed;
                BridgeLog.Error ("Control", "PlacementV1 (" + kind + ") : " + exc.Message);
            }
        }

        // ------------------------------------------------------------------ the header (layout placement_v1)

        sealed class Header
        {
            internal int Kind, Code, Mode, Executed, BodyIndex, Placements;
            internal double Ut, Pid, Sma = double.NaN, Ecc = double.NaN, Inc = double.NaN, Lan = double.NaN,
                ArgPe = double.NaN, Mean = double.NaN, PeAlt = double.NaN, ApAlt = double.NaN, Altitude = double.NaN,
                Speed = double.NaN, Terrain = double.NaN, QTarget = double.NaN, QNow, MaxQ = double.NaN, LastUt,
                Lat = double.NaN, Lon = double.NaN;
            internal bool Settling;

            internal Header (int kind, int code, int mode, Context c)
            {
                Kind = kind;
                Code = code;
                Mode = mode;
                Ut = c.Ut;
                Pid = c.Vessel != null ? (double)c.Pid : double.NaN;
                BodyIndex = c.BodyIndex;
                QNow = c.QNow;
                Placements = placements;
                LastUt = lastUt;
                Settling = c.Settling;
            }

            internal void Elements (Orbit o)
            {
                Sma = o.semiMajorAxis;
                Ecc = o.eccentricity;
                Inc = o.inclination;
                Lan = o.LAN;
                ArgPe = o.argumentOfPeriapsis;
                Mean = o.meanAnomalyAtEpoch;
            }

            internal List<double> List ()
            {
                var r = new List<double> (Placement.HeaderStride) {
                    Placement.Protocol, Placement.Schema, Kind, Code, Executed, Mode, Ut, Pid, BodyIndex,
                    Sma, Ecc, Inc, Lan, ArgPe, Mean, PeAlt, ApAlt, Altitude, Speed, Terrain, QTarget, QNow, MaxQ,
                    Placements, LastUt, Settling ? 1.0 : 0.0, Lat, Lon
                };
                return r;
            }
        }
    }
}
