using System.Collections.Generic;
using KRPC.Service.Attributes;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// PlacementV1 RPCs: put the active vessel on a given state (the Ship's re-entry bench), around its main body or,
    /// around a named one. See PlacementV1.cs, Model/Placement.cs and docs/services/placement_v1.md.
    /// </summary>
    public static partial class ControlService
    {
        /// <summary>
        /// PlacementV1, read-only: what a placement of the active vessel would meet now. Header (layout placement_v1,
        /// protocol 1, schema 1, 28 values): protocol, schema, kind (0 status), code (0 nothing against, else the
        /// refusal: 1 not flight, 2 not the active vessel, 4 warp, 5 settling, 7 dense now...), executed (0), mode (0),
        /// UT, vessel persistentId, body index, then the target's fields (NaN), q now (Pa), max q (NaN), placements done
        /// since the DLL loaded, UT of the last one, settling (1 while it settles), the vessel's latitude and longitude
        /// (deg). persistentId: decimal string, empty = the active vessel. Nothing is written.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> PlacementStatusV1 (string persistentId = "")
        {
            return PlacementV1.Status (persistentId);
        }

        /// <summary>
        /// PlacementV1 (born closed): put the ACTIVE vessel at latitude, longitude (deg), altitude (m above sea level),
        /// with the surface-relative speed (m/s) at the flight path angle (deg, positive climbing) and the heading (deg,
        /// 0 north, 90 east), around its current main body, through KSP's FlightGlobals.SetShipOrbit (the cheat menu's
        /// "Set Orbit": on rails, the orbit set at this UT, the unpack held 10 frames, off rails by KSP itself). mode:
        /// bit 1 EXECUTE (without it a dry run: every check and the elements, nothing moves), bit 2 refuse when the
        /// dynamic pressure now or at the target exceeds maxQPa (&gt; 0). Executing needs persistentId, the active
        /// vessel's; one placement per call, refused while the last one settles. Refused also: warp, easing in, a
        /// target less than 1000 m above the terrain, a trajectory not elliptic inside the SOI, |latitude| &gt; 89.
        /// Returns the header of layout placement_v1 (kind 1): code 0 accepted, executed 1 when placed, the elements
        /// (sma m, e, inclination, LAN, argument of periapsis deg, mean anomaly rad at UT), periapsis and apoapsis
        /// altitudes, terrain altitude, q at the target and now (Pa). See docs/services/placement_v1.md.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> PlacementSurfaceV1 (string persistentId, double latitude, double longitude,
            double altitude, double speed, double flightPathAngle, double heading, int mode = 0, double maxQPa = 0.0)
        {
            return PlacementV1.Surface (persistentId, latitude, longitude, altitude, speed, flightPathAngle, heading,
                mode, maxQPa);
        }

        /// <summary>
        /// PlacementV1 (born closed): put the ACTIVE vessel on the ellipse (semi-major axis m, eccentricity in [0, 1),
        /// inclination, LAN, argument of periapsis deg, mean anomaly rad at the current UT) around its current main body,
        /// through FlightGlobals.SetShipOrbit. mode and refusals as PlacementSurfaceV1; the q at the target uses the
        /// inertial speed (above the surface-relative one by up to the body's rotation speed there). Returns the
        /// header of layout placement_v1 (kind 2). See docs/services/placement_v1.md.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> PlacementOrbitV1 (string persistentId, double semiMajorAxis, double eccentricity,
            double inclination, double longitudeOfAscendingNode, double argumentOfPeriapsis, double meanAnomaly,
            int mode = 0, double maxQPa = 0.0)
        {
            return PlacementV1.Elements (persistentId, semiMajorAxis, eccentricity, inclination,
                longitudeOfAscendingNode, argumentOfPeriapsis, meanAnomaly, mode, maxQPa);
        }

        /// <summary>
        /// PlacementV1 around ANOTHER BODY (born closed): PlacementSurfaceV1 around the body named `body`, one of
        /// the game's own bodies found by its name (CelestialBody.bodyName; the exact name, else the only one that
        /// differs by case alone), whose latitude, longitude, altitude, terrain, rotation, atmosphere and sphere of
        /// influence are then the ones used. The move is still FlightGlobals.SetShipOrbit, given that body's index:
        /// KSP's own change of sphere of influence. mode: bits 1 and 2 as PlacementSurfaceV1, and bit 4 CHANGE BODY,
        /// without which a body that is not the vessel's main body is refused (code 15), dry run or not. More
        /// refusals: 14 no body of that name (or several), 16 the vessel would change body to a point inside the new
        /// body's atmosphere. Naming the vessel's own body is PlacementSurfaceV1. Returns the header of layout
        /// placement_v1 (kind 1), body index: the named body's (-1 unknown). See docs/services/placement_v1.md.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> PlacementSurfaceBodyV1 (string persistentId, string body, double latitude,
            double longitude, double altitude, double speed, double flightPathAngle, double heading, int mode = 0,
            double maxQPa = 0.0)
        {
            return PlacementV1.SurfaceBody (persistentId, body, latitude, longitude, altitude, speed, flightPathAngle,
                heading, mode, maxQPa);
        }

        /// <summary>
        /// PlacementV1 around ANOTHER BODY (born closed): PlacementOrbitV1 on an ellipse around the body named
        /// `body` (its gravitational parameter, radius, terrain, atmosphere and sphere of influence). The body, mode
        /// bit 4 and the refusals 14, 15 and 16 as PlacementSurfaceBodyV1. Returns the header of layout placement_v1
        /// (kind 2), body index: the named body's. See docs/services/placement_v1.md.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> PlacementOrbitBodyV1 (string persistentId, string body, double semiMajorAxis,
            double eccentricity, double inclination, double longitudeOfAscendingNode, double argumentOfPeriapsis,
            double meanAnomaly, int mode = 0, double maxQPa = 0.0)
        {
            return PlacementV1.ElementsBody (persistentId, body, semiMajorAxis, eccentricity, inclination,
                longitudeOfAscendingNode, argumentOfPeriapsis, meanAnomaly, mode, maxQPa);
        }
    }
}
