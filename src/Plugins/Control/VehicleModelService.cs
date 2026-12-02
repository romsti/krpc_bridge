using System.Collections.Generic;
using KRPC.Service.Attributes;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// RPCs, read-only: the vehicle model a client needs and estimated on its side, published by the DLL.
    /// B-1 authority_v1 (AuthorityRead.cs, Model/Authority.cs) and B-5 mass_properties_v1 (MassPropertiesRead.cs,
    /// Model/MassProperties.cs). See docs/services/authority_v1.md and
    /// docs/services/mass_properties_v1.md.
    /// </summary>
    public static partial class ControlService
    {
        /// <summary>
        /// (B-1), read-only: the CONTROL AUTHORITY of the loaded vessel persistentId (decimal string; empty =
        /// the active vessel) per body axis AND per sense, N.m about the current centre of mass, body frame (x
        /// pitch, y roll, z yaw): for each family (0 gimbals at full thrust of their engines, 1 RCS, 2 reaction
        /// wheels, 3 control surfaces as KSP estimates them, 4 the total of gimbals, RCS and wheels) the largest
        /// positive and negative torque on each axis at full command on that axis alone, and the torque vectors
        /// that realize them (their cross-coupling); one row per effector module. pressureAtm: the static
        /// pressure (atm) for the RCS Isp and the engines' thrust; negative = now. Header (layout authority_v1,
        /// protocol 1, schema 1, 22 values): protocol, schema, persistentId, found, UT, pressure used (atm),
        /// pressure given (1/0), Mach, dynamic pressure (Pa), precision mode, Vessel.MOI (kg.m^2, x y z), centre
        /// of mass from the reference transform (m, body), all engines' full thrust at the pressure and their
        /// thrust now (kN), family count (5), family stride (28), module count, module stride (15). Family row:
        /// family, modules, usable modules, status (-1 absent, 0 exact, 2 approximate, 3 unmodeled), positive
        /// authority x y z, negative authority x y z (N.m, magnitudes), then per axis x y z and sense +, - the
        /// realizing torque vector (18). Module row: family, part flightID, part persistentId, module index,
        /// usable, status, positive x y z, negative x y z, and three extras (gimbal: full thrust kN, thrust now
        /// kN, pivots mapped; RCS: Isp now, Isp at the pressure, column scale; wheel: authority limiter, actuator
        /// mode, wheel state; surface: axes answered, authority limiter, range). Nothing is written. A vessel not
        /// loaded: found 0, families empty.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> AuthorityV1 (string persistentId = "", double pressureAtm = -1.0)
        {
            return AuthorityRead.Read (persistentId, pressureAtm);
        }

        /// <summary>
        /// (B-5), read-only: the MASS PROPERTIES of the loaded vessel persistentId (decimal string; empty = the
        /// active vessel), body frame, lengths from the reference transform: the mass and centre of mass (KSP's
        /// sum of physicsMass at the rigidbodies' centres), the full inertia tensor about it (xx yy zz xy xz yz,
        /// kg.m^2, own tensors and the parallel-axis terms at the rigidbodies' centres), Vessel.MOI and its
        /// replica; the rates under draining from the per-part mass rates measured since the previous read of the
        /// same vessel (dM/dt, dCoM/dt, dI/dt, the same per kilogram, and the finite difference of CoM and I to
        /// check them); per decoupler, the part that leaves, the leaving and the remaining sides' mass, CoM and
        /// tensor, and whether the control point leaves. mode bit 1: one row per part. Header layout
        /// mass_properties_v1 (protocol 1, schema 1, 66 values), decoupler stride 29, part stride 12; see
        /// docs/services/mass_properties_v1.md. Nothing is written. A vessel not loaded: found 0, no row.
        /// </summary>
        [KRPCProcedure]
        public static IList<double> MassPropertiesV1 (string persistentId = "", int mode = 0)
        {
            return MassPropertiesRead.Read (persistentId, mode);
        }
    }
}
