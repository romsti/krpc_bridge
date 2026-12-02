using System;

namespace KRPC.Bridge.Model
{
    /// <summary>
    /// The pure part of conn.control.authority_v1 (Control/AuthorityRead.cs),
    /// the CONTROL AUTHORITY of a vessel PER BODY AXIS AND PER SENSE, published as a capability. System only:
    /// compiled as is by build/tests (AuthorityTests.cs).
    ///
    /// WHY. The bridge computes the effectors' columns every attitude step (AttitudeV1), but publishes their
    /// authority only inside the frames of an armed vessel, per family and as a half span (EffectorRegistry:
    /// symmetric, no sense). A client that wants "how much torque can this vessel make, about pitch, nose up and
    /// nose down" regresses it from frames or sums kRPC's Engine/RCS readings module by module. An RCS
    /// block is not symmetric (a module answers one sense of an axis with other nozzles than the other), a gimbal
    /// box need not be (gimbalRangeXN != XP), and a reaction wheel's torque is not an RCS's.
    ///
    /// DEFINITION. Body frame of the vessel (ReferenceTransform: x right = pitch axis, y = roll axis, z = yaw
    /// axis), torques in N.m about the CURRENT centre of mass. For a body axis a and a sense s (+1, -1), the
    /// authority A_s,a is the largest s * tau_a a family realizes at FULL COMMAND on that axis alone, and the
    /// realizing torque VECTOR (its two other components are the cross-coupling that comes with it):
    ///   * ctrlState families (RCS, reaction wheels; the control surfaces as KSP estimates them): the command
    ///     axis that drives body axis a (pitch -> x, roll -> y, yaw -> z) at +1 and at -1; column bPos (torque per
    ///     unit of a positive command) and bNeg (per unit of a negative command: torque = u bNeg for u &lt; 0), the
    ///     convention of AttitudeGeometry.AddRcsColumns / AddWheel / AddSurface. The candidate vectors are bPos
    ///     and -bNeg; A_s,a = max(0, s * candidate_a), its vector the candidate that gives it (zero if none).
    ///     RCS and wheels share ONE command (ctrlState), so their combined authority is taken from the SUMMED
    ///     columns, not the sum of the two maxima.
    ///   * gimbals: per module, the columns per degree and per kN at the rest pose (gimbal_authority_v1) over the
    ///     box [xMin, xMax] x [yMin, yMax] (deg, limiter applied), times the module's thrust at full throttle
    ///     (kN). A linear function on a box is extreme at a corner: x* = xMax when s colX_a &gt; 0, else xMin (the
    ///     same for y). Every module is commanded on its own (AttitudeV1 allocates per module): the family is the
    ///     sum of the modules' extremes.
    ///   * the total: gimbals plus the RCS-and-wheels combination. The control surfaces are NOT in it (q and Mach
    ///     dependent, KSP's own estimate: unmodeled, EffectorRegistry), they are published apart.
    /// Pressure: an RCS nozzle's thrust is proportional to its exhaust velocity, realISP x G x ispMult (ModuleRCS.
    /// CalculateThrust, decompiled), realISP = atmosphereCurve(p): the columns at another pressure are the columns
    /// now times Isp(p) / realISP (IspScale). An engine's full thrust at p is ModuleEngines.MaxThrustOutputAtm.
    /// </summary>
    internal static class Authority
    {
        internal const int Protocol = 1;
        internal const int Schema = 1;

        internal const int HeaderStride = 22;
        internal const int FamilyStride = 28;
        internal const int ModuleStride = 15;

        // Families (row order of the table).
        internal const int FamilyGimbal = 0;
        internal const int FamilyRcs = 1;
        internal const int FamilyWheel = 2;
        internal const int FamilySurface = 3;
        internal const int FamilyTotal = 4;          // gimbals + (RCS and wheels on their shared command)
        internal const int FamilyCount = 5;

        internal static readonly string[] FamilyNames = { "gimbal", "rcs", "wheel", "surface", "total" };

        /// <summary>
        /// The torque vectors of a family or a module: 18 values, the vector realizing the authority of body axis
        /// a in sense s at [Index (a, s) .. + 2]; s 0 positive, 1 negative.
        /// </summary>
        internal const int VectorCount = 18;

        internal static int Index (int axis, int sense)
        {
            return 3 * (2 * axis + sense);
        }

        /// <summary>
        /// The two senses of every body axis of a ctrlState column set: the candidates bPos (command +1) and
        /// -bNeg (command -1) of the command axis a, the better one for each sense, ADDED into vectors (18).
        /// Columns as AttitudeGeometry writes them: torque component r of command axis a at [3a + r].
        /// Non-finite columns count as zero.
        /// </summary>
        internal static void AddCtrl (double[] bPos, double[] bNeg, double[] vectors)
        {
            for (int a = 0; a < 3; a++) {
                for (int s = 0; s < 2; s++) {
                    double sign = s == 0 ? 1.0 : -1.0;
                    double plus = Finite (bPos [3 * a + a]) * sign;
                    double minus = -Finite (bNeg [3 * a + a]) * sign;
                    int k = Index (a, s);
                    if (plus >= minus && plus > 0.0) {
                        for (int r = 0; r < 3; r++)
                            vectors [k + r] += Finite (bPos [3 * a + r]);
                    } else if (minus > 0.0) {
                        for (int r = 0; r < 3; r++)
                            vectors [k + r] -= Finite (bNeg [3 * a + r]);
                    }
                }
            }
        }

        /// <summary>
        /// One gimbal module: columns per degree per kN (colX, colY, body), its box in degrees and its thrust (kN);
        /// for every axis and sense the box corner that is extreme on that axis, its torque ADDED into vectors (18).
        /// A box that does not contain 0 is taken as it is (the corner is still the extreme). Nothing is added for
        /// a thrust that is not positive and finite.
        /// </summary>
        internal static void AddGimbal (double[] colX, double[] colY, double xMin, double xMax, double yMin,
            double yMax, double thrustKn, double[] vectors)
        {
            if (!(thrustKn > 0.0) || double.IsInfinity (thrustKn))
                return;
            for (int a = 0; a < 3; a++) {
                for (int s = 0; s < 2; s++) {
                    double sign = s == 0 ? 1.0 : -1.0;
                    double cx = Finite (colX [a]), cy = Finite (colY [a]);
                    double x = sign * cx > 0.0 ? xMax : (sign * cx < 0.0 ? xMin : 0.0);
                    double y = sign * cy > 0.0 ? yMax : (sign * cy < 0.0 ? yMin : 0.0);
                    x = Finite (x);
                    y = Finite (y);
                    // The corner must improve on the neutral (an asymmetric box may not contain 0).
                    if (sign * (cx * x + cy * y) <= 0.0)
                        continue;
                    int k = Index (a, s);
                    for (int r = 0; r < 3; r++)
                        vectors [k + r] += thrustKn * (Finite (colX [r]) * x + Finite (colY [r]) * y);
                }
            }
        }

        /// <summary>The authority per axis and sense from the vectors: pos[a] = +tau_a of (a, +), neg[a] = -tau_a of (a, -).</summary>
        internal static void Senses (double[] vectors, double[] pos, double[] neg)
        {
            for (int a = 0; a < 3; a++) {
                pos [a] = Math.Max (0.0, vectors [Index (a, 0) + a]);
                neg [a] = Math.Max (0.0, -vectors [Index (a, 1) + a]);
            }
        }

        /// <summary>
        /// The scale of an RCS module's columns at another pressure: Isp(p) / realISP. 1 when the pressure is
        /// the current one (ispAt NaN) or when either Isp is not positive and finite (the columns are kept).
        /// </summary>
        internal static double IspScale (double ispNow, double ispAt)
        {
            if (double.IsNaN (ispAt))
                return 1.0;
            if (!(ispNow > 0.0) || double.IsInfinity (ispNow) || !(ispAt >= 0.0) || double.IsInfinity (ispAt))
                return 1.0;
            return ispAt / ispNow;
        }

        /// <summary>Adds the 9 values of src times scale into dst.</summary>
        internal static void AddScaled (double[] src, double scale, double[] dst)
        {
            for (int k = 0; k < 9; k++)
                dst [k] += scale * Finite (src [k]);
        }

        /// <summary>
        /// One family or module row: family, part flightID, part persistentId, module index, usable, status,
        /// pos (3), neg (3), three extras (ModuleStride values). The vectors give pos and neg.
        /// </summary>
        internal static void ModuleRow (System.Collections.Generic.List<double> rows, int family, double flightId,
            double persistentId, double moduleIndex, bool usable, int status, double[] vectors, double extra0,
            double extra1, double extra2)
        {
            var pos = new double[3];
            var neg = new double[3];
            Senses (vectors, pos, neg);
            rows.Add (family);
            rows.Add (flightId);
            rows.Add (persistentId);
            rows.Add (moduleIndex);
            rows.Add (usable ? 1.0 : 0.0);
            rows.Add (status);
            for (int a = 0; a < 3; a++)
                rows.Add (pos [a]);
            for (int a = 0; a < 3; a++)
                rows.Add (neg [a]);
            rows.Add (extra0);
            rows.Add (extra1);
            rows.Add (extra2);
        }

        /// <summary>One family row (FamilyStride values): family, modules, usable modules, status, pos, neg, the 18 vectors.</summary>
        internal static void FamilyRow (System.Collections.Generic.List<double> rows, int family, int modules,
            int usable, int status, double[] vectors)
        {
            var pos = new double[3];
            var neg = new double[3];
            Senses (vectors, pos, neg);
            rows.Add (family);
            rows.Add (modules);
            rows.Add (usable);
            rows.Add (modules == 0 ? EffectorRegistry.StatusAbsent : status);
            for (int a = 0; a < 3; a++)
                rows.Add (pos [a]);
            for (int a = 0; a < 3; a++)
                rows.Add (neg [a]);
            for (int k = 0; k < VectorCount; k++)
                rows.Add (vectors [k]);
        }

        /// <summary>The worse of two statuses where Absent (-1) is the best (EffectorRegistry.Worse).</summary>
        internal static int Worse (int a, int b)
        {
            return EffectorRegistry.Worse (a, b);
        }

        static double Finite (double v)
        {
            return double.IsNaN (v) || double.IsInfinity (v) ? 0.0 : v;
        }
    }
}
