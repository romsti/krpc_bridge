using System;
using System.Collections.Generic;
using KRPC.Bridge.Core;
using KRPC.Bridge.Model;
using UnityEngine;

namespace KRPC.Bridge.Control
{
    /// <summary>
    /// conn.control.authority_v1 (B-1), the game side: the control authority of a loaded vessel per body
    /// axis and per sense, by family (gimbals, RCS, reaction wheels, control surfaces) and in total, with one row
    /// per effector module. The rules are pure (Model/Authority.cs); the columns are the ones AttitudeV1 builds
    /// every step, from the same functions:
    ///   * gimbals: gimbal_authority_v1 (GimbalAuthorityRead: columns per degree and per kN at the rest pose of
    ///     the pivots, the box with its limiter), times the part's engines' full thrust at the pressure,
    ///     ModuleEngines.MaxThrustOutputAtm (stock: thrust limiter, Isp at the pressure, the flow multipliers;
    ///     an engine need not be lit: this is the authority it gives once lit at full throttle);
    ///   * RCS: AttitudeGeometry.AddRcsColumns (ModuleRCS.FixedUpdate's single-axis firing at full thrust, Isp
    ///     now), scaled by EffectorRegistry.RcsScale in precision mode and by Isp(p) / realISP at another pressure;
    ///   * reaction wheels: AttitudeGeometry.AddWheel (PitchTorque, RollTorque, YawTorque x authorityLimiter; the
    ///     wheels driven by the autopilot path only, actuatorModeCycle 0);
    ///   * control surfaces: AttitudeGeometry.AddSurface (KSP's GetPotentialTorque at the current q and Mach;
    ///     unmodeled, out of the total).
    /// Read-only: nothing is written, nothing is armed; the vessel need not be the active one.
    /// </summary>
    internal static class AuthorityRead
    {
        const double KpaPerAtm = 101.325;

        /// <summary>The answer (see docs/services/authority_v1.md). "" = the active vessel.</summary>
        internal static IList<double> Read (string persistentId, double pressureAtm)
        {
            Vessel v;
            uint pid;
            if (string.IsNullOrEmpty (persistentId)) {
                v = FlightGlobals.ActiveVessel;
                pid = v != null ? v.persistentId : 0u;
                if (v != null && !v.loaded)
                    v = null;
            } else {
                pid = VesselLookup.ParsePersistentId (persistentId);
                v = VesselLookup.FindLoaded (pid);
            }
            bool given = pressureAtm >= 0.0 && !double.IsInfinity (pressureAtm);
            var reference = v != null ? v.ReferenceTransform : null;
            bool found = v != null && reference != null;

            var vectors = new double[Authority.FamilyCount][];
            for (int f = 0; f < Authority.FamilyCount; f++)
                vectors [f] = new double[Authority.VectorCount];
            var modules = new int[Authority.FamilyCount];
            var usable = new int[Authority.FamilyCount];
            var status = new int[Authority.FamilyCount];
            for (int f = 0; f < Authority.FamilyCount; f++)
                status [f] = EffectorRegistry.StatusAbsent;
            var rows = new List<double> ();
            int rowCount = 0;
            var ctrlPos = new double[9];
            var ctrlNeg = new double[9];
            double engineFull = 0.0, engineNow = 0.0;
            bool precision = FlightInputHandler.fetch != null && FlightInputHandler.fetch.precisionMode;

            if (found) {
                Vector3 com = v.CurrentCoM;
                rowCount += Gimbals (v, persistentId, given, pressureAtm, vectors, modules, usable, status, rows);
                var mPos = new double[9];
                var mNeg = new double[9];
                var wheelScratch = new double[3];
                for (int p = 0; p < v.parts.Count; p++) {
                    var part = v.parts [p];
                    if (part == null)
                        continue;
                    for (int m = 0; m < part.Modules.Count; m++) {
                        var module = part.Modules [m];
                        var engine = module as ModuleEngines;
                        if (engine != null) {
                            engineFull += FullThrust (engine, part, given, pressureAtm);
                            engineNow += Finite (engine.finalThrust);
                            continue;
                        }
                        var rcs = module as ModuleRCS;
                        if (rcs != null) {
                            Clear (mPos, mNeg);
                            AttitudeGeometry.AddRcsColumns (rcs, com, reference, precision, mPos, mNeg);
                            bool contributes = Contributes (mPos, mNeg);
                            double ispAt = given && rcs.atmosphereCurve != null
                                ? (double)rcs.atmosphereCurve.Evaluate ((float)pressureAtm) : double.NaN;
                            double scale = EffectorRegistry.RcsScale (precision, rcs.useLever, rcs.precisionFactor)
                                * Authority.IspScale (rcs.realISP, ispAt);
                            int st = EffectorRegistry.RcsStatus (precision, rcs.useLever, rcs.precisionFactor,
                                rcs.fullThrust);
                            var own = new double[Authority.VectorCount];
                            var sPos = new double[9];
                            var sNeg = new double[9];
                            Authority.AddScaled (mPos, scale, sPos);
                            Authority.AddScaled (mNeg, scale, sNeg);
                            Authority.AddCtrl (sPos, sNeg, own);
                            Authority.ModuleRow (rows, Authority.FamilyRcs, part.flightID, part.persistentId, m,
                                contributes, st, own, rcs.realISP, given ? ispAt : (double)rcs.realISP, scale);
                            rowCount++;
                            modules [Authority.FamilyRcs]++;
                            if (contributes) {
                                usable [Authority.FamilyRcs]++;
                                status [Authority.FamilyRcs] = Authority.Worse (status [Authority.FamilyRcs], st);
                                Authority.AddScaled (sPos, 1.0, ctrlPos);
                                Authority.AddScaled (sNeg, 1.0, ctrlNeg);
                                Authority.AddCtrl (sPos, sNeg, vectors [Authority.FamilyRcs]);
                            }
                            continue;
                        }
                        var wheel = module as ModuleReactionWheel;
                        if (wheel != null) {
                            Clear (mPos, mNeg);
                            wheelScratch [0] = wheelScratch [1] = wheelScratch [2] = 0.0;
                            bool active = AttitudeGeometry.AddWheel (wheel, wheelScratch, mPos, mNeg);
                            bool contributes = active && Contributes (mPos, mNeg);
                            var own = new double[Authority.VectorCount];
                            Authority.AddCtrl (mPos, mNeg, own);
                            Authority.ModuleRow (rows, Authority.FamilyWheel, part.flightID, part.persistentId, m,
                                contributes, EffectorRegistry.StatusExact, own, wheel.authorityLimiter,
                                wheel.actuatorModeCycle, (double)(int)wheel.wheelState);
                            rowCount++;
                            modules [Authority.FamilyWheel]++;
                            if (contributes) {
                                usable [Authority.FamilyWheel]++;
                                status [Authority.FamilyWheel] = Authority.Worse (status [Authority.FamilyWheel],
                                    EffectorRegistry.StatusExact);
                                Authority.AddScaled (mPos, 1.0, ctrlPos);
                                Authority.AddScaled (mNeg, 1.0, ctrlNeg);
                                Authority.AddCtrl (mPos, mNeg, vectors [Authority.FamilyWheel]);
                            }
                            continue;
                        }
                        var surface = module as ModuleControlSurface;
                        if (surface != null) {
                            Clear (mPos, mNeg);
                            bool contributes = AttitudeGeometry.AddSurface (surface, mPos, mNeg);
                            var own = new double[Authority.VectorCount];
                            Authority.AddCtrl (mPos, mNeg, own);
                            Authority.ModuleRow (rows, Authority.FamilySurface, part.flightID, part.persistentId, m,
                                contributes, EffectorRegistry.StatusUnmodeled, own,
                                AttitudeGeometry.SurfaceAnsweredAxes (surface), surface.authorityLimiter,
                                surface.ctrlSurfaceRange);
                            rowCount++;
                            modules [Authority.FamilySurface]++;
                            if (contributes) {
                                usable [Authority.FamilySurface]++;
                                status [Authority.FamilySurface] = EffectorRegistry.StatusUnmodeled;
                                Authority.AddCtrl (mPos, mNeg, vectors [Authority.FamilySurface]);
                            }
                        }
                    }
                }
                // The total: the gimbals, and the RCS and wheels on their ONE shared command (summed columns).
                for (int k = 0; k < Authority.VectorCount; k++)
                    vectors [Authority.FamilyTotal] [k] = vectors [Authority.FamilyGimbal] [k];
                Authority.AddCtrl (ctrlPos, ctrlNeg, vectors [Authority.FamilyTotal]);
                int total = EffectorRegistry.StatusAbsent;
                for (int f = 0; f < Authority.FamilySurface; f++) {
                    modules [Authority.FamilyTotal] += modules [f];
                    usable [Authority.FamilyTotal] += usable [f];
                    if (usable [f] > 0)
                        total = Authority.Worse (total, status [f]);
                }
                status [Authority.FamilyTotal] = total;
            }

            var o = new List<double> (Authority.HeaderStride + Authority.FamilyCount * Authority.FamilyStride + rows.Count);
            o.Add (Authority.Protocol);
            o.Add (Authority.Schema);
            o.Add (pid);
            o.Add (found ? 1.0 : 0.0);
            o.Add (Ut ());
            o.Add (found ? (given ? pressureAtm : v.staticPressurekPa / KpaPerAtm) : double.NaN);
            o.Add (given ? 1.0 : 0.0);
            o.Add (found ? v.mach : double.NaN);
            o.Add (found ? v.dynamicPressurekPa * 1000.0 : double.NaN);
            o.Add (precision ? 1.0 : 0.0);
            Vector3 moi = found ? v.MOI : new Vector3 (float.NaN, float.NaN, float.NaN);
            o.Add (moi.x * Frames.TonneToKilogram);
            o.Add (moi.y * Frames.TonneToKilogram);
            o.Add (moi.z * Frames.TonneToKilogram);
            Vector3 comBody = found
                ? reference.InverseTransformDirection (AttitudeGeometry.Sub (v.CurrentCoM, reference.position))
                : new Vector3 (float.NaN, float.NaN, float.NaN);
            o.Add (comBody.x);
            o.Add (comBody.y);
            o.Add (comBody.z);
            o.Add (found ? engineFull : double.NaN);
            o.Add (found ? engineNow : double.NaN);
            o.Add (Authority.FamilyCount);
            o.Add (Authority.FamilyStride);
            o.Add (rowCount);
            o.Add (Authority.ModuleStride);
            for (int f = 0; f < Authority.FamilyCount; f++)
                Authority.FamilyRow (o, f, modules [f], usable [f], status [f], vectors [f]);
            o.AddRange (rows);
            return o;
        }

        /// <summary>
        /// The gimbal modules, from gimbal_authority_v1's answer for the same vessel: one row each, the family's
        /// vectors. Returns the number of rows.
        /// </summary>
        static int Gimbals (Vessel v, string persistentId, bool given, double pressureAtm, double[][] vectors,
            int[] modules, int[] usable, int[] status, List<double> rows)
        {
            var g = GimbalAuthorityRead.Read (persistentId);
            int count = (int)g [5], stride = (int)g [6];
            if (g.Count < GimbalAuthorityRead.HeaderStride + count * stride || stride < GimbalAuthorityRead.ModuleStride)
                return 0;
            var colX = new double[3];
            var colY = new double[3];
            int written = 0;
            for (int i = 0; i < count; i++) {
                int b = GimbalAuthorityRead.HeaderStride + i * stride;
                uint flightId = (uint)g [b];
                int ordinal = (int)g [b + 2];
                bool mapped = g [b + 4] == 1.0, live = g [b + 5] == 1.0;
                double xMin = g [b + 7], xMax = g [b + 8], yMin = g [b + 9], yMax = g [b + 10];
                for (int r = 0; r < 3; r++) {
                    colX [r] = g [b + 13 + r];
                    colY [r] = g [b + 16 + r];
                }
                Part part = null;
                for (int p = 0; p < v.parts.Count && part == null; p++)
                    if (v.parts [p] != null && v.parts [p].flightID == flightId)
                        part = v.parts [p];
                double full = 0.0, now = 0.0;
                int moduleIndex = -1;
                if (part != null) {
                    int seen = 0;
                    for (int m = 0; m < part.Modules.Count; m++) {
                        var engine = part.Modules [m] as ModuleEngines;
                        if (engine != null) {
                            full += FullThrust (engine, part, given, pressureAtm);
                            now += Finite (engine.finalThrust);
                        }
                        if (part.Modules [m] is ModuleGimbal) {
                            if (seen == ordinal)
                                moduleIndex = m;
                            seen++;
                        }
                    }
                }
                var own = new double[Authority.VectorCount];
                if (live)
                    Authority.AddGimbal (colX, colY, xMin, xMax, yMin, yMax, full, own);
                bool contributes = live && full > 0.0;
                // A module with non-parallel pivots is published on its linearized free columns: approximate.
                int st = mapped ? EffectorRegistry.StatusApproximate : EffectorRegistry.StatusExact;
                Authority.ModuleRow (rows, Authority.FamilyGimbal, flightId, g [b + 1], moduleIndex, contributes, st,
                    own, full, now, mapped ? 1.0 : 0.0);
                written++;
                modules [Authority.FamilyGimbal]++;
                if (contributes) {
                    usable [Authority.FamilyGimbal]++;
                    status [Authority.FamilyGimbal] = Authority.Worse (status [Authority.FamilyGimbal], st);
                    for (int k = 0; k < Authority.VectorCount; k++)
                        vectors [Authority.FamilyGimbal] [k] += own [k];
                }
            }
            return written;
        }

        /// <summary>
        /// The engine's full thrust (kN) at the pressure: KSP's ModuleEngines.MaxThrustOutputAtm (thrust limiter,
        /// Isp at the pressure, the flow multipliers at the part's density and Mach now). The part's own static
        /// pressure when none is given.
        /// </summary>
        static double FullThrust (ModuleEngines engine, Part part, bool given, double pressureAtm)
        {
            try {
                double p = given ? pressureAtm : part.staticPressureAtm;
                return Finite (engine.MaxThrustOutputAtm (false, true, (float)p, 310.0, part.atmDensity));
            } catch (Exception) {
                return 0.0;
            }
        }

        static void Clear (double[] a, double[] b)
        {
            for (int k = 0; k < 9; k++) {
                a [k] = 0.0;
                b [k] = 0.0;
            }
        }

        static bool Contributes (double[] a, double[] b)
        {
            for (int k = 0; k < 9; k++)
                if (a [k] != 0.0 || b [k] != 0.0)
                    return true;
            return false;
        }

        static double Finite (double v)
        {
            return double.IsNaN (v) || double.IsInfinity (v) ? 0.0 : v;
        }

        static double Ut ()
        {
            try {
                return Planetarium.fetch != null ? Planetarium.GetUniversalTime () : double.NaN;
            } catch (Exception) {
                return double.NaN;
            }
        }
    }
}
