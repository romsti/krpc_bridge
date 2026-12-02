using System;

namespace KRPC.Bridge.Model
{
    // -----------------------------------------------------------------------------------
    // AttitudeV1 control law, PURE maths. No Unity, no KSP, no kRPC type in this file:
    // it is compiled three times - the real plugin (net472), the stub type-check
    // (build/verify) and the standalone test harness (build/tests), which also writes the
    // golden vectors replayed by the client's Python mirror.
    //
    // Keep the arithmetic ORDER of every expression unchanged when editing: the Python
    // mirror repeats it operation by operation, and the golden test compares the two.
    //
    // Frame: vessel body (x right = pitch axis, y nose = roll axis, z bottom = yaw axis),
    // the frame of Vessel.angularVelocity, Vessel.MOI and every torque below.
    //
    // Law, per body axis:
    //   H(z)  same 2nd-order low-pass on the measured omega_dot AND on the realized torque
    //   alpha = sum_j |B_aj| * span_j / I_a                       (authority, every tick;
    //           a gimbal module mapped per pivot counts its unclamped columns)
    //   w_r   = sat_wmax( sign(e) * min(K_lin |e|, sqrt(2 eta alpha |e|)) ) + w_ff - w_pch
    //   nu    = w_dot_ff + K_w (w_r - w),  |nu| <= alpha
    //   dM_d  = I (nu - w_dot_f)            M_d = M_f + dM_d      (torque-form INDI)
    //   du    = argmin |W_v (B du - (M_d - M))|^2 + gamma |W_u (u0 + du - u_pref)|^2
    //           lb <= du <= ub, active set, warm start
    //           W_v = w_axis / I (errors in rad/s^2); W_u,j = priority_j * e_j / span_j,
    //           e_j = |W_v B_j| span_j the acceleration of actuator j at full span: the
    //           regularization costs gamma * (own effect)^2, whatever the vessel size
    //   nu_h  = I^-1 (M_d - M - B du)       unrealizable part; w_pch integrates it (PCH)
    //   guards per axis a (M3): |r_f,a| > 0.5 alpha_a for 1 s ; |w_a| > 1.5 x (the
    //           largest AutoPilot limit on that axis over the last second, or the law's
    //           previous |w_r,a| if larger: M4) for 0.5 s ; |nu_h,a| / alpha_a > 0.9 for
    //           1 s. The vessel-wide guards of M2 stay published for comparison; an armed
    //           loop falls back on these, on its armed axes only (AttitudeWrite.cs).
    //
    // The allocation target is M_d - M (M = realized torque, unfiltered), which is the
    // torque-form INDI command M_f + I (nu - w_dot_f) expressed as an increment from the
    // realized actuator state u0: the filter lag of M_f is compensated, as in synchronized
    // INDI (Smeur 2016).
    //
    // Lot 3, 3.1 (born false, AttitudeInput.UseTorqueFree): with control surfaces as an actuator,
    // the allocation target is M_d - M - M_free, M_free the torque increment the surfaces make in
    // this step toward the target of the SERVED command (rate-limited actuators: the increments
    // start from the measured deflections, Grondman 2018; Steffensen 2023). Without the flag the
    // arithmetic above is untouched (the Python mirror and the golden vectors do not see it).
    //
    // Option 128 (born 0, AttitudeInput.TrimNullColumns; option 128 of AttitudeOptionsV1): a column
    // whose own effect at full span e_j is below EffectFloor moves no torque at all (a gimbal with
    // no thrust). Its regularization weight was the floor's, sqrt(gamma) priority 1e-9 / span ~
    // 1e-12: its KKT multiplier, ~1e-24 per degree, never passed KktTolerance, so the active set
    // kept a dead gimbal at the bound it reached under thrust (the super hope's coast: 33 % of the
    // time at a stop; the heavy booster's descent ignition: 78-100 % of the travel, a 1-3.7 MN.m
    // kick). For the first TrimNullColumns columns (the gimbals') such a column gets the zero-span
    // weight, sqrt(gamma): decoupled from every torque row, the WLS then puts it exactly at u_pref
    // (neutral) within its box. The mirror and golden vectors of the option: attitude_v1_golden_trim.json.
    //
    // Option 1024 (born false, AttitudeInput.RollTargetValid; option 1024 of AttitudeOptionsV1): the ROLL POINTED. The
    // roll axis was rate damping only (w_s = 0 on body y): to align the roll (the tower's pins at a catch), the
    // client handed the roll to the kRPC AutoPilot, which aligned it from 14 to 39 deg at RCS +-1 while the lateral
    // force fell to 0.28-0.40 of its authority. With the input, Error[1] is the roll error (RollError: the
    // rotation about the nose that brings the roof, -z, onto the roll target's part across the nose) and the roll
    // gets the square-root reference of the other axes, on its own authority and its own AutoPilot limit
    // (OmegaMaxAxis[1], else OmegaMax): w_r,y = sat(sign(e) min(K_lin |e|, sqrt(2 eta alpha_y |e|))) + w_ff - w_pch,
    // nu_y = w_dot_ff + K_w,roll (w_r,y - w_y). The same allocation serves it, beside the translation's columns.
    // Without the input every expression is the one above, bit for bit. Golden vectors: attitude_v1_golden_roll.json.
    // -----------------------------------------------------------------------------------

    /// <summary>Gains and weights of the AttitudeV1 law. Born with the plan R2 values.</summary>
    internal sealed class AttitudeGains
    {
        internal double FilterOmegaC = 18.0;      // rad/s, 2nd-order low-pass of H(z)
        internal double FilterZeta = 0.7;
        internal double KOmegaPitchYaw = 3.0;     // 1/s  ~ 1/(3 tau_gimbal)
        internal double KOmegaRoll = 2.0;         // 1/s  roll: rate damping only
        internal double KLin = 0.75;              // 1/s  ~ K_omega / 4
        internal double Eta = 0.6;                // fraction of authority for braking
        internal double TauPch = 1.0;             // s    leak of the hedge integral
        internal double Gamma = 1e-4;             // regularization, relative to own effect^2
        internal double EffectFloor = 1e-9;       // rad/s^2: keeps a dead actuator regularized
        internal double WvPitchYaw = 1.0;         // torque-error weights (per unit accel)
        internal double WvRoll = 0.3;
        internal double AlphaFloor = 1e-6;        // rad/s^2
        internal double OmegaMaxDefault = 1.0;    // rad/s, kRPC AutoPilot default
        internal double TauResidual = 0.2;        // s, residual guard filter
        internal int MaxIterations = 20;
        // Per-axis guards (M3): an armed loop falls back on these, on its armed axes only.
        // Replayed on flight B (a recorded flight): no trigger where the AutoPilot
        // held its attitude; left only in the flip, the RCS-vs-aero stall and the tumble.
        internal double GuardResidualRatio = 0.5;     // |r_f,a| > ratio * alpha_a ...
        internal double GuardResidualSeconds = 1.0;   // ... for longer than this
        internal double GuardOmegaRatio = 1.5;        // |w_a| > ratio * w_max,a (AP's limit) ...
        internal double GuardOmegaSeconds = 0.5;
        // M4 : the omega limit is RELATIVE - the largest AP limit of the last second, or the
        // law's own |w_r| of the previous tick if larger. The AP cap (B1.2) moves down as
        // the target nears while the vessel still turns: flight B, |w_x| / w_max reached 2.8
        // between 500 and 100 m with the AP holding 1.1 deg.
        internal double GuardOmegaPeakSeconds = 1.0;
        internal double GuardSaturationRatio = 0.9;   // |nu_h,a| / alpha_a > ratio ...
        internal double GuardSaturationSeconds = 1.0;
    }

    /// <summary>Direct-form-I biquad, three independent axes, same coefficients.</summary>
    internal sealed class Biquad3
    {
        internal double B0, B1, B2, A1, A2;
        internal double Dt = -1.0, OmegaC = -1.0, Zeta = -1.0;
        internal bool Primed;
        internal readonly double[] X1 = new double[3];
        internal readonly double[] X2 = new double[3];
        internal readonly double[] Y1 = new double[3];
        internal readonly double[] Y2 = new double[3];

        /// <summary>Tustin with prewarping at omegaC. Recomputed only when a parameter moves.</summary>
        internal void Configure (double dt, double omegaC, double zeta)
        {
            if (dt == Dt && omegaC == OmegaC && zeta == Zeta)
                return;
            Dt = dt;
            OmegaC = omegaC;
            Zeta = zeta;
            double k = omegaC / Math.Tan (omegaC * dt / 2.0);
            double k2 = k * k;
            double w2 = omegaC * omegaC;
            double a0 = k2 + 2.0 * zeta * omegaC * k + w2;
            B0 = w2 / a0;
            B1 = 2.0 * w2 / a0;
            B2 = w2 / a0;
            A1 = (2.0 * w2 - 2.0 * k2) / a0;
            A2 = (k2 - 2.0 * zeta * omegaC * k + w2) / a0;
            Primed = false;
        }

        internal void Reset ()
        {
            Primed = false;
        }

        /// <summary>
        /// moves the filter's whole memory (inputs and outputs) by `delta` per axis, as if
        /// its input had always carried that constant offset: with a unit DC gain (B0 + B1 + B2 =
        /// 1 + A1 + A2) the output moves by exactly delta and keeps moving as before. Nothing when
        /// not primed (the next sample primes it anyway).
        /// </summary>
        internal void Shift (double[] delta)
        {
            if (!Primed)
                return;
            for (int a = 0; a < 3; a++) {
                X1 [a] += delta [a];
                X2 [a] += delta [a];
                Y1 [a] += delta [a];
                Y2 [a] += delta [a];
            }
        }

        /// <summary>Filters x (3 values) into y. The first sample primes the steady state.</summary>
        internal void Step (double[] x, double[] y)
        {
            if (!Primed) {
                for (int a = 0; a < 3; a++) {
                    X1 [a] = x [a];
                    X2 [a] = x [a];
                    Y1 [a] = x [a];
                    Y2 [a] = x [a];
                }
                Primed = true;
            }
            for (int a = 0; a < 3; a++) {
                double v = B0 * x [a] + B1 * X1 [a] + B2 * X2 [a] - A1 * Y1 [a] - A2 * Y2 [a];
                X2 [a] = X1 [a];
                X1 [a] = x [a];
                Y2 [a] = Y1 [a];
                Y1 [a] = v;
                y [a] = v;
            }
        }
    }

    /// <summary>Everything the law remembers from one tick to the next, per vessel.</summary>
    internal sealed class AttitudeLawState
    {
        internal readonly Biquad3 FilterOmegaDot = new Biquad3 ();
        internal readonly Biquad3 FilterTorque = new Biquad3 ();
        internal readonly double[] OmegaPch = new double[3];
        internal bool HavePrevious;
        internal readonly double[] PrevOmegaDotF = new double[3];
        internal readonly double[] PrevTorqueF = new double[3];
        internal bool HaveResidualF;
        internal readonly double[] ResidualF = new double[3];
        internal int[] ActiveSet = new int[0];
        internal double ResidualHighSeconds;
        internal double SaturationHighSeconds;
        // Per-axis guard timers (M3), seconds the condition has held.
        internal readonly double[] AxisResidualHigh = new double[3];
        internal readonly double[] AxisOmegaHigh = new double[3];
        internal readonly double[] AxisSaturationHigh = new double[3];
        // M4 : peak of the AP limit over GuardOmegaPeakSeconds, its age, and the previous w_r.
        internal readonly double[] OmegaMaxPeak = new double[3];
        internal readonly double[] OmegaMaxPeakAge = new double[3];
        internal readonly double[] PrevOmegaRef = new double[3];

        internal void Reset ()
        {
            FilterOmegaDot.Reset ();
            FilterTorque.Reset ();
            for (int a = 0; a < 3; a++) {
                OmegaPch [a] = 0.0;
                PrevOmegaDotF [a] = 0.0;
                PrevTorqueF [a] = 0.0;
                ResidualF [a] = 0.0;
            }
            HavePrevious = false;
            HaveResidualF = false;
            ActiveSet = new int[0];
            ResidualHighSeconds = 0.0;
            SaturationHighSeconds = 0.0;
            ResetAxisGuards ();
        }

        /// <summary>
        /// the realized torque M the next Step receives changes DEFINITION by `delta` (N.m,
        /// body): control surfaces enter or leave the law's M (their realized torque, which acted
        /// all along, was outside M and seen only through the measured acceleration). The torque
        /// filter's memory and the previous filtered torque move by delta, as if the new definition
        /// had always held at its present value: M_f follows M at once, so neither the allocation
        /// target M_d - M nor the INDI residual (delta of M_f) takes the step -- without it the
        /// target jumps by -delta and relaxes over H(z)'s time (tenths of a second). The
        /// approximation is the constant past: the surfaces' own torque history within the
        /// filter's memory is not kept. Nothing to move before the first filtered step.
        /// </summary>
        internal void ShiftTorque (double[] delta)
        {
            if (!FilterTorque.Primed)
                return;
            FilterTorque.Shift (delta);
            if (HavePrevious)
                for (int a = 0; a < 3; a++)
                    PrevTorqueF [a] += delta [a];
        }

        internal void ResetAxisGuards ()
        {
            for (int a = 0; a < 3; a++) {
                AxisResidualHigh [a] = 0.0;
                AxisOmegaHigh [a] = 0.0;
                AxisSaturationHigh [a] = 0.0;
                OmegaMaxPeak [a] = 0.0;
                OmegaMaxPeakAge [a] = 0.0;
                PrevOmegaRef [a] = 0.0;
            }
        }
    }

    /// <summary>One tick of input. Arrays are reused; N is the actuator count.</summary>
    internal sealed class AttitudeInput
    {
        internal double Dt;
        internal readonly double[] Omega = new double[3];
        internal readonly double[] OmegaDotMeasured = new double[3];
        internal bool OmegaDotValid;              // false: tick gap, filters restart
        internal readonly double[] Torque = new double[3];    // realized, N.m
        internal readonly double[] Inertia = new double[3];   // kg.m^2, diagonal
        internal bool ReferenceValid;
        internal readonly double[] Error = new double[3];     // pointing error rotation vector, rad
        internal readonly double[] OmegaFf = new double[3];
        internal readonly double[] OmegaDotFf = new double[3];
        internal double OmegaMax;                 // <= 0: gains default
        internal readonly double[] OmegaMaxAxis = new double[3];  // AP limit per axis, <= 0: OmegaMax
        internal int N;
        internal double[] B = new double[0];      // column j of axis a at [a * N + j]
        internal double[] U0 = new double[0];
        internal double[] UMin = new double[0];
        internal double[] UMax = new double[0];
        internal double[] UPref = new double[0];
        internal double[] Priority = new double[0];   // >= 1: higher = used last
        // columns of the AUTHORITY sum (alpha), same layout as B, read only when
        // UseBAuthority (a gimbal module mapped per pivot this tick): its columns with no pivot
        // at its bound; every other column a copy of B. False: alpha from B, unchanged.
        internal double[] BAuthority = new double[0];
        internal bool UseBAuthority;
        // Lot 3, 3.1 (SurfaceModelV1, armed): the torque increment (N.m, body) the actuators make
        // this step WITHOUT any new command -- the control surfaces still slewing toward the
        // target of the served ctrlState. Subtracted from the allocation target when
        // UseTorqueFree (born false: the allocation target is then M_d - M, unchanged).
        internal readonly double[] TorqueFree = new double[3];
        internal bool UseTorqueFree;
        // Option 128 (born 0): the leading columns whose null effect gets the zero-span weight toward
        // UPref (see the header). 0: the regularization of before, bit for bit.
        internal int TrimNullColumns;
        // Option 1024 (born false): Error[1] is a roll error (RollError) the roll reference follows (see the header).
        // False: the roll is rate damping, as before.
        internal bool RollTargetValid;

        internal void Resize (int n)
        {
            if (N == n && B.Length == 3 * n)
                return;
            N = n;
            B = new double[3 * n];
            BAuthority = new double[3 * n];
            U0 = new double[n];
            UMin = new double[n];
            UMax = new double[n];
            UPref = new double[n];
            Priority = new double[n];
        }
    }

    /// <summary>One tick of output. Arrays are reused.</summary>
    internal sealed class AttitudeOutput
    {
        internal bool Computed;                   // reference, law and allocation ran
        internal bool Filtered;                   // H(z), residual and authority ran (no reference needed)
        internal readonly double[] OmegaDotF = new double[3];
        internal readonly double[] TorqueF = new double[3];
        internal readonly double[] Alpha = new double[3];
        internal readonly double[] OmegaSqrt = new double[3];
        internal readonly double[] OmegaRef = new double[3];
        internal readonly double[] OmegaPch = new double[3];
        internal readonly double[] Nu = new double[3];
        internal readonly double[] DeltaTorqueDesired = new double[3];   // I (nu - w_dot_f)
        internal readonly double[] TorqueDesired = new double[3];        // M_f + dM_d
        internal readonly double[] TorqueAllocTarget = new double[3];    // M_d - M
        internal readonly double[] TorqueAllocated = new double[3];      // B du
        internal readonly double[] NuHedge = new double[3];
        internal readonly double[] Residual = new double[3];
        internal readonly double[] ResidualF = new double[3];
        internal double[] DeltaU = new double[0];
        internal double[] U = new double[0];
        internal double[] RegularizationWeight = new double[0];
        internal int[] ActiveSet = new int[0];
        internal int Iterations;
        internal bool Converged;
        internal int ActiveCount;
        internal double SaturationFraction;
        internal bool ResidualGuard;              // |r_f| > 0.5 alpha for more than 1 s
        internal bool SaturationGuard;            // > 50 % saturated for more than 1 s
        internal bool OmegaGuard;                 // |w| > 1.5 w_max
        // Per-axis guards (M3). Unrealized = |nu_h| / alpha, the unrealizable share of the
        // authority (NaN when the law did not run). AxisGuardMask: bit 3a residual, 3a+1
        // omega, 3a+2 saturation, for body axis a (0 x pitch, 1 y roll, 2 z yaw).
        internal readonly double[] Unrealized = new double[3];
        internal readonly double[] OmegaMaxAxis = new double[3];
        internal readonly double[] OmegaGuardLimit = new double[3];   // M4: the relative limit used
        internal readonly bool[] AxisResidualGuard = new bool[3];
        internal readonly bool[] AxisOmegaGuard = new bool[3];
        internal readonly bool[] AxisSaturationGuard = new bool[3];
        internal int AxisGuardMask;
        // columns this step whose null effect got the zero-span weight (0 without the input).
        internal int NullColumnsTrimmed;

        internal void Resize (int n)
        {
            if (DeltaU.Length == n)
                return;
            DeltaU = new double[n];
            U = new double[n];
            RegularizationWeight = new double[n];
            ActiveSet = new int[n];
        }
    }

    /// <summary>Preallocated work space of the allocation (no per-tick garbage in Unity).</summary>
    internal sealed class AttitudeWork
    {
        internal int M, N;
        internal double[] A = new double[0];      // m x n, row-major
        internal double[] Bv = new double[0];     // m
        internal double[] Lb = new double[0];
        internal double[] Ub = new double[0];
        internal double[] X = new double[0];
        internal double[] P = new double[0];
        internal double[] R = new double[0];      // m
        internal double[] G = new double[0];      // n
        internal double[] H = new double[0];      // n x n
        internal double[] L = new double[0];      // n x n
        internal double[] Y = new double[0];      // n
        internal int[] Free = new int[0];
        internal int[] W = new int[0];

        internal void Resize (int m, int n)
        {
            if (M == m && N == n)
                return;
            M = m;
            N = n;
            A = new double[m * n];
            Bv = new double[m];
            Lb = new double[n];
            Ub = new double[n];
            X = new double[n];
            P = new double[n];
            R = new double[m];
            G = new double[n];
            H = new double[n * n];
            L = new double[n * n];
            Y = new double[n];
            Free = new int[n];
            W = new int[n];
        }
    }

    internal static class AttitudeMath
    {
        // Working-set codes of the bounded least squares.
        internal const int SetFree = 0;
        internal const int SetLower = -1;
        internal const int SetUpper = 1;
        internal const int SetFixed = 2;           // lb == ub: never released
        internal const double BoundTolerance = 1e-12;
        internal const double KktTolerance = 1e-12;

        /// <summary>
        /// Pointing error as a body rotation vector: angle * unit(nose x d), nose = +y.
        /// The roll component is zero by construction. d need not be normalized.
        /// </summary>
        internal static bool PointingError (double dx, double dy, double dz, double[] e)
        {
            double n = Math.Sqrt (dx * dx + dy * dy + dz * dz);
            e [0] = 0.0;
            e [1] = 0.0;
            e [2] = 0.0;
            if (!(n > 1e-12) || double.IsInfinity (n))
                return false;
            double ux = dx / n;
            double uy = dy / n;
            double uz = dz / n;
            // nose (0,1,0) x d = (uz, 0, -ux)
            double s = Math.Sqrt (uz * uz + ux * ux);
            double angle = Math.Atan2 (s, uy);
            if (s > 1e-12) {
                e [0] = angle * (uz / s);
                e [2] = angle * (-ux / s);
            } else if (uy < 0.0) {
                // Antipodal: any axis orthogonal to the nose. Pitch, by convention.
                e [0] = Math.PI;
            }
            return true;
        }

        // The smallest part across the nose of a roll target (sin of 0.057 deg): the target reaches the body through
        // Unity's float transforms (relative error ~1e-7, the ground test of 15/10: an up vector along the nose came out
        // 1e-7 across it and pointed a random roll), so the roll error's noise stays under 1e-4 rad.
        internal const double RollTargetMinAcross = 1e-3;

        /// <summary>
        /// the roll error of a roll target u (body frame): the rotation about the nose (+y) that brings the
        /// roof (-z) onto u's part across the nose, atan2(-u_x, -u_z), in (-pi, pi]; a positive rate about +y reduces a
        /// positive error. NaN when u has no usable part across the nose (|(u_x, u_z)| at most RollTargetMinAcross of
        /// |u|) or is not finite.
        /// </summary>
        internal static double RollError (double ux, double uy, double uz)
        {
            double n = Math.Sqrt (ux * ux + uy * uy + uz * uz);
            double s = Math.Sqrt (ux * ux + uz * uz);
            if (!(n > 1e-12) || double.IsInfinity (n) || !(s > RollTargetMinAcross * n))
                return double.NaN;
            return Math.Atan2 (-ux, -uz);
        }

        /// <summary>sign(e) min(kLin |e|, sqrt(2 eta alpha |e|)), saturated at omegaMax.</summary>
        internal static double SqrtReference (double e, double alpha, double eta, double kLin,
            double omegaMax)
        {
            double mag = Math.Abs (e);
            double lin = kLin * mag;
            double sq = Math.Sqrt (2.0 * eta * alpha * mag);
            double w = lin < sq ? lin : sq;
            if (e < 0.0)
                w = -w;
            if (w > omegaMax)
                w = omegaMax;
            if (w < -omegaMax)
                w = -omegaMax;
            return w;
        }

        /// <summary>
        /// One tick of the law. Never throws on finite input; non-finite input leaves
        /// output.Computed false and resets the state.
        /// </summary>
        internal static void Step (AttitudeGains g, AttitudeInput inp, AttitudeLawState st,
            AttitudeWork work, AttitudeOutput o)
        {
            int n = inp.N;
            o.Resize (n);
            o.Computed = false;
            o.Filtered = false;
            // Per-axis guards: an early return publishes none (the old vessel-wide ones
            // keep their M2 behaviour, stale values included, for comparison).
            for (int a = 0; a < 3; a++) {
                o.Unrealized [a] = double.NaN;
                o.OmegaMaxAxis [a] = double.NaN;
                o.OmegaGuardLimit [a] = double.NaN;
                o.AxisResidualGuard [a] = false;
                o.AxisOmegaGuard [a] = false;
                o.AxisSaturationGuard [a] = false;
            }
            o.AxisGuardMask = 0;
            o.NullColumnsTrimmed = 0;
            double dt = inp.Dt;
            if (!(dt > 0.0) || !Finite3 (inp.Omega) || !Finite3 (inp.Torque) ||
                    !Finite3 (inp.Inertia) || !(inp.Inertia [0] > 0.0) ||
                    !(inp.Inertia [1] > 0.0) || !(inp.Inertia [2] > 0.0) ||
                    !FiniteAll (inp.B, 3 * n) || !FiniteAll (inp.U0, n) ||
                    !FiniteAll (inp.UMin, n) || !FiniteAll (inp.UMax, n) ||
                    !FiniteAll (inp.UPref, n) || !FiniteAll (inp.Priority, n)) {
                st.Reset ();
                return;
            }

            // ------------------------------------------------------------- H(z)
            st.FilterOmegaDot.Configure (dt, g.FilterOmegaC, g.FilterZeta);
            st.FilterTorque.Configure (dt, g.FilterOmegaC, g.FilterZeta);
            if (!inp.OmegaDotValid || !Finite3 (inp.OmegaDotMeasured)) {
                // Tick gap: both filters restart together, never one without the other.
                st.FilterOmegaDot.Reset ();
                st.FilterTorque.Reset ();
                st.HavePrevious = false;
                st.HaveResidualF = false;
                st.ResetAxisGuards ();
                return;
            }
            st.FilterOmegaDot.Step (inp.OmegaDotMeasured, o.OmegaDotF);
            st.FilterTorque.Step (inp.Torque, o.TorqueF);

            // ------------------------------------------------------ INDI residual
            IndiResidual (g, inp, st, o, dt);

            // --------------------------------------------------------- authority
            // a mapped gimbal module's local columns fall when its pivots clamp (box
            // corner); its authority reads the unclamped ones (AttitudeInput.BAuthority).
            double[] bAuthority = inp.UseBAuthority && inp.BAuthority.Length >= 3 * n &&
                FiniteAll (inp.BAuthority, 3 * n) ? inp.BAuthority : inp.B;
            for (int a = 0; a < 3; a++) {
                double sum = 0.0;
                for (int j = 0; j < n; j++) {
                    double span = Math.Abs (inp.UMax [j]) > Math.Abs (inp.UMin [j])
                        ? Math.Abs (inp.UMax [j]) : Math.Abs (inp.UMin [j]);
                    sum = sum + Math.Abs (bAuthority [a * n + j]) * span;
                }
                double alpha = sum / inp.Inertia [a];
                o.Alpha [a] = alpha > g.AlphaFloor ? alpha : g.AlphaFloor;
            }

            o.Filtered = true;

            // Guards that do not need a reference.
            double omegaMax = inp.OmegaMax > 0.0 ? inp.OmegaMax : g.OmegaMaxDefault;
            double wNorm = Math.Sqrt (inp.Omega [0] * inp.Omega [0] + inp.Omega [1] * inp.Omega [1]
                + inp.Omega [2] * inp.Omega [2]);
            o.OmegaGuard = wNorm > 1.5 * omegaMax;
            bool residualHigh = false;
            for (int a = 0; a < 3; a++)
                if (Math.Abs (o.ResidualF [a]) > 0.5 * o.Alpha [a])
                    residualHigh = true;
            st.ResidualHighSeconds = residualHigh ? st.ResidualHighSeconds + dt : 0.0;
            o.ResidualGuard = st.ResidualHighSeconds > 1.0;

            // Per-axis guards that do not need a reference (M3).
            for (int a = 0; a < 3; a++) {
                double wMaxAxis = inp.OmegaMaxAxis [a] > 0.0 ? inp.OmegaMaxAxis [a] : omegaMax;
                o.OmegaMaxAxis [a] = wMaxAxis;
                st.AxisResidualHigh [a] = Math.Abs (o.ResidualF [a]) > g.GuardResidualRatio * o.Alpha [a]
                    ? st.AxisResidualHigh [a] + dt : 0.0;
                o.AxisResidualGuard [a] = st.AxisResidualHigh [a] > g.GuardResidualSeconds;
                // M4 : relative limit, peak of the AP limit over the last second or the
                // law's previous |w_r|, whichever is larger.
                if (wMaxAxis >= st.OmegaMaxPeak [a] || st.OmegaMaxPeakAge [a] >= g.GuardOmegaPeakSeconds) {
                    st.OmegaMaxPeak [a] = wMaxAxis;
                    st.OmegaMaxPeakAge [a] = 0.0;
                } else {
                    st.OmegaMaxPeakAge [a] = st.OmegaMaxPeakAge [a] + dt;
                }
                double reference = Math.Abs (st.PrevOmegaRef [a]);
                double limit = st.OmegaMaxPeak [a] > reference ? st.OmegaMaxPeak [a] : reference;
                o.OmegaGuardLimit [a] = g.GuardOmegaRatio * limit;
                st.AxisOmegaHigh [a] = Math.Abs (inp.Omega [a]) > o.OmegaGuardLimit [a]
                    ? st.AxisOmegaHigh [a] + dt : 0.0;
                o.AxisOmegaGuard [a] = st.AxisOmegaHigh [a] > g.GuardOmegaSeconds;
            }

            if (!inp.ReferenceValid || !Finite3 (inp.Error) || !Finite3 (inp.OmegaFf) ||
                    !Finite3 (inp.OmegaDotFf)) {
                // No reference: filters stay warm, the hedge and the allocation do not run.
                for (int a = 0; a < 3; a++)
                    st.OmegaPch [a] = 0.0;
                st.SaturationHighSeconds = 0.0;
                o.SaturationGuard = false;
                for (int a = 0; a < 3; a++) {
                    st.AxisSaturationHigh [a] = 0.0;
                    st.PrevOmegaRef [a] = 0.0;
                }
                o.AxisGuardMask = AxisGuardMask (o);
                return;
            }

            // ------------------------------------------ reference and pseudo-control
            // Option 1024 (born false): the roll's own limit, read only with a roll target.
            double omegaMaxRoll = inp.OmegaMaxAxis [1] > 0.0 ? inp.OmegaMaxAxis [1] : omegaMax;
            for (int a = 0; a < 3; a++) {
                double ws = a == 1 ? (inp.RollTargetValid ? SqrtReference (inp.Error [1], o.Alpha [1], g.Eta,
                    g.KLin, omegaMaxRoll) : 0.0) : SqrtReference (inp.Error [a], o.Alpha [a], g.Eta,
                    g.KLin, omegaMax);
                o.OmegaSqrt [a] = ws;
                o.OmegaRef [a] = ws + inp.OmegaFf [a] - st.OmegaPch [a];
                double k = a == 1 ? g.KOmegaRoll : g.KOmegaPitchYaw;
                double nu = inp.OmegaDotFf [a] + k * (o.OmegaRef [a] - inp.Omega [a]);
                if (nu > o.Alpha [a])
                    nu = o.Alpha [a];
                if (nu < -o.Alpha [a])
                    nu = -o.Alpha [a];
                o.Nu [a] = nu;
                o.DeltaTorqueDesired [a] = inp.Inertia [a] * (nu - o.OmegaDotF [a]);
                o.TorqueDesired [a] = o.TorqueF [a] + o.DeltaTorqueDesired [a];
                o.TorqueAllocTarget [a] = o.TorqueDesired [a] - inp.Torque [a];
                // Lot 3 (born false): what the slewing surfaces will add anyway is not asked again.
                if (inp.UseTorqueFree && !double.IsNaN (inp.TorqueFree [a]) &&
                        !double.IsInfinity (inp.TorqueFree [a]))
                    o.TorqueAllocTarget [a] = o.TorqueAllocTarget [a] - inp.TorqueFree [a];
            }

            // ------------------------------------------------------ allocation (WLS)
            Allocate (g, inp, st, work, o, n, dt);

            // ------------------------------------------------------- hedge (PCH)
            Hedge (g, inp, st, o, n, dt, omegaMax);
            o.AxisGuardMask = AxisGuardMask (o);
            o.Computed = true;
        }

        // Step: the residual of the incremental dynamics, r = delta(w_dot_f) - I^-1 delta(M_f), and its filter.
        static void IndiResidual (AttitudeGains g, AttitudeInput inp, AttitudeLawState st, AttitudeOutput o,
            double dt)
        {
            // r = delta(w_dot_f) - I^-1 delta(M_f): what the torque increment did not explain.
            double beta = dt / (g.TauResidual + dt);
            for (int a = 0; a < 3; a++) {
                if (st.HavePrevious)
                    o.Residual [a] = (o.OmegaDotF [a] - st.PrevOmegaDotF [a])
                        - (o.TorqueF [a] - st.PrevTorqueF [a]) / inp.Inertia [a];
                else
                    o.Residual [a] = 0.0;
            }
            if (st.HavePrevious) {
                if (!st.HaveResidualF) {
                    for (int a = 0; a < 3; a++)
                        st.ResidualF [a] = o.Residual [a];
                    st.HaveResidualF = true;
                } else {
                    for (int a = 0; a < 3; a++)
                        st.ResidualF [a] = st.ResidualF [a] + beta * (o.Residual [a] - st.ResidualF [a]);
                }
            }
            for (int a = 0; a < 3; a++) {
                o.ResidualF [a] = st.ResidualF [a];
                st.PrevOmegaDotF [a] = o.OmegaDotF [a];
                st.PrevTorqueF [a] = o.TorqueF [a];
            }
            st.HavePrevious = true;
        }

        // Step: the weighted least squares of the allocation, solved in the actuators' box, and its saturation.
        static void Allocate (AttitudeGains g, AttitudeInput inp, AttitudeLawState st, AttitudeWork work,
            AttitudeOutput o, int n, double dt)
        {
            int m = 3 + n;
            work.Resize (m, n);
            double sqrtGamma = Math.Sqrt (g.Gamma);
            for (int i = 0; i < m * n; i++)
                work.A [i] = 0.0;
            for (int a = 0; a < 3; a++) {
                double wv = (a == 1 ? g.WvRoll : g.WvPitchYaw) / inp.Inertia [a];
                for (int j = 0; j < n; j++)
                    work.A [a * n + j] = wv * inp.B [a * n + j];
                work.Bv [a] = wv * o.TorqueAllocTarget [a];
            }
            for (int j = 0; j < n; j++) {
                // Own effect at full span, in the weighted acceleration units of the rows.
                double eff2 = 0.0;
                for (int a = 0; a < 3; a++)
                    eff2 = eff2 + work.A [a * n + j] * work.A [a * n + j];
                double span = Math.Abs (inp.UMax [j]) > Math.Abs (inp.UMin [j])
                    ? Math.Abs (inp.UMax [j]) : Math.Abs (inp.UMin [j]);
                double wu;
                if (span > 1e-9) {
                    double eff = Math.Sqrt (eff2) * span;
                    if (j < inp.TrimNullColumns && eff < g.EffectFloor) {
                        // Option 128 (born 0): a dead column, regularized for real toward u_pref.
                        wu = sqrtGamma;
                        o.NullColumnsTrimmed++;
                    } else {
                        if (eff < g.EffectFloor)
                            eff = g.EffectFloor;
                        wu = sqrtGamma * inp.Priority [j] * eff / span;
                    }
                } else {
                    wu = sqrtGamma;     // zero span: the box fixes it anyway
                }
                o.RegularizationWeight [j] = wu;
                work.A [(3 + j) * n + j] = wu;
                work.Bv [3 + j] = wu * (inp.UPref [j] - inp.U0 [j]);
                work.Lb [j] = inp.UMin [j] - inp.U0 [j];
                work.Ub [j] = inp.UMax [j] - inp.U0 [j];
                if (!(work.Lb [j] <= work.Ub [j])) {
                    // Inverted or non-finite box: this actuator is not moved.
                    work.Lb [j] = 0.0;
                    work.Ub [j] = 0.0;
                }
                int prev = st.ActiveSet.Length == n ? st.ActiveSet [j] : SetFree;
                work.W [j] = prev == SetFixed ? SetFree : prev;
            }
            bool converged;
            int iterations = SolveBoxLeastSquares (work, m, n, g.MaxIterations, out converged);
            if (st.ActiveSet.Length != n)
                st.ActiveSet = new int[n];
            int active = 0;
            for (int j = 0; j < n; j++) {
                o.DeltaU [j] = work.X [j];
                o.U [j] = inp.U0 [j] + work.X [j];
                o.ActiveSet [j] = work.W [j];
                st.ActiveSet [j] = work.W [j];
                if (work.W [j] == SetLower || work.W [j] == SetUpper)
                    active++;
            }
            o.Iterations = iterations;
            o.Converged = converged;
            o.ActiveCount = active;
            o.SaturationFraction = n > 0 ? (double)active / n : 0.0;
            st.SaturationHighSeconds = o.SaturationFraction > 0.5
                ? st.SaturationHighSeconds + dt : 0.0;
            o.SaturationGuard = st.SaturationHighSeconds > 1.0;
        }

        // Step: the hedge (PCH) of what the allocation could not give, and the per-axis saturation guard (M3).
        static void Hedge (AttitudeGains g, AttitudeInput inp, AttitudeLawState st, AttitudeOutput o, int n,
            double dt, double omegaMax)
        {
            double leak = dt / g.TauPch;
            for (int a = 0; a < 3; a++) {
                double achieved = 0.0;
                for (int j = 0; j < n; j++)
                    achieved = achieved + inp.B [a * n + j] * o.DeltaU [j];
                o.TorqueAllocated [a] = achieved;
                o.NuHedge [a] = (o.TorqueAllocTarget [a] - achieved) / inp.Inertia [a];
                double pch = st.OmegaPch [a] + dt * o.NuHedge [a] - leak * st.OmegaPch [a];
                if (pch > omegaMax)
                    pch = omegaMax;
                if (pch < -omegaMax)
                    pch = -omegaMax;
                st.OmegaPch [a] = pch;
                o.OmegaPch [a] = pch;
            }

            // Per-axis saturation guard (M3), in the torque space: the unrealizable share of
            // the authority, whatever the number of columns at a bound.
            for (int a = 0; a < 3; a++) {
                st.PrevOmegaRef [a] = o.OmegaRef [a];
                o.Unrealized [a] = Math.Abs (o.NuHedge [a]) / o.Alpha [a];
                st.AxisSaturationHigh [a] = o.Unrealized [a] > g.GuardSaturationRatio
                    ? st.AxisSaturationHigh [a] + dt : 0.0;
                o.AxisSaturationGuard [a] = st.AxisSaturationHigh [a] > g.GuardSaturationSeconds;
            }
        }

        /// <summary>Bit 3a residual, 3a+1 omega, 3a+2 saturation, body axis a.</summary>
        internal static int AxisGuardMask (AttitudeOutput o)
        {
            int mask = 0;
            for (int a = 0; a < 3; a++) {
                if (o.AxisResidualGuard [a])
                    mask |= 1 << (3 * a);
                if (o.AxisOmegaGuard [a])
                    mask |= 1 << (3 * a + 1);
                if (o.AxisSaturationGuard [a])
                    mask |= 1 << (3 * a + 2);
            }
            return mask;
        }

        /// <summary>
        /// Box-constrained linear least squares, primal active set:
        ///   min |A x - b|^2  s.t.  lb &lt;= x &lt;= ub   (A = work.A, m x n, b = work.Bv).
        /// work.W holds the warm-start working set (0 free, -1 at lb, +1 at ub) and is left
        /// holding the final one (2 = fixed, lb == ub). work.X receives x. A must have full
        /// column rank on every free subset (the regularization rows guarantee it). Returns
        /// the iteration count; converged is false when MaxIterations ran out or a
        /// Cholesky pivot failed (x is then the last feasible iterate).
        /// </summary>
        internal static int SolveBoxLeastSquares (AttitudeWork work, int m, int n, int maxIterations,
            out bool converged)
        {
            double[] A = work.A, b = work.Bv, lb = work.Lb, ub = work.Ub, x = work.X;
            double[] p = work.P, r = work.R, grad = work.G, H = work.H, L = work.L, y = work.Y;
            int[] w = work.W, free = work.Free;
            converged = false;

            // Feasible start: the warm working set at its bounds, the rest at clamp(0).
            for (int j = 0; j < n; j++) {
                if (ub [j] - lb [j] <= BoundTolerance) {
                    w [j] = SetFixed;
                    x [j] = lb [j];
                } else if (w [j] == SetLower) {
                    x [j] = lb [j];
                } else if (w [j] == SetUpper) {
                    x [j] = ub [j];
                } else {
                    w [j] = SetFree;
                    double v = 0.0;
                    if (v < lb [j])
                        v = lb [j];
                    if (v > ub [j])
                        v = ub [j];
                    x [j] = v;
                }
            }

            int iteration = 0;
            while (iteration < maxIterations) {
                iteration++;

                // Residual r = b - A x.
                for (int i = 0; i < m; i++) {
                    double s = b [i];
                    for (int j = 0; j < n; j++)
                        s = s - A [i * n + j] * x [j];
                    r [i] = s;
                }
                int nf = 0;
                for (int j = 0; j < n; j++)
                    if (w [j] == SetFree)
                        free [nf++] = j;

                // Step p on the free variables: min |A_F p - r|^2 (normal equations).
                for (int j = 0; j < n; j++)
                    p [j] = 0.0;
                if (nf > 0) {
                    for (int fi = 0; fi < nf; fi++) {
                        int ci = free [fi];
                        double gs = 0.0;
                        for (int i = 0; i < m; i++)
                            gs = gs + A [i * n + ci] * r [i];
                        y [fi] = gs;
                        for (int fk = 0; fk <= fi; fk++) {
                            int ck = free [fk];
                            double hs = 0.0;
                            for (int i = 0; i < m; i++)
                                hs = hs + A [i * n + ci] * A [i * n + ck];
                            H [fi * n + fk] = hs;
                        }
                    }
                    if (!CholeskySolve (H, L, y, nf, n))
                        return iteration;       // not converged, x feasible
                    for (int fi = 0; fi < nf; fi++)
                        p [free [fi]] = y [fi];
                }

                // Longest feasible fraction of the step.
                double step = 1.0;
                int block = -1;
                int blockSide = SetFree;
                for (int fi = 0; fi < nf; fi++) {
                    int j = free [fi];
                    if (p [j] > 0.0 && x [j] + p [j] > ub [j] + BoundTolerance) {
                        double t = (ub [j] - x [j]) / p [j];
                        if (t < step) {
                            step = t;
                            block = j;
                            blockSide = SetUpper;
                        }
                    } else if (p [j] < 0.0 && x [j] + p [j] < lb [j] - BoundTolerance) {
                        double t = (lb [j] - x [j]) / p [j];
                        if (t < step) {
                            step = t;
                            block = j;
                            blockSide = SetLower;
                        }
                    }
                }
                for (int fi = 0; fi < nf; fi++) {
                    int j = free [fi];
                    x [j] = x [j] + step * p [j];
                }
                if (block >= 0) {
                    x [block] = blockSide == SetUpper ? ub [block] : lb [block];
                    w [block] = blockSide;
                    continue;
                }
                // Clean the full step against round-off, then test the multipliers.
                for (int fi = 0; fi < nf; fi++) {
                    int j = free [fi];
                    if (x [j] > ub [j])
                        x [j] = ub [j];
                    if (x [j] < lb [j])
                        x [j] = lb [j];
                }
                // grad = A^T (A x - b)
                for (int i = 0; i < m; i++) {
                    double s = -b [i];
                    for (int j = 0; j < n; j++)
                        s = s + A [i * n + j] * x [j];
                    r [i] = s;
                }
                int worst = -1;
                double worstValue = -KktTolerance;
                for (int j = 0; j < n; j++) {
                    if (w [j] != SetLower && w [j] != SetUpper)
                        continue;
                    double gs = 0.0;
                    for (int i = 0; i < m; i++)
                        gs = gs + A [i * n + j] * r [i];
                    grad [j] = gs;
                    double lambda = w [j] == SetLower ? gs : -gs;
                    if (lambda < worstValue) {
                        worstValue = lambda;
                        worst = j;
                    }
                }
                if (worst < 0) {
                    converged = true;
                    return iteration;
                }
                w [worst] = SetFree;
            }
            return iteration;
        }

        /// <summary>
        /// Solves H y = g in place (g given in y), H symmetric positive definite of size nf,
        /// lower triangle stored with row stride ld. Returns false on a non-positive pivot.
        /// </summary>
        internal static bool CholeskySolve (double[] H, double[] L, double[] y, int nf, int ld)
        {
            for (int j = 0; j < nf; j++) {
                double d = H [j * ld + j];
                for (int k = 0; k < j; k++)
                    d = d - L [j * ld + k] * L [j * ld + k];
                if (!(d > 0.0))
                    return false;
                double ljj = Math.Sqrt (d);
                L [j * ld + j] = ljj;
                for (int i = j + 1; i < nf; i++) {
                    double s = H [i * ld + j];
                    for (int k = 0; k < j; k++)
                        s = s - L [i * ld + k] * L [j * ld + k];
                    L [i * ld + j] = s / ljj;
                }
            }
            // Forward: L z = g.
            for (int i = 0; i < nf; i++) {
                double s = y [i];
                for (int k = 0; k < i; k++)
                    s = s - L [i * ld + k] * y [k];
                y [i] = s / L [i * ld + i];
            }
            // Backward: L^T y = z.
            for (int i = nf - 1; i >= 0; i--) {
                double s = y [i];
                for (int k = i + 1; k < nf; k++)
                    s = s - L [k * ld + i] * y [k];
                y [i] = s / L [i * ld + i];
            }
            return true;
        }

        internal static bool FiniteAll (double[] v, int count)
        {
            if (v == null || v.Length < count)
                return false;
            for (int i = 0; i < count; i++)
                if (double.IsNaN (v [i]) || double.IsInfinity (v [i]))
                    return false;
            return true;
        }

        internal static bool Finite3 (double[] v)
        {
            return v != null && v.Length >= 3 &&
                !double.IsNaN (v [0]) && !double.IsInfinity (v [0]) &&
                !double.IsNaN (v [1]) && !double.IsInfinity (v [1]) &&
                !double.IsNaN (v [2]) && !double.IsInfinity (v [2]);
        }
    }
}
