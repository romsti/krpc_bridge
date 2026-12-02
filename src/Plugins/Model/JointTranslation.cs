using System;

namespace KRPC.Bridge.Model
{
    // AttitudeV1 lateral force, computed levers (bit 4): the joint allocation, beside the layer of
    // AttitudeTranslation.cs (moved whole from that file). PURE: System only, like it.

    /// <summary>
    /// Computed levers (bit 4): the joint allocation of the lateral force. Six variables, all
    /// in one bounded least squares solved by the law's own active-set solver
    /// (AttitudeMath.SolveBoxLeastSquares, unchanged, work space preallocated here):
    ///   phi_x, phi_z  body tilt of every nozzle (deg): force K phi, torque Kt phi;
    ///   r_x, r_y      ctrlState.X, ctrlState.Y: force Rf r, torque Rt r (RcsTranslationColumns);
    ///   d_p, d_y      differential motif amplitudes: torque Bd d, no force.
    /// Rows: Fx, Fz (target m (ax, az)), tau_x, tau_y, tau_z (target 0), then one
    /// regularization row per variable. Units: forces / m (m/s^2); torques / (m L), L the
    /// gimbals' own lever (sigma(Kt) / sigma(K)), so a torque row reads as the force it would
    /// take at that lever, times TorqueWeight for pitch and yaw (RollWeight = 0 for roll, which
    /// no lever of the translation can cancel: computed, not allocated). Variables normalized
    /// by their bound (|y| &lt;= 1) for the conditioning. PURE: System only.
    /// </summary>
    internal sealed class JointTranslation
    {
        internal const int Variables = 6;
        internal const int ForceRows = 2;
        internal const int TorqueRows = 3;
        internal const int Rows = ForceRows + TorqueRows + Variables;

        /// <summary>
        /// Lexicographic weight of the torque rows, at the gimbals' lever: the torque comes
        /// first. In a weighted least squares a conflict is shared in the ratio of the squared
        /// weights, so the torque the translation may leave to buy force is 1e-6 of the force
        /// deficit times L. 1e3 and not more: with SqrtGamma the normal matrix stays within a
        /// condition number of (1e3 / 1e-3)^2 = 1e12, 4000 times under 1 / eps.
        /// </summary>
        internal const double TorqueWeight = 1e3;
        /// <summary>
        /// Weight of the ROLL torque row (tau_y): 0 -- the row is kept (its residual is
        /// computed, Torque[1]) but allocates nothing. None of the translation's levers can
        /// cancel roll (the motifs make none, the RCS translation of a symmetric ring none), so a
        /// roll row could only be met by bending the tilt or trading RCS against tilt along the
        /// null space. Its coefficients are the roll of a common tilt of clusters whose thrust
        /// centroid sits about 1 cm off the axis, a few kN.m per degree that every differential
        /// throttle change moves. Measured on the heavy booster model (TranslationTests
        /// .HeavyHover): lexicographic, the tilt hopped from step to step on a pure z demand and
        /// delivered 0.13 of 0.2 m/s^2; at the force rows' weight (1) it still outweighed the
        /// regularization 3 to 1 along the null space and made a period-2 cycle (throttles 0.027
        /// / 0.090 at 0.08, instant engines). The law's roll channel (INDI) takes that roll, as it
        /// does in modes 1 and 3.
        /// </summary>
        internal const double RollWeight = 0.0;
        /// <summary>
        /// Regularization, per unit of each variable's own effect at full span (force / m and
        /// torque / (m L), as the law normalizes by the own effect): it only picks one solution
        /// among the exact ones (six variables, four weighed rows: a two-dimensional null space
        /// at least) and keeps every free subset of full rank. 1e-3 of the force rows: the force target is met to
        /// about 1e-6 when it is reachable (the law's 1e-2 trades attitude for effort, the
        /// translation must not).
        /// </summary>
        internal const double SqrtGamma = 1e-3;
        /// <summary>Active-set iterations: each adds or frees one of 6 bounds; the law's 20 x 3.</summary>
        internal const int MaxIterations = 64;
        /// <summary>A column whose own effect is below this share of the largest is absent (bounds 0).</summary>
        internal const double AbsentColumn = 1e-12;
        /// <summary>
        /// Authority: the target along each direction is this many times the upper bound of
        /// the lateral force (sum |force column| x span), so the closest reachable point is
        /// the far face of the reachable set (the torque the target could buy stays under
        /// 1e-5 of that bound, by the torque weight).
        /// </summary>
        internal const double AuthorityTargetFactor = 10.0;
        /// <summary>
        /// Authority numerically null below this share of the force upper bound: the size of
        /// the solver's own relative imprecision on the force (regularization, weights).
        /// </summary>
        internal const double NullAuthority = 1e-6;
        /// <summary>Force target met (no "limited by" reason) within this share of it.</summary>
        internal const double TargetTolerance = 1e-3;

        // ------------------------------------------------------------------ inputs
        internal double Mass;
        /// <summary>Force per degree of body tilt: {Fx/phi_x, Fx/phi_z, Fz/phi_x, Fz/phi_z}, N.</summary>
        internal readonly double[] K = new double[4];
        /// <summary>Torque per degree of tilt, row r (x, y, z): [2r] phi_x, [2r + 1] phi_z, N.m.</summary>
        internal readonly double[] Kt = new double[6];
        /// <summary>RCS force per unit command: {Fx/X, Fx/Y, Fz/X, Fz/Y}, N.</summary>
        internal readonly double[] Rf = new double[4];
        /// <summary>RCS torque per unit command, row r: [2r] X, [2r + 1] Y, N.m.</summary>
        internal readonly double[] Rt = new double[6];
        /// <summary>Motif torque per unit amplitude, row r: [2r] d_p, [2r + 1] d_y, N.m.</summary>
        internal readonly double[] Bd = new double[6];
        /// <summary>Bounds: |phi| (deg), |r|, |d|.</summary>
        internal double PhiMax, RcsMax, DiffMax;
        /// <summary>
        /// Regularization factor of the two motif variables (tilt and RCS: 1). The plugin sets
        /// 1 / DiffPriority (2 by default): the law favours the differential for the ATTITUDE
        /// (priority 0.5 against the gimbals' 1), so the translation spares it in the inverse
        /// ratio and balances its torque with the RCS first -- the RCS answers at once, the
        /// differential at the engines' throttle response, and every amplitude it takes is
        /// removed from the law's attitude share of the motifs. Measured on the heavy booster
        /// at 0.2 m/s^2: at 1 the differential took 98 % of its bound and the RCS 0.25 of its
        /// 0.5. Only the choice among exact solutions moves: at saturation (the authority) the
        /// bounds decide.
        /// </summary>
        internal double DiffWeight = 1.0;
        /// <summary>The worst gimbal's directional fraction may not exceed this (the whole solution is scaled).</summary>
        internal double FracGimbal = 1.0;
        /// <summary>
        /// Bounds of each variable in units of its span (lower, upper): -1 and 1, the span both ways, for every
        /// caller but an earlier change's free authority, which narrows the motifs' to what the attitude leaves
        /// (AttitudeTranslation.FreeDiffBounds). CopyInputs and a new instance start at -1 / 1.
        /// </summary>
        internal readonly double[] Lower = { -1.0, -1.0, -1.0, -1.0, -1.0, -1.0 };
        internal readonly double[] Upper = { 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 };
        internal int Gimbals;
        /// <summary>4 per gimbal: axisX.x, axisX.z, axisY.x, axisY.z (body components of its rotation axes).</summary>
        internal double[] GimbalAxes = new double[0];
        /// <summary>4 per gimbal: its directional ranges xn, xp, yn, yp (deg, &gt;= 0).</summary>
        internal double[] GimbalRanges = new double[0];
        internal bool[] GimbalUsable = new bool[0];

        // ---------------------------------------------------------------- prepared
        /// <summary>Lever (m) turning a torque into its force equivalent.</summary>
        internal double Lever;
        /// <summary>Upper bound of the lateral force, N: sum over the present columns of |force| x span.</summary>
        internal double ForceBound;
        internal bool Prepared;
        readonly double[] col = new double[(ForceRows + TorqueRows) * Variables];
        readonly double[] span = new double[Variables];
        readonly double[] effect = new double[Variables];
        readonly bool[] present = new bool[Variables];
        readonly AttitudeWork work = new AttitudeWork ();

        // ----------------------------------------------------------------- outputs
        /// <summary>phi_x, phi_z (deg), r_x, r_y, d_p, d_y, after the gimbal-fraction scale.</summary>
        internal readonly double[] X = new double[Variables];
        internal readonly double[] Force = new double[2];
        internal readonly double[] Torque = new double[3];
        internal double Scale = 1.0;
        internal bool AtPhiBound, AtRcsBound, AtDiffBound, Converged;
        internal int Iterations;
        /// <summary>Authority per direction (+x, -x, +z, -z), m/s^2, of the last Authority call.</summary>
        internal readonly double[] Directions = new double[4];

        internal void Resize (int gimbals)
        {
            if (GimbalUsable.Length != gimbals) {
                GimbalAxes = new double[4 * gimbals];
                GimbalRanges = new double[4 * gimbals];
                GimbalUsable = new bool[gimbals];
            }
            Gimbals = gimbals;
        }

        /// <summary>Clears every input column and bound (the caller then adds what it has).</summary>
        internal void Clear ()
        {
            Mass = 0.0;
            for (int k = 0; k < 4; k++) {
                K [k] = 0.0;
                Rf [k] = 0.0;
            }
            for (int k = 0; k < 6; k++) {
                Kt [k] = 0.0;
                Rt [k] = 0.0;
                Bd [k] = 0.0;
            }
            PhiMax = RcsMax = DiffMax = 0.0;
            DiffWeight = 1.0;
            for (int g = 0; g < GimbalUsable.Length; g++)
                GimbalUsable [g] = false;
            Prepared = false;
        }

        static double Norm2 (double a, double b)
        {
            return Math.Sqrt (a * a + b * b);
        }

        /// <summary>
        /// Columns, lever, spans, own effects and the force bound. False (nothing usable) when
        /// the mass is not positive, an input is not finite, or every column is absent.
        /// </summary>
        internal bool Prepare ()
        {
            Prepared = false;
            ForceBound = 0.0;
            if (!(Mass > 0.0) || !AttitudeTranslation.Finite (Mass))
                return false;
            for (int k = 0; k < 4; k++)
                if (!AttitudeTranslation.Finite (K [k]) || !AttitudeTranslation.Finite (Rf [k]))
                    return false;
            for (int k = 0; k < 6; k++)
                if (!AttitudeTranslation.Finite (Kt [k]) || !AttitudeTranslation.Finite (Rt [k]) ||
                        !AttitudeTranslation.Finite (Bd [k]))
                    return false;
            // Rows 0-1 force, 2-4 torque; column j at [row * Variables + j].
            for (int r = 0; r < ForceRows + TorqueRows; r++)
                for (int j = 0; j < Variables; j++)
                    col [r * Variables + j] = 0.0;
            for (int c = 0; c < 2; c++) {
                col [0 * Variables + c] = K [c];
                col [1 * Variables + c] = K [2 + c];
                col [0 * Variables + 2 + c] = Rf [c];
                col [1 * Variables + 2 + c] = Rf [2 + c];
                for (int r = 0; r < TorqueRows; r++) {
                    col [(2 + r) * Variables + c] = Kt [2 * r + c];
                    col [(2 + r) * Variables + 2 + c] = Rt [2 * r + c];
                    col [(2 + r) * Variables + 4 + c] = Bd [2 * r + c];
                }
            }
            // The lever of the torque rows: the gimbals' own (torque of a tilt over its force);
            // without a gimbal, the RCS's; without either, 1 m (nothing to weigh).
            double sk = AttitudeTranslation.MaxSingular2 (K [0], K [1], K [2], K [3]);
            double skt = AttitudeTranslation.MaxSingular2 (Kt [0], Kt [1], Kt [4], Kt [5]);
            double sr = AttitudeTranslation.MaxSingular2 (Rf [0], Rf [1], Rf [2], Rf [3]);
            double srt = AttitudeTranslation.MaxSingular2 (Rt [0], Rt [1], Rt [4], Rt [5]);
            if (sk > 0.0 && skt > 0.0)
                Lever = skt / sk;
            else if (sr > 0.0 && srt > 0.0)
                Lever = srt / sr;
            else
                Lever = 1.0;
            if (!(Lever > 0.0) || !AttitudeTranslation.Finite (Lever))
                Lever = 1.0;
            span [0] = span [1] = PhiMax > 0.0 && AttitudeTranslation.Finite (PhiMax) ? PhiMax : 0.0;
            span [2] = span [3] = RcsMax > 0.0 && AttitudeTranslation.Finite (RcsMax) ? RcsMax : 0.0;
            span [4] = span [5] = DiffMax > 0.0 && AttitudeTranslation.Finite (DiffMax) ? DiffMax : 0.0;
            double maxEffect = 0.0;
            for (int j = 0; j < Variables; j++) {
                double f2 = 0.0, t2 = 0.0;
                for (int r = 0; r < ForceRows; r++)
                    f2 = f2 + col [r * Variables + j] * col [r * Variables + j];
                for (int r = ForceRows; r < ForceRows + TorqueRows; r++) {
                    // Pitch and yaw at 1, roll at RollWeight (as the rows are weighed).
                    double w = r == ForceRows + 1 ? RollWeight : 1.0;
                    t2 = t2 + w * w * col [r * Variables + j] * col [r * Variables + j];
                }
                // Own effect at full span, acceleration-equivalent (torque at the lever L).
                effect [j] = Math.Sqrt (f2 / (Mass * Mass) + t2 / (Mass * Mass * Lever * Lever)) * span [j];
                if (effect [j] > maxEffect)
                    maxEffect = effect [j];
            }
            if (!(maxEffect > 0.0) || !AttitudeTranslation.Finite (maxEffect))
                return false;
            for (int j = 0; j < Variables; j++) {
                present [j] = effect [j] > AbsentColumn * maxEffect;
                if (present [j])
                    ForceBound = ForceBound + Norm2 (col [0 * Variables + j], col [1 * Variables + j]) * span [j];
            }
            Prepared = true;
            return true;
        }

        /// <summary>
        /// Solves for the lateral force (fx, fz) (N, body) with zero torque. Then the whole
        /// solution is scaled so that the worst usable gimbal stays within FracGimbal of its
        /// directional range (the tilt box is on body axes, a gimbal's box on its own). False
        /// when not prepared or the target is not finite; Converged false when the solver ran
        /// out of iterations or a Cholesky pivot failed (X is then its last feasible iterate).
        /// </summary>
        internal bool Solve (double fx, double fz)
        {
            for (int j = 0; j < Variables; j++)
                X [j] = 0.0;
            Force [0] = Force [1] = 0.0;
            Torque [0] = Torque [1] = Torque [2] = 0.0;
            Scale = 1.0;
            AtPhiBound = AtRcsBound = AtDiffBound = false;
            Converged = false;
            Iterations = 0;
            if (!Prepared || !AttitudeTranslation.Finite (fx) || !AttitudeTranslation.Finite (fz))
                return false;
            work.Resize (Rows, Variables);
            double[] A = work.A, b = work.Bv;
            for (int i = 0; i < Rows * Variables; i++)
                A [i] = 0.0;
            double inv = 1.0 / Mass;
            double invT = TorqueWeight / (Mass * Lever);
            double invRoll = RollWeight / (Mass * Lever);
            for (int j = 0; j < Variables; j++) {
                double s = present [j] ? span [j] : 0.0;
                for (int r = 0; r < ForceRows; r++)
                    A [r * Variables + j] = col [r * Variables + j] * s * inv;
                // Torque rows x (pitch) and z (yaw) lexicographic, y (roll) at RollWeight (0).
                for (int r = ForceRows; r < ForceRows + TorqueRows; r++)
                    A [r * Variables + j] = col [r * Variables + j] * s *
                        (r == ForceRows + 1 ? invRoll : invT);
                // Absent: fixed at 0 by its bounds, never in the free set; any positive weight.
                double wr = j >= 4 && DiffWeight > 0.0 && AttitudeTranslation.Finite (DiffWeight) ? DiffWeight : 1.0;
                A [(ForceRows + TorqueRows + j) * Variables + j] = present [j] ? SqrtGamma * wr * effect [j] : 1.0;
                work.Lb [j] = present [j] ? Lower [j] : 0.0;
                work.Ub [j] = present [j] ? Upper [j] : 0.0;
                work.W [j] = AttitudeMath.SetFree;
            }
            b [0] = fx * inv;
            b [1] = fz * inv;
            for (int i = ForceRows; i < Rows; i++)
                b [i] = 0.0;
            bool converged;
            Iterations = AttitudeMath.SolveBoxLeastSquares (work, Rows, Variables, MaxIterations,
                out converged);
            Converged = converged;
            const double atBound = 1.0 - 1e-9;
            for (int j = 0; j < Variables; j++) {
                double y = work.X [j];
                X [j] = present [j] ? y * span [j] : 0.0;
                bool bound = present [j] && Math.Abs (y) >= atBound;
                if (bound && j < 2)
                    AtPhiBound = true;
                else if (bound && j < 4)
                    AtRcsBound = true;
                else if (bound)
                    AtDiffBound = true;
            }
            // The worst gimbal fraction of the tilt, as ComputeCommon's bound 1.
            double worst = 0.0;
            for (int g = 0; g < Gimbals && g < GimbalUsable.Length; g++) {
                if (!GimbalUsable [g])
                    continue;
                double cx = X [0] * GimbalAxes [4 * g] + X [1] * GimbalAxes [4 * g + 1];
                double cy = X [0] * GimbalAxes [4 * g + 2] + X [1] * GimbalAxes [4 * g + 3];
                double f = AttitudeTranslation.GimbalFraction (cx, cy, GimbalRanges [4 * g],
                    GimbalRanges [4 * g + 1], GimbalRanges [4 * g + 2], GimbalRanges [4 * g + 3]);
                if (f > worst)
                    worst = f;
            }
            if (worst > FracGimbal) {
                Scale = FracGimbal > 0.0 && !double.IsInfinity (worst) ? FracGimbal / worst : 0.0;
                for (int j = 0; j < Variables; j++)
                    X [j] = X [j] * Scale;
            }
            for (int j = 0; j < Variables; j++) {
                Force [0] = Force [0] + col [0 * Variables + j] * X [j];
                Force [1] = Force [1] + col [1 * Variables + j] * X [j];
                for (int r = 0; r < TorqueRows; r++)
                    Torque [r] = Torque [r] + col [(ForceRows + r) * Variables + j] * X [j];
            }
            return true;
        }

        /// <summary>
        /// The largest torque-free lateral acceleration (m/s^2) the allocation reaches, the
        /// smallest over the body directions +x, -x, +z, -z (Directions): each asks
        /// AuthorityTargetFactor x ForceBound along the direction and keeps the component of
        /// the force reached (after the gimbal scale) along it. 0 when not prepared, when a
        /// solve fails or does not converge (its last iterate is within the bounds but may carry
        /// torque: not an honest authority), or when it is numerically null (NullAuthority x
        /// ForceBound / m).
        /// </summary>
        internal double Authority ()
        {
            for (int q = 0; q < 4; q++)
                Directions [q] = 0.0;
            if (!Prepared || !(ForceBound > 0.0))
                return 0.0;
            double target = AuthorityTargetFactor * ForceBound;
            double best = double.PositiveInfinity;
            for (int q = 0; q < 4; q++) {
                double ux = q == 0 ? 1.0 : (q == 1 ? -1.0 : 0.0);
                double uz = q == 2 ? 1.0 : (q == 3 ? -1.0 : 0.0);
                if (!Solve (ux * target, uz * target) || !Converged)
                    return 0.0;
                double a = (Force [0] * ux + Force [1] * uz) / Mass;
                Directions [q] = a;
                if (a < best)
                    best = a;
            }
            if (!(best > NullAuthority * ForceBound / Mass) || double.IsInfinity (best))
                return 0.0;
            return best;
        }

        /// <summary>
        /// the reach along the unit body direction (ux, uz), m/s^2, solved as one direction of
        /// Authority: the component along it of the force reached for a target AuthorityTargetFactor x
        /// ForceBound along it, after the gimbal scale. 0 when numerically null (NullAuthority) or not
        /// prepared; NaN when the solve fails or does not converge.
        /// </summary>
        internal double AuthorityAlong (double ux, double uz)
        {
            if (!Prepared || !(ForceBound > 0.0))
                return 0.0;
            double target = AuthorityTargetFactor * ForceBound;
            if (!Solve (ux * target, uz * target) || !Converged)
                return double.NaN;
            double a = (Force [0] * ux + Force [1] * uz) / Mass;
            if (!(a > NullAuthority * ForceBound / Mass) || double.IsInfinity (a))
                return 0.0;
            return a;
        }

        /// <summary>
        /// every input of src (columns, bounds, gimbal geometry), the variables' bounds back to -1 / 1;
        /// not prepared until Prepare.
        /// </summary>
        internal void CopyInputs (JointTranslation src)
        {
            Mass = src.Mass;
            for (int k = 0; k < 4; k++) {
                K [k] = src.K [k];
                Rf [k] = src.Rf [k];
            }
            for (int k = 0; k < 6; k++) {
                Kt [k] = src.Kt [k];
                Rt [k] = src.Rt [k];
                Bd [k] = src.Bd [k];
            }
            PhiMax = src.PhiMax;
            RcsMax = src.RcsMax;
            DiffMax = src.DiffMax;
            DiffWeight = src.DiffWeight;
            FracGimbal = src.FracGimbal;
            Resize (src.Gimbals);
            for (int g = 0; g < src.Gimbals; g++) {
                GimbalUsable [g] = src.GimbalUsable [g];
                for (int q = 0; q < 4; q++) {
                    GimbalAxes [4 * g + q] = src.GimbalAxes [4 * g + q];
                    GimbalRanges [4 * g + q] = src.GimbalRanges [4 * g + q];
                }
            }
            for (int j = 0; j < Variables; j++) {
                Lower [j] = -1.0;
                Upper [j] = 1.0;
            }
            Prepared = false;
        }
    }
}
