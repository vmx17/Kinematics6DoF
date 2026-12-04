using System;
using System.Collections.Generic;
using System.Linq;

namespace Kinematics.FiniteDifferenceJacobianDls
{
    /// <summary>
    /// Provides manipulator kinematics using finite-difference Jacobians and damped least squares.
    /// </summary>
    public class FiniteDifferenceJacobianDlsSolver
    {
        /// <summary>
        /// Optional diagnostic callback used when verbose output is enabled.
        /// </summary>
        public Action<string>? Logger { get; set; }

        private void Log(string message) => Logger?.Invoke(message);

        // MDH parameters mapped directly to the table rows.
        // Each index t corresponds to the MDH row used to build ^{t}T_{t+1}:
        // t = 0 => ^0T1 (uses alpha_0, a_0, d1, theta1)
        // t = 1 => ^1T2 (uses alpha_1, a_1, d2, theta2)
        // ...
        // Note: there is a fixed row "e" between joints 3 and 4 at index 3.
        private static readonly double[] alpha = { 0.0, Math.PI / 2.0, Math.PI, -Math.PI / 2.0, 0.0, -Math.PI / 2.0, Math.PI / 2.0 };
        private static readonly double[] a     = { 0.0, 29.690, 108.0, 20.0, 0.0, 0.0, 0.0 };
        // d array stores d1..d6 with the fixed 'e' row included (d_e = 0)
        private static readonly double[] d     = { 127.0, 0.0, 0.0, 0.0, 168.980, 0.0, 24.290 };
        // theta offsets for theta_i (theta_i = theta_offset[t] + jointAngle when that row corresponds to a joint)
        private static readonly double[] theta_offset = { 0.0, Math.PI / 2.0, 0.0, 0.0, 0.0, -Math.PI / 2.0, 0.0 };

        // --- Joint limits (degrees -> radians) ---
        private const double DEG_TO_RAD = Math.PI / 180.0;
        // θ1..θ5 : [-179.9999, 180.0000], θ6: [-359.9999, 360.0000]
        private static readonly double[] jointMin = {
            -179.9999 * DEG_TO_RAD,
            -179.9999 * DEG_TO_RAD,
            -179.9999 * DEG_TO_RAD,
            -179.9999 * DEG_TO_RAD,
            -179.9999 * DEG_TO_RAD,
            -359.9999 * DEG_TO_RAD
        };
        private static readonly double[] jointMax = {
             180.0000 * DEG_TO_RAD,
             180.0000 * DEG_TO_RAD,
             180.0000 * DEG_TO_RAD,
             180.0000 * DEG_TO_RAD,
             180.0000 * DEG_TO_RAD,
             360.0000 * DEG_TO_RAD
        };

        // Utility: clamp q to joint limits (in-place)
        private static void EnforceJointLimits(double[] q)
        {
            if (q == null) return;
            var n = Math.Min(q.Length, 6);
            for (var i = 0; i < n; i++)
            {
                if (q[i] < jointMin[i]) q[i] = jointMin[i];
                else if (q[i] > jointMax[i]) q[i] = jointMax[i];
            }
        }

        // Utility: check if q is within joint limits
        private static bool WithinJointLimits(double[] q)
        {
            if (q == null || q.Length < 6) return false;
            for (var i = 0; i < 6; i++)
            {
                if (q[i] < jointMin[i] - 1e-12 || q[i] > jointMax[i] + 1e-12) return false;
            }
            return true;
        }

        /// <summary>
        /// Computes the Forward Kinematics for the manipulator.
        /// Uses the MDH row mapping described above. The transform rows include the fixed 'e' row at index 3.
        /// </summary>
        /// <param name="jointAngles">length-6 array: theta1..theta6</param>
        /// <param name="tool">6-element tool (Xt,Yt,Zt,rx,ry,rz) or null for identity</param>
        /// <param name="mount">6-element mount (X0,Y0,Z0,rx0,ry0,rz0) or null for identity</param>
        /// <param name="verbose">0 none, 1 origins, 2 full matrices after each step</param>
        /// <returns>4x4 homogeneous transform of TCP in world coordinates</returns>
        public double[,] Forward(double[] jointAngles, double[] tool, double[] mount, int verbose = 0)
        {
            if (jointAngles == null || jointAngles.Length != 6)
                throw new ArgumentException("jointAngles must be length 6 (theta1..theta6).", nameof(jointAngles));
            ValidatePose(tool, nameof(tool));
            ValidatePose(mount, nameof(mount));

            double[] toolPose = tool ?? new double[6];
            double[] mountPose = mount ?? new double[6];

            // Compose base mounting transformation (row-major)
            double[,] T_base = FiniteDifferenceJacobianDlsSolver.ComposeTransform(mountPose);
            // Compose tool transformation (row-major)
            double[,] T_tool = FiniteDifferenceJacobianDlsSolver.ComposeTransform(toolPose);

            // Start with the base transform
            double[,] T = T_base;

            // There are 7 MDH rows (including the fixed 'e' row). For rows t=0..6:
            // - when row corresponds to joint i, joint index mapping is:
            //     if t < 3 -> jointIndex = t  (t=0->joint1, t=1->joint2, t=2->joint3)
            //     if t == 3 -> fixed 'e' (no joint angle)
            //     if t > 3 -> jointIndex = t-1 (t=4->joint4 (index3), t=5->joint5 (index4), t=6->joint6 (index5))
            for (var t = 0; t < alpha.Length; t++)
            {
                double theta;
                if (t == 3)
                {
                    // fixed row 'e' — no joint angle, only offset
                    theta = theta_offset[t];
                }
                else
                {
                    var jointIndex = (t < 3) ? t : (t - 1);
                    theta = theta_offset[t] + jointAngles[jointIndex];
                }

                double[,] T_i = FiniteDifferenceJacobianDlsSolver.MDHTransform(alpha[t], a[t], theta, d[t]);

                // Multiply chain: T = T * T_i  (row-major; vectors treated as column vectors)
                T = FiniteDifferenceJacobianDlsSolver.MatMul(T, T_i);

                if (verbose >= 2)
                {
                    Log($"--- After applying row {t} (MDH row {(t == 3 ? "e" : $"joint { (t < 3 ? t+1 : t) }")} ) ---");
                    PrintMatrix(T_i);
                    Log("--- Cumulative T ---");
                    PrintMatrix(T);
                }
            }

            // Apply tool transform
            T = FiniteDifferenceJacobianDlsSolver.MatMul(T, T_tool);

            if (verbose == 1)
            {
                // Output local origins in absolute coordinates after each MDH row
                double[,] T_tmp = T_base;
                for (var t = 0; t < alpha.Length; t++)
                {
                    double theta;
                    if (t == 3)
                        theta = theta_offset[t];
                    else
                    {
                        var jointIndex = (t < 3) ? t : (t - 1);
                        theta = theta_offset[t] + jointAngles[jointIndex];
                    }

                    double[,] T_i = FiniteDifferenceJacobianDlsSolver.MDHTransform(alpha[t], a[t], theta, d[t]);
                    T_tmp = FiniteDifferenceJacobianDlsSolver.MatMul(T_tmp, T_i);
                    double[] origin = { 0, 0, 0, 1 };
                    double[] absOrigin = FiniteDifferenceJacobianDlsSolver.MatVecMul(T_tmp, origin);
                    Log($"Origin after row {t} -> ({absOrigin[0]:F3}, {absOrigin[1]:F3}, {absOrigin[2]:F3})");
                }
            }

            return T;
        }

        /// <summary>
        /// Finds distinct IK solutions using deterministic multi-start finite-difference Jacobian DLS.
        /// </summary>
        /// <param name="T_target">4x4 target transformation matrix (double[,]) for TCP.</param>
        /// <param name="mount">Array of 6 base mounting parameters.</param>
        /// <param name="tool">Array of 6 tool parameters.</param>
        /// <param name="verbose">Verbosity level.</param>
        /// <returns>Verified joint-angle solutions found from the deterministic seed set.</returns>
        public double[][] InverseMultiStartDls(double[,] T_target, double[] mount, double[] tool, int verbose = 0)
        {
            ValidateTarget(T_target, nameof(T_target));
            ValidatePose(mount, nameof(mount));
            ValidatePose(tool, nameof(tool));

            var seeds = new List<double[]> { new double[6] };
            for (var joint = 0; joint < 6; joint++)
            {
                foreach (var angle in new[] { -Math.PI / 2.0, Math.PI / 2.0 })
                {
                    var seed = new double[6];
                    seed[joint] = angle;
                    seeds.Add(seed);
                }
            }

            seeds.Add(new[] { Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0 });
            seeds.Add(new[] { -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0 });
            seeds.Add(Enumerable.Repeat(Math.PI / 2.0, 6).ToArray());
            seeds.Add(Enumerable.Repeat(-Math.PI / 2.0, 6).ToArray());

            var solutions = new List<double[]>();
            foreach (var seed in seeds)
            {
                var candidate = InverseJacobianDls(
                    T_target,
                    seed,
                    mount,
                    tool,
                    out var success,
                    maxIterations: 300,
                    tolerance: 1e-5,
                    alpha: 0.75,
                    damping: 1e-2,
                    verbose: 0);

                if (!success || !WithinJointLimits(candidate))
                    continue;

                var poseError = PoseError(Forward(candidate, tool, mount), T_target);
                if (VectorNorm(poseError) >= 1e-5)
                    continue;

                var duplicate = solutions.Exists(solution =>
                {
                    for (var i = 0; i < 6; i++)
                        if (Math.Abs(NormalizeAngle(solution[i] - candidate[i])) > 1e-4)
                            return false;
                    return true;
                });

                if (!duplicate)
                {
                    solutions.Add(candidate);
                    if (verbose > 0)
                        Log($"Geometric IK candidate accepted: {FormatQ(candidate)}");
                }
            }

            if (verbose > 0)
                Log($"Geometric IK found {solutions.Count} verified solution(s) from {seeds.Count} deterministic seeds.");

            return solutions.ToArray();
        }

        /// <summary>
        /// Solves inverse kinematics using a finite-difference Jacobian and damped least squares.
        /// </summary>
        /// <param name="T_target">4x4 target transformation matrix (double[,]) for TCP.</param>
        /// <param name="q_initial">Initial guess for joint angles (double[6]).</param>
        /// <param name="mount">Array of 6 base mounting parameters.</param>
        /// <param name="tool">Array of 6 tool parameters.</param>
        /// <param name="success">True if solution found within tolerance.</param>
        /// <param name="maxIterations">Maximum number of iterations.</param>
        /// <param name="tolerance">Solution tolerance.</param>
        /// <param name="alpha">Step size scaling factor.</param>
        /// <param name="damping">Damping factor for Jacobian inversion.</param>
        /// <param name="verbose">Verbosity level.</param>
        /// <returns>Joint angles solution (double[6]).</returns>
        public double[] InverseJacobianDls(
            double[,] T_target,
            double[] q_initial,
            double[] mount,
            double[] tool,
            out bool success,
            int maxIterations = 300,
            double tolerance = 1e-6,
            double alpha = 1.0,
            double damping = 1e-3,
            int verbose = 0)
        {
            ValidateTarget(T_target, nameof(T_target));
            if (q_initial == null || q_initial.Length != 6)
                throw new ArgumentException("q_initial must be length 6", nameof(q_initial));
            ValidatePose(mount, nameof(mount));
            ValidatePose(tool, nameof(tool));
            if (maxIterations <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxIterations));
            if (!double.IsFinite(tolerance) || tolerance <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(tolerance));
            if (!double.IsFinite(alpha) || alpha <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(alpha));
            if (!double.IsFinite(damping) || damping <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(damping));

            var toolArg = tool ?? new double[6];
            var mountArg = mount ?? new double[6];
            var q = (double[])q_initial.Clone();
            EnforceJointLimits(q);
            success = false;
            var lambda = damping;

            for (var iteration = 0; iteration < maxIterations; iteration++)
            {
                var current = Forward(q, toolArg, mountArg);
                var error = PoseError(current, T_target);
                var errorNorm = VectorNorm(error);
                if (verbose > 0)
                    Log($"Iter {iteration}: pose error = {errorNorm:E3}");

                if (errorNorm < tolerance)
                {
                    success = true;
                    break;
                }

                var weightedError = ScaleOrientation(error);
                var jacobian = Jacobian(q, toolArg, mountArg);
                var accepted = false;

                for (var dampingAttempt = 0; dampingAttempt < 8 && !accepted; dampingAttempt++)
                {
                    var pseudoInverse = DampedPseudoInverse(jacobian, lambda);
                    var step = MatVecMul(pseudoInverse, weightedError);
                    var largestStep = step.Max(Math.Abs);
                    if (largestStep > 0.5)
                    {
                        var scale = 0.5 / largestStep;
                        for (var i = 0; i < step.Length; i++)
                            step[i] *= scale;
                    }

                    for (var lineSearch = 0; lineSearch < 8; lineSearch++)
                    {
                        var scale = alpha * Math.Pow(0.5, lineSearch);
                        var trial = (double[])q.Clone();
                        for (var i = 0; i < trial.Length; i++)
                            trial[i] += scale * step[i];
                        EnforceJointLimits(trial);

                        var trialError = ScaleOrientation(PoseError(Forward(trial, toolArg, mountArg), T_target));
                        if (VectorNorm(trialError) < VectorNorm(weightedError))
                        {
                            q = trial;
                            lambda = Math.Max(damping, lambda * 0.5);
                            accepted = true;
                            break;
                        }
                    }

                    if (!accepted)
                        lambda *= 10.0;
                }

                if (!accepted)
                    break;
            }

            success = VectorNorm(PoseError(Forward(q, toolArg, mountArg), T_target)) < tolerance
                && WithinJointLimits(q);
            return q;
        }

        // --- Utility functions (unchanged) ---

        // Compose a homogeneous transformation from (X, Y, Z, rx, ry, rz)
        private static double[,] ComposeTransform(double[] pose)
        {
            double[,] T = FiniteDifferenceJacobianDlsSolver.Identity4();
            if (pose == null) return T;
            T = FiniteDifferenceJacobianDlsSolver.MatMul(T, FiniteDifferenceJacobianDlsSolver.RotZ(pose[5]));
            T = FiniteDifferenceJacobianDlsSolver.MatMul(T, FiniteDifferenceJacobianDlsSolver.RotY(pose[4]));
            T = FiniteDifferenceJacobianDlsSolver.MatMul(T, FiniteDifferenceJacobianDlsSolver.RotX(pose[3]));
            T[0, 3] = pose[0];
            T[1, 3] = pose[1];
            T[2, 3] = pose[2];
            return T;
        }

        // MDH transformation matrix (follows the sequence: RotX(alpha) -> TransX(a) -> RotZ(theta) -> TransZ(d))
        private static double[,] MDHTransform(double alpha, double a, double theta, double d)
        {
            double ca = Math.Cos(alpha), sa = Math.Sin(alpha);
            double ct = Math.Cos(theta), st = Math.Sin(theta);

            // Build RotX(alpha)
            double[,] Rx = new double[,] {
                {1,0,0,0},
                {0,ca,-sa,0},
                {0,sa,ca,0},
                {0,0,0,1}
            };
            // TransX(a)
            double[,] Tx = FiniteDifferenceJacobianDlsSolver.Identity4();
            Tx[0, 3] = a;
            // RotZ(theta)
            double[,] Rz = new double[,] {
                {ct,-st,0,0},
                {st,ct,0,0},
                {0,0,1,0},
                {0,0,0,1}
            };
            // TransZ(d)
            double[,] Tz = FiniteDifferenceJacobianDlsSolver.Identity4();
            Tz[2, 3] = d;

            // Sequence: RotX(alpha) -> TransX(a) -> RotZ(theta) -> TransZ(d)
            double[,] T = FiniteDifferenceJacobianDlsSolver.MatMul(Rx, Tx);
            T = FiniteDifferenceJacobianDlsSolver.MatMul(T, Rz);
            T = FiniteDifferenceJacobianDlsSolver.MatMul(T, Tz);
            return T;
        }

        // Rotation matrices
        private static double[,] RotX(double angle)
        {
            double c = Math.Cos(angle), s = Math.Sin(angle);
            return new double[,] {
                {1,0,0,0},
                {0,c,-s,0},
                {0,s,c,0},
                {0,0,0,1}
            };
        }
        private static double[,] RotY(double angle)
        {
            double c = Math.Cos(angle), s = Math.Sin(angle);
            return new double[,] {
                {c,0,s,0},
                {0,1,0,0},
                {-s,0,c,0},
                {0,0,0,1}
            };
        }
        private static double[,] RotZ(double angle)
        {
            double c = Math.Cos(angle), s = Math.Sin(angle);
            return new double[,] {
                {c,-s,0,0},
                {s,c,0,0},
                {0,0,1,0},
                {0,0,0,1}
            };
        }

        // Matrix multiplication (4x4)
        private static double[,] MatMul(double[,] A, double[,] B)
        {
            int n = 4;
            double[,] C = new double[n, n];
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                {
                    double s = 0.0;
                    for (int k = 0; k < n; k++)
                        s += A[i, k] * B[k, j];
                    C[i, j] = s;
                }
            return C;
        }

        // Matrix-vector multiplication (4x4 * 4x1)
        private static double[] MatVecMul(double[,] M, double[] v)
        {
            if (M.GetLength(1) != v.Length)
                throw new ArgumentException("Matrix column count must match vector length.", nameof(v));

            double[] r = new double[M.GetLength(0)];
            for (int i = 0; i < M.GetLength(0); i++)
            {
                double s = 0.0;
                for (int j = 0; j < M.GetLength(1); j++)
                    s += M[i, j] * v[j];
                r[i] = s;
            }
            return r;
        }

        // Identity matrix (4x4)
        private static double[,] Identity4()
        {
            double[,] I = new double[4, 4];
            for (int i = 0; i < 4; i++)
                I[i, i] = 1.0;
            return I;
        }

        // Matrix inverse (for 4x4 homogeneous, only rotation+translation)
        private static double[,] MatInv(double[,] T)
        {
            double[,] R = new double[3, 3];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    R[i, j] = T[i, j];
            double[,] Rt = new double[3, 3];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    Rt[i, j] = R[j, i];
            double[] p = { T[0, 3], T[1, 3], T[2, 3] };
            double[] pt = new double[3];
            for (int i = 0; i < 3; i++)
            {
                pt[i] = 0;
                for (int j = 0; j < 3; j++)
                    pt[i] -= Rt[i, j] * p[j];
            }
            double[,] Tinv = FiniteDifferenceJacobianDlsSolver.Identity4();
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    Tinv[i, j] = Rt[i, j];
            for (int i = 0; i < 3; i++)
                Tinv[i, 3] = pt[i];
            return Tinv;
        }

        // Print matrix (for verbose)
        private void PrintMatrix(double[,] M)
        {
            for (int i = 0; i < M.GetLength(0); i++)
            {
                var row = new System.Text.StringBuilder();
                for (int j = 0; j < M.GetLength(1); j++)
                    row.Append($"{M[i, j]:F4}\t");
                Log(row.ToString());
            }
        }

        private static void ValidatePose(double[]? pose, string parameterName)
        {
            if (pose != null && pose.Length != 6)
                throw new ArgumentException("Pose must contain exactly 6 values (x, y, z, rx, ry, rz).", parameterName);
        }

        private static void ValidateTarget(double[,] target, string parameterName)
        {
            if (target == null || target.GetLength(0) != 4 || target.GetLength(1) != 4)
                throw new ArgumentException("Target transform must be a 4x4 matrix.", parameterName);
        }

        // Pose error between two transforms (position + full orientation via angle-axis)
        private static double[] PoseError(double[,] T1, double[,] T2)
        {
            var error = new double[6];
            for (var i = 0; i < 3; i++)
                error[i] = T2[i, 3] - T1[i, 3];

            var rotationError = new double[3, 3];
            for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                {
                    var value = 0.0;
                    for (var k = 0; k < 3; k++)
                        value += T2[i, k] * T1[j, k];
                    rotationError[i, j] = value;
                }

            var trace = rotationError[0, 0] + rotationError[1, 1] + rotationError[2, 2];
            var angle = Math.Acos(Math.Clamp((trace - 1.0) * 0.5, -1.0, 1.0));
            var skew = new[]
            {
                rotationError[2, 1] - rotationError[1, 2],
                rotationError[0, 2] - rotationError[2, 0],
                rotationError[1, 0] - rotationError[0, 1]
            };

            if (angle < 1e-8)
            {
                for (var i = 0; i < 3; i++)
                    error[i + 3] = 0.5 * skew[i];
            }
            else if (Math.PI - angle < 1e-6)
            {
                var axis = new[]
                {
                    Math.Sqrt(Math.Max(0.0, (rotationError[0, 0] + 1.0) * 0.5)),
                    Math.Sqrt(Math.Max(0.0, (rotationError[1, 1] + 1.0) * 0.5)),
                    Math.Sqrt(Math.Max(0.0, (rotationError[2, 2] + 1.0) * 0.5))
                };

                if (axis[0] >= axis[1] && axis[0] >= axis[2])
                {
                    axis[1] = Math.CopySign(axis[1], rotationError[0, 1] + rotationError[1, 0]);
                    axis[2] = Math.CopySign(axis[2], rotationError[0, 2] + rotationError[2, 0]);
                }
                else if (axis[1] >= axis[2])
                {
                    axis[0] = Math.CopySign(axis[0], rotationError[0, 1] + rotationError[1, 0]);
                    axis[2] = Math.CopySign(axis[2], rotationError[1, 2] + rotationError[2, 1]);
                }
                else
                {
                    axis[0] = Math.CopySign(axis[0], rotationError[0, 2] + rotationError[2, 0]);
                    axis[1] = Math.CopySign(axis[1], rotationError[1, 2] + rotationError[2, 1]);
                }

                var axisNorm = VectorNorm(axis);
                for (var i = 0; i < 3; i++)
                    error[i + 3] = angle * axis[i] / axisNorm;
            }
            else
            {
                var scale = angle / (2.0 * Math.Sin(angle));
                for (var i = 0; i < 3; i++)
                    error[i + 3] = scale * skew[i];
            }

            return error;
        }

        // Jacobian (numerical) using full pose error (position + angle-axis)
        private double[,] Jacobian(double[] q, double[] tool, double[] mount)
        {
            var jointCount = q.Length;
            var jacobian = new double[6, jointCount];
            const double epsilon = 1e-6;
            var current = Forward(q, tool, mount);

            for (var joint = 0; joint < jointCount; joint++)
            {
                var perturbed = (double[])q.Clone();
                perturbed[joint] += epsilon;
                var poseDelta = PoseError(current, Forward(perturbed, tool, mount));
                for (var row = 0; row < 6; row++)
                    jacobian[row, joint] = poseDelta[row] / epsilon * (row >= 3 ? 100.0 : 1.0);
            }

            return jacobian;
        }

        private static double[,] DampedPseudoInverse(double[,] jacobian, double damping)
        {
            var taskDimension = jacobian.GetLength(0);
            var jointDimension = jacobian.GetLength(1);
            var normal = new double[taskDimension, taskDimension];

            for (var row = 0; row < taskDimension; row++)
                for (var column = 0; column < taskDimension; column++)
                {
                    for (var joint = 0; joint < jointDimension; joint++)
                        normal[row, column] += jacobian[row, joint] * jacobian[column, joint];
                    if (row == column)
                        normal[row, column] += damping * damping;
                }

            var normalInverse = MatrixInverse(normal);
            var pseudoInverse = new double[jointDimension, taskDimension];
            for (var joint = 0; joint < jointDimension; joint++)
                for (var task = 0; task < taskDimension; task++)
                    for (var inner = 0; inner < taskDimension; inner++)
                        pseudoInverse[joint, task] += jacobian[inner, joint] * normalInverse[inner, task];

            return pseudoInverse;
        }

        // Matrix inverse (Gauss-Jordan; small matrices)
        private static double[,] MatrixInverse(double[,] matrix)
        {
            var size = matrix.GetLength(0);
            if (size != matrix.GetLength(1))
                throw new ArgumentException("Matrix must be square.", nameof(matrix));

            var work = (double[,])matrix.Clone();
            var inverse = new double[size, size];
            for (var i = 0; i < size; i++)
                inverse[i, i] = 1.0;

            for (var column = 0; column < size; column++)
            {
                var pivotRow = column;
                for (var row = column + 1; row < size; row++)
                    if (Math.Abs(work[row, column]) > Math.Abs(work[pivotRow, column]))
                        pivotRow = row;

                if (Math.Abs(work[pivotRow, column]) < 1e-15)
                    throw new InvalidOperationException("Damped normal matrix is singular.");

                if (pivotRow != column)
                    for (var j = 0; j < size; j++)
                    {
                        (work[column, j], work[pivotRow, j]) = (work[pivotRow, j], work[column, j]);
                        (inverse[column, j], inverse[pivotRow, j]) = (inverse[pivotRow, j], inverse[column, j]);
                    }

                var pivot = work[column, column];
                for (var j = 0; j < size; j++)
                {
                    work[column, j] /= pivot;
                    inverse[column, j] /= pivot;
                }

                for (var row = 0; row < size; row++)
                {
                    if (row == column)
                        continue;
                    var factor = work[row, column];
                    for (var j = 0; j < size; j++)
                    {
                        work[row, j] -= factor * work[column, j];
                        inverse[row, j] -= factor * inverse[column, j];
                    }
                }
            }

            return inverse;
        }

        // Normalize angle to range (-PI, PI]
        private static double NormalizeAngle(double angle)
        {
            double a = angle;
            while (a <= -Math.PI) a += 2.0 * Math.PI;
            while (a > Math.PI) a -= 2.0 * Math.PI;
            return a;
        }

        // Helper to format q array for printing (diagnostics)
        private static string FormatQ(double[] q)
        {
            if (q == null) return "(null)";
            var s = "";
            for (int i = 0; i < q.Length; i++)
                s += $"{q[i]:F6}" + (i + 1 < q.Length ? ", " : "");
            return s;
        }

        private static double VectorNorm(double[] vector)
        {
            double sum = 0;
            for (int i = 0; i < vector.Length; i++)
                sum += vector[i] * vector[i];
            return Math.Sqrt(sum);
        }

        private static double[] ScaleOrientation(double[] vector)
        {
            if (vector.Length != 6) throw new ArgumentException("Expected vector of length 6.", nameof(vector));
            double[] scaled = new double[6];
            Array.Copy(vector, scaled, 3);
            for (int i = 3; i < 6; i++)
                scaled[i] = vector[i] * 100.0;
            return scaled;
        }
    }
}
