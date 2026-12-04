using System;
using System.Collections.Generic;

namespace Kinematics.AnalyticalJacobianDls
{
    /// <summary>
    /// Provides manipulator kinematics using an analytical Jacobian and damped least squares.
    /// </summary>
    public class AnalyticalJacobianDlsSolver
    {
        // --- MDH parameters (rows 0..6, row 3 is fixed 'e') ---
        private static readonly double[] alpha = { 0.0, Math.PI / 2.0, 0.0, Math.PI / 2.0, 0.0, -Math.PI / 2.0, -Math.PI / 2.0 };
        private static readonly double[] a     = { 0.0, 29.690, 108.0, 0.0, 168.980, 0.0, 0.0 };
        private static readonly double[] d     = { 127.0, 0.0, 0.0, -20.0, 0.0, 0.0, 24.290 };
        private static readonly double[] theta_offset = { 0.0, Math.PI / 2.0, -Math.PI / 2.0, 0.0, -Math.PI, 0.0, 0.0 };

        // --- Joint limits ---
        private const double DEG_TO_RAD = Math.PI / 180.0;
        private const double ORIENTATION_LENGTH_SCALE = 100.0;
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

        private static void EnforceJointLimits(double[] q)
        {
            if (q == null) return;
            int n = Math.Min(6, q.Length);
            for (int i = 0; i < n; i++)
            {
                if (q[i] < jointMin[i]) q[i] = jointMin[i];
                else if (q[i] > jointMax[i]) q[i] = jointMax[i];
            }
        }

        private static bool WithinJointLimits(double[] q)
        {
            if (q == null || q.Length < 6) return false;
            for (int i = 0; i < 6; i++)
                if (q[i] < jointMin[i] - 1e-12 || q[i] > jointMax[i] + 1e-12)
                    return false;
            return true;
        }

        // --- Forward Kinematics ---
        public double[,] Forward(double[] jointAngles, double[] tool, double[] mount, int verbose = 0)
        {
            ValidateJointAngles(jointAngles, nameof(jointAngles));
            ValidatePose(tool, nameof(tool));
            ValidatePose(mount, nameof(mount));

            double[] toolPose = tool ?? new double[6];
            double[] mountPose = mount ?? new double[6];

            double[,] T_base = ComposeTransform(mountPose);
            double[,] T_tool = ComposeTransform(toolPose);
            double[,] T = T_base;

            for (int t = 0; t < alpha.Length; t++)
            {
                double theta;
                if (t == 3)
                    theta = theta_offset[t]; // fixed row
                else
                {
                    int jointIndex = (t < 3) ? t : t - 1;
                    theta = theta_offset[t] + jointAngles[jointIndex];
                }

                double[,] Ti = MDHTransform(alpha[t], a[t], theta, d[t]);
                T = MatMul(T, Ti);

                if (verbose >= 2)
                {
                    Console.WriteLine($"--- Row {t} applied ---");
                    PrintMatrix(Ti);
                    Console.WriteLine("Cumulative:");
                    PrintMatrix(T);
                }
            }

            T = MatMul(T, T_tool);

            if (verbose == 1)
            {
                double[,] T_tmp = T_base;
                for (int t = 0; t < alpha.Length; t++)
                {
                    double theta;
                    if (t == 3)
                        theta = theta_offset[t];
                    else
                    {
                        int jointIndex = (t < 3) ? t : t - 1;
                        theta = theta_offset[t] + jointAngles[jointIndex];
                    }
                    double[,] Ti = MDHTransform(alpha[t], a[t], theta, d[t]);
                    T_tmp = MatMul(T_tmp, Ti);
                    double[] origin = MatVecMul(T_tmp, new[] { 0.0, 0.0, 0.0, 1.0 });
                    Console.WriteLine($"Origin after row {t}: ({origin[0]:F3},{origin[1]:F3},{origin[2]:F3})");
                }
            }

            return T;
        }

        /// <summary>
        /// Finds distinct IK solutions using deterministic multi-start analytical Jacobian DLS.
        /// Candidates are returned only when they satisfy joint limits and reproduce the target by forward kinematics.
        /// </summary>
        public double[][] InverseMultiStartDls(double[,] T_target, double[] mount, double[] tool, int verbose = 0)
        {
            var mountParameters = mount ?? throw new ArgumentNullException(nameof(mount));
            var toolParameters = tool ?? throw new ArgumentNullException(nameof(tool));
            ValidateTarget(T_target, nameof(T_target));
            ValidatePose(mountParameters, nameof(mount));
            ValidatePose(toolParameters, nameof(tool));

            var seeds = new List<double[]> { new double[6] };
            for (var joint = 0; joint < 6; joint++)
                foreach (var angle in new[] { -Math.PI / 2.0, Math.PI / 2.0 })
                {
                    var seed = new double[6];
                    seed[joint] = angle;
                    seeds.Add(seed);
                }

            seeds.Add(new[] { Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0 });
            seeds.Add(new[] { -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0, -Math.PI / 2.0, Math.PI / 2.0 });
            seeds.Add(new[] { Math.PI / 2.0, Math.PI / 2.0, Math.PI / 2.0, Math.PI / 2.0, Math.PI / 2.0, Math.PI / 2.0 });
            seeds.Add(new[] { -Math.PI / 2.0, -Math.PI / 2.0, -Math.PI / 2.0, -Math.PI / 2.0, -Math.PI / 2.0, -Math.PI / 2.0 });

            var solutions = new List<double[]>();
            foreach (var seed in seeds)
            {
                var candidate = InverseJacobianDls(
                    T_target,
                    seed,
                    mountParameters,
                    toolParameters,
                    out var success,
                    maxIterations: 300,
                    tolerancePos: 1e-4,
                    toleranceOri: 1e-5,
                    damping: 1e-2,
                    alpha: 0.5,
                    verbose: 0);

                if (!success || !WithinJointLimits(candidate))
                    continue;

                var error = PoseErrorSE3(Forward(candidate, toolParameters, mountParameters), T_target);
                var positionError = Math.Sqrt(error[0] * error[0] + error[1] * error[1] + error[2] * error[2]);
                var orientationError = Math.Sqrt(error[3] * error[3] + error[4] * error[4] + error[5] * error[5]);
                if (positionError >= 1e-4 || orientationError >= 1e-5)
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
                    if (verbose >= 2)
                        Console.WriteLine($"[Geometric IK] accepted FK-verified candidate: {FormatQ(candidate)}");
                }
            }

            if (verbose >= 1)
                Console.WriteLine($"[Geometric IK] verified solutions={solutions.Count} from {seeds.Count} seeds");

            return solutions.ToArray();
        }

        // --- Jacobian IK (Analytical) ---
        public double[] InverseJacobianDls(
            double[,] T_target,
            double[] q_initial,
            double[] mount,
            double[] tool,
            out bool success,
            int maxIterations = 300,
            double tolerancePos = 1e-6,
            double toleranceOri = 1e-6,
            double damping = 1e-3,
            double alpha = 1.0,
            int verbose = 0)
        {
            ValidateTarget(T_target, nameof(T_target));
            ValidateJointAngles(q_initial, nameof(q_initial));
            ValidatePose(mount, nameof(mount));
            ValidatePose(tool, nameof(tool));
            if (maxIterations <= 0)
                throw new ArgumentOutOfRangeException(nameof(maxIterations), "Must be greater than zero.");
            if (!double.IsFinite(tolerancePos) || tolerancePos <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(tolerancePos), "Must be finite and greater than zero.");
            if (!double.IsFinite(toleranceOri) || toleranceOri <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(toleranceOri), "Must be finite and greater than zero.");
            if (!double.IsFinite(damping) || damping <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(damping), "Must be finite and greater than zero.");
            if (!double.IsFinite(alpha) || alpha <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(alpha), "Must be finite and greater than zero.");

            var toolArg = tool ?? new double[6];
            var mountArg = mount ?? new double[6];

            double[,] T_base = ComposeTransform(mountArg);
            double[,] T_tool = ComposeTransform(toolArg);
            double[,] T_target_robot = MatMul(MatInv(T_base), T_target);
            T_target_robot = MatMul(T_target_robot, MatInv(T_tool));

            double[] q = (double[])q_initial.Clone();
            EnforceJointLimits(q);
            success = false;
            double lambda = damping;

            for (int iter = 0; iter < maxIterations; iter++)
            {
                double[,] T_curr_robot = Forward(q, new double[6], new double[6], 0);
                double[] err = PoseErrorSE3(T_curr_robot, T_target_robot);
                double[,] T_curr_tcp = MatMul(MatMul(T_base, T_curr_robot), T_tool);
                double[] tcpError = PoseErrorSE3(T_curr_tcp, T_target);
                double posNorm = VectorNorm(new[] { tcpError[0], tcpError[1], tcpError[2] });
                double oriNorm = VectorNorm(new[] { tcpError[3], tcpError[4], tcpError[5] });

                if (verbose >= 1)
                    Console.WriteLine($"[Jacobian IK] iter={iter} pos={posNorm:E3} ori={oriNorm:E3}");

                if (posNorm < tolerancePos && oriNorm < toleranceOri && WithinJointLimits(q))
                {
                    success = true;
                    break;
                }

                double[,] J = AnalyticalJacobian(q);
                double[] weightedError = ScaleOrientation(err);
                for (int row = 3; row < 6; row++)
                    for (int column = 0; column < 6; column++)
                        J[row, column] *= ORIENTATION_LENGTH_SCALE;

                bool accepted = false;
                for (int dampingAttempt = 0; dampingAttempt < 8 && !accepted; dampingAttempt++)
                {
                    var normal = new double[6, 6];
                    var rightHandSide = new double[6];
                    for (int row = 0; row < 6; row++)
                    {
                        for (int column = 0; column < 6; column++)
                        {
                            for (int task = 0; task < 6; task++)
                                normal[row, column] += J[task, row] * J[task, column];
                            if (row == column)
                                normal[row, column] += lambda * lambda;
                        }

                        for (int task = 0; task < 6; task++)
                            rightHandSide[row] += J[task, row] * weightedError[task];
                    }

                    if (!TrySolveLinearSystem(normal, rightHandSide, out var dq))
                    {
                        lambda *= 10.0;
                        continue;
                    }

                    double largestStep = 0.0;
                    for (int joint = 0; joint < 6; joint++)
                        largestStep = Math.Max(largestStep, Math.Abs(dq[joint]));
                    if (largestStep > 0.5)
                        for (int joint = 0; joint < 6; joint++)
                            dq[joint] *= 0.5 / largestStep;

                    double currentErrorNorm = VectorNorm(weightedError);
                    for (int lineSearch = 0; lineSearch < 10; lineSearch++)
                    {
                        double stepScale = alpha * Math.Pow(0.5, lineSearch);
                        var candidate = new double[6];
                        for (int joint = 0; joint < 6; joint++)
                            candidate[joint] = q[joint] + stepScale * dq[joint];
                        EnforceJointLimits(candidate);

                        var candidateTransform = Forward(candidate, new double[6], new double[6], 0);
                        var candidateError = ScaleOrientation(PoseErrorSE3(candidateTransform, T_target_robot));
                        if (VectorNorm(candidateError) < currentErrorNorm)
                        {
                            q = candidate;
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

            double[,] T_final_robot = Forward(q, new double[6], new double[6], 0);
            double[,] T_final_tcp = MatMul(MatMul(T_base, T_final_robot), T_tool);
            double[] errF = PoseErrorSE3(T_final_tcp, T_target);
            double pF = VectorNorm(new[] { errF[0], errF[1], errF[2] });
            double oF = VectorNorm(new[] { errF[3], errF[4], errF[5] });
            success = pF < tolerancePos && oF < toleranceOri && WithinJointLimits(q);

            return q;
        }

        // --- Pose / Error utilities ---
        private static double[] PoseErrorSE3(double[,] T_curr, double[,] T_target)
        {
            double[] err = new double[6];
            for (int i = 0; i < 3; i++)
                err[i] = T_target[i, 3] - T_curr[i, 3];

            double[,] R_c = new double[3, 3];
            double[,] R_t = new double[3, 3];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                {
                    R_c[i, j] = T_curr[i, j];
                    R_t[i, j] = T_target[i, j];
                }

            double[,] R_cT = new double[3, 3];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    R_cT[i, j] = R_c[j, i];

            double[,] R_err = new double[3, 3];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                {
                    double s = 0;
                    for (int k = 0; k < 3; k++)
                        s += R_t[i, k] * R_cT[k, j];
                    R_err[i, j] = s;
                }

            double trace = R_err[0, 0] + R_err[1, 1] + R_err[2, 2];
            double theta = Math.Acos(Math.Clamp((trace - 1.0) * 0.5, -1.0, 1.0));
            double[] skew =
            {
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1]
            };

            if (theta < 1e-8)
            {
                for (int i = 0; i < 3; i++)
                    err[i + 3] = 0.5 * skew[i];
            }
            else if (Math.PI - theta < 1e-6)
            {
                double[] axis =
                {
                    Math.Sqrt(Math.Max(0.0, (R_err[0, 0] + 1.0) * 0.5)),
                    Math.Sqrt(Math.Max(0.0, (R_err[1, 1] + 1.0) * 0.5)),
                    Math.Sqrt(Math.Max(0.0, (R_err[2, 2] + 1.0) * 0.5))
                };

                if (axis[0] >= axis[1] && axis[0] >= axis[2])
                {
                    axis[1] = Math.CopySign(axis[1], R_err[0, 1] + R_err[1, 0]);
                    axis[2] = Math.CopySign(axis[2], R_err[0, 2] + R_err[2, 0]);
                }
                else if (axis[1] >= axis[2])
                {
                    axis[0] = Math.CopySign(axis[0], R_err[0, 1] + R_err[1, 0]);
                    axis[2] = Math.CopySign(axis[2], R_err[1, 2] + R_err[2, 1]);
                }
                else
                {
                    axis[0] = Math.CopySign(axis[0], R_err[0, 2] + R_err[2, 0]);
                    axis[1] = Math.CopySign(axis[1], R_err[1, 2] + R_err[2, 1]);
                }

                double axisNorm = VectorNorm(axis);
                for (int i = 0; i < 3; i++)
                    err[i + 3] = theta * axis[i] / axisNorm;
            }
            else
            {
                double scale = theta / (2.0 * Math.Sin(theta));
                for (int i = 0; i < 3; i++)
                    err[i + 3] = scale * skew[i];
            }

            return err;
        }

        // --- Analytical Jacobian ---
        private double[,] AnalyticalJacobian(double[] q)
        {
            double[,] J = new double[6, 6];
            double[,] T = Identity4();
            var origins = new List<double[]>();
            var axes = new List<double[]>();

            for (int t = 0; t < alpha.Length; t++)
            {
                int jointIndex = (t == 3) ? -1 : (t < 3 ? t : t - 1);
                double theta = (jointIndex == -1)
                    ? theta_offset[t]
                    : theta_offset[t] + q[jointIndex];

                double[,] Ti = MDHTransform(alpha[t], a[t], theta, d[t]);
                T = MatMul(T, Ti);

                if (jointIndex != -1)
                {
                    origins.Add(new[] { T[0, 3], T[1, 3], T[2, 3] });
                    axes.Add(new[] { T[0, 2], T[1, 2], T[2, 2] });
                }
            }

            double[] pT = { T[0, 3], T[1, 3], T[2, 3] };

            for (int i = 0; i < 6; i++)
            {
                double[] Oi = origins[i];
                double[] zi = axes[i];
                double vx = pT[0] - Oi[0];
                double vy = pT[1] - Oi[1];
                double vz = pT[2] - Oi[2];

                // linear: z × (p - O)
                J[0, i] = zi[1] * vz - zi[2] * vy;
                J[1, i] = zi[2] * vx - zi[0] * vz;
                J[2, i] = zi[0] * vy - zi[1] * vx;

                // angular: z
                J[3, i] = zi[0];
                J[4, i] = zi[1];
                J[5, i] = zi[2];
            }

            return J;
        }

        private static bool TrySolveLinearSystem(double[,] matrix, double[] rightHandSide, out double[] solution)
        {
            int n = rightHandSide.Length;
            if (matrix.GetLength(0) != n || matrix.GetLength(1) != n)
                throw new ArgumentException("Matrix dimensions must match the right-hand side.", nameof(matrix));

            var work = (double[,])matrix.Clone();
            solution = (double[])rightHandSide.Clone();

            for (int column = 0; column < n; column++)
            {
                int pivotRow = column;
                for (int row = column + 1; row < n; row++)
                    if (Math.Abs(work[row, column]) > Math.Abs(work[pivotRow, column]))
                        pivotRow = row;

                if (!double.IsFinite(work[pivotRow, column]) || Math.Abs(work[pivotRow, column]) < 1e-15)
                    return false;

                if (pivotRow != column)
                {
                    for (int j = column; j < n; j++)
                        (work[column, j], work[pivotRow, j]) = (work[pivotRow, j], work[column, j]);
                    (solution[column], solution[pivotRow]) = (solution[pivotRow], solution[column]);
                }

                double pivot = work[column, column];
                for (int row = column + 1; row < n; row++)
                {
                    double factor = work[row, column] / pivot;
                    for (int j = column + 1; j < n; j++)
                        work[row, j] -= factor * work[column, j];
                    solution[row] -= factor * solution[column];
                }
            }

            for (int row = n - 1; row >= 0; row--)
            {
                for (int column = row + 1; column < n; column++)
                    solution[row] -= work[row, column] * solution[column];
                solution[row] /= work[row, row];
                if (!double.IsFinite(solution[row]))
                    return false;
            }

            return true;
        }

        // --- Generic utilities ---
        private static void ValidateJointAngles(double[] jointAngles, string parameterName)
        {
            if (jointAngles == null || jointAngles.Length != 6)
                throw new ArgumentException("Joint angles must contain exactly 6 values.", parameterName);
            for (int i = 0; i < jointAngles.Length; i++)
                if (!double.IsFinite(jointAngles[i]))
                    throw new ArgumentException("Joint angles must all be finite.", parameterName);
        }

        private static void ValidatePose(double[] pose, string parameterName)
        {
            if (pose == null)
                return;
            if (pose.Length != 6)
                throw new ArgumentException("Pose must contain exactly 6 values.", parameterName);
            for (int i = 0; i < pose.Length; i++)
                if (!double.IsFinite(pose[i]))
                    throw new ArgumentException("Pose values must all be finite.", parameterName);
        }

        private static void ValidateTarget(double[,] target, string parameterName)
        {
            if (target == null || target.GetLength(0) != 4 || target.GetLength(1) != 4)
                throw new ArgumentException("Target transform must be a 4x4 matrix.", parameterName);
            for (int row = 0; row < 4; row++)
                for (int column = 0; column < 4; column++)
                    if (!double.IsFinite(target[row, column]))
                        throw new ArgumentException("Target transform values must all be finite.", parameterName);
        }

        private static double VectorNorm(double[] vector)
        {
            double sum = 0.0;
            for (int i = 0; i < vector.Length; i++)
                sum += vector[i] * vector[i];
            return Math.Sqrt(sum);
        }

        private static double[] ScaleOrientation(double[] vector)
        {
            var scaled = (double[])vector.Clone();
            for (int i = 3; i < 6; i++)
                scaled[i] *= ORIENTATION_LENGTH_SCALE;
            return scaled;
        }

        private static double[,] ComposeTransform(double[] pose)
        {
            double[,] T = Identity4();
            if (pose == null) return T;
            T = MatMul(T, RotZ(pose[5]));
            T = MatMul(T, RotY(pose[4]));
            T = MatMul(T, RotX(pose[3]));
            T[0, 3] = pose[0];
            T[1, 3] = pose[1];
            T[2, 3] = pose[2];
            return T;
        }

        private static double[,] MDHTransform(double alpha, double a, double theta, double d)
        {
            double ca = Math.Cos(alpha), sa = Math.Sin(alpha);
            double ct = Math.Cos(theta), st = Math.Sin(theta);

            double[,] Rx = {
                {1,0,0,0},
                {0,ca,-sa,0},
                {0,sa,ca,0},
                {0,0,0,1}
            };
            double[,] Tx = Identity4(); Tx[0, 3] = a;
            double[,] Rz = {
                {ct,-st,0,0},
                {st, ct,0,0},
                {0, 0,1,0},
                {0, 0,0,1}
            };
            double[,] Tz = Identity4(); Tz[2, 3] = d;

            return MatMul(MatMul(MatMul(Rx, Tx), Rz), Tz);
        }

        private static double[,] RotX(double a)
        {
            double c = Math.Cos(a), s = Math.Sin(a);
            return new double[,] {
                {1,0,0,0},
                {0,c,-s,0},
                {0,s,c,0},
                {0,0,0,1}
            };
        }
        private static double[,] RotY(double a)
        {
            double c = Math.Cos(a), s = Math.Sin(a);
            return new double[,] {
                {c,0,s,0},
                {0,1,0,0},
                {-s,0,c,0},
                {0,0,0,1}
            };
        }
        private static double[,] RotZ(double a)
        {
            double c = Math.Cos(a), s = Math.Sin(a);
            return new double[,] {
                {c,-s,0,0},
                {s, c,0,0},
                {0, 0,1,0},
                {0, 0,0,1}
            };
        }

        private static double[,] MatMul(double[,] A, double[,] B)
        {
            double[,] C = new double[4, 4];
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                {
                    double s = 0;
                    for (int k = 0; k < 4; k++)
                        s += A[i, k] * B[k, j];
                    C[i, j] = s;
                }
            return C;
        }

        private static double[] MatVecMul(double[,] M, double[] v)
        {
            double[] r = new double[4];
            for (int i = 0; i < 4; i++)
            {
                double s = 0;
                for (int j = 0; j < 4; j++)
                    s += M[i, j] * v[j];
                r[i] = s;
            }
            return r;
        }

        private static double[,] Identity4()
        {
            double[,] I = new double[4, 4];
            for (int i = 0; i < 4; i++) I[i, i] = 1.0;
            return I;
        }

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
            double[,] Tinv = Identity4();
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    Tinv[i, j] = Rt[i, j];
            for (int i = 0; i < 3; i++)
                Tinv[i, 3] = pt[i];
            return Tinv;
        }

        private static void PrintMatrix(double[,] M)
        {
            for (int i = 0; i < M.GetLength(0); i++)
            {
                for (int j = 0; j < M.GetLength(1); j++)
                    Console.Write($"{M[i, j]:F4}\t");
                Console.WriteLine();
            }
        }

        // Angle-axis error (legacy)
        private static double[] PoseError(double[,] T1, double[,] T2)
        {
            return PoseErrorSE3(T1, T2);
        }

        // Numerical Jacobian (legacy)
        private double[,] Jacobian(double[] q, double[] tool, double[] mount)
        {
            int n = q.Length;
            double[,] J = new double[6, n];
            double eps = 1e-6;
            double[,] T0 = Forward(q, tool ?? new double[6], mount ?? new double[6], 0);
            for (int i = 0; i < n; i++)
            {
                double[] qd = (double[])q.Clone();
                qd[i] += eps;
                double[,] Td = Forward(qd, tool ?? new double[6], mount ?? new double[6], 0);
                double[] dPose = PoseError(T0, Td);
                for (int r = 0; r < 6; r++)
                    J[r, i] = dPose[r] / eps;
            }
            return J;
        }

        private static double[,] MatrixInverse(double[,] M)
        {
            int n = M.GetLength(0);
            double[,] A = new double[n, n];
            Array.Copy(M, A, M.Length);
            double[,] I = new double[n, n];
            for (int i = 0; i < n; i++) I[i, i] = 1.0;
            for (int i = 0; i < n; i++)
            {
                double diag = A[i, i];
                if (Math.Abs(diag) < 1e-12) throw new InvalidOperationException("Matrix singular.");
                for (int j = 0; j < n; j++)
                {
                    A[i, j] /= diag;
                    I[i, j] /= diag;
                }
                for (int k = 0; k < n; k++)
                {
                    if (k == i) continue;
                    double factor = A[k, i];
                    for (int j = 0; j < n; j++)
                    {
                        A[k, j] -= factor * A[i, j];
                        I[k, j] -= factor * I[i, j];
                    }
                }
            }
            return I;
        }

        private static double[,] TransformUpToJointCount(double[] q, int jointCount)
        {
            double[,] T = Identity4();
            for (int t = 0; t < alpha.Length; t++)
            {
                int rowJointIndex = (t == 3) ? -1 : (t < 3 ? t : t - 1);
                bool apply = false;
                if (rowJointIndex == -1)
                {
                    if (jointCount > 3) apply = true;
                }
                else
                {
                    if (rowJointIndex < jointCount) apply = true;
                }
                if (!apply) continue;

                double theta = (rowJointIndex == -1)
                    ? theta_offset[t]
                    : theta_offset[t] + q[rowJointIndex];

                double[,] Ti = MDHTransform(alpha[t], a[t], theta, d[t]);
                T = MatMul(T, Ti);
            }
            return T;
        }

        private static double NormalizeAngle(double angle)
        {
            double a = angle;
            while (a <= -Math.PI) a += 2.0 * Math.PI;
            while (a > Math.PI) a -= 2.0 * Math.PI;
            return a;
        }

        // ZYX Euler extraction (R = Rz(rz) Ry(ry) Rx(rx))
        private static bool TryExtractZYX(double[,] R, out double rx, out double ry, out double rz)
        {
            if (R.GetLength(0) != 3 || R.GetLength(1) != 3)
            {
                rx = ry = rz = 0;
                return false;
            }

            double r00 = R[0, 0], r10 = R[1, 0], r20 = R[2, 0];
            double r21 = R[2, 1], r22 = R[2, 2];
            double r01 = R[0, 1], r11 = R[1, 1];

            double cy = Math.Sqrt(r00 * r00 + r10 * r10);
            ry = Math.Atan2(-r20, cy);

            const double EPS = 1e-12;
            if (cy < EPS)
            {
                rx = 0.0;
                rz = Math.Atan2(-r01, r11);
            }
            else
            {
                rx = Math.Atan2(r21, r22);
                rz = Math.Atan2(r10, r00);
            }
            return true;
        }

        private static string FormatQ(double[] q)
        {
            if (q == null) return "(null)";
            var parts = new string[q.Length];
            for (int i = 0; i < q.Length; i++)
                parts[i] = q[i].ToString("F6");
            return string.Join(", ", parts);
        }
    }
}
