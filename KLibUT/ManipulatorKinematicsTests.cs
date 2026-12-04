using System;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using KinematicsRM;
using RowMeasureUtility;
using FiniteDifferenceJacobianDlsSolver = Kinematics.FiniteDifferenceJacobianDls.FiniteDifferenceJacobianDlsSolver;
using AnalyticalJacobianDlsSolver = Kinematics.AnalyticalJacobianDls.AnalyticalJacobianDlsSolver;

namespace KLibUT
{
    [TestClass]
    public class ManipulatorKinematicsTests
    {
        private static Manipulator6DoF CreateDefaultRobot() =>
            ManipulatorFactory.CreateManipulator("MiRobot"); // uses default "null" tool

        private static double NormalizeAngle(double a)
        {
            while (a > Math.PI) a -= 2 * Math.PI;
            while (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }

        private static double JointVectorMaxError(double[] a, double[] b) =>
            a.Zip(b, (x, y) => Math.Abs(NormalizeAngle(x - y))).Max();

        private static bool MiRobotJointAnglesEquivalent(double[] actual, double[] expected, double tolerance) =>
            Enumerable.Range(0, 4).All(index =>
                Math.Abs(NormalizeAngle(actual[index] - expected[index])) < tolerance)
            && Math.Abs(NormalizeAngle(actual[4] + actual[5] - expected[4] - expected[5])) < tolerance;

        private static double[][] CreateRoundTripJointConfigurations() => new[]
        {
            new[] { 0.15, -0.35, 0.65, 0.25, 0.65, -0.2 },
            new[] { -0.4, 0.25, -0.6, 0.5, -0.7, 0.35 },
            new[] { 0.3, -0.1, 0.9, -0.35, 0.8, -0.25 }
        };

        private static double[] CreatePerturbedJointGuess(double[] joints)
        {
            var offsets = new[] { 0.015, -0.012, 0.01, -0.014, 0.012, -0.01 };
            return joints.Zip(offsets, (angle, offset) => angle + offset).ToArray();
        }

        private static double PosePositionError(double[,] A, double[,] B)
        {
            double s = 0;
            for (var i = 0; i < 3; i++)
            {
                var d = A[i, 3] - B[i, 3];
                s += d * d;
            }
            return Math.Sqrt(s);
        }

        private static double PoseOrientationAngle(double[,] A, double[,] B)
        {
            double trace = 0;
            for (var r = 0; r < 3; r++)
                for (var c = 0; c < 3; c++)
                    trace += A[r, c] * B[r, c];
            return Math.Acos(Math.Clamp((trace - 1.0) * 0.5, -1.0, 1.0));
        }

        private static bool JointAnglesWithinLimits(double[] joints)
        {
            if (joints == null || joints.Length != 6) return false;
            var degree = Math.PI / 180.0;
            for (var i = 0; i < 5; i++)
                if (joints[i] < -179.9999 * degree || joints[i] > 180.0 * degree)
                    return false;
            return joints[5] >= -359.9999 * degree && joints[5] <= 360.0 * degree;
        }

        private static double PoseOrientationFroError(double[,] A, double[,] B)
        {
            double s = 0;
            for (var r = 0; r < 3; r++)
                for (var c = 0; c < 3; c++)
                {
                    var d = A[r, c] - B[r, c];
                    s += d * d;
                }
            return Math.Sqrt(s);
        }

        private static bool MatrixIsOrthonormal(double[,] R, double tolerance = 1e-6)
        {
            for (var r = 0; r < 3; r++)
                for (var c = 0; c < 3; c++)
                {
                    double dot = 0;
                    for (var k = 0; k < 3; k++) dot += R[k, r] * R[k, c];
                    if (r == c)
                    {
                        if (Math.Abs(dot - 1.0) > tolerance) return false;
                    }
                    else if (Math.Abs(dot) > tolerance) return false;
                }
            var det =
                R[0,0]*(R[1,1]*R[2,2]-R[1,2]*R[2,1]) -
                R[0,1]*(R[1,0]*R[2,2]-R[1,2]*R[2,0]) +
                R[0,2]*(R[1,0]*R[2,1]-R[1,1]*R[2,0]);
            return Math.Abs(det - 1.0) < 1e-4;
        }

        [TestMethod]
        public void Forward_ForZeroAngles_MatchesReadmeReferenceFrame()
        {
            var robot = CreateDefaultRobot();
            var q = new double[6];
            var T = robot.Forward(q);
            var R = new double[3,3];
            for (var r = 0; r < 3; r++)
                for (var c = 0; c < 3; c++)
                    R[r,c] = T[r,c];
            Assert.IsTrue(MatrixIsOrthonormal(R), "Rotation not orthonormal at zero joints.");
            Assert.AreEqual(198.67, T[0, 3], 1e-9, "README zero-pose X coordinate mismatch.");
            Assert.AreEqual(0.0, T[1, 3], 1e-9, "README zero-pose Y coordinate mismatch.");
            Assert.AreEqual(230.71, T[2, 3], 1e-9, "README zero-pose Z coordinate mismatch.");
            Assert.AreEqual(-1.0, T[0, 0], 1e-9);
            Assert.AreEqual(1.0, T[1, 1], 1e-9);
            Assert.AreEqual(-1.0, T[2, 2], 1e-9);
        }

        [TestMethod]
        public void InverseJacobian_RoundTripZeroPose_Succeeds()
        {
            var robot = CreateDefaultRobot();
            var q_target = new double[6];
            var T_target = robot.Forward(q_target);
            var q_guess = new double[6];
            var q_sol = robot.InverseJacobian(T_target, q_guess, out var success,
                                              maxIterations : 500, tolerance : 1e-8, alpha:0.5, damping:1e-3);
            Assert.IsTrue(success && q_sol != null, "InverseJacobian failed on zero pose.");
            Assert.IsLessThan(1e-4, JointVectorMaxError(q_target, q_sol!), "Joint error too large.");
        }

        [TestMethod]
        public void InverseJacobian_RoundTripRandomSamples()
        {
            var robot = CreateDefaultRobot();
            var rnd = new Random(1234);
            const int samples = 5;
            const double jointScale = 0.4; // stay within MiRobot joint limits
            for (var s = 0; s < samples; s++)
            {
                var q = Enumerable.Range(0,6)
                    .Select(_ => (rnd.NextDouble()*2 - 1) * Math.PI * jointScale)
                    .ToArray();
                var T = robot.Forward(q);
                var q_guess = new double[6];
                var q_sol = robot.InverseJacobian(T, q_guess, out var success,
                                                  maxIterations:800, tolerance:1e-6, alpha:0.5, damping:1e-3);
                Assert.IsTrue(success && q_sol != null, $"Sample {s}: numeric IK failed.");

                var reproducedPose = robot.Forward(q_sol!);
                var positionError = PosePositionError(T, reproducedPose);
                var orientationError = PoseOrientationFroError(T, reproducedPose);
                Assert.IsLessThan(5e-3, positionError,
                    $"Sample {s}: position error too large ({positionError}).");
                Assert.IsLessThan(5e-3, orientationError,
                    $"Sample {s}: orientation error too large ({orientationError}).");
            }
        }

        [TestMethod]
        public void InverseJacobian_ConvergesFromNearPiOrientationError()
        {
            var robot = CreateDefaultRobot();
            var initialJoints = new double[6];
            var targetJoints = new[] { 0.0, 0.0, 0.0, Math.PI, 0.0, 0.0 };
            var initialPose = robot.Forward(initialJoints);
            var targetPose = robot.Forward(targetJoints);

            Assert.IsTrue(Math.PI - PoseOrientationAngle(initialPose, targetPose) < 2e-5,
                "The setup must exercise a near-180-degree orientation error.");

            var solution = robot.InverseJacobian(
                targetPose,
                initialJoints,
                out var success,
                maxIterations: 800,
                tolerance: 1e-6,
                alpha: 0.5,
                damping: 1e-3);

            Assert.IsTrue(success && solution != null,
                "RM Jacobian IK did not converge from the near-180-degree orientation error.");
            var actualPose = robot.Forward(solution!);
            Assert.IsLessThan(1e-4, PosePositionError(actualPose, targetPose));
            Assert.IsLessThan(1e-5, PoseOrientationFroError(actualPose, targetPose));
        }

        [TestMethod]
        public void InverseGeometric_ContainsZeroConfiguration()
        {
            var robot = CreateDefaultRobot();
            var q_target = new double[6];
            var T_target = robot.Forward(q_target);
            var solutions = robot.InverseGeometric(T_target, verbose:0);
            Assert.IsNotEmpty(solutions, "No geometric solutions.");
            var found = solutions.Any(sol => JointVectorMaxError(sol, q_target) < 1e-4);
            Assert.IsTrue(found, "Zero configuration absent.");
        }

        [TestMethod]
        public void InverseGeometric_RoundTripRandomSamples_ReproducesTargetPose()
        {
            var robot = CreateDefaultRobot();
            var rnd = new Random(1234);

            for (var sample = 0; sample < 5; sample++)
            {
                var q_target = Enumerable.Range(0, 6)
                    .Select(_ => (rnd.NextDouble() * 2 - 1) * Math.PI * 0.4)
                    .ToArray();
                var targetPose = robot.Forward(q_target);
                var solutions = robot.InverseGeometric(targetPose, verbose: 0);

                Assert.IsNotEmpty(solutions, $"Sample {sample}: no geometric IK solutions.");

                var reproducesTarget = solutions.Any(solution =>
                {
                    var reproducedPose = robot.Forward(solution);
                    return PosePositionError(reproducedPose, targetPose) < 5e-3
                        && PoseOrientationFroError(reproducedPose, targetPose) < 5e-3;
                });

                Assert.IsTrue(reproducesTarget,
                    $"Sample {sample}: no geometric solution reproduces the target pose.");
            }
        }

        [TestMethod]
        public void NumericSolution_AppearsInGeometricSolutions()
        {
            var robot = CreateDefaultRobot();
            var q_target = new[] { 0.1, -0.2, 0.05, 0.3, -0.15, 0.2 };
            var T_target = robot.Forward(q_target);
            var q_guess = new double[6];
            var q_num = robot.InverseJacobian(T_target, q_guess, out var success,
                                              maxIterations:700, tolerance:1e-6, alpha:0.5, damping:1e-3);
            Assert.IsTrue(success && q_num != null, "Numeric IK failed.");
            var solutions = robot.InverseGeometric(T_target, verbose:0);
            var present = solutions.Any(sol => JointVectorMaxError(sol, q_num!) < 5e-3);
            Assert.IsTrue(present, "Numeric solution not in geometric set.");
        }

        [TestMethod]
        public void RoundTripPoseErrorsWithinTolerance()
        {
            var robot = CreateDefaultRobot();
            var q = new[] { 0.2, -0.1, 0.05, -0.3, 0.4, -0.25 };
            var T = robot.Forward(q);
            var q_guess = new double[6];
            var q_sol = robot.InverseJacobian(T, q_guess, out var success,
                                              maxIterations:900, tolerance:1e-7, alpha:0.4, damping:1e-3);
            Assert.IsTrue(success && q_sol != null, "InverseJacobian failed.");
            var T_chk = robot.Forward(q_sol!);
            var posErr = PosePositionError(T, T_chk);
            var oriErr = PoseOrientationFroError(T, T_chk);
            Assert.IsLessThan(1e-3, posErr, $"Position error {posErr}");
            Assert.IsLessThan(1e-3, oriErr, $"Orientation error {oriErr}");
        }

        [TestMethod]
        public void FiniteDifferenceDls_MultiStartReturnsForwardVerifiedSolutions()
        {
            var solver = new FiniteDifferenceJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var configurations = new[]
            {
                new double[6],
                new[] { 0.1, -0.2, 0.05, 0.3, -0.15, 0.2 }
            };

            foreach (var joints in configurations)
            {
                var target = solver.Forward(joints, tool, mount);
                var solutions = solver.InverseMultiStartDls(target, mount, tool);

                Assert.IsTrue(solutions.Length > 0, "No inverse solution was found.");
                Assert.IsTrue(solutions.All(solution =>
                {
                    if (!JointAnglesWithinLimits(solution))
                        return false;
                    var actual = solver.Forward(solution, tool, mount);
                    return PosePositionError(actual, target) < 1e-4
                        && PoseOrientationFroError(actual, target) < 2e-5;
                }), "A returned solution violates limits or fails to reproduce the complete target pose.");
            }
        }

        [TestMethod]
        public void FiniteDifferenceDls_InverseJacobianReproducesTargetPose()
        {
            var solver = new FiniteDifferenceJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var targetJoints = new[] { 0.1, -0.2, 0.05, 0.3, -0.15, 0.2 };
            var target = solver.Forward(targetJoints, tool, mount);

            var solution = solver.InverseJacobianDls(
                target,
                new double[6],
                mount,
                tool,
                out var success,
                maxIterations: 500,
                tolerance: 1e-5,
                alpha: 0.75,
                damping: 1e-2);

            Assert.IsTrue(success, "GPT-6 Jacobian IK did not converge.");
            var reproduced = solver.Forward(solution, tool, mount);
            Assert.IsLessThan(1e-3, PosePositionError(target, reproduced), "Position error too large.");
            Assert.IsLessThan(1e-5, PoseOrientationFroError(target, reproduced), "Orientation error too large.");
        }

        [TestMethod]
        public void AnalyticalDls_MultiStartReproducesSeededForwardPoses()
        {
            var solver = new AnalyticalJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var configurations = new[]
            {
                new double[6],
                new[] { 0.1, -0.2, 0.05, 0.3, -0.15, 0.2 },
                new[] { -0.25, 0.15, -0.1, 0.2, 0.1, -0.3 }
            };

            for (var sample = 0; sample < configurations.Length; sample++)
            {
                var target = solver.Forward(configurations[sample], tool, mount);
                var solutions = solver.InverseMultiStartDls(target, mount, tool);

                Assert.IsNotEmpty(solutions, $"Sample {sample}: no GPT-62 geometric solutions.");
                Assert.IsTrue(solutions.All(solution =>
                {
                    if (!JointAnglesWithinLimits(solution))
                        return false;
                    var reproduced = solver.Forward(solution, tool, mount);
                    return PosePositionError(target, reproduced) < 1e-3
                        && PoseOrientationFroError(target, reproduced) < 2e-5;
                }), $"Sample {sample}: a returned solution violates limits or fails to reproduce the full target pose.");
            }
        }

        [TestMethod]
        public void AnalyticalDls_InverseJacobianReproducesTargetPose()
        {
            var solver = new AnalyticalJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var targetJoints = new[] { 0.1, -0.2, 0.05, 0.3, -0.15, 0.2 };
            var target = solver.Forward(targetJoints, tool, mount);

            var solution = solver.InverseJacobianDls(
                target,
                new double[6],
                mount,
                tool,
                out var success,
                maxIterations: 800,
                tolerancePos: 1e-4,
                toleranceOri: 1e-5,
                damping: 1e-3,
                alpha: 0.5);

            Assert.IsTrue(success, "GPT-62 Jacobian IK did not converge.");
            var reproduced = solver.Forward(solution, tool, mount);
            Assert.IsLessThan(1e-3, PosePositionError(target, reproduced), "Position error too large.");
            Assert.IsLessThan(1e-5, PoseOrientationFroError(target, reproduced), "Orientation error too large.");
        }

        [TestMethod]
        public void InverseGeometric_RoundTripRecoversOriginalJointAngles()
        {
            var robot = CreateDefaultRobot();
            var configurations = CreateRoundTripJointConfigurations();

            for (var sample = 0; sample < configurations.Length; sample++)
            {
                var targetJoints = configurations[sample];
                var targetPose = robot.Forward(targetJoints);
                var solutions = robot.InverseGeometric(targetPose, verbose: 0);

                Assert.IsTrue(solutions.Any(solution => MiRobotJointAnglesEquivalent(solution, targetJoints, 5e-3)),
                    $"Sample {sample}: original [{string.Join(", ", targetJoints)}] was not found. " +
                    $"Returned: {string.Join("; ", solutions.Select(solution => $"[{string.Join(", ", solution)}]"))}");
            }
        }

        [TestMethod]
        public void InverseJacobian_RoundTripRecoversOriginalJointAngles()
        {
            var robot = CreateDefaultRobot();
            var configurations = CreateRoundTripJointConfigurations();

            for (var sample = 0; sample < configurations.Length; sample++)
            {
                var targetJoints = configurations[sample];
                var targetPose = robot.Forward(targetJoints);
                var solution = robot.InverseJacobian(
                    targetPose,
                    CreatePerturbedJointGuess(targetJoints),
                    out var success,
                    maxIterations: 800,
                    tolerance: 1e-8,
                    alpha: 0.5,
                    damping: 1e-3);

                Assert.IsTrue(success, $"Sample {sample}: Jacobian IK did not converge.");
                Assert.IsTrue(MiRobotJointAnglesEquivalent(solution, targetJoints, 5e-3),
                    $"Sample {sample}: Jacobian IK returned [{string.Join(", ", solution)}], which is not " +
                    $"equivalent to original [{string.Join(", ", targetJoints)}].");
            }
        }

        [TestMethod]
        public void InverseJacobian_WarmStartTracksReachableForwardPath()
        {
            var robot = CreateDefaultRobot();
            var startJoints = new[] { 0.15, -0.35, 0.65, 0.25, 0.65, -0.2 };
            var endJoints = (double[])startJoints.Clone();
            endJoints[0] += 0.05;
            var qPrevious = CreatePerturbedJointGuess(startJoints);
            const int pathSteps = 5;

            for (var step = 0; step <= pathSteps; step++)
            {
                var pathJoints = Enumerable.Range(0, 6)
                    .Select(index => startJoints[index] +
                        (endJoints[index] - startJoints[index]) * step / pathSteps)
                    .ToArray();
                var targetPose = robot.Forward(pathJoints);
                var solution = robot.InverseJacobian(
                    targetPose,
                    qPrevious,
                    out var success,
                    maxIterations: 300,
                    tolerance: 1e-6,
                    alpha: 0.5,
                    damping: 1e-3);

                Assert.IsTrue(success && solution != null, $"Path point {step}: Jacobian IK did not converge.");
                var actualPose = robot.Forward(solution!);
                Assert.IsLessThan(1e-4, PosePositionError(targetPose, actualPose),
                    $"Path point {step}: position error too large.");
                Assert.IsLessThan(1e-6, PoseOrientationFroError(targetPose, actualPose),
                    $"Path point {step}: orientation error too large.");

                var maximumJointStep = qPrevious.Zip(solution!, (previous, current) =>
                    Math.Abs(current - previous)).Max();
                Assert.IsLessThan(0.1, maximumJointStep,
                    $"Path point {step}: joint solution jumped by {maximumJointStep} rad.");
                qPrevious = solution!;
            }
        }

        [TestMethod]
        public void FiniteDifferenceDls_MultiStartRecoversOriginalJointAngles()
        {
            var solver = new FiniteDifferenceJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var configurations = CreateRoundTripJointConfigurations();

            for (var sample = 0; sample < configurations.Length; sample++)
            {
                var targetJoints = configurations[sample];
                var targetPose = solver.Forward(targetJoints, tool, mount);
                var solutions = solver.InverseMultiStartDls(targetPose, mount, tool);

                Assert.IsTrue(solutions.Any(solution => JointVectorMaxError(solution, targetJoints) < 5e-3),
                    $"Sample {sample}: GPT-6 did not return the original joint angles.");
            }
        }

        [TestMethod]
        public void FiniteDifferenceDls_InverseJacobianRecoversOriginalJointAngles()
        {
            var solver = new FiniteDifferenceJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var configurations = CreateRoundTripJointConfigurations();

            for (var sample = 0; sample < configurations.Length; sample++)
            {
                var targetJoints = configurations[sample];
                var targetPose = solver.Forward(targetJoints, tool, mount);
                var solution = solver.InverseJacobianDls(
                    targetPose,
                    CreatePerturbedJointGuess(targetJoints),
                    mount,
                    tool,
                    out var success,
                    maxIterations: 500,
                    tolerance: 1e-5,
                    alpha: 0.75,
                    damping: 1e-2);

                Assert.IsTrue(success, $"Sample {sample}: GPT-6 Jacobian IK did not converge.");
                Assert.IsLessThan(5e-3, JointVectorMaxError(solution, targetJoints),
                    $"Sample {sample}: GPT-6 Jacobian IK did not recover the original joint angles.");
            }
        }

        [TestMethod]
        public void AnalyticalDls_MultiStartRecoversOriginalJointAngles()
        {
            var solver = new AnalyticalJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var configurations = CreateRoundTripJointConfigurations();

            for (var sample = 0; sample < configurations.Length; sample++)
            {
                var targetJoints = configurations[sample];
                var targetPose = solver.Forward(targetJoints, tool, mount);
                var solutions = solver.InverseMultiStartDls(targetPose, mount, tool);

                Assert.IsTrue(solutions.Any(solution => JointVectorMaxError(solution, targetJoints) < 5e-3),
                    $"Sample {sample}: GPT-62 did not return the original joint angles.");
            }
        }

        [TestMethod]
        public void AnalyticalDls_InverseJacobianRecoversOriginalJointAngles()
        {
            var solver = new AnalyticalJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var configurations = CreateRoundTripJointConfigurations();

            for (var sample = 0; sample < configurations.Length; sample++)
            {
                var targetJoints = configurations[sample];
                var targetPose = solver.Forward(targetJoints, tool, mount);
                var solution = solver.InverseJacobianDls(
                    targetPose,
                    CreatePerturbedJointGuess(targetJoints),
                    mount,
                    tool,
                    out var success,
                    maxIterations: 800,
                    tolerancePos: 1e-4,
                    toleranceOri: 1e-5,
                    damping: 1e-3,
                    alpha: 0.5);

                Assert.IsTrue(success, $"Sample {sample}: GPT-62 Jacobian IK did not converge.");
                Assert.IsLessThan(5e-3, JointVectorMaxError(solution, targetJoints),
                    $"Sample {sample}: GPT-62 Jacobian IK did not recover the original joint angles.");
            }
        }

        [TestMethod]
        public void AnalyticalDls_InverseJacobianConvergesFromNearPiOrientationError()
        {
            var solver = new AnalyticalJacobianDlsSolver();
            var mount = new[] { 15.0, -8.0, 20.0, 0.1, -0.05, 0.2 };
            var tool = new[] { 12.0, 3.0, 8.0, -0.1, 0.05, 0.15 };
            var initialJoints = new double[6];
            var targetJoints = new[] { 0.0, 0.0, 0.0, Math.PI - 1e-5, 0.0, 0.0 };
            var initialPose = solver.Forward(initialJoints, tool, mount);
            var targetPose = solver.Forward(targetJoints, tool, mount);

            Assert.IsTrue(Math.PI - PoseOrientationAngle(initialPose, targetPose) < 2e-5,
                "The setup must exercise a near-180-degree orientation error.");

            var solution = solver.InverseJacobianDls(
                targetPose,
                initialJoints,
                mount,
                tool,
                out var success,
                maxIterations: 800,
                tolerancePos: 1e-4,
                toleranceOri: 1e-5,
                damping: 1e-3,
                alpha: 0.5);

            Assert.IsTrue(success, "GPT-62 Jacobian IK did not converge from the near-180-degree orientation error.");
            var actualPose = solver.Forward(solution, tool, mount);
            Assert.IsLessThan(1e-4, PosePositionError(actualPose, targetPose));
            Assert.IsLessThan(1e-5, PoseOrientationFroError(actualPose, targetPose));
        }

        [TestMethod]
        public void AnalyticalDls_InverseJacobianPreservesSixthJointBeyondPi()
        {
            var solver = new AnalyticalJacobianDlsSolver();
            var joints = new[] { 0.2, -0.3, 0.4, 0.1, -0.2, 1.5 * Math.PI };
            var initialGuess = (double[])joints.Clone();
            initialGuess[5] -= 0.02;
            var targetPose = solver.Forward(joints, null, null);

            var solution = solver.InverseJacobianDls(
                targetPose,
                initialGuess,
                null,
                null,
                out var success);

            Assert.IsTrue(success, "GPT-62 Jacobian IK should accept an already-solved in-limit configuration.");
            Assert.AreEqual(joints[5], solution[5], 1e-6,
                "The sixth joint's valid range extends beyond ±π and must not be normalized away.");
        }

        [TestMethod]
        public void ToolOffsetChangesTCPButNotFlange()
        {
            var robot = CreateDefaultRobot();
            var q = new double[6];
            var flangePose = ExtractFlange(robot, q);
            var tcpDefault = robot.Forward(q);

            var toolName = "testTool";
            ManipulatorFactory.RegisterTool(toolName,
                positionLocal: new[] { 10.0, 0.0, 5.0 },
                rxyz: new[] { 0.0, 0.0, 0.0 },
                overwrite: true);
            var robot2 = ManipulatorFactory.CreateManipulator("MiRobot", toolName);
            var tcpWithTool = robot2.Forward(q);
            var flangePose2 = ExtractFlange(robot2, q);

            var flangeShift = PosePositionError(flangePose, flangePose2);
            Assert.IsLessThan(1e-9, flangeShift, $"Flange moved: {flangeShift}");
            Assert.AreNotEqual(tcpDefault[0,3], tcpWithTool[0,3], "TCP X unchanged.");
            Assert.AreNotEqual(tcpDefault[2,3], tcpWithTool[2,3], "TCP Z unchanged.");
        }

        // Extract flange by removing tool transform from TCP.
        private static double[,] ExtractFlange(Manipulator6DoF robot, double[] q)
        {
            var T_tcp = robot.Forward(q);
            var tool = robot.Tool;
            // Inverse of tool transform (R^T and -R^T * p)
            var R = tool.Rotation;
            var p = tool.PositionLocal;
            var RT = new double[3,3];
            for (var r = 0; r < 3; r++)
                for (var c = 0; c < 3; c++)
                    RT[r,c] = R[c,r];
            var Rp = new[]
            {
                RT[0,0]*p[0] + RT[0,1]*p[1] + RT[0,2]*p[2],
                RT[1,0]*p[0] + RT[1,1]*p[1] + RT[1,2]*p[2],
                RT[2,0]*p[0] + RT[2,1]*p[1] + RT[2,2]*p[2]
            };
            var T_flange = MathUtil.Identity();
            // R_flange = R_tcp * R_tool^T
            for (var r = 0; r < 3; r++)
                for (var c = 0; c < 3; c++)
                {
                    double v = 0;
                    for (var k = 0; k < 3; k++) v += T_tcp[r,k] * RT[k,c];
                    T_flange[r,c] = v;
                }
            // P_flange = P_tcp - R_flange * p_tool  (same as T_tcp * tool_inv)
            var p_flange = new[]
            {
                T_tcp[0,3] - (T_flange[0,0]*p[0] + T_flange[0,1]*p[1] + T_flange[0,2]*p[2]),
                T_tcp[1,3] - (T_flange[1,0]*p[0] + T_flange[1,1]*p[1] + T_flange[1,2]*p[2]),
                T_tcp[2,3] - (T_flange[2,0]*p[0] + T_flange[2,1]*p[1] + T_flange[2,2]*p[2])
            };
            T_flange[0,3] = p_flange[0];
            T_flange[1,3] = p_flange[1];
            T_flange[2,3] = p_flange[2];
            return T_flange;
        }
    }
}
