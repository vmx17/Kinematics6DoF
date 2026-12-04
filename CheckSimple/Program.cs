using System;
using System.Globalization;
using System.Text;
using KinematicsRM;

/// <summary>
/// Console application that checks README-compliant RM forward kinematics and warm-start IK tracking along a reachable path.
/// </summary>
public class Program
{
    public static void Main(string[] args)
    {
        // Use invariant culture so numeric output always uses a decimal point.
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

        var kin = ManipulatorFactory.CreateManipulator("MiRobot");

        Console.WriteLine("=============================================");
        Console.WriteLine("    KinematicsRM 経路追従テスト");
        Console.WriteLine("=============================================");

        // --- Define the basic posture (all joints at zero) ---
        // Based on the specification [cite: 76].
        double[] q_basic = { 0, 0, 0, 0, 0, 0 };

        // --- 1. Forward kinematics (FK) test ---
        var forwardPassed = TestForwardKinematics(kin, q_basic);

        Console.WriteLine("\n=============================================");

        // --- 2. Inverse kinematics (IK) test ---
        var inversePassed = TestInverseKinematics(kin);

        Console.WriteLine("=============================================");
        Environment.ExitCode = forwardPassed && inversePassed ? 0 : 1;
    }

    /// <summary>
    /// Tests forward kinematics (FK).
    /// </summary>
    public static bool TestForwardKinematics(Manipulator6DoF kin, double[] q_basic)
    {
        Console.WriteLine("--- 1. 順運動学 (FK) テスト ---");
        Console.WriteLine("[1.1] 姿勢: 基本姿勢 (All Zero)");

        // verbose=1 also prints the origins of intermediate frames [cite: 117].
        double[,] T_result = kin.Forward(q_basic, verbose: 1);

        Console.WriteLine("\n  角度 (入力):");
        Console.WriteLine($"  {TestHelper.FormatAngles(q_basic)}");
        Console.WriteLine("\n  結果 (TCP):");
        Console.WriteLine($"  {TestHelper.FormatPose(T_result)}");

        // Compare with the O6 (flange) value in the specification [cite: 86].
        // O6 (J6:Flange) (198.670, 0, 230.710)
        double[] expected_O6 = { 198.670, 0, 230.710 };
        double[] actual_O6 = { T_result[0, 3], T_result[1, 3], T_result[2, 3] };

        if (TestHelper.ValidatePosition(actual_O6, expected_O6))
        {
            Console.WriteLine("\n  [検証: OK] FK結果は仕様書の O6 の値と一致します。");
            return true;
        }
        else
        {
            Console.WriteLine($"\n  [検証: NG] FK結果が仕様書 (O6) と異なります。");
            Console.WriteLine($"    期待値: ({expected_O6[0]:F3}, {expected_O6[1]:F3}, {expected_O6[2]:F3})");
            return false;
        }
    }

    /// <summary>
    /// Tests inverse kinematics (IK).
    /// </summary>
    public static bool TestInverseKinematics(Manipulator6DoF kin)
    {
        Console.WriteLine("--- 2. 逆運動学 (IK) テスト ---");

        var targetJoints = new[] { 0.15, -0.35, 0.65, 0.25, 0.65, -0.2 };
        var endJoints = (double[])targetJoints.Clone();
        endJoints[0] += 0.05;
        var qPrevious = targetJoints.Zip(new[] { 0.015, -0.012, 0.01, -0.014, 0.012, -0.01 },
            (angle, offset) => angle + offset).ToArray();
        const int pathSteps = 5;
        var passed = true;

        Console.WriteLine("関節1を連続的に動かしてFKで生成した姿勢列を、前のIK解を初期値として逐次追従します。");
        for (var step = 0; step <= pathSteps; step++)
        {
            var pathJoints = targetJoints.Zip(endJoints,
                (start, end) => start + (end - start) * step / pathSteps).ToArray();
            var targetPose = kin.Forward(pathJoints);

            var q = kin.InverseJacobian(
                targetPose,
                qPrevious,
                out var success,
                maxIterations: 300,
                tolerance: 1e-6,
                alpha: 0.5,
                damping: 1e-3);

            if (!success || q is null)
            {
                Console.WriteLine($"  [検証: NG] 経路点 {step}: IKが収束しませんでした。");
                return false;
            }

            var actualPose = kin.Forward(q);
            var positionError = TestHelper.PositionError(targetPose, actualPose);
            var orientationError = TestHelper.OrientationError(targetPose, actualPose);
            var jointStep = TestHelper.MaximumJointStep(qPrevious, q);
            var pointPassed = positionError < 1e-4 && orientationError < 1e-6 && jointStep < 0.1;
            Console.WriteLine($"  点 {step}: q={TestHelper.FormatAngles(q)}, Δqmax={jointStep:F6} rad, " +
                $"位置誤差={positionError:E2} mm, 姿勢誤差={orientationError:E2} {(pointPassed ? "OK" : "NG")}");

            passed &= pointPassed;
            qPrevious = q;
        }

        Console.WriteLine(passed
            ? "  [検証: OK] 全経路点でTCP姿勢を再現し、関節解も連続しています。"
            : "  [検証: NG] TCP誤差または関節解の連続性が許容値を超えました。");
        return passed;
    }
}

/// <summary>
/// Formatting and validation helpers for tests.
/// </summary>
internal static class TestHelper
{
    // Convert radians to degrees.
    public static double ToDegrees(double rad)
    {
        return rad * 180.0 / Math.PI;
    }

    /// <summary>
    /// Formats a position and orientation as a string.
    /// Position: 3 decimal places [cite: 21]; angles: 4 decimal places [cite: 21].
    /// </summary>
    public static string FormatPose(double[,] T_matrix)
    {
        double x = T_matrix[0, 3];
        double y = T_matrix[1, 3];
        double z = T_matrix[2, 3];

        // Extract Euler angles in Z-Y-X order (rtz, rty, rtx).
        double rty_rad = Math.Asin(-T_matrix[2, 0]);
        double rtx_rad, rtz_rad;

        if (Math.Abs(Math.Cos(rty_rad)) > 1e-6) // Not at a singularity.
        {
            rtx_rad = Math.Atan2(T_matrix[2, 1], T_matrix[2, 2]);
            rtz_rad = Math.Atan2(T_matrix[1, 0], T_matrix[0, 0]);
        }
        else // Singular case (gimbal lock).
        {
            rtz_rad = 0;
            rtx_rad = Math.Atan2(-T_matrix[1, 2], T_matrix[1, 1]);
        }

        return $"P:({x:F3}, {y:F3}, {z:F3}) mm, R:({ToDegrees(rtx_rad):F4}, {ToDegrees(rty_rad):F4}, {ToDegrees(rtz_rad):F4}) deg";
    }

    /// <summary>
    /// Formats an array of joint angles as a string.
    /// </summary>
    public static string FormatAngles(double[] jointAngles)
    {
        StringBuilder sb = new StringBuilder();
        sb.Append("[");
        for (int i = 0; i < jointAngles.Length; i++)
        {
            sb.AppendFormat(CultureInfo.InvariantCulture, "{0:F4}", ToDegrees(jointAngles[i]));
            if (i < jointAngles.Length - 1) sb.Append(", ");
        }
        sb.Append("] deg");
        return sb.ToString();
    }

    /// <summary>
    /// Checks whether two position vectors differ by less than 0.001 mm.
    /// </summary>
    public static bool ValidatePosition(double[] pos1, double[] pos2, double tolerance = 0.001)
    {
        return Math.Abs(pos1[0] - pos2[0]) < tolerance &&
               Math.Abs(pos1[1] - pos2[1]) < tolerance &&
               Math.Abs(pos1[2] - pos2[2]) < tolerance;
    }

    public static double PositionError(double[,] a, double[,] b)
    {
        var dx = a[0, 3] - b[0, 3];
        var dy = a[1, 3] - b[1, 3];
        var dz = a[2, 3] - b[2, 3];
        return Math.Sqrt(dx * dx + dy * dy + dz * dz);
    }

    public static double OrientationError(double[,] a, double[,] b)
    {
        var sum = 0.0;
        for (var r = 0; r < 3; r++)
            for (var c = 0; c < 3; c++)
            {
                var difference = a[r, c] - b[r, c];
                sum += difference * difference;
            }
        return Math.Sqrt(sum);
    }

    public static double MaximumJointStep(double[] previous, double[] current)
    {
        var maximum = 0.0;
        for (var i = 0; i < previous.Length; i++)
            maximum = Math.Max(maximum, Math.Abs(current[i] - previous[i]));
        return maximum;
    }
}
