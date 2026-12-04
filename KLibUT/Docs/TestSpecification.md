# Inverse Kinematics Test Specification

## 1. Purpose and Scope

The 22 MSTest cases in `KLibUT\ManipulatorKinematicsTests.cs` verify forward/inverse kinematics consistency, recovery of original joint angles, warm-start tracking along a continuous path, returned joint limits, and the relationship between the TCP and flange.

The tested solvers are `KinematicsRM`, `Kinematics.FiniteDifferenceJacobianDls`, and `Kinematics.AnalyticalJacobianDls`. RM provides geometric IK and analytical-Jacobian DLS. The finite-difference DLS estimates its Jacobian numerically; the analytical DLS computes it analytically. Both DLS solvers' `InverseMultiStartDls` methods perform numerical searches from multiple initial seeds; they are not closed-form geometric IK. The test project is a WinUI/MSIX application targeting `net11.0-windows10.0.26100.0`. Tests for both DLS solvers also use non-identity mount and tool transforms.

## 2. Common Measurements

- Position error: Euclidean distance between the three translation components of two transforms.
- Orientation error: Frobenius norm of the difference between the 3×3 rotation matrices.
- Joint-angle error: Maximum absolute joint difference after normalizing each difference to `(-π, π]`.
- Joint limits: Approximately `[-180°, 180°]` for joints 1–5 and `[-360°, 360°]` for joint 6.
- Random MiRobot samples use the fixed seed `1234`, so every run uses the same configurations.
- Original-joint recovery tests use `[0.15, -0.35, 0.65, 0.25, 0.65, -0.2]`, `[-0.4, 0.25, -0.6, 0.5, -0.7, 0.35]`, and `[0.3, -0.1, 0.9, -0.35, 0.8, -0.25]`.
- In the current MiRobot MDH definition, joints 5 and 6 have collinear rotation axes, so the FK pose depends on their combined angle. RM IK tests therefore compare joints 1–4 and the sum of joints 5 and 6; they do not require the last two angles to match individually.

## 3. Notation and Test Cases

The module-combination column shows the processing sequence called by each test. `FK` means forward kinematics, `IK-J` means RM Jacobian inverse kinematics, and `MS-DLS` means deterministic multi-start DLS search. `FD-DLS` and `AJ-DLS` refer to the finite-difference and analytical Jacobian implementations, respectively. `→` means the output from the left-hand operation is used as input to the next operation.

| # | Test method | Module combination | Input and checks | What passing demonstrates |
|---|---|---|---|---|
| 1 | `Forward_ForZeroAngles_MatchesReadmeReferenceFrame` | `RM.FK` | MiRobot at all-zero joint angles. Check the README TCP position `(198.67, 0, 230.71)` mm, axis directions, and rotation-matrix orthonormality. | RM FK matches the README robot parameters and zero-pose frame. This does not verify IK. |
| 2 | `InverseJacobian_RoundTripZeroPose_Succeeds` | `RM.FK → RM.IK-J` | Generate both the target pose and initial guess from the zero configuration. Maximum joint-angle error `<1e-4`. | RM Jacobian IK reports success and recovers the known zero configuration. |
| 3 | `InverseJacobian_RoundTripRandomSamples` | `RM.FK → RM.IK-J → RM.FK` | Five fixed-seed configurations with each joint in `[-0.4π, 0.4π]`; initialize IK at zero. Position and orientation errors `<5e-3`. | Applying FK to the RM Jacobian IK result reproduces the source TCP pose. A different joint configuration is acceptable if the pose matches. |
| 4 | `InverseGeometric_ContainsZeroConfiguration` | `RM.FK → RM.IK-G` | All joints at zero. The IK solution set must contain the zero configuration within angle error `<1e-4`. | RM geometric IK returns the known zero configuration as a solution. |
| 5 | `InverseGeometric_RoundTripRandomSamples_ReproducesTargetPose` | `RM.FK → RM.IK-G → RM.FK` | Five fixed-seed configurations with each joint in `[-0.4π, 0.4π]`. Position and orientation errors `<5e-3`. | RM geometric IK returns at least one FK-verified solution for each target. This does not prove that every solution or branch is enumerated. |
| 6 | `NumericSolution_AppearsInGeometricSolutions` | `RM.FK → {RM.IK-J, RM.IK-G}` | Joint angles `[0.1, -0.2, 0.05, 0.3, -0.15, 0.2]`; initialize Jacobian IK at zero. Difference between the two IK solutions `<5e-3`. | The geometric solution set contains a solution close to the Jacobian IK result for the same target. This does not prove the two methods return identical solution sets. |
| 7 | `RoundTripPoseErrorsWithinTolerance` | `RM.FK → RM.IK-J → RM.FK` | Joint angles `[0.2, -0.1, 0.05, -0.3, 0.4, -0.25]`; initialize at zero. Position and orientation errors `<1e-3`. | RM Jacobian IK reproduces both TCP position and orientation for the specified nonzero pose. |
| 8 | `FiniteDifferenceDls_MultiStartReturnsForwardVerifiedSolutions` | `FD-DLS.FK → FD-DLS.MS-DLS → FD-DLS.FK` | Zero configuration and `[0.1, -0.2, 0.05, 0.3, -0.15, 0.2]`, with non-identity mount and tool transforms. Every solution must satisfy joint limits, with position error `<1e-4` and orientation error `<2e-5`. | Every candidate returned by finite-difference multi-start DLS is within joint limits and reproduces the complete target pose. |
| 9 | `FiniteDifferenceDls_InverseJacobianReproducesTargetPose` | `FD-DLS.FK → FD-DLS.IK-J → FD-DLS.FK` | Joint angles `[0.1, -0.2, 0.05, 0.3, -0.15, 0.2]`; initialize at zero and use non-identity mount and tool transforms. Position error `<1e-3`, orientation error `<1e-5`. | Finite-difference Jacobian DLS reproduces the target TCP pose, including mount and tool transforms. |
| 10 | `AnalyticalDls_MultiStartReproducesSeededForwardPoses` | `AJ-DLS.FK → AJ-DLS.MS-DLS → AJ-DLS.FK` | Zero configuration, `[0.1, -0.2, 0.05, 0.3, -0.15, 0.2]`, and `[-0.25, 0.15, -0.1, 0.2, 0.1, -0.3]`, with non-identity mount and tool transforms. All solutions within limits; position error `<1e-3`, orientation error `<2e-5`. | Every candidate returned by analytical multi-start DLS is within joint limits and reproduces the complete target pose. |
| 11 | `AnalyticalDls_InverseJacobianReproducesTargetPose` | `AJ-DLS.FK → AJ-DLS.IK-J → AJ-DLS.FK` | Joint angles `[0.1, -0.2, 0.05, 0.3, -0.15, 0.2]`; initialize at zero and use non-identity mount and tool transforms. Position error `<1e-3`, orientation error `<1e-5`. | Analytical Jacobian DLS reproduces the target TCP pose, including mount and tool transforms. |
| 12 | `InverseGeometric_RoundTripRecoversOriginalJointAngles` | `RM.FK → RM.IK-G` | The three common configurations. Errors for joints 1–4 and for the combined angle of joints 5–6 must each be `<5e-3` rad. | RM geometric IK returns the original configuration or an equivalent configuration that produces the same pose. |
| 13 | `InverseJacobian_RoundTripRecoversOriginalJointAngles` | `RM.FK → RM.IK-J` | The three common configurations. Initialize from the original angles plus `[0.015, -0.012, 0.01, -0.014, 0.012, -0.01]` rad. Error for joints 1–4 and the combined angle of joints 5–6 `<5e-3` rad. | RM Jacobian IK recovers the identifiable original joint values from a nearby initial guess. Joints 5 and 6 are checked by their sum because their individual values are not identifiable. |
| 14 | `FiniteDifferenceDls_MultiStartRecoversOriginalJointAngles` | `FD-DLS.FK → FD-DLS.MS-DLS` | The three common configurations, with non-identity mount and tool transforms. Maximum angle difference from the original `<5e-3`. | The finite-difference multi-start search includes the original six-joint configuration among its candidates. |
| 15 | `FiniteDifferenceDls_InverseJacobianRecoversOriginalJointAngles` | `FD-DLS.FK → FD-DLS.IK-J` | The three common configurations, with a fixed offset applied to the initial guess and non-identity mount and tool transforms. Maximum angle difference from the original `<5e-3`. | Finite-difference Jacobian DLS converges to the original configuration from a nearby initial guess. |
| 16 | `AnalyticalDls_MultiStartRecoversOriginalJointAngles` | `AJ-DLS.FK → AJ-DLS.MS-DLS` | The three common configurations, with non-identity mount and tool transforms. Maximum angle difference from the original `<5e-3`. | The analytical multi-start search includes the original six-joint configuration among its candidates. |
| 17 | `AnalyticalDls_InverseJacobianRecoversOriginalJointAngles` | `AJ-DLS.FK → AJ-DLS.IK-J` | The three common configurations, with a fixed offset applied to the initial guess and non-identity mount and tool transforms. Maximum angle difference from the original `<5e-3`. | Analytical Jacobian DLS converges to the original configuration from a nearby initial guess. |
| 18 | `AnalyticalDls_InverseJacobianConvergesFromNearPiOrientationError` | `AJ-DLS.FK → AJ-DLS.IK-J → AJ-DLS.FK` | Target with joint 4 at `π-1e-5`, zero initial guess, and non-identity mount and tool transforms. Confirm an initial orientation error near 180°; TCP position error `<1e-4`, rotation-matrix error `<1e-5`. | Analytical Jacobian DLS computes orientation error stably near 180° and converges to the TCP target. |
| 19 | `AnalyticalDls_InverseJacobianPreservesSixthJointBeyondPi` | `AJ-DLS.FK → AJ-DLS.IK-J` | Target joint 6 at `1.5π` (270°), with an initial guess offset by `0.02` rad. IK succeeds and the returned joint-6 angle differs from the target by `<1e-6` rad. | Analytical Jacobian DLS does not wrap iterative updates at ±π and preserves the defined ±360° range of joint 6. |
| 20 | `ToolOffsetChangesTCPButNotFlange` | `RM.FK(default tool) → flange extraction` and `RM.FK(test tool) → flange extraction` | All joints at zero. Flange position difference `<1e-9`; TCP X and Z positions change. | Tool offsets affect the TCP pose without changing the robot flange position. |
| 21 | `InverseJacobian_ConvergesFromNearPiOrientationError` | `RM.FK → RM.IK-J → RM.FK` | Target with joint 4 at `π`, zero initial guess. Confirm an initial orientation error near 180°; TCP position error `<1e-4`, rotation-matrix error `<1e-5`. | RM computes orientation error stably near 180° and converges to the TCP target. |
| 22 | `InverseJacobian_WarmStartTracksReachableForwardPath` | `RM.FK → RM.IK-J → RM.FK` (repeated sequentially) | Generate five path segments by changing joint 1 by `0.05` rad using FK, and use each IK solution as the next initial guess. TCP position error `<1e-4`, rotation-matrix error `<1e-6`, maximum per-joint step `<0.1` rad. | RM Jacobian IK tracks a reachable sequence of poses, reproduces each TCP pose, and limits solution jumps. This test does not show that an arbitrary straight TCP path is reachable. |

## 4. Execution and Results

`RunTests.bat` opens the solution in Visual Studio and runs all tests in Test Explorer using the `Test.RunAllTests` command. Review the results in Visual Studio Test Explorer. On 2026-12-03, all 22 tests, including the path-tracking test, passed.

This test project runs in a WinUI/MSIX test container. Currently, `dotnet test` only builds the project and does not execute the tests; direct execution with `vstest.console.exe` fails because the WinUI COM class is not registered. Therefore, the batch file's exit code reports Visual Studio launch/exit status, not test pass/fail. Confirm test results in Test Explorer.

## 5. Scope and Limitations

- These tests verify internal FK/IK consistency for each solver; they do not establish that the MDH constants or outputs match a physically measured or calibrated robot.
- Random tests use a fixed seed for reproducibility and cover only part of the joint range. They do not cover all singularities, unreachable poses, limit boundaries, or solution branches.
- `InverseMultiStartDls` performs numerical search from multiple initial seeds for the two DLS solvers; it does not test a closed-form geometric solution.
- The tool-offset test checks changes to TCP X and Z positions but does not measure the magnitude of the TCP orientation change.
