package yall.filter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N6;
import org.wpilib.math.util.Nat;
import yall.filter.PoseMahalanobisGate.ConfidenceLevel;
import yall.filter.PoseMahalanobisGate.RejectionReason;
import yall.filter.PoseMahalanobisGate.Result;
import yall.results.VisionPoseEstimate;

class PoseMahalanobisGateTest {

  private static Matrix<N2, N2> diag2(double sx, double sy) {
    return MatBuilder.fill(Nat.N2(), Nat.N2(), sx * sx, 0.0, 0.0, sy * sy);
  }

  private static Matrix<N3, N3> diag3(double sx, double sy, double st) {
    return MatBuilder.fill(
        Nat.N3(), Nat.N3(), sx * sx, 0.0, 0.0, 0.0, sy * sy, 0.0, 0.0, 0.0, st * st);
  }

  private static Matrix<N6, N6> diag6(
      double sx, double sy, double sz, double srx, double sry, double srz) {
    Matrix<N6, N6> m = new Matrix<>(Nat.N6(), Nat.N6());
    double[] stds = {sx, sy, sz, srx, sry, srz};
    for (int i = 0; i < 6; i++) {
      m.set(i, i, stds[i] * stds[i]);
    }
    return m;
  }

  // Independent closed-form chi-squared CDF oracle for k = 2, 3, 6.
  private static double chiSquaredCdf(int dof, double x) {
    return switch (dof) {
      case 2 -> 1.0 - Math.exp(-0.5 * x);
      case 3 -> erf(Math.sqrt(0.5 * x)) - Math.sqrt(2.0 * x / Math.PI) * Math.exp(-0.5 * x);
      case 6 -> {
        double t = 0.5 * x;
        yield 1.0 - Math.exp(-t) * (1.0 + t + 0.5 * t * t);
      }
      default -> throw new IllegalArgumentException("Unsupported dof: " + dof);
    };
  }

  // Abramowitz & Stegun 7.1.26 erf approximation (max error < 1.5e-7) for independent CDF validation.
  private static double erf(double z) {
    double sign = z < 0.0 ? -1.0 : 1.0;
    double x = Math.abs(z);
    double t = 1.0 / (1.0 + 0.3275911 * x);
    double poly =
        (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t
                + 0.254829592)
            * t;
    return sign * (1.0 - poly * Math.exp(-x * x));
  }

  @ParameterizedTest
  @EnumSource(ConfidenceLevel.class)
  void confidenceLevelCriticalValuesMatchClosedFormChiSquaredCdf(ConfidenceLevel level) {
    assertEquals(level.probability(), chiSquaredCdf(2, level.threshold2Dof()), 1e-6);
    assertEquals(level.probability(), chiSquaredCdf(3, level.threshold3Dof()), 1e-6);
    assertEquals(level.probability(), chiSquaredCdf(6, level.threshold6Dof()), 1e-6);
  }

  @Test
  void gates2dPositionAndPoseAtChiSquaredBoundary() {
    var gate = new PoseMahalanobisGate(ConfidenceLevel.P95);

    // 2-DOF XY: S = diag(0.5^2, 0.5^2), threshold = 5.991464547107977
    Matrix<N2, N2> cov2 = diag2(0.5, 0.5);
    double boundaryDx = 0.5 * Math.sqrt(ConfidenceLevel.P95.threshold2Dof());

    Result justInside2 =
        gate.evaluate2dPosition(
            new Translation2d(1.0, 2.0),
            new Translation2d(1.0 + boundaryDx * 0.999, 2.0),
            cov2,
            1.0);
    assertTrue(justInside2.accepted());
    assertEquals(2, justInside2.degreesOfFreedom());
    assertEquals(Optional.empty(), justInside2.rejectionReason());
    assertTrue(justInside2.mahalanobisDistanceSquared() < justInside2.threshold());

    Result justOutside2 =
        gate.evaluate2dPosition(
            new Translation2d(1.0, 2.0),
            new Translation2d(1.0 + boundaryDx * 1.001, 2.0),
            cov2,
            2.0);
    assertFalse(justOutside2.accepted());
    assertEquals(Optional.of(RejectionReason.CHI_SQUARED_OUTLIER), justOutside2.rejectionReason());
    assertTrue(justOutside2.mahalanobisDistanceSquared() > justOutside2.threshold());

    // 3-DOF SE(2): S = diag(0.2^2, 0.2^2, 0.1^2), threshold = 7.814727903251173
    Matrix<N3, N3> cov3 = diag3(0.2, 0.2, 0.1);
    // Residual [0.3, 0.3, 0.1] -> d^2 = (0.3/0.2)^2 + (0.3/0.2)^2 + (0.1/0.1)^2 = 2.25 + 2.25 + 1 = 5.5
    Result inlier2d =
        gate.evaluate2d(
            new Pose2d(2.0, 3.0, Rotation2d.fromRadians(0.5)),
            new Pose2d(2.3, 3.3, Rotation2d.fromRadians(0.6)),
            cov3,
            3.0);
    assertTrue(inlier2d.accepted());
    assertEquals(3, inlier2d.degreesOfFreedom());
    assertEquals(5.5, inlier2d.mahalanobisDistanceSquared(), 1e-12);
    assertEquals(Math.sqrt(5.5), inlier2d.mahalanobisDistance(), 1e-12);

    // Residual [0.4, 0.4, 0.1] -> d^2 = 4 + 4 + 1 = 9.0 > 7.8147
    Result outlier2d =
        gate.evaluate2d(
            new Pose2d(2.0, 3.0, Rotation2d.fromRadians(0.5)),
            new Pose2d(2.4, 3.4, Rotation2d.fromRadians(0.6)),
            cov3,
            4.0);
    assertFalse(outlier2d.accepted());
    assertEquals(Optional.of(RejectionReason.CHI_SQUARED_OUTLIER), outlier2d.rejectionReason());
    assertEquals(9.0, outlier2d.mahalanobisDistanceSquared(), 1e-12);
  }

  @Test
  void correlatedCovarianceRespectsMahalanobisEllipseOrientation() {
    // Strong positive x-y correlation: rho = 0.9, sigma_x = sigma_y = 1.0, sigma_theta = 0.5
    Matrix<N3, N3> correlated =
        MatBuilder.fill(
            Nat.N3(),
            Nat.N3(),
            1.0,
            0.9,
            0.0,
            0.9,
            1.0,
            0.0,
            0.0,
            0.0,
            0.25);

    var gate = new PoseMahalanobisGate(ConfidenceLevel.P95);
    Pose2d pred = new Pose2d(0.0, 0.0, Rotation2d.ZERO);

    // Step along major axis (+1.5, +1.5): d^2 = [1.5, 1.5] S^-1 [1.5, 1.5]^T = 2*2.25 / 1.9 = 2.3684
    Result alongMajor =
        gate.evaluate2d(pred, new Pose2d(1.5, 1.5, Rotation2d.ZERO), correlated, 1.0);
    assertTrue(alongMajor.accepted());
    assertEquals(4.5 / 1.9, alongMajor.mahalanobisDistanceSquared(), 1e-12);

    // Equal Euclidean step along minor axis (+1.5, -1.5): d^2 = 2*2.25 / 0.1 = 45.0 >> threshold
    Result alongMinor =
        gate.evaluate2d(pred, new Pose2d(1.5, -1.5, Rotation2d.ZERO), correlated, 2.0);
    assertFalse(alongMinor.accepted());
    assertEquals(Optional.of(RejectionReason.CHI_SQUARED_OUTLIER), alongMinor.rejectionReason());
    assertEquals(45.0, alongMinor.mahalanobisDistanceSquared(), 1e-12);
  }

  @Test
  void gates3dPoseWith6DofChiSquaredAndMatchesPlanar2dProjection() {
    var gate = new PoseMahalanobisGate(ConfidenceLevel.P99);
    Matrix<N6, N6> cov6 = diag6(0.25, 0.25, 0.20, 0.05, 0.05, 0.10);

    Pose3d pred = new Pose3d(new Translation3d(4.0, 2.0, 0.0), new Rotation3d(0.0, 0.0, 0.2));
    // Residual: [0.25, -0.25, 0.20, 0.05, -0.05, 0.10] -> each axis is 1 sigma -> d^2 = 6.0 <= 16.81
    Pose3d inlier =
        new Pose3d(
            new Translation3d(4.25, 1.75, 0.20),
            pred.getRotation().rotateBy(new Rotation3d(VecBuilder.fill(0.05, -0.05, 0.10))));
    Result resInlier = gate.evaluate3d(pred, inlier, cov6, 1.0);
    assertTrue(resInlier.accepted());
    assertEquals(6, resInlier.degreesOfFreedom());
    assertEquals(6.0, resInlier.mahalanobisDistanceSquared(), 1e-9);

    // Outlier: z jumps by 1.0 m (5 sigma -> d^2 = 25.0 > 16.8119)
    Pose3d outlier = new Pose3d(new Translation3d(4.0, 2.0, 1.0), pred.getRotation());
    Result resOutlier = gate.evaluate3d(pred, outlier, cov6, 2.0);
    assertFalse(resOutlier.accepted());
    assertEquals(Optional.of(RejectionReason.CHI_SQUARED_OUTLIER), resOutlier.rejectionReason());
    assertEquals(25.0, resOutlier.mahalanobisDistanceSquared(), 1e-12);

    // Planar consistency invariant: lifting a 2D pose into 3D gives identical d^2.
    Pose2d pred2d = new Pose2d(1.5, -2.3, Rotation2d.fromDegrees(170));
    Pose2d meas2d = new Pose2d(1.7, -2.0, Rotation2d.fromDegrees(-175));
    double d2From2d =
        PoseMahalanobisGate.mahalanobisDistanceSquared2d(pred2d, meas2d, diag3(0.25, 0.25, 0.10))
            .orElseThrow();
    double d2From3d =
        PoseMahalanobisGate.mahalanobisDistanceSquared3d(new Pose3d(pred2d), new Pose3d(meas2d), cov6)
            .orElseThrow();
    assertEquals(d2From2d, d2From3d, 1e-12);
  }

  @Test
  void wrapsAnglesAcrossPlusMinusPiIn2dAnd3d() {
    var gate = new PoseMahalanobisGate(ConfidenceLevel.P95);
    double sigmaTheta = Math.toRadians(5.0);
    Matrix<N3, N3> cov2d = diag3(0.5, 0.5, sigmaTheta);

    // 2D: +179 deg vs -179 deg -> shortest angular residual is +2 deg (0.4 sigma -> d^2 = 0.16)
    Pose2d predPosPi = new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(179.0));
    Pose2d measNegPi = new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(-179.0));
    Result wrapPosToNeg = gate.evaluate2d(predPosPi, measNegPi, cov2d, 1.0);
    assertTrue(wrapPosToNeg.accepted());
    assertEquals(Math.pow(2.0 / 5.0, 2), wrapPosToNeg.mahalanobisDistanceSquared(), 1e-12);

    // 2D reverse direction: -179 deg vs +179 deg -> -2 deg -> identical d^2
    Result wrapNegToPos = gate.evaluate2d(measNegPi, predPosPi, cov2d, 2.0);
    assertTrue(wrapNegToPos.accepted());
    assertEquals(wrapPosToNeg.mahalanobisDistanceSquared(), wrapNegToPos.mahalanobisDistanceSquared(), 1e-12);

    // 2D multi-turn representations of the same angle near +/-pi
    Pose2d predMultiTurn = new Pose2d(3.0, 4.0, Rotation2d.fromRadians(3.0 * Math.PI - 0.02));
    Pose2d measMultiTurn = new Pose2d(3.0, 4.0, Rotation2d.fromRadians(-5.0 * Math.PI + 0.02));
    Result multiTurnRes = gate.evaluate2d(predMultiTurn, measMultiTurn, cov2d, 3.0);
    assertTrue(multiTurnRes.accepted());
    assertEquals(Math.pow(0.04 / sigmaTheta, 2), multiTurnRes.mahalanobisDistanceSquared(), 1e-12);

    // 2D opposite headings (0 vs pi) must still be rejected as a large angular outlier.
    Result opposite2d =
        gate.evaluate2d(
            new Pose2d(3.0, 4.0, Rotation2d.ZERO),
            new Pose2d(3.0, 4.0, Rotation2d.fromRadians(Math.PI)),
            cov2d,
            4.0);
    assertFalse(opposite2d.accepted());
    assertEquals(Optional.of(RejectionReason.CHI_SQUARED_OUTLIER), opposite2d.rejectionReason());
    assertEquals(Math.pow(Math.PI / sigmaTheta, 2), opposite2d.mahalanobisDistanceSquared(), 1e-10);

    // 3D wraparound across +/-pi on roll, pitch, and yaw independently
    Matrix<N6, N6> cov3d = diag6(0.5, 0.5, 0.5, sigmaTheta, sigmaTheta, sigmaTheta);
    double expectedWrapD2 = Math.pow(2.0 / 5.0, 2);

    Result rollWrap =
        gate.evaluate3d(
            new Pose3d(0, 0, 0, new Rotation3d(Math.toRadians(179), 0, 0)),
            new Pose3d(0, 0, 0, new Rotation3d(Math.toRadians(-179), 0, 0)),
            cov3d,
            5.0);
    assertTrue(rollWrap.accepted());
    assertEquals(expectedWrapD2, rollWrap.mahalanobisDistanceSquared(), 1e-11);

    Result pitchWrap =
        gate.evaluate3d(
            new Pose3d(0, 0, 0, new Rotation3d(0, Math.toRadians(179), 0)),
            new Pose3d(0, 0, 0, new Rotation3d(0, Math.toRadians(-179), 0)),
            cov3d,
            6.0);
    assertTrue(pitchWrap.accepted());
    assertEquals(expectedWrapD2, pitchWrap.mahalanobisDistanceSquared(), 1e-11);

    Result yawWrap =
        gate.evaluate3d(
            new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.toRadians(-179))),
            new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.toRadians(179))),
            cov3d,
            7.0);
    assertTrue(yawWrap.accepted());
    assertEquals(expectedWrapD2, yawWrap.mahalanobisDistanceSquared(), 1e-11);
  }

  @Test
  void rejectsNonMonotonicTimestampsWithoutPoisoningHighWaterMark() {
    var gate = new PoseMahalanobisGate(ConfidenceLevel.P95);
    Matrix<N3, N3> cov = diag3(0.5, 0.5, 0.2);
    Pose2d pred = new Pose2d(2.0, 2.0, Rotation2d.ZERO);
    Pose2d good = new Pose2d(2.1, 2.0, Rotation2d.ZERO);
    Pose2d wildOutlier = new Pose2d(15.0, 2.0, Rotation2d.ZERO);

    assertTrue(Double.isNaN(gate.getLastAcceptedTimestampSeconds()));

    // First sample at t = 10.0 accepted
    assertTrue(gate.evaluate2d(pred, good, cov, 10.0).accepted());
    assertEquals(10.0, gate.getLastAcceptedTimestampSeconds());

    // Duplicate timestamp (t == 10.0) rejected
    Result duplicate = gate.evaluate2d(pred, good, cov, 10.0);
    assertFalse(duplicate.accepted());
    assertEquals(Optional.of(RejectionReason.NON_MONOTONIC_TIMESTAMP), duplicate.rejectionReason());
    assertTrue(Double.isNaN(duplicate.mahalanobisDistanceSquared()));
    assertTrue(Double.isNaN(duplicate.mahalanobisDistance()));

    // Backward timestamp (t < 10.0) rejected
    Result backward = gate.evaluate2d(pred, good, cov, 9.98);
    assertFalse(backward.accepted());
    assertEquals(Optional.of(RejectionReason.NON_MONOTONIC_TIMESTAMP), backward.rejectionReason());
    assertEquals(10.0, gate.getLastAcceptedTimestampSeconds());

    // Rejected outlier with a huge future timestamp must NOT poison the high-water mark
    Result futureOutlier = gate.evaluate2d(pred, wildOutlier, cov, 999.0);
    assertFalse(futureOutlier.accepted());
    assertEquals(Optional.of(RejectionReason.CHI_SQUARED_OUTLIER), futureOutlier.rejectionReason());
    assertEquals(10.0, gate.getLastAcceptedTimestampSeconds());

    // Rejected invalid covariance with a huge future timestamp must NOT poison the high-water mark
    Result futureBadCov = gate.evaluate2d(pred, good, null, 1500.0);
    assertFalse(futureBadCov.accepted());
    assertEquals(Optional.of(RejectionReason.INVALID_COVARIANCE), futureBadCov.rejectionReason());
    assertEquals(10.0, gate.getLastAcceptedTimestampSeconds());

    // Next valid frame at t = 10.02 is accepted
    assertTrue(gate.evaluate2d(pred, good, cov, 10.02).accepted());
    assertEquals(10.02, gate.getLastAcceptedTimestampSeconds());

    // Counters match exact history
    assertEquals(2L, gate.getAcceptedCount());
    assertEquals(4L, gate.getRejectedCount());
    assertEquals(2L, gate.getRejectedCount(RejectionReason.NON_MONOTONIC_TIMESTAMP));
    assertEquals(1L, gate.getRejectedCount(RejectionReason.CHI_SQUARED_OUTLIER));
    assertEquals(1L, gate.getRejectedCount(RejectionReason.INVALID_COVARIANCE));

    // resetTimestamp clears high-water mark while preserving counters
    gate.resetTimestamp();
    assertTrue(Double.isNaN(gate.getLastAcceptedTimestampSeconds()));
    assertEquals(2L, gate.getAcceptedCount());
    assertTrue(gate.evaluate2d(pred, good, cov, 0.0).accepted());
    assertEquals(0.0, gate.getLastAcceptedTimestampSeconds());

    // reset clears both timestamp and counters
    gate.reset();
    assertTrue(Double.isNaN(gate.getLastAcceptedTimestampSeconds()));
    assertEquals(0L, gate.getAcceptedCount());
    assertEquals(0L, gate.getRejectedCount());
  }

  @Test
  void rejectsInvalidAndNonSpdCovariancesAcross2dAnd3d() {
    var gate = new PoseMahalanobisGate(ConfidenceLevel.P99);
    Pose2d pred2 = new Pose2d(1.0, 1.0, Rotation2d.ZERO);
    Pose2d meas2 = new Pose2d(1.05, 1.0, Rotation2d.ZERO);
    Pose3d pred3 = new Pose3d(pred2);
    Pose3d meas3 = new Pose3d(meas2);

    // 1. Null covariance
    assertInvalidCov(gate.evaluate2d(pred2, meas2, null, 1.0));
    assertInvalidCov(gate.evaluate2dWithStdDevs(pred2, meas2, null, 1.1));
    assertInvalidCov(gate.evaluate3d(pred3, meas3, null, 1.2));
    assertInvalidCov(gate.evaluate3dWithStdDevs(pred3, meas3, null, 1.3));
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(null));

    // 2. Non-square matrix
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(VecBuilder.fill(1.0, 2.0, 3.0)));

    // 3. Zero matrix and zero diagonal entry
    assertInvalidCov(gate.evaluate2d(pred2, meas2, new Matrix<>(Nat.N3(), Nat.N3()), 1.4));
    assertInvalidCov(gate.evaluate2d(pred2, meas2, diag3(1.0, 0.0, 1.0), 1.5));

    // 4. Negative diagonal (negative variance)
    Matrix<N3, N3> negDiag =
        MatBuilder.fill(Nat.N3(), Nat.N3(), 1.0, 0.0, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0, 1.0);
    assertInvalidCov(gate.evaluate2d(pred2, meas2, negDiag, 1.6));
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(negDiag));

    // 5. Negative definite (-I)
    Matrix<N3, N3> negDef =
        MatBuilder.fill(Nat.N3(), Nat.N3(), -1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0);
    assertInvalidCov(gate.evaluate2d(pred2, meas2, negDef, 1.7));

    // 6. Positive diagonals but indefinite (|rho| > 1 -> negative eigenvalue)
    Matrix<N3, N3> indefinite =
        MatBuilder.fill(Nat.N3(), Nat.N3(), 1.0, 1.2, 0.0, 1.2, 1.0, 0.0, 0.0, 0.0, 1.0);
    assertInvalidCov(gate.evaluate2d(pred2, meas2, indefinite, 1.8));
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(indefinite));

    // 7. Positive semi-definite / singular (rank-deficient, rho = 1.0)
    Matrix<N3, N3> singular =
        MatBuilder.fill(Nat.N3(), Nat.N3(), 1.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    assertInvalidCov(gate.evaluate2d(pred2, meas2, singular, 1.9));
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(singular));

    // 8. Asymmetric matrix (exceeds symmetry tolerance)
    Matrix<N3, N3> asymmetric =
        MatBuilder.fill(Nat.N3(), Nat.N3(), 1.0, 0.2, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
    assertInvalidCov(gate.evaluate2d(pred2, meas2, asymmetric, 2.0));
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(asymmetric));

    // 9. NaN and Infinity entries
    Matrix<N3, N3> nanCov =
        MatBuilder.fill(Nat.N3(), Nat.N3(), 1.0, Double.NaN, 0.0, Double.NaN, 1.0, 0.0, 0.0, 0.0, 1.0);
    assertInvalidCov(gate.evaluate2d(pred2, meas2, nanCov, 2.1));

    Matrix<N3, N3> infCov =
        MatBuilder.fill(Nat.N3(), Nat.N3(), Double.POSITIVE_INFINITY, 0, 0, 0, 1, 0, 0, 0, 1);
    assertInvalidCov(gate.evaluate2d(pred2, meas2, infCov, 2.2));

    // 10. 6x6 rank-deficient & rotated singular matrices (no identical rows, hidden zero eigenvalue)
    Matrix<N6, N6> singular6 = diag6(1, 1, 1, 1, 1, 1);
    singular6.set(3, 4, 1.0);
    singular6.set(4, 3, 1.0); // rows 3 and 4 identical -> singular
    assertInvalidCov(gate.evaluate3d(pred3, meas3, singular6, 2.3));
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(singular6));

    // Rank-2 3x3 matrix B^T B where B is 2x3: positive distinct diagonals, hidden zero eigenvalue
    Matrix<N3, N3> hiddenSingular3 =
        MatBuilder.fill(
            Nat.N3(),
            Nat.N3(),
            1.0,
            2.0,
            3.0,
            2.0,
            5.0,
            8.0,
            3.0,
            8.0,
            13.0); // [1,2,3]^T[1,2,3] + [0,1,2]^T[0,1,2] -> rank 2, det == 0
    assertInvalidCov(gate.evaluate2d(pred2, meas2, hiddenSingular3, 2.35));
    assertFalse(PoseMahalanobisGate.isSymmetricPositiveDefinite(hiddenSingular3));

    // 11. Invalid diagonal stdDevs vectors
    assertInvalidCov(gate.evaluate2dWithStdDevs(pred2, meas2, VecBuilder.fill(0.5, 0.0, 0.1), 2.4));
    assertInvalidCov(
        gate.evaluate2dWithStdDevs(pred2, meas2, VecBuilder.fill(0.5, -0.2, 0.1), 2.5));
    assertInvalidCov(
        gate.evaluate2dWithStdDevs(pred2, meas2, VecBuilder.fill(0.5, Double.NaN, 0.1), 2.6));
    assertInvalidCov(
        gate.evaluate2dWithStdDevs(
            pred2, meas2, VecBuilder.fill(0.5, Double.POSITIVE_INFINITY, 0.1), 2.7));
    assertInvalidCov(
        gate.evaluate2dWithStdDevs(pred2, meas2, VecBuilder.fill(0.5, 1e200, 0.1), 2.8));

    // 12. Valid tiny asymmetry within default tolerance (1e-9) passes
    Matrix<N3, N3> tinyAsym =
        MatBuilder.fill(
            Nat.N3(), Nat.N3(), 1.0, 0.2 + 1e-11, 0.0, 0.2, 1.0, 0.0, 0.0, 0.0, 1.0);
    assertTrue(PoseMahalanobisGate.isSymmetricPositiveDefinite(tinyAsym));
    assertTrue(gate.evaluate2d(pred2, meas2, tinyAsym, 3.0).accepted());
  }

  @Test
  void acceptsExtremeScaleHeadingAssistedDiagonalCovariance() {
    // MegaTag2-style estimate: tight X/Y stdDevs (0.05 m) with huge heading stdDev (1e6 rad -> 1e12 var).
    var gate = new PoseMahalanobisGate(ConfidenceLevel.P95);
    Matrix<N3, N3> megaTag2Cov = diag3(0.05, 0.05, 1e6);
    assertTrue(PoseMahalanobisGate.isSymmetricPositiveDefinite(megaTag2Cov));

    Pose2d pred = new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(0));
    Pose2d meas = new Pose2d(5.05, 2.95, Rotation2d.fromDegrees(90));
    Result res = gate.evaluate2d(pred, meas, megaTag2Cov, 1.0);
    assertTrue(res.accepted());
    // d^2 should be dominated by XY: (0.05/0.05)^2 + (-0.05/0.05)^2 = 2.0
    assertEquals(2.0, res.mahalanobisDistanceSquared(), 1e-9);
  }

  @Test
  void integratesWithVisionPoseEstimateAndRejectsNonFiniteInputs() {
    var gate = new PoseMahalanobisGate(ConfidenceLevel.P95);
    Pose2d predicted = new Pose2d(4.0, 2.0, Rotation2d.fromDegrees(178));

    VisionPoseEstimate goodEstimate =
        new VisionPoseEstimate(
            "cam",
            new Pose3d(4.1, 2.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(-179))),
            5.0,
            List.of(1, 2),
            2.0,
            0.0,
            false,
            VecBuilder.fill(0.2, 0.2, Math.toRadians(10)));
    Result res = gate.evaluate2d(predicted, goodEstimate);
    assertTrue(res.accepted());
    assertEquals(Optional.empty(), res.reasonDescription());
    assertEquals(0.25 + 0.09, res.mahalanobisDistanceSquared(), 1e-12);

    // VisionPoseEstimate overloads with explicit innovation covariance in 2D and 3D
    VisionPoseEstimate nextEstimate =
        new VisionPoseEstimate(
            "cam",
            new Pose3d(4.1, 2.0, 0.0, new Rotation3d(0.0, 0.0, Math.toRadians(-179))),
            6.0,
            List.of(1, 2),
            2.0,
            0.0,
            false,
            VecBuilder.fill(0.2, 0.2, Math.toRadians(10)));
    assertTrue(gate.evaluate2d(predicted, nextEstimate, diag3(0.2, 0.2, Math.toRadians(10))).accepted());
    VisionPoseEstimate thirdEstimate =
        new VisionPoseEstimate(
            "cam",
            new Pose3d(4.1, 2.0, 0.05, new Rotation3d(0.0, 0.0, Math.toRadians(-179))),
            7.0,
            List.of(1, 2),
            2.0,
            0.0,
            false,
            VecBuilder.fill(0.2, 0.2, Math.toRadians(10)));
    assertTrue(
        gate.evaluate3d(
                new Pose3d(predicted),
                thirdEstimate,
                diag6(0.2, 0.2, 0.2, 0.1, 0.1, Math.toRadians(10)))
            .accepted());

    // 3D diagonal stdDevs overload (valid + outlier)
    Result res3dStdDevs =
        gate.evaluate3dWithStdDevs(
            new Pose3d(predicted),
            thirdEstimate.pose(),
            VecBuilder.fill(0.2, 0.2, 0.2, 0.1, 0.1, Math.toRadians(10)),
            8.0);
    assertTrue(res3dStdDevs.accepted());

    Result res3dStdDevsOutlier =
        gate.evaluate3dWithStdDevs(
            new Pose3d(predicted),
            new Pose3d(10.0, 2.0, 0.0, new Rotation3d()),
            VecBuilder.fill(0.2, 0.2, 0.2, 0.1, 0.1, 0.1),
            9.0);
    assertFalse(res3dStdDevsOutlier.accepted());
    assertEquals(
        Optional.of(RejectionReason.CHI_SQUARED_OUTLIER.description()),
        res3dStdDevsOutlier.reasonDescription());

    // Unfiltered estimate has zero stdDevs -> rejected as INVALID_COVARIANCE
    VisionPoseEstimate unfiltered =
        VisionPoseEstimate.unfiltered(
            "cam", new Pose3d(predicted), 10.0, List.of(1), 2.0, 0.05, false);
    assertInvalidCov(gate.evaluate2d(predicted, unfiltered));

    // Non-finite inputs rejected as NON_FINITE_INPUT
    Result nanTimestamp = gate.evaluate2d(predicted, predicted, diag3(1, 1, 1), Double.NaN);
    assertFalse(nanTimestamp.accepted());
    assertEquals(Optional.of(RejectionReason.NON_FINITE_INPUT), nanTimestamp.rejectionReason());

    Result nanPose2d =
        gate.evaluate2d(
            predicted, new Pose2d(Double.NaN, 2.0, Rotation2d.ZERO), diag3(1, 1, 1), 11.0);
    assertFalse(nanPose2d.accepted());
    assertEquals(Optional.of(RejectionReason.NON_FINITE_INPUT), nanPose2d.rejectionReason());

    Result infPose3d =
        gate.evaluate3d(
            new Pose3d(predicted),
            new Pose3d(Double.POSITIVE_INFINITY, 0, 0, Rotation3d.ZERO),
            diag6(1, 1, 1, 1, 1, 1),
            12.0);
    assertFalse(infPose3d.accepted());
    assertEquals(Optional.of(RejectionReason.NON_FINITE_INPUT), infPose3d.rejectionReason());

    Result nanQuat =
        gate.evaluate3d(
            new Pose3d(predicted),
            new Pose3d(new Translation3d(4, 2, 0), new Rotation3d(new Quaternion(Double.NaN, 0, 0, 0))),
            diag6(1, 1, 1, 1, 1, 1),
            13.0);
    assertFalse(nanQuat.accepted());
    assertEquals(Optional.of(RejectionReason.NON_FINITE_INPUT), nanQuat.rejectionReason());
  }

  @Test
  void seededPropertyTestsVerifyOracleParitySymmetryAndAngleShiftInvariance() {
    Random rng = new Random(20270101L);

    // 1. Seeded 3D (6-DOF) SPD oracle parity & symmetry:
    //    d^2(pred, meas, S) == nu^T S^-1 nu == d^2(meas, pred, S)
    for (int trial = 0; trial < 50; trial++) {
      Matrix<N6, N6> s = randomSpd6(rng);
      Pose3d pred = randomPose3d(rng);
      Pose3d meas = randomPose3d(rng);

      OptionalDouble forward = PoseMahalanobisGate.mahalanobisDistanceSquared3d(pred, meas, s);
      OptionalDouble reverse = PoseMahalanobisGate.mahalanobisDistanceSquared3d(meas, pred, s);
      assertTrue(forward.isPresent(), "trial " + trial);
      assertTrue(reverse.isPresent(), "trial " + trial);
      assertTrue(forward.getAsDouble() >= 0.0);

      // Symmetry invariant: log(R_p^-1 R_m) = -log(R_m^-1 R_p), so quadratic form is identical
      assertEquals(forward.getAsDouble(), reverse.getAsDouble(), 1e-9, "symmetry trial " + trial);

      // Independent oracle using EJML S.inv()
      var relRot = meas.getRotation().relativeTo(pred.getRotation()).toVector();
      Matrix<N6, N1> nu =
          VecBuilder.fill(
              meas.getX() - pred.getX(),
              meas.getY() - pred.getY(),
              meas.getZ() - pred.getZ(),
              relRot.get(0),
              relRot.get(1),
              relRot.get(2));
      double oracle = nu.transpose().times(s.inv()).times(nu).get(0, 0);
      assertEquals(oracle, forward.getAsDouble(), 1e-8 * Math.max(1.0, oracle), "oracle trial " + trial);
    }

    // 2. Seeded 2D heading-shift invariance across +/-pi wraparound
    for (int trial = 0; trial < 50; trial++) {
      Matrix<N3, N3> s = randomSpd3(rng);
      double px = rng.nextGaussian() * 4.0;
      double py = rng.nextGaussian() * 4.0;
      double pt = (rng.nextDouble() * 2.0 - 1.0) * Math.PI;
      double mx = px + rng.nextGaussian() * 0.5;
      double my = py + rng.nextGaussian() * 0.5;
      double mt = pt + rng.nextGaussian() * 0.4;

      double shift = (rng.nextDouble() * 8.0 - 4.0) * Math.PI;

      Pose2d p0 = new Pose2d(px, py, Rotation2d.fromRadians(pt));
      Pose2d m0 = new Pose2d(mx, my, Rotation2d.fromRadians(mt));
      Pose2d pShift = new Pose2d(px, py, Rotation2d.fromRadians(pt + shift));
      Pose2d mShift = new Pose2d(mx, my, Rotation2d.fromRadians(mt + shift));

      double d0 = PoseMahalanobisGate.mahalanobisDistanceSquared2d(p0, m0, s).orElseThrow();
      double dShift =
          PoseMahalanobisGate.mahalanobisDistanceSquared2d(pShift, mShift, s).orElseThrow();
      assertEquals(d0, dShift, 1e-10 * Math.max(1.0, d0), "shift invariance trial " + trial);
    }
  }

  @Test
  void rejectsInvalidConfigurationParameters() {
    assertThrows(NullPointerException.class, () -> new PoseMahalanobisGate(null));
    assertThrows(IllegalArgumentException.class, () -> new PoseMahalanobisGate(0.0, 5.0, 10.0));
    assertThrows(IllegalArgumentException.class, () -> new PoseMahalanobisGate(5.0, -1.0, 10.0));
    assertThrows(
        IllegalArgumentException.class, () -> new PoseMahalanobisGate(5.0, 10.0, Double.NaN));
    assertThrows(
        IllegalArgumentException.class,
        () -> new PoseMahalanobisGate(5.0, 10.0, Double.POSITIVE_INFINITY));
    assertThrows(
        IllegalArgumentException.class,
        () -> new PoseMahalanobisGate().withSymmetryTolerance(-1e-9));
    assertThrows(
        IllegalArgumentException.class,
        () -> new PoseMahalanobisGate().withSymmetryTolerance(Double.NaN));
    assertThrows(
        IllegalArgumentException.class,
        () -> PoseMahalanobisGate.isSymmetricPositiveDefinite(diag2(1, 1), -1.0));

    // Fluent configuration updates thresholds and symmetry tolerance cleanly
    var custom =
        new PoseMahalanobisGate()
            .withThreshold2dPosition(4.0)
            .withThreshold2d(9.0)
            .withThreshold3d(16.0)
            .withSymmetryTolerance(1e-6);
    assertEquals(4.0, custom.getThreshold2dPosition());
    assertEquals(9.0, custom.getThreshold2d());
    assertEquals(16.0, custom.getThreshold3d());
    assertEquals(1e-6, custom.getSymmetryTolerance());

    // Exact boundary d^2 == threshold is accepted
    Result exactBoundary =
        custom.evaluate2dPosition(
            new Translation2d(0.0, 0.0), new Translation2d(2.0, 0.0), diag2(1.0, 1.0), 1.0);
    assertTrue(exactBoundary.accepted());
    assertEquals(4.0, exactBoundary.mahalanobisDistanceSquared(), 1e-12);
  }

  private static void assertInvalidCov(Result result) {
    assertFalse(result.accepted());
    assertEquals(Optional.of(RejectionReason.INVALID_COVARIANCE), result.rejectionReason());
    assertTrue(Double.isNaN(result.mahalanobisDistanceSquared()));
  }

  private static Matrix<N3, N3> randomSpd3(Random rng) {
    Matrix<N3, N3> a = new Matrix<>(Nat.N3(), Nat.N3());
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) {
        a.set(r, c, rng.nextGaussian() * 0.5);
      }
    }
    Matrix<N3, N3> spd = a.transpose().times(a);
    for (int i = 0; i < 3; i++) {
      spd.set(i, i, spd.get(i, i) + 0.25);
    }
    return spd;
  }

  private static Matrix<N6, N6> randomSpd6(Random rng) {
    Matrix<N6, N6> a = new Matrix<>(Nat.N6(), Nat.N6());
    for (int r = 0; r < 6; r++) {
      for (int c = 0; c < 6; c++) {
        a.set(r, c, rng.nextGaussian() * 0.5);
      }
    }
    Matrix<N6, N6> spd = a.transpose().times(a);
    for (int i = 0; i < 6; i++) {
      spd.set(i, i, spd.get(i, i) + 0.25);
    }
    return spd;
  }

  private static Pose3d randomPose3d(Random rng) {
    return new Pose3d(
        new Translation3d(rng.nextGaussian() * 3.0, rng.nextGaussian() * 3.0, rng.nextGaussian()),
        new Rotation3d(
            (rng.nextDouble() * 2.0 - 1.0) * Math.PI,
            (rng.nextDouble() * 2.0 - 1.0) * Math.PI,
            (rng.nextDouble() * 2.0 - 1.0) * Math.PI));
  }
}
