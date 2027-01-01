package yall.filter;

import java.util.EnumMap;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N6;
import org.wpilib.math.util.MathUtil;
import yall.results.VisionPoseEstimate;

/**
 * Chi-squared Mahalanobis distance outlier gate for 2D and 3D pose measurements.
 *
 * <p>Given a predicted pose, a measured pose, an innovation covariance matrix {@code S}, and a
 * monotonic measurement timestamp, this gate computes the squared Mahalanobis distance {@code d² =
 * νᵀ S⁻¹ ν} using Cholesky factorization ({@code S = L Lᵀ}, {@code d² = ‖L⁻¹ ν‖₂²}) and rejects
 * measurements that fail any of:
 *
 * <ul>
 *   <li>Finite pose and timestamp validation
 *   <li>Strict monotonic timestamp ordering ({@code timestamp > lastAcceptedTimestamp})
 *   <li>Symmetric positive-definite (SPD) innovation covariance validation
 *   <li>Chi-squared gating ({@code d² <= threshold}) for 2-DOF XY position, 3-DOF SE(2) {@link
 *       Pose2d}, or 6-DOF SE(3) {@link Pose3d}
 * </ul>
 *
 * <p>Heading residuals in 2D are wrapped to {@code (-π, π]} via {@link MathUtil#angleModulus}, and
 * orientation residuals in 3D are computed on SO(3) via the shortest-arc rotation vector {@code
 * measured.getRotation().relativeTo(predicted.getRotation()).toVector()}, avoiding discontinuities
 * across {@code ±π} and Euler gimbal lock.
 *
 * <p>The monotonic timestamp high-water mark advances only when a measurement is accepted, so a
 * corrupt or outlier measurement with a future timestamp cannot poison subsequent valid frames.
 */
public class PoseMahalanobisGate {

  /** Default relative/absolute tolerance when checking covariance symmetry. */
  public static final double DEFAULT_SYMMETRY_TOLERANCE = 1e-9;

  private static final double MIN_RELATIVE_PIVOT = 1e-12;
  private static final double MIN_DIAGONAL_VARIANCE = Double.MIN_NORMAL;

  /**
   * Standard chi-squared gating confidence levels with exact critical values for 2-DOF (2D XY),
   * 3-DOF (2D pose {@code [x, y, θ]}), and 6-DOF (3D pose {@code [x, y, z, rx, ry, rz]}).
   */
  public enum ConfidenceLevel {
    /** 90% confidence level ({@code α = 0.10}). */
    P90(0.90, 4.605170185988090, 6.251388631170324, 10.644640675668420),
    /** 95% confidence level ({@code α = 0.05}). */
    P95(0.95, 5.991464547107977, 7.814727903251173, 12.591587243743973),
    /** 99% confidence level ({@code α = 0.01}). */
    P99(0.99, 9.210340371976169, 11.344866730144357, 16.811893829770916),
    /** 99.5% confidence level ({@code α = 0.005}). */
    P995(0.995, 10.596634733096050, 12.838156466598637, 18.547584178511059),
    /** 99.7% confidence level ({@code α = 0.003}). */
    P997(0.997, 11.618285980628016, 13.931422665512009, 19.804652358849559),
    /** 99.9% confidence level ({@code α = 0.001}). */
    P999(0.999, 13.815510557964160, 16.266236196237998, 22.457744484825191);

    private final double probability;
    private final double threshold2Dof;
    private final double threshold3Dof;
    private final double threshold6Dof;

    ConfidenceLevel(
        double probability, double threshold2Dof, double threshold3Dof, double threshold6Dof) {
      this.probability = probability;
      this.threshold2Dof = threshold2Dof;
      this.threshold3Dof = threshold3Dof;
      this.threshold6Dof = threshold6Dof;
    }

    /**
     * Inlier acceptance probability {@code 1 - α}.
     *
     * @return Confidence probability in {@code (0, 1)}.
     */
    public double probability() {
      return probability;
    }

    /**
     * Chi-squared critical value for 2 degrees of freedom ({@code [x, y]}).
     *
     * @return Critical value {@code χ²₂(p)}.
     */
    public double threshold2Dof() {
      return threshold2Dof;
    }

    /**
     * Chi-squared critical value for 3 degrees of freedom ({@code [x, y, θ]}).
     *
     * @return Critical value {@code χ²₃(p)}.
     */
    public double threshold3Dof() {
      return threshold3Dof;
    }

    /**
     * Chi-squared critical value for 6 degrees of freedom ({@code [x, y, z, rx, ry, rz]}).
     *
     * @return Critical value {@code χ²₆(p)}.
     */
    public double threshold6Dof() {
      return threshold6Dof;
    }
  }

  /** Reason a pose measurement was rejected by {@link PoseMahalanobisGate}. */
  public enum RejectionReason {
    /** Predicted pose, measured pose, or timestamp was NaN or infinite. */
    NON_FINITE_INPUT("non-finite input"),
    /** Measurement timestamp was not strictly greater than the last accepted timestamp. */
    NON_MONOTONIC_TIMESTAMP("non-monotonic timestamp"),
    /** Innovation covariance was null, non-finite, asymmetric, singular, or not positive definite. */
    INVALID_COVARIANCE("invalid or non-SPD covariance"),
    /** Squared Mahalanobis distance exceeded the chi-squared threshold. */
    CHI_SQUARED_OUTLIER("mahalanobis outlier");

    private final String description;

    RejectionReason(String description) {
      this.description = description;
    }

    /**
     * Human-readable reason string suitable for logs or {@link PoseFilterStats#recordRejected}.
     *
     * @return Short rejection description.
     */
    public String description() {
      return description;
    }
  }

  /**
   * Outcome of a single gate evaluation.
   *
   * @param accepted Whether the measurement passed the gate.
   * @param mahalanobisDistanceSquared Computed squared Mahalanobis distance {@code d²}, or {@link
   *     Double#NaN} if rejected before distance computation.
   * @param threshold Chi-squared threshold applied for this evaluation.
   * @param degreesOfFreedom Degrees of freedom used ({@code 2}, {@code 3}, or {@code 6}).
   * @param rejectionReason Empty when accepted, or the specific reason when rejected.
   */
  public record Result(
      boolean accepted,
      double mahalanobisDistanceSquared,
      double threshold,
      int degreesOfFreedom,
      Optional<RejectionReason> rejectionReason) {

    /** Validates result invariants. */
    public Result {
      Objects.requireNonNull(rejectionReason, "rejectionReason must not be null");
      if (degreesOfFreedom <= 0) {
        throw new IllegalArgumentException("degreesOfFreedom must be positive");
      }
      if (accepted != rejectionReason.isEmpty()) {
        throw new IllegalArgumentException(
            "accepted must be true if and only if rejectionReason is empty");
      }
    }

    /**
     * Mahalanobis distance {@code d = sqrt(d²)}, or {@link Double#NaN} if not computed.
     *
     * @return Non-negative Mahalanobis distance, or {@link Double#NaN}.
     */
    public double mahalanobisDistance() {
      return Double.isFinite(mahalanobisDistanceSquared)
          ? Math.sqrt(mahalanobisDistanceSquared)
          : Double.NaN;
    }

    /**
     * Human-readable rejection reason, or empty if accepted.
     *
     * @return Rejection reason description, if rejected.
     */
    public Optional<String> reasonDescription() {
      return rejectionReason.map(RejectionReason::description);
    }

    private static Result accepted(double distanceSquared, double threshold, int dof) {
      return new Result(true, distanceSquared, threshold, dof, Optional.empty());
    }

    private static Result rejected(
        RejectionReason reason, double distanceSquared, double threshold, int dof) {
      return new Result(false, distanceSquared, threshold, dof, Optional.of(reason));
    }
  }

  private double threshold2Dof;
  private double threshold3Dof;
  private double threshold6Dof;
  private double symmetryTolerance = DEFAULT_SYMMETRY_TOLERANCE;
  private double lastAcceptedTimestampSeconds = Double.NaN;
  private long acceptedCount;
  private long rejectedCount;
  private final Map<RejectionReason, Long> rejectedByReason = new EnumMap<>(RejectionReason.class);

  /** Creates a gate with 99% chi-squared confidence thresholds ({@link ConfidenceLevel#P99}). */
  public PoseMahalanobisGate() {
    this(ConfidenceLevel.P99);
  }

  /**
   * Creates a gate configured with standard chi-squared thresholds for the given confidence level.
   *
   * @param confidenceLevel Desired inlier confidence level.
   */
  public PoseMahalanobisGate(ConfidenceLevel confidenceLevel) {
    Objects.requireNonNull(confidenceLevel, "confidenceLevel must not be null");
    this.threshold2Dof = confidenceLevel.threshold2Dof();
    this.threshold3Dof = confidenceLevel.threshold3Dof();
    this.threshold6Dof = confidenceLevel.threshold6Dof();
  }

  /**
   * Creates a gate with explicit chi-squared thresholds for 2-DOF XY position, 3-DOF 2D pose, and
   * 6-DOF 3D pose evaluations.
   *
   * @param threshold2Dof Positive chi-squared threshold for 2-DOF ({@code [x, y]}) gating.
   * @param threshold3Dof Positive chi-squared threshold for 3-DOF ({@code [x, y, θ]}) gating.
   * @param threshold6Dof Positive chi-squared threshold for 6-DOF ({@code [x, y, z, rx, ry, rz]})
   *     gating.
   */
  public PoseMahalanobisGate(double threshold2Dof, double threshold3Dof, double threshold6Dof) {
    this.threshold2Dof = requirePositiveFinite(threshold2Dof, "threshold2Dof");
    this.threshold3Dof = requirePositiveFinite(threshold3Dof, "threshold3Dof");
    this.threshold6Dof = requirePositiveFinite(threshold6Dof, "threshold6Dof");
  }

  /**
   * Sets all thresholds (2-DOF, 3-DOF, and 6-DOF) from a standard confidence level.
   *
   * @param confidenceLevel Desired confidence level.
   * @return This gate, for chaining.
   */
  public PoseMahalanobisGate withConfidenceLevel(ConfidenceLevel confidenceLevel) {
    Objects.requireNonNull(confidenceLevel, "confidenceLevel must not be null");
    this.threshold2Dof = confidenceLevel.threshold2Dof();
    this.threshold3Dof = confidenceLevel.threshold3Dof();
    this.threshold6Dof = confidenceLevel.threshold6Dof();
    return this;
  }

  /**
   * Sets the chi-squared threshold used for 2-DOF ({@code [x, y]}) position gating.
   *
   * @param threshold Positive finite chi-squared threshold.
   * @return This gate, for chaining.
   */
  public PoseMahalanobisGate withThreshold2dPosition(double threshold) {
    this.threshold2Dof = requirePositiveFinite(threshold, "threshold2Dof");
    return this;
  }

  /**
   * Sets the chi-squared threshold used for 3-DOF ({@code [x, y, θ]}) 2D pose gating.
   *
   * @param threshold Positive finite chi-squared threshold.
   * @return This gate, for chaining.
   */
  public PoseMahalanobisGate withThreshold2d(double threshold) {
    this.threshold3Dof = requirePositiveFinite(threshold, "threshold3Dof");
    return this;
  }

  /**
   * Sets the chi-squared threshold used for 6-DOF ({@code [x, y, z, rx, ry, rz]}) 3D pose gating.
   *
   * @param threshold Positive finite chi-squared threshold.
   * @return This gate, for chaining.
   */
  public PoseMahalanobisGate withThreshold3d(double threshold) {
    this.threshold6Dof = requirePositiveFinite(threshold, "threshold6Dof");
    return this;
  }

  /**
   * Sets the symmetry tolerance used when validating innovation covariance matrices.
   *
   * @param tolerance Non-negative finite tolerance; off-diagonal pairs must satisfy {@code |S_ij -
   *     S_ji| <= tolerance * max(1, |S_ij|, |S_ji|)}.
   * @return This gate, for chaining.
   */
  public PoseMahalanobisGate withSymmetryTolerance(double tolerance) {
    if (!Double.isFinite(tolerance) || tolerance < 0.0) {
      throw new IllegalArgumentException("symmetryTolerance must be finite and non-negative");
    }
    this.symmetryTolerance = tolerance;
    return this;
  }

  /**
   * Evaluates a 2D position-only measurement ({@code [x, y]}, 2-DOF) against a predicted position.
   *
   * @param predicted Predicted robot translation.
   * @param measured Measured robot translation.
   * @param innovationCovariance 2x2 SPD innovation covariance matrix in {@code [m², m²]}.
   * @param timestampSeconds Measurement capture timestamp in seconds (strictly increasing).
   * @return Gate evaluation result.
   */
  public Result evaluate2dPosition(
      Translation2d predicted,
      Translation2d measured,
      Matrix<N2, N2> innovationCovariance,
      double timestampSeconds) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(measured, "measured must not be null");

    if (!Double.isFinite(timestampSeconds) || !isFinite(predicted) || !isFinite(measured)) {
      return recordRejection(RejectionReason.NON_FINITE_INPUT, Double.NaN, threshold2Dof, 2);
    }
    if (isNonMonotonic(timestampSeconds)) {
      return recordRejection(
          RejectionReason.NON_MONOTONIC_TIMESTAMP, Double.NaN, threshold2Dof, 2);
    }

    double[] residual = {measured.getX() - predicted.getX(), measured.getY() - predicted.getY()};
    return evaluateResidual(residual, innovationCovariance, threshold2Dof, timestampSeconds);
  }

  /**
   * Evaluates the translation components ({@code [x, y]}, 2-DOF) of a 2D pose measurement.
   *
   * @param predicted Predicted robot pose.
   * @param measured Measured robot pose.
   * @param innovationCovariance 2x2 SPD innovation covariance matrix.
   * @param timestampSeconds Measurement capture timestamp in seconds (strictly increasing).
   * @return Gate evaluation result.
   */
  public Result evaluate2dPosition(
      Pose2d predicted,
      Pose2d measured,
      Matrix<N2, N2> innovationCovariance,
      double timestampSeconds) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(measured, "measured must not be null");
    return evaluate2dPosition(
        predicted.getTranslation(),
        measured.getTranslation(),
        innovationCovariance,
        timestampSeconds);
  }

  /**
   * Evaluates a 2D pose measurement ({@code [x, y, θ]}, 3-DOF) with heading wraparound across
   * {@code ±π}.
   *
   * @param predicted Predicted robot pose.
   * @param measured Measured robot pose.
   * @param innovationCovariance 3x3 SPD innovation covariance matrix ordered {@code [x, y, θ]}.
   * @param timestampSeconds Measurement capture timestamp in seconds (strictly increasing).
   * @return Gate evaluation result.
   */
  public Result evaluate2d(
      Pose2d predicted,
      Pose2d measured,
      Matrix<N3, N3> innovationCovariance,
      double timestampSeconds) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(measured, "measured must not be null");

    if (!Double.isFinite(timestampSeconds) || !isFinite(predicted) || !isFinite(measured)) {
      return recordRejection(RejectionReason.NON_FINITE_INPUT, Double.NaN, threshold3Dof, 3);
    }
    if (isNonMonotonic(timestampSeconds)) {
      return recordRejection(
          RejectionReason.NON_MONOTONIC_TIMESTAMP, Double.NaN, threshold3Dof, 3);
    }

    double[] residual = residual2d(predicted, measured);
    return evaluateResidual(residual, innovationCovariance, threshold3Dof, timestampSeconds);
  }

  /**
   * Evaluates a 2D pose measurement ({@code [x, y, θ]}, 3-DOF) using diagonal standard deviations
   * {@code [σ_x, σ_y, σ_θ]}.
   *
   * @param predicted Predicted robot pose.
   * @param measured Measured robot pose.
   * @param stdDevs 3x1 vector of strictly positive finite standard deviations {@code [m, m, rad]}.
   * @param timestampSeconds Measurement capture timestamp in seconds (strictly increasing).
   * @return Gate evaluation result.
   */
  public Result evaluate2dWithStdDevs(
      Pose2d predicted, Pose2d measured, Matrix<N3, N1> stdDevs, double timestampSeconds) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(measured, "measured must not be null");

    if (!Double.isFinite(timestampSeconds) || !isFinite(predicted) || !isFinite(measured)) {
      return recordRejection(RejectionReason.NON_FINITE_INPUT, Double.NaN, threshold3Dof, 3);
    }
    if (isNonMonotonic(timestampSeconds)) {
      return recordRejection(
          RejectionReason.NON_MONOTONIC_TIMESTAMP, Double.NaN, threshold3Dof, 3);
    }

    double[] residual = residual2d(predicted, measured);
    return evaluateDiagonalStdDevs(residual, stdDevs, threshold3Dof, timestampSeconds);
  }

  /**
   * Evaluates a {@link VisionPoseEstimate} in 2D ({@code [x, y, θ]}, 3-DOF) using the estimate's
   * own standard deviations and capture timestamp.
   *
   * @param predicted Predicted robot pose at the estimate's capture timestamp.
   * @param estimate Vision pose estimate whose standard deviations have been populated.
   * @return Gate evaluation result.
   */
  public Result evaluate2d(Pose2d predicted, VisionPoseEstimate estimate) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(estimate, "estimate must not be null");
    return evaluate2dWithStdDevs(
        predicted, estimate.pose2d(), estimate.stdDevs(), estimate.timestampSeconds());
  }

  /**
   * Evaluates a {@link VisionPoseEstimate} in 2D ({@code [x, y, θ]}, 3-DOF) with a caller-supplied
   * full 3x3 innovation covariance matrix (for example {@code H P Hᵀ + R}).
   *
   * @param predicted Predicted robot pose at the estimate's capture timestamp.
   * @param estimate Vision pose estimate.
   * @param innovationCovariance 3x3 SPD innovation covariance matrix ordered {@code [x, y, θ]}.
   * @return Gate evaluation result.
   */
  public Result evaluate2d(
      Pose2d predicted, VisionPoseEstimate estimate, Matrix<N3, N3> innovationCovariance) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(estimate, "estimate must not be null");
    return evaluate2d(
        predicted, estimate.pose2d(), innovationCovariance, estimate.timestampSeconds());
  }

  /**
   * Evaluates a 3D pose measurement ({@code [x, y, z, rx, ry, rz]}, 6-DOF) using shortest-arc
   * SO(3) rotational innovation so wrapping across {@code ±π} on any axis is continuous.
   *
   * @param predicted Predicted 3D robot pose.
   * @param measured Measured 3D robot pose.
   * @param innovationCovariance 6x6 SPD innovation covariance matrix ordered {@code [x, y, z, rx, ry,
   *     rz]}.
   * @param timestampSeconds Measurement capture timestamp in seconds (strictly increasing).
   * @return Gate evaluation result.
   */
  public Result evaluate3d(
      Pose3d predicted,
      Pose3d measured,
      Matrix<N6, N6> innovationCovariance,
      double timestampSeconds) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(measured, "measured must not be null");

    if (!Double.isFinite(timestampSeconds) || !isFinite(predicted) || !isFinite(measured)) {
      return recordRejection(RejectionReason.NON_FINITE_INPUT, Double.NaN, threshold6Dof, 6);
    }
    if (isNonMonotonic(timestampSeconds)) {
      return recordRejection(
          RejectionReason.NON_MONOTONIC_TIMESTAMP, Double.NaN, threshold6Dof, 6);
    }

    double[] residual = residual3d(predicted, measured);
    if (residual == null) {
      return recordRejection(RejectionReason.NON_FINITE_INPUT, Double.NaN, threshold6Dof, 6);
    }
    return evaluateResidual(residual, innovationCovariance, threshold6Dof, timestampSeconds);
  }

  /**
   * Evaluates a 3D pose measurement ({@code [x, y, z, rx, ry, rz]}, 6-DOF) using diagonal standard
   * deviations.
   *
   * @param predicted Predicted 3D robot pose.
   * @param measured Measured 3D robot pose.
   * @param stdDevs 6x1 vector of strictly positive finite standard deviations {@code [m, m, m, rad,
   *     rad, rad]}.
   * @param timestampSeconds Measurement capture timestamp in seconds (strictly increasing).
   * @return Gate evaluation result.
   */
  public Result evaluate3dWithStdDevs(
      Pose3d predicted, Pose3d measured, Matrix<N6, N1> stdDevs, double timestampSeconds) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(measured, "measured must not be null");

    if (!Double.isFinite(timestampSeconds) || !isFinite(predicted) || !isFinite(measured)) {
      return recordRejection(RejectionReason.NON_FINITE_INPUT, Double.NaN, threshold6Dof, 6);
    }
    if (isNonMonotonic(timestampSeconds)) {
      return recordRejection(
          RejectionReason.NON_MONOTONIC_TIMESTAMP, Double.NaN, threshold6Dof, 6);
    }

    double[] residual = residual3d(predicted, measured);
    if (residual == null) {
      return recordRejection(RejectionReason.NON_FINITE_INPUT, Double.NaN, threshold6Dof, 6);
    }
    return evaluateDiagonalStdDevs(residual, stdDevs, threshold6Dof, timestampSeconds);
  }

  /**
   * Evaluates a {@link VisionPoseEstimate} in 3D ({@code [x, y, z, rx, ry, rz]}, 6-DOF).
   *
   * @param predicted Predicted 3D robot pose at the estimate's capture timestamp.
   * @param estimate Vision pose estimate.
   * @param innovationCovariance 6x6 SPD innovation covariance matrix ordered {@code [x, y, z, rx, ry,
   *     rz]}.
   * @return Gate evaluation result.
   */
  public Result evaluate3d(
      Pose3d predicted, VisionPoseEstimate estimate, Matrix<N6, N6> innovationCovariance) {
    Objects.requireNonNull(predicted, "predicted must not be null");
    Objects.requireNonNull(estimate, "estimate must not be null");
    return evaluate3d(
        predicted, estimate.pose(), innovationCovariance, estimate.timestampSeconds());
  }

  /**
   * Computes the stateless squared Mahalanobis distance for 2-DOF XY translation.
   *
   * @param predicted Predicted translation.
   * @param measured Measured translation.
   * @param covariance 2x2 SPD covariance matrix.
   * @return Squared Mahalanobis distance, or empty if inputs are non-finite or covariance is not
   *     SPD.
   */
  public static OptionalDouble mahalanobisDistanceSquared2dPosition(
      Translation2d predicted, Translation2d measured, Matrix<N2, N2> covariance) {
    if (predicted == null || measured == null || !isFinite(predicted) || !isFinite(measured)) {
      return OptionalDouble.empty();
    }
    double[] residual = {measured.getX() - predicted.getX(), measured.getY() - predicted.getY()};
    return computeMahalanobisSquared(residual, covariance, DEFAULT_SYMMETRY_TOLERANCE);
  }

  /**
   * Computes the stateless squared Mahalanobis distance for 3-DOF SE(2) {@link Pose2d}.
   *
   * @param predicted Predicted 2D pose.
   * @param measured Measured 2D pose.
   * @param covariance 3x3 SPD covariance matrix ordered {@code [x, y, θ]}.
   * @return Squared Mahalanobis distance, or empty if inputs are non-finite or covariance is not
   *     SPD.
   */
  public static OptionalDouble mahalanobisDistanceSquared2d(
      Pose2d predicted, Pose2d measured, Matrix<N3, N3> covariance) {
    if (predicted == null || measured == null || !isFinite(predicted) || !isFinite(measured)) {
      return OptionalDouble.empty();
    }
    return computeMahalanobisSquared(
        residual2d(predicted, measured), covariance, DEFAULT_SYMMETRY_TOLERANCE);
  }

  /**
   * Computes the stateless squared Mahalanobis distance for 6-DOF SE(3) {@link Pose3d}.
   *
   * @param predicted Predicted 3D pose.
   * @param measured Measured 3D pose.
   * @param covariance 6x6 SPD covariance matrix ordered {@code [x, y, z, rx, ry, rz]}.
   * @return Squared Mahalanobis distance, or empty if inputs are non-finite or covariance is not
   *     SPD.
   */
  public static OptionalDouble mahalanobisDistanceSquared3d(
      Pose3d predicted, Pose3d measured, Matrix<N6, N6> covariance) {
    if (predicted == null || measured == null || !isFinite(predicted) || !isFinite(measured)) {
      return OptionalDouble.empty();
    }
    double[] residual = residual3d(predicted, measured);
    if (residual == null) {
      return OptionalDouble.empty();
    }
    return computeMahalanobisSquared(residual, covariance, DEFAULT_SYMMETRY_TOLERANCE);
  }

  /**
   * Tests whether a square matrix is finite, symmetric within {@link #DEFAULT_SYMMETRY_TOLERANCE},
   * and strictly positive definite via Cholesky factorization.
   *
   * @param covariance Candidate covariance matrix.
   * @return {@code true} if the matrix is valid SPD, {@code false} otherwise.
   */
  public static boolean isSymmetricPositiveDefinite(Matrix<?, ?> covariance) {
    return isSymmetricPositiveDefinite(covariance, DEFAULT_SYMMETRY_TOLERANCE);
  }

  /**
   * Tests whether a square matrix is finite, symmetric within {@code symmetryTolerance}, and
   * strictly positive definite via Cholesky factorization.
   *
   * @param covariance Candidate covariance matrix.
   * @param symmetryTolerance Non-negative finite relative/absolute symmetry tolerance.
   * @return {@code true} if the matrix is valid SPD, {@code false} otherwise.
   */
  public static boolean isSymmetricPositiveDefinite(
      Matrix<?, ?> covariance, double symmetryTolerance) {
    if (!Double.isFinite(symmetryTolerance) || symmetryTolerance < 0.0) {
      throw new IllegalArgumentException("symmetryTolerance must be finite and non-negative");
    }
    if (covariance == null) {
      return false;
    }
    int n = covariance.getNumRows();
    if (n <= 0 || covariance.getNumCols() != n) {
      return false;
    }
    return choleskyLower(covariance, n, symmetryTolerance) != null;
  }

  /**
   * Configured chi-squared threshold for 2-DOF ({@code [x, y]}) gating.
   *
   * @return Threshold value.
   */
  public double getThreshold2dPosition() {
    return threshold2Dof;
  }

  /**
   * Configured chi-squared threshold for 3-DOF ({@code [x, y, θ]}) 2D pose gating.
   *
   * @return Threshold value.
   */
  public double getThreshold2d() {
    return threshold3Dof;
  }

  /**
   * Configured chi-squared threshold for 6-DOF ({@code [x, y, z, rx, ry, rz]}) 3D pose gating.
   *
   * @return Threshold value.
   */
  public double getThreshold3d() {
    return threshold6Dof;
  }

  /**
   * Configured symmetry tolerance for covariance validation.
   *
   * @return Non-negative tolerance.
   */
  public double getSymmetryTolerance() {
    return symmetryTolerance;
  }

  /**
   * Timestamp of the most recently accepted measurement, or {@link Double#NaN} if none have been
   * accepted since creation or reset.
   *
   * @return Last accepted timestamp in seconds, or {@link Double#NaN}.
   */
  public double getLastAcceptedTimestampSeconds() {
    return lastAcceptedTimestampSeconds;
  }

  /**
   * Total number of measurements accepted by this gate.
   *
   * @return Accepted count.
   */
  public long getAcceptedCount() {
    return acceptedCount;
  }

  /**
   * Total number of measurements rejected by this gate.
   *
   * @return Rejected count.
   */
  public long getRejectedCount() {
    return rejectedCount;
  }

  /**
   * Number of measurements rejected for a specific reason.
   *
   * @param reason Rejection reason to query.
   * @return Rejection count for that reason.
   */
  public long getRejectedCount(RejectionReason reason) {
    Objects.requireNonNull(reason, "reason must not be null");
    return rejectedByReason.getOrDefault(reason, 0L);
  }

  /** Clears only the monotonic timestamp high-water mark, preserving counters and thresholds. */
  public void resetTimestamp() {
    lastAcceptedTimestampSeconds = Double.NaN;
  }

  /** Clears the monotonic timestamp high-water mark and all acceptance/rejection counters. */
  public void reset() {
    lastAcceptedTimestampSeconds = Double.NaN;
    acceptedCount = 0;
    rejectedCount = 0;
    rejectedByReason.clear();
  }

  private boolean isNonMonotonic(double timestampSeconds) {
    return !Double.isNaN(lastAcceptedTimestampSeconds)
        && timestampSeconds <= lastAcceptedTimestampSeconds;
  }

  private Result evaluateResidual(
      double[] residual, Matrix<?, ?> covariance, double threshold, double timestampSeconds) {
    int dof = residual.length;
    OptionalDouble distanceSquaredOpt =
        computeMahalanobisSquared(residual, covariance, symmetryTolerance);
    if (distanceSquaredOpt.isEmpty()) {
      return recordRejection(RejectionReason.INVALID_COVARIANCE, Double.NaN, threshold, dof);
    }
    return applyThreshold(distanceSquaredOpt.getAsDouble(), threshold, dof, timestampSeconds);
  }

  private Result evaluateDiagonalStdDevs(
      double[] residual, Matrix<?, N1> stdDevs, double threshold, double timestampSeconds) {
    int dof = residual.length;
    if (stdDevs == null || stdDevs.getNumRows() != dof || stdDevs.getNumCols() != 1) {
      return recordRejection(RejectionReason.INVALID_COVARIANCE, Double.NaN, threshold, dof);
    }
    double sumSq = 0.0;
    for (int i = 0; i < dof; i++) {
      double sigma = stdDevs.get(i, 0);
      if (!Double.isFinite(sigma) || sigma <= 0.0) {
        return recordRejection(RejectionReason.INVALID_COVARIANCE, Double.NaN, threshold, dof);
      }
      double variance = sigma * sigma;
      if (!Double.isFinite(variance) || variance < MIN_DIAGONAL_VARIANCE) {
        return recordRejection(RejectionReason.INVALID_COVARIANCE, Double.NaN, threshold, dof);
      }
      double normalized = residual[i] / sigma;
      sumSq += normalized * normalized;
    }
    if (!Double.isFinite(sumSq) || sumSq < 0.0) {
      return recordRejection(RejectionReason.INVALID_COVARIANCE, Double.NaN, threshold, dof);
    }
    return applyThreshold(sumSq, threshold, dof, timestampSeconds);
  }

  private Result applyThreshold(
      double distanceSquared, double threshold, int dof, double timestampSeconds) {
    if (distanceSquared <= threshold) {
      acceptedCount++;
      lastAcceptedTimestampSeconds = timestampSeconds;
      return Result.accepted(distanceSquared, threshold, dof);
    }
    return recordRejection(RejectionReason.CHI_SQUARED_OUTLIER, distanceSquared, threshold, dof);
  }

  private Result recordRejection(
      RejectionReason reason, double distanceSquared, double threshold, int dof) {
    rejectedCount++;
    rejectedByReason.merge(reason, 1L, Long::sum);
    return Result.rejected(reason, distanceSquared, threshold, dof);
  }

  private static double[] residual2d(Pose2d predicted, Pose2d measured) {
    double dx = measured.getX() - predicted.getX();
    double dy = measured.getY() - predicted.getY();
    double dTheta =
        MathUtil.angleModulus(
            measured.getRotation().getRadians() - predicted.getRotation().getRadians());
    return new double[] {dx, dy, dTheta};
  }

  private static double[] residual3d(Pose3d predicted, Pose3d measured) {
    double dx = measured.getX() - predicted.getX();
    double dy = measured.getY() - predicted.getY();
    double dz = measured.getZ() - predicted.getZ();
    Rotation3d relativeRotation = measured.getRotation().relativeTo(predicted.getRotation());
    Vector<N3> rotVec = relativeRotation.toVector();
    double drx = rotVec.get(0);
    double dry = rotVec.get(1);
    double drz = rotVec.get(2);
    if (!Double.isFinite(dx)
        || !Double.isFinite(dy)
        || !Double.isFinite(dz)
        || !Double.isFinite(drx)
        || !Double.isFinite(dry)
        || !Double.isFinite(drz)) {
      return null;
    }
    return new double[] {dx, dy, dz, drx, dry, drz};
  }

  private static OptionalDouble computeMahalanobisSquared(
      double[] residual, Matrix<?, ?> covariance, double symmetryTolerance) {
    int n = residual.length;
    if (covariance == null || covariance.getNumRows() != n || covariance.getNumCols() != n) {
      return OptionalDouble.empty();
    }
    for (double v : residual) {
      if (!Double.isFinite(v)) {
        return OptionalDouble.empty();
      }
    }

    double[] lower = choleskyLower(covariance, n, symmetryTolerance);
    if (lower == null) {
      return OptionalDouble.empty();
    }

    // Solve L * w = residual via forward substitution, then accumulate d² = ||w||₂².
    double[] w = new double[n];
    double sumSq = 0.0;
    for (int i = 0; i < n; i++) {
      double acc = residual[i];
      int rowOffset = i * n;
      for (int k = 0; k < i; k++) {
        acc -= lower[rowOffset + k] * w[k];
      }
      double wi = acc / lower[rowOffset + i];
      if (!Double.isFinite(wi)) {
        return OptionalDouble.empty();
      }
      w[i] = wi;
      sumSq += wi * wi;
    }
    if (!Double.isFinite(sumSq) || sumSq < 0.0) {
      return OptionalDouble.empty();
    }
    return OptionalDouble.of(sumSq);
  }

  /**
   * Validates finiteness, symmetry, and strict positive-definiteness of {@code S}, returning its
   * row-major lower-triangular Cholesky factor {@code L} such that {@code S = L Lᵀ}, or {@code
   * null} if {@code S} is invalid or not SPD.
   */
  private static double[] choleskyLower(Matrix<?, ?> s, int n, double symmetryTolerance) {
    double[] sym = new double[n * n];
    for (int i = 0; i < n; i++) {
      double diag = s.get(i, i);
      if (!Double.isFinite(diag) || diag < MIN_DIAGONAL_VARIANCE) {
        return null;
      }
      sym[i * n + i] = diag;
      for (int j = i + 1; j < n; j++) {
        double upper = s.get(i, j);
        double lower = s.get(j, i);
        if (!Double.isFinite(upper) || !Double.isFinite(lower)) {
          return null;
        }
        double scale = Math.max(1.0, Math.max(Math.abs(upper), Math.abs(lower)));
        if (Math.abs(upper - lower) > symmetryTolerance * scale) {
          return null;
        }
        double avg = 0.5 * (upper + lower);
        sym[i * n + j] = avg;
        sym[j * n + i] = avg;
      }
    }

    double[] l = new double[n * n];
    for (int i = 0; i < n; i++) {
      int rowI = i * n;
      double sumSqOffDiag = 0.0;
      for (int j = 0; j < i; j++) {
        int rowJ = j * n;
        double sum = sym[rowI + j];
        for (int k = 0; k < j; k++) {
          sum -= l[rowI + k] * l[rowJ + k];
        }
        double lij = sum / l[rowJ + j];
        if (!Double.isFinite(lij)) {
          return null;
        }
        l[rowI + j] = lij;
        sumSqOffDiag += lij * lij;
      }
      double diag = sym[rowI + i];
      double pivot = diag - sumSqOffDiag;
      // Checking pivot relative to this row's diagonal preserves scale invariance across
      // heterogeneous units (e.g. tight meter XY variances with large heading variances).
      if (!Double.isFinite(pivot)
          || pivot <= MIN_RELATIVE_PIVOT * diag
          || pivot < MIN_DIAGONAL_VARIANCE) {
        return null;
      }
      l[rowI + i] = Math.sqrt(pivot);
    }
    return l;
  }

  private static boolean isFinite(Translation2d translation) {
    return Double.isFinite(translation.getX()) && Double.isFinite(translation.getY());
  }

  private static boolean isFinite(Pose2d pose) {
    Rotation2d rot = pose.getRotation();
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(rot.getCos())
        && Double.isFinite(rot.getSin())
        && Double.isFinite(rot.getRadians());
  }

  private static boolean isFinite(Pose3d pose) {
    if (!Double.isFinite(pose.getX())
        || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getZ())) {
      return false;
    }
    Quaternion q = pose.getRotation().getQuaternion();
    double w = q.getW();
    double x = q.getX();
    double y = q.getY();
    double z = q.getZ();
    if (!Double.isFinite(w) || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
      return false;
    }
    double normSq = w * w + x * x + y * y + z * z;
    return Double.isFinite(normSq) && normSq > 0.0;
  }

  private static double requirePositiveFinite(double value, String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and positive");
    }
    return value;
  }
}
