package yall.filter;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import yall.results.VisionPoseEstimate;

/**
 * Immutable utility for AprilTag ambiguity filtering, tag-distance gating, and distance-scaled
 * standard deviation computation.
 *
 * <p>Mirrors {@link VisionPoseFilter}'s tag-ambiguity and standard-deviation conventions while
 * returning a new filter instance from every {@code withX} method:
 *
 * <pre>{@code
 * AprilTagAmbiguityFilter filter =
 *     AprilTagAmbiguityFilter.defaults()
 *         .withMaxAmbiguity(0.15)
 *         .withMaxTagDistance(Meters.of(3.5), Meters.of(7.5));
 * }</pre>
 *
 * <p>Default settings match {@link VisionPoseFilter}:
 *
 * <ul>
 *   <li>Maximum single-tag ambiguity: {@code 0.2} (multi-tag estimates bypass ambiguity gating;
 *       {@link Double#NaN} ambiguity on single-tag estimates is accepted unless {@link
 *       #withRejectUnknownAmbiguity(boolean)} is enabled).
 *   <li>Maximum average tag distance: {@code 4 m} for single-tag, {@code 8 m} for multi-tag.
 *   <li>Standard deviations: {@code base * (1 + distance² / distanceDivisor)} with single-tag base
 *       {@code [4, 4, 8]}, multi-tag base {@code [0.5, 0.5, 1]}, distance divisor {@code 30}, and
 *       heading-assisted theta standard deviation {@code 1e6} rad.
 * </ul>
 */
public final class AprilTagAmbiguityFilter {

  /** Default maximum accepted ambiguity for single-tag estimates. */
  public static final double DEFAULT_MAX_AMBIGUITY = 0.2;

  /** Default maximum average tag distance for single-tag estimates. */
  public static final Distance DEFAULT_MAX_SINGLE_TAG_DISTANCE = Meters.of(4.0);

  /** Default maximum average tag distance for multi-tag estimates. */
  public static final Distance DEFAULT_MAX_MULTI_TAG_DISTANCE = Meters.of(8.0);

  /** Default divisor applied to squared tag distance when scaling standard deviations. */
  public static final double DEFAULT_DISTANCE_DIVISOR = 30.0;

  /** Default heading standard deviation (radians) for heading-assisted estimates. */
  public static final double DEFAULT_HEADING_ASSISTED_THETA_STD_DEV_RADIANS = 1e6;

  private static final double DEFAULT_SINGLE_TAG_STD_DEV_X = 4.0;
  private static final double DEFAULT_SINGLE_TAG_STD_DEV_Y = 4.0;
  private static final double DEFAULT_SINGLE_TAG_STD_DEV_THETA = 8.0;
  private static final double DEFAULT_MULTI_TAG_STD_DEV_X = 0.5;
  private static final double DEFAULT_MULTI_TAG_STD_DEV_Y = 0.5;
  private static final double DEFAULT_MULTI_TAG_STD_DEV_THETA = 1.0;

  private static final String REASON_NON_FINITE_POSE = "non-finite pose";
  private static final String REASON_NO_TAGS = "no tags";
  private static final String REASON_AMBIGUOUS = "ambiguous";
  private static final String REASON_INVALID_TAG_DISTANCE = "invalid tag distance";
  private static final String REASON_TAGS_TOO_FAR = "tags too far";

  private static final AprilTagAmbiguityFilter DEFAULT_INSTANCE = new AprilTagAmbiguityFilter();
  private static final AprilTagAmbiguityFilter ACCEPT_ALL_INSTANCE =
      DEFAULT_INSTANCE.withMaxAmbiguity(null).withMaxTagDistance(null, null);

  private final Optional<Double> maxAmbiguity;
  private final boolean rejectUnknownAmbiguity;
  private final Optional<Distance> maxSingleTagDistance;
  private final Optional<Distance> maxMultiTagDistance;
  private final double singleTagStdDevX;
  private final double singleTagStdDevY;
  private final double singleTagStdDevTheta;
  private final double multiTagStdDevX;
  private final double multiTagStdDevY;
  private final double multiTagStdDevTheta;
  private final double distanceDivisor;
  private final double headingAssistedThetaStdDevRad;

  /** Creates a filter with the default checks and standard deviations. */
  public AprilTagAmbiguityFilter() {
    this(
        Optional.of(DEFAULT_MAX_AMBIGUITY),
        false,
        Optional.of(DEFAULT_MAX_SINGLE_TAG_DISTANCE),
        Optional.of(DEFAULT_MAX_MULTI_TAG_DISTANCE),
        DEFAULT_SINGLE_TAG_STD_DEV_X,
        DEFAULT_SINGLE_TAG_STD_DEV_Y,
        DEFAULT_SINGLE_TAG_STD_DEV_THETA,
        DEFAULT_MULTI_TAG_STD_DEV_X,
        DEFAULT_MULTI_TAG_STD_DEV_Y,
        DEFAULT_MULTI_TAG_STD_DEV_THETA,
        DEFAULT_DISTANCE_DIVISOR,
        DEFAULT_HEADING_ASSISTED_THETA_STD_DEV_RADIANS);
  }

  private AprilTagAmbiguityFilter(
      Optional<Double> maxAmbiguity,
      boolean rejectUnknownAmbiguity,
      Optional<Distance> maxSingleTagDistance,
      Optional<Distance> maxMultiTagDistance,
      double singleTagStdDevX,
      double singleTagStdDevY,
      double singleTagStdDevTheta,
      double multiTagStdDevX,
      double multiTagStdDevY,
      double multiTagStdDevTheta,
      double distanceDivisor,
      double headingAssistedThetaStdDevRad) {
    this.maxAmbiguity = maxAmbiguity;
    this.rejectUnknownAmbiguity = rejectUnknownAmbiguity;
    this.maxSingleTagDistance = maxSingleTagDistance;
    this.maxMultiTagDistance = maxMultiTagDistance;
    this.singleTagStdDevX = singleTagStdDevX;
    this.singleTagStdDevY = singleTagStdDevY;
    this.singleTagStdDevTheta = singleTagStdDevTheta;
    this.multiTagStdDevX = multiTagStdDevX;
    this.multiTagStdDevY = multiTagStdDevY;
    this.multiTagStdDevTheta = multiTagStdDevTheta;
    this.distanceDivisor = distanceDivisor;
    this.headingAssistedThetaStdDevRad = headingAssistedThetaStdDevRad;
  }

  /**
   * Returns a shared immutable filter configured with the default checks and standard deviations.
   *
   * @return The default filter.
   */
  public static AprilTagAmbiguityFilter defaults() {
    return DEFAULT_INSTANCE;
  }

  /**
   * Returns a shared immutable filter that accepts every finite estimate that used at least one
   * tag, with ambiguity and tag-distance checks disabled.
   *
   * @return A filter with ambiguity and distance checks off.
   */
  public static AprilTagAmbiguityFilter acceptAll() {
    return ACCEPT_ALL_INSTANCE;
  }

  /**
   * Returns a copy of this filter with a new single-tag pose ambiguity limit. Multi-tag estimates
   * are not checked against this limit.
   *
   * @param ambiguity Largest accepted single-tag ambiguity in {@code [0, 1]}, or {@code null} to
   *     turn the check off.
   * @return A new filter with the updated ambiguity limit.
   * @throws IllegalArgumentException if {@code ambiguity} is non-null and non-finite or outside
   *     {@code [0, 1]}.
   */
  public AprilTagAmbiguityFilter withMaxAmbiguity(Double ambiguity) {
    if (ambiguity != null
        && (!Double.isFinite(ambiguity) || ambiguity < 0.0 || ambiguity > 1.0)) {
      throw new IllegalArgumentException("maxAmbiguity must be finite and in [0, 1]");
    }
    Optional<Double> normalized =
        ambiguity == null ? Optional.empty() : Optional.of(ambiguity == 0.0 ? 0.0 : ambiguity);
    return new AprilTagAmbiguityFilter(
        normalized,
        rejectUnknownAmbiguity,
        maxSingleTagDistance,
        maxMultiTagDistance,
        singleTagStdDevX,
        singleTagStdDevY,
        singleTagStdDevTheta,
        multiTagStdDevX,
        multiTagStdDevY,
        multiTagStdDevTheta,
        distanceDivisor,
        headingAssistedThetaStdDevRad);
  }

  /**
   * Returns a copy of this filter configuring whether single-tag estimates with {@link Double#NaN}
   * ambiguity are rejected when the ambiguity check is active. Multi-tag estimates are still
   * accepted regardless of ambiguity.
   *
   * @param rejectUnknownAmbiguity {@code true} to reject single-tag estimates whose ambiguity is
   *     {@link Double#NaN}; {@code false} to accept them (the default, matching {@link
   *     VisionPoseFilter}).
   * @return A new filter with the updated unknown-ambiguity behavior.
   */
  public AprilTagAmbiguityFilter withRejectUnknownAmbiguity(boolean rejectUnknownAmbiguity) {
    return new AprilTagAmbiguityFilter(
        maxAmbiguity,
        rejectUnknownAmbiguity,
        maxSingleTagDistance,
        maxMultiTagDistance,
        singleTagStdDevX,
        singleTagStdDevY,
        singleTagStdDevTheta,
        multiTagStdDevX,
        multiTagStdDevY,
        multiTagStdDevTheta,
        distanceDivisor,
        headingAssistedThetaStdDevRad);
  }

  /**
   * Returns a copy of this filter with new average tag-distance limits.
   *
   * @param maxSingleTagDistance Limit for single-tag estimates, or {@code null} to turn it off.
   * @param maxMultiTagDistance Limit for multi-tag estimates, or {@code null} to turn it off.
   * @return A new filter with the updated tag-distance limits.
   * @throws IllegalArgumentException if either non-null distance is non-finite or negative.
   */
  public AprilTagAmbiguityFilter withMaxTagDistance(
      Distance maxSingleTagDistance, Distance maxMultiTagDistance) {
    Optional<Distance> single = normalizeDistanceLimit("maxSingleTagDistance", maxSingleTagDistance);
    Optional<Distance> multi = normalizeDistanceLimit("maxMultiTagDistance", maxMultiTagDistance);
    return new AprilTagAmbiguityFilter(
        maxAmbiguity,
        rejectUnknownAmbiguity,
        single,
        multi,
        singleTagStdDevX,
        singleTagStdDevY,
        singleTagStdDevTheta,
        multiTagStdDevX,
        multiTagStdDevY,
        multiTagStdDevTheta,
        distanceDivisor,
        headingAssistedThetaStdDevRad);
  }

  /**
   * Returns a copy of this filter with new distance-scaled standard deviation parameters: {@code
   * base * (1 + d² / distanceDivisor)}, where {@code d} is the average tag distance in meters.
   *
   * @param singleTagBase Base standard deviations of x (m), y (m) and heading (rad) for one tag.
   * @param multiTagBase Base standard deviations for several tags.
   * @param distanceDivisor Divisor for the squared tag distance (must be finite and positive).
   * @return A new filter with the updated standard deviation model.
   * @throws NullPointerException if {@code singleTagBase} or {@code multiTagBase} is {@code null}.
   * @throws IllegalArgumentException if any matrix entry or {@code distanceDivisor} is non-finite
   *     or non-positive.
   */
  public AprilTagAmbiguityFilter withStdDevs(
      Matrix<N3, N1> singleTagBase, Matrix<N3, N1> multiTagBase, double distanceDivisor) {
    Objects.requireNonNull(singleTagBase, "singleTagBase must not be null");
    Objects.requireNonNull(multiTagBase, "multiTagBase must not be null");
    validatePositiveStdDevs("singleTagBase", singleTagBase);
    validatePositiveStdDevs("multiTagBase", multiTagBase);
    if (!Double.isFinite(distanceDivisor) || distanceDivisor <= 0.0) {
      throw new IllegalArgumentException("distanceDivisor must be finite and positive");
    }
    return new AprilTagAmbiguityFilter(
        maxAmbiguity,
        rejectUnknownAmbiguity,
        maxSingleTagDistance,
        maxMultiTagDistance,
        singleTagBase.get(0, 0),
        singleTagBase.get(1, 0),
        singleTagBase.get(2, 0),
        multiTagBase.get(0, 0),
        multiTagBase.get(1, 0),
        multiTagBase.get(2, 0),
        distanceDivisor,
        headingAssistedThetaStdDevRad);
  }

  /**
   * Returns a copy of this filter with a new heading standard deviation for heading-assisted
   * estimates (such as Limelight MegaTag2 or PhotonVision trig solves).
   *
   * @param thetaStdDev Heading standard deviation (must be finite and positive).
   * @return A new filter with the updated heading-assisted theta standard deviation.
   * @throws NullPointerException if {@code thetaStdDev} is {@code null}.
   * @throws IllegalArgumentException if {@code thetaStdDev} is non-finite or non-positive.
   */
  public AprilTagAmbiguityFilter withHeadingAssistedThetaStdDev(Angle thetaStdDev) {
    Objects.requireNonNull(thetaStdDev, "thetaStdDev must not be null");
    double thetaRad = thetaStdDev.in(Radians);
    if (!Double.isFinite(thetaRad) || thetaRad <= 0.0) {
      throw new IllegalArgumentException("thetaStdDev must be finite and positive");
    }
    return new AprilTagAmbiguityFilter(
        maxAmbiguity,
        rejectUnknownAmbiguity,
        maxSingleTagDistance,
        maxMultiTagDistance,
        singleTagStdDevX,
        singleTagStdDevY,
        singleTagStdDevTheta,
        multiTagStdDevX,
        multiTagStdDevY,
        multiTagStdDevTheta,
        distanceDivisor,
        thetaRad);
  }

  /**
   * The largest accepted single-tag ambiguity.
   *
   * @return The limit, or empty if the ambiguity check is off.
   */
  public Optional<Double> getMaxAmbiguity() {
    return maxAmbiguity;
  }

  /**
   * Whether single-tag estimates with {@link Double#NaN} ambiguity are rejected when the ambiguity
   * check is active.
   *
   * @return {@code true} if unknown single-tag ambiguity is rejected.
   */
  public boolean isRejectUnknownAmbiguity() {
    return rejectUnknownAmbiguity;
  }

  /**
   * The largest accepted average tag distance for a single-tag estimate.
   *
   * @return The limit, or empty if it is off.
   */
  public Optional<Distance> getMaxSingleTagDistance() {
    return maxSingleTagDistance;
  }

  /**
   * The largest accepted average tag distance for a multi-tag estimate.
   *
   * @return The limit, or empty if it is off.
   */
  public Optional<Distance> getMaxMultiTagDistance() {
    return maxMultiTagDistance;
  }

  /**
   * A copy of the base standard deviations {@code [x, y, theta]} for single-tag estimates.
   *
   * @return Single-tag base standard deviations.
   */
  public Matrix<N3, N1> getSingleTagStdDevs() {
    return VecBuilder.fill(singleTagStdDevX, singleTagStdDevY, singleTagStdDevTheta);
  }

  /**
   * A copy of the base standard deviations {@code [x, y, theta]} for multi-tag estimates.
   *
   * @return Multi-tag base standard deviations.
   */
  public Matrix<N3, N1> getMultiTagStdDevs() {
    return VecBuilder.fill(multiTagStdDevX, multiTagStdDevY, multiTagStdDevTheta);
  }

  /**
   * The divisor for squared tag distance in the standard deviation formula.
   *
   * @return The divisor.
   */
  public double getDistanceDivisor() {
    return distanceDivisor;
  }

  /**
   * The heading standard deviation applied to heading-assisted estimates.
   *
   * @return Heading standard deviation as an {@link Angle}.
   */
  public Angle getHeadingAssistedThetaStdDev() {
    return Radians.of(headingAssistedThetaStdDevRad);
  }

  /**
   * Checks whether an AprilTag pose estimate passes finiteness, tag-count, single-tag ambiguity,
   * and tag-distance gates.
   *
   * @param estimate Estimate to check.
   * @return Why the estimate was rejected, or empty if it passes every enabled check.
   * @throws NullPointerException if {@code estimate} is {@code null}.
   */
  public Optional<String> check(VisionPoseEstimate estimate) {
    Objects.requireNonNull(estimate, "estimate must not be null");
    if (!isFinite(estimate)) {
      return Optional.of(REASON_NON_FINITE_POSE);
    }
    int tags = estimate.tagCount();
    if (tags == 0) {
      return Optional.of(REASON_NO_TAGS);
    }
    if (maxAmbiguity.isPresent() && tags == 1) {
      double ambiguity = estimate.ambiguity();
      if (Double.isNaN(ambiguity)) {
        if (rejectUnknownAmbiguity) {
          return Optional.of(REASON_AMBIGUOUS);
        }
      } else if (!Double.isFinite(ambiguity)
          || ambiguity < 0.0
          || ambiguity > maxAmbiguity.get()) {
        return Optional.of(REASON_AMBIGUOUS);
      }
    }
    double distance = estimate.averageTagDistanceMeters();
    if (!Double.isNaN(distance) && distance < 0.0) {
      return Optional.of(REASON_INVALID_TAG_DISTANCE);
    }
    Optional<Distance> maxDistance = tags == 1 ? maxSingleTagDistance : maxMultiTagDistance;
    if (maxDistance.isPresent() && distance > maxDistance.get().in(Meters)) {
      return Optional.of(REASON_TAGS_TOO_FAR);
    }
    return Optional.empty();
  }

  /**
   * Returns whether {@link #check(VisionPoseEstimate)} accepts the estimate.
   *
   * @param estimate Estimate to test.
   * @return {@code true} if accepted, {@code false} if rejected.
   * @throws NullPointerException if {@code estimate} is {@code null}.
   */
  public boolean accepts(VisionPoseEstimate estimate) {
    return check(estimate).isEmpty();
  }

  /**
   * Computes distance-scaled standard deviations {@code [x, y, theta]} for an estimate without
   * mutating the filter. Non-finite or non-positive tag distances fall back to a scale factor of
   * {@code 1.0} so {@link Double#NaN} or infinity never propagates into the pose estimator.
   *
   * @param estimate Estimate to weigh.
   * @return Finite, positive standard deviations {@code [x, y, theta]}.
   * @throws NullPointerException if {@code estimate} is {@code null}.
   */
  public Matrix<N3, N1> computeStdDevs(VisionPoseEstimate estimate) {
    Objects.requireNonNull(estimate, "estimate must not be null");
    boolean multiTag = estimate.tagCount() > 1;
    double baseX = multiTag ? multiTagStdDevX : singleTagStdDevX;
    double baseY = multiTag ? multiTagStdDevY : singleTagStdDevY;
    double baseTheta = multiTag ? multiTagStdDevTheta : singleTagStdDevTheta;

    double distance = estimate.averageTagDistanceMeters();
    double scale =
        (Double.isFinite(distance) && distance > 0.0)
            ? 1.0 + (distance * distance) / distanceDivisor
            : 1.0;

    double theta =
        estimate.headingAssisted() ? headingAssistedThetaStdDevRad : baseTheta * scale;
    return VecBuilder.fill(baseX * scale, baseY * scale, theta);
  }

  /**
   * Returns a copy of {@code estimate} with distance-scaled standard deviations filled in.
   *
   * @param estimate Estimate to weigh.
   * @return The estimate with {@link VisionPoseEstimate#stdDevs()} populated.
   * @throws NullPointerException if {@code estimate} is {@code null}.
   */
  public VisionPoseEstimate applyStdDevs(VisionPoseEstimate estimate) {
    return estimate.withStdDevs(computeStdDevs(estimate));
  }

  /**
   * Checks {@code estimate} and, if accepted, returns it with distance-scaled standard deviations
   * applied.
   *
   * @param estimate Estimate to filter and weigh.
   * @return The weighted estimate, or empty if rejected.
   * @throws NullPointerException if {@code estimate} is {@code null}.
   */
  public Optional<VisionPoseEstimate> filter(VisionPoseEstimate estimate) {
    if (check(estimate).isPresent()) {
      return Optional.empty();
    }
    return Optional.of(applyStdDevs(estimate));
  }

  @Override
  public boolean equals(Object obj) {
    if (this == obj) {
      return true;
    }
    if (!(obj instanceof AprilTagAmbiguityFilter other)) {
      return false;
    }
    return rejectUnknownAmbiguity == other.rejectUnknownAmbiguity
        && Double.compare(singleTagStdDevX, other.singleTagStdDevX) == 0
        && Double.compare(singleTagStdDevY, other.singleTagStdDevY) == 0
        && Double.compare(singleTagStdDevTheta, other.singleTagStdDevTheta) == 0
        && Double.compare(multiTagStdDevX, other.multiTagStdDevX) == 0
        && Double.compare(multiTagStdDevY, other.multiTagStdDevY) == 0
        && Double.compare(multiTagStdDevTheta, other.multiTagStdDevTheta) == 0
        && Double.compare(distanceDivisor, other.distanceDivisor) == 0
        && Double.compare(headingAssistedThetaStdDevRad, other.headingAssistedThetaStdDevRad) == 0
        && maxAmbiguity.equals(other.maxAmbiguity)
        && maxSingleTagDistance.equals(other.maxSingleTagDistance)
        && maxMultiTagDistance.equals(other.maxMultiTagDistance);
  }

  @Override
  public int hashCode() {
    return Objects.hash(
        maxAmbiguity,
        rejectUnknownAmbiguity,
        maxSingleTagDistance,
        maxMultiTagDistance,
        singleTagStdDevX,
        singleTagStdDevY,
        singleTagStdDevTheta,
        multiTagStdDevX,
        multiTagStdDevY,
        multiTagStdDevTheta,
        distanceDivisor,
        headingAssistedThetaStdDevRad);
  }

  @Override
  public String toString() {
    return "AprilTagAmbiguityFilter["
        + "maxAmbiguity="
        + maxAmbiguity
        + ", rejectUnknownAmbiguity="
        + rejectUnknownAmbiguity
        + ", maxSingleTagDistance="
        + maxSingleTagDistance
        + ", maxMultiTagDistance="
        + maxMultiTagDistance
        + ", distanceDivisor="
        + distanceDivisor
        + ", headingAssistedThetaStdDevRad="
        + headingAssistedThetaStdDevRad
        + "]";
  }

  private static boolean isFinite(VisionPoseEstimate estimate) {
    var pose = estimate.pose();
    if (pose == null || pose.getRotation() == null) {
      return false;
    }
    return Double.isFinite(estimate.timestampSeconds())
        && Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getZ())
        && Double.isFinite(pose.getRotation().getX())
        && Double.isFinite(pose.getRotation().getY())
        && Double.isFinite(pose.getRotation().getZ());
  }

  private static Optional<Distance> normalizeDistanceLimit(String name, Distance limit) {
    if (limit == null) {
      return Optional.empty();
    }
    double meters = limit.in(Meters);
    if (!Double.isFinite(meters) || meters < 0.0) {
      throw new IllegalArgumentException(name + " must be finite and non-negative");
    }
    return Optional.of(Meters.of(meters == 0.0 ? 0.0 : meters));
  }

  private static void validatePositiveStdDevs(String name, Matrix<N3, N1> stdDevs) {
    for (int i = 0; i < 3; i++) {
      double value = stdDevs.get(i, 0);
      if (!Double.isFinite(value) || value <= 0.0) {
        throw new IllegalArgumentException(name + " entries must be finite and positive");
      }
    }
  }
}
