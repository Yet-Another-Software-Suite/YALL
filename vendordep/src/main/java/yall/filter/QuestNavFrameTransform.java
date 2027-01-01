package yall.filter;

import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Converts field poses and field-relative velocities between the WPILib Blue-corner origin and a
 * field-center origin, and gates velocity innovations across QuestNav pose resets. Immutable.
 *
 * <p>The Blue-corner frame has its origin at the corner of the field on the Blue alliance's right,
 * +X toward the Red alliance wall, +Y left and counterclockwise-positive yaw. The center frame has
 * its origin at the middle of the field, with the axes chosen by {@link CenterAxes}. Both are
 * right-handed with +Z up, so heights, roll rates and yaw rates don't change between them.
 *
 * <p>Only field-relative values are converted. Robot-relative velocities are the same in every field
 * frame and must not be passed in.
 *
 * @param fieldLengthMeters Field size along X, in meters.
 * @param fieldWidthMeters Field size along Y, in meters.
 * @param centerAxes Which way the center frame's axes point.
 */
public record QuestNavFrameTransform(
    double fieldLengthMeters, double fieldWidthMeters, CenterAxes centerAxes) {

  /** Default field length, in meters. */
  public static final double DEFAULT_FIELD_LENGTH_METERS = 16.54048;

  /** Default field width, in meters. */
  public static final double DEFAULT_FIELD_WIDTH_METERS = 8.06958;

  /** Shortest time between samples that gives a usable velocity, in seconds. */
  private static final double MIN_DT_SECONDS = 1e-4;

  /** Longest time between samples that gives a usable velocity, in seconds. */
  private static final double MAX_DT_SECONDS = 0.25;

  /** Direction of the center frame's axes. */
  public enum CenterAxes {
    /**
     * +X toward the Blue alliance wall: the Blue-corner axes turned 180 degrees. This is the
     * default.
     */
    X_TOWARD_BLUE_WALL(-1.0),
    /** +X toward the Red alliance wall: the Blue-corner axes, only moved to the center. */
    X_TOWARD_RED_WALL(1.0);

    /** Sign applied to X and Y when converting from Blue-corner axes. */
    private final double sign;

    CenterAxes(double sign) {
      this.sign = sign;
    }
  }

  /** Why a velocity innovation was or wasn't produced. */
  public enum GateStatus {
    /** The innovation is usable. */
    ACCEPTED,
    /** A pose reset happened between the samples, so the pose jumped. */
    RESET_EPOCH_CHANGED,
    /** The samples are out of order, too close together or too far apart. */
    INVALID_TIME_STEP,
    /** A sample or the predicted velocity has a NaN or infinite value. */
    NON_FINITE
  }

  /**
   * A QuestNav robot pose, tagged with the pose reset it was captured after.
   *
   * @param pose Field pose of the robot.
   * @param timestampSeconds Capture time in seconds, on one monotonic clock.
   * @param resetEpoch A counter the caller increases on every pose reset and every QuestNav app
   *     restart. It must describe the frame's capture time, not the time the frame was read.
   */
  public record PoseSample(Pose2d pose, double timestampSeconds, long resetEpoch) {
    /** Checks that the pose isn't null. */
    public PoseSample {
      Objects.requireNonNull(pose, "pose");
    }
  }

  /**
   * The result of gating a velocity innovation.
   *
   * @param status Why the innovation was accepted or suppressed.
   * @param innovation Measured minus predicted field-relative velocity. Zero when suppressed.
   */
  public record VelocityInnovation(GateStatus status, ChassisVelocities innovation) {
    /**
     * Whether the innovation may be used.
     *
     * @return true if the status is {@link GateStatus#ACCEPTED}.
     */
    public boolean accepted() {
      return status == GateStatus.ACCEPTED;
    }

    private static VelocityInnovation suppressed(GateStatus status) {
      return new VelocityInnovation(status, new ChassisVelocities(0.0, 0.0, 0.0));
    }
  }

  /**
   * Checks the field size and axes.
   *
   * @throws IllegalArgumentException if a field dimension isn't finite and positive.
   */
  public QuestNavFrameTransform {
    if (!Double.isFinite(fieldLengthMeters)
        || fieldLengthMeters <= 0
        || !Double.isFinite(fieldWidthMeters)
        || fieldWidthMeters <= 0) {
      throw new IllegalArgumentException("Field dimensions must be finite and positive");
    }
    Objects.requireNonNull(centerAxes, "centerAxes");
  }

  /** Creates a transform for the default field size, with +X toward the Blue alliance wall. */
  public QuestNavFrameTransform() {
    this(DEFAULT_FIELD_LENGTH_METERS, DEFAULT_FIELD_WIDTH_METERS, CenterAxes.X_TOWARD_BLUE_WALL);
  }

  /**
   * Converts a Blue-corner pose to the center frame.
   *
   * @param blueCorner Pose in the Blue-corner frame.
   * @return The same pose in the center frame.
   */
  public Pose2d toFieldCenter(Pose2d blueCorner) {
    double sign = centerAxes.sign;
    return new Pose2d(
        new Translation2d(
            sign * (blueCorner.getX() - fieldLengthMeters / 2),
            sign * (blueCorner.getY() - fieldWidthMeters / 2)),
        convertHeading(blueCorner.getRotation()));
  }

  /**
   * Converts a center-frame pose to the Blue-corner frame.
   *
   * @param center Pose in the center frame.
   * @return The same pose in the Blue-corner frame.
   */
  public Pose2d toBlueCorner(Pose2d center) {
    double sign = centerAxes.sign;
    return new Pose2d(
        new Translation2d(
            sign * center.getX() + fieldLengthMeters / 2,
            sign * center.getY() + fieldWidthMeters / 2),
        convertHeading(center.getRotation()));
  }

  /**
   * Converts a Blue-corner 3D pose to the center frame. Z, roll and pitch of the robot are kept.
   *
   * @param blueCorner Pose in the Blue-corner frame.
   * @return The same pose in the center frame.
   */
  public Pose3d toFieldCenter(Pose3d blueCorner) {
    double sign = centerAxes.sign;
    return new Pose3d(
        new Translation3d(
            sign * (blueCorner.getX() - fieldLengthMeters / 2),
            sign * (blueCorner.getY() - fieldWidthMeters / 2),
            blueCorner.getZ()),
        convertRotation(blueCorner.getRotation()));
  }

  /**
   * Converts a center-frame 3D pose to the Blue-corner frame. Z, roll and pitch of the robot are
   * kept.
   *
   * @param center Pose in the center frame.
   * @return The same pose in the Blue-corner frame.
   */
  public Pose3d toBlueCorner(Pose3d center) {
    double sign = centerAxes.sign;
    return new Pose3d(
        new Translation3d(
            sign * center.getX() + fieldLengthMeters / 2,
            sign * center.getY() + fieldWidthMeters / 2,
            center.getZ()),
        convertRotation(center.getRotation()));
  }

  /**
   * Converts a field-relative velocity from Blue-corner axes to center-frame axes.
   *
   * @param blueCorner Field-relative velocity in the Blue-corner frame.
   * @return The same velocity in the center frame.
   */
  public ChassisVelocities toFieldCenterVelocity(ChassisVelocities blueCorner) {
    return convertVelocity(blueCorner);
  }

  /**
   * Converts a field-relative velocity from center-frame axes to Blue-corner axes.
   *
   * @param center Field-relative velocity in the center frame.
   * @return The same velocity in the Blue-corner frame.
   */
  public ChassisVelocities toBlueCornerVelocity(ChassisVelocities center) {
    return convertVelocity(center);
  }

  /**
   * Converts a field-relative velocity vector from Blue-corner axes to center-frame axes. The origin
   * offset doesn't apply to velocities.
   *
   * @param blueCorner Velocity vector in the Blue-corner frame, in meters per second.
   * @return The same vector in the center frame.
   */
  public Translation2d toFieldCenterVelocity(Translation2d blueCorner) {
    return convertVector(blueCorner);
  }

  /**
   * Converts a field-relative velocity vector from center-frame axes to Blue-corner axes.
   *
   * @param center Velocity vector in the center frame, in meters per second.
   * @return The same vector in the Blue-corner frame.
   */
  public Translation2d toBlueCornerVelocity(Translation2d center) {
    return convertVector(center);
  }

  /**
   * Gives the other alliance's equivalent of a Blue-corner pose: a 180 degree turn about the field
   * center. Applying it twice gives the original pose.
   *
   * @param pose Pose in the Blue-corner frame.
   * @return The rotated pose in the Blue-corner frame.
   */
  public Pose2d flipAllianceBlueCorner(Pose2d pose) {
    return new Pose2d(
        new Translation2d(fieldLengthMeters - pose.getX(), fieldWidthMeters - pose.getY()),
        halfTurn(pose.getRotation()));
  }

  /**
   * The 3D form of {@link #flipAllianceBlueCorner(Pose2d)}.
   *
   * @param pose Pose in the Blue-corner frame.
   * @return The rotated pose in the Blue-corner frame.
   */
  public Pose3d flipAllianceBlueCorner(Pose3d pose) {
    return new Pose3d(
        new Translation3d(
            fieldLengthMeters - pose.getX(), fieldWidthMeters - pose.getY(), pose.getZ()),
        halfTurn(pose.getRotation()));
  }

  /**
   * Gives the other alliance's equivalent of a center-frame pose: a 180 degree turn about the
   * origin.
   *
   * @param pose Pose in the center frame.
   * @return The rotated pose in the center frame.
   */
  public Pose2d flipAllianceCenter(Pose2d pose) {
    return new Pose2d(
        new Translation2d(-pose.getX(), -pose.getY()), halfTurn(pose.getRotation()));
  }

  /**
   * The 3D form of {@link #flipAllianceCenter(Pose2d)}.
   *
   * @param pose Pose in the center frame.
   * @return The rotated pose in the center frame.
   */
  public Pose3d flipAllianceCenter(Pose3d pose) {
    return new Pose3d(
        new Translation3d(-pose.getX(), -pose.getY(), pose.getZ()), halfTurn(pose.getRotation()));
  }

  /**
   * Gives the other alliance's equivalent of a field-relative velocity, in either frame. X and Y are
   * negated; the yaw rate is unchanged, since the symmetry is a rotation and not a mirror.
   *
   * @param velocity Field-relative velocity.
   * @return The rotated velocity.
   */
  public ChassisVelocities flipAllianceVelocity(ChassisVelocities velocity) {
    return new ChassisVelocities(-velocity.vx, -velocity.vy, velocity.omega);
  }

  /**
   * Compares the velocity between two QuestNav poses with a predicted velocity. A pose reset moves
   * the pose without the robot moving, so a pair of samples from different reset epochs is
   * suppressed instead of being read as a very fast motion. The next pair from the new epoch is
   * accepted again.
   *
   * <p>Both poses and the predicted velocity must be in the same field frame.
   *
   * @param previous The earlier sample.
   * @param current The later sample.
   * @param predicted Expected field-relative velocity, such as from odometry.
   * @return The innovation, or a zero innovation and the reason it was suppressed.
   */
  public VelocityInnovation velocityInnovation(
      PoseSample previous, PoseSample current, ChassisVelocities predicted) {
    Objects.requireNonNull(previous, "previous");
    Objects.requireNonNull(current, "current");
    Objects.requireNonNull(predicted, "predicted");
    if (previous.resetEpoch() != current.resetEpoch()) {
      return VelocityInnovation.suppressed(GateStatus.RESET_EPOCH_CHANGED);
    }
    double dt = current.timestampSeconds() - previous.timestampSeconds();
    if (!Double.isFinite(dt)) {
      return VelocityInnovation.suppressed(GateStatus.NON_FINITE);
    }
    if (dt < MIN_DT_SECONDS || dt > MAX_DT_SECONDS) {
      return VelocityInnovation.suppressed(GateStatus.INVALID_TIME_STEP);
    }
    Pose2d from = previous.pose();
    Pose2d to = current.pose();
    double vx = (to.getX() - from.getX()) / dt - predicted.vx;
    double vy = (to.getY() - from.getY()) / dt - predicted.vy;
    // minus() wraps to half a turn either way, so crossing +/-180 degrees isn't a full turn.
    double omega = to.getRotation().minus(from.getRotation()).getRadians() / dt - predicted.omega;
    if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)) {
      return VelocityInnovation.suppressed(GateStatus.NON_FINITE);
    }
    return new VelocityInnovation(GateStatus.ACCEPTED, new ChassisVelocities(vx, vy, omega));
  }

  private Rotation2d convertHeading(Rotation2d heading) {
    return centerAxes == CenterAxes.X_TOWARD_BLUE_WALL ? halfTurn(heading) : heading;
  }

  private Rotation3d convertRotation(Rotation3d rotation) {
    return centerAxes == CenterAxes.X_TOWARD_BLUE_WALL ? halfTurn(rotation) : rotation;
  }

  private ChassisVelocities convertVelocity(ChassisVelocities velocity) {
    return new ChassisVelocities(
        centerAxes.sign * velocity.vx, centerAxes.sign * velocity.vy, velocity.omega);
  }

  private Translation2d convertVector(Translation2d vector) {
    return new Translation2d(centerAxes.sign * vector.getX(), centerAxes.sign * vector.getY());
  }

  private static Rotation2d halfTurn(Rotation2d heading) {
    return heading.rotateBy(new Rotation2d(Math.PI));
  }

  /** Turns about the field's Z axis, so the robot's own roll and pitch are kept. */
  private static Rotation3d halfTurn(Rotation3d rotation) {
    return rotation.rotateBy(new Rotation3d(0.0, 0.0, Math.PI));
  }
}
