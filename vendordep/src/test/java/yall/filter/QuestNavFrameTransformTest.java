package yall.filter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yall.filter.QuestNavFrameTransform.CenterAxes;
import yall.filter.QuestNavFrameTransform.GateStatus;
import yall.filter.QuestNavFrameTransform.PoseSample;

class QuestNavFrameTransformTest {

  private static final double EPS = 1e-9;
  private static final double LENGTH = 16.54048;
  private static final double WIDTH = 8.06958;

  private final QuestNavFrameTransform transform = new QuestNavFrameTransform();

  private static Pose2d pose(double x, double y, double degrees) {
    return new Pose2d(new Translation2d(x, y), new Rotation2d(Math.toRadians(degrees)));
  }

  private static void assertPose(Pose2d expected, Pose2d actual) {
    assertEquals(expected.getX(), actual.getX(), EPS);
    assertEquals(expected.getY(), actual.getY(), EPS);
    // Compared by cosine and sine so that +180 and -180 degrees match.
    assertEquals(expected.getRotation().getCos(), actual.getRotation().getCos(), EPS);
    assertEquals(expected.getRotation().getSin(), actual.getRotation().getSin(), EPS);
  }

  private static void assertPose(Pose3d expected, Pose3d actual) {
    assertEquals(0.0, expected.getTranslation().getDistance(actual.getTranslation()), EPS);
    // Applying both rotations to each axis compares them without Euler or quaternion sign issues.
    for (var axis :
        new Translation3d[] {
          new Translation3d(1, 0, 0), new Translation3d(0, 1, 0), new Translation3d(0, 0, 1)
        }) {
      assertEquals(
          0.0,
          axis.rotateBy(expected.getRotation())
              .getDistance(axis.rotateBy(actual.getRotation())),
          EPS);
    }
  }

  private static void assertVelocity(double vx, double vy, double omega, ChassisVelocities actual) {
    assertEquals(vx, actual.vx, EPS);
    assertEquals(vy, actual.vy, EPS);
    assertEquals(omega, actual.omega, EPS);
  }

  @Test
  void defaultsAndValidation() {
    assertEquals(LENGTH, transform.fieldLengthMeters());
    assertEquals(WIDTH, transform.fieldWidthMeters());
    assertEquals(CenterAxes.X_TOWARD_BLUE_WALL, transform.centerAxes());
    for (double bad : new double[] {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new QuestNavFrameTransform(bad, WIDTH, CenterAxes.X_TOWARD_RED_WALL));
      assertThrows(
          IllegalArgumentException.class,
          () -> new QuestNavFrameTransform(LENGTH, bad, CenterAxes.X_TOWARD_RED_WALL));
    }
    assertThrows(NullPointerException.class, () -> new QuestNavFrameTransform(1, 1, null));
  }

  @Test
  void convertsBlueCornerToBlueFacingCenter() {
    assertPose(pose(LENGTH / 2, WIDTH / 2, 180), transform.toFieldCenter(pose(0, 0, 0)));
    assertPose(pose(0, 0, -150), transform.toFieldCenter(pose(LENGTH / 2, WIDTH / 2, 30)));
    assertPose(pose(0, 0, 0), transform.toBlueCorner(pose(LENGTH / 2, WIDTH / 2, 180)));
  }

  @Test
  void convertsToRedFacingCenterOnACustomField() {
    var custom = new QuestNavFrameTransform(10, 6, CenterAxes.X_TOWARD_RED_WALL);
    assertPose(pose(-4, -1, 30), custom.toFieldCenter(pose(1, 2, 30)));
    assertPose(pose(1, 2, 30), custom.toBlueCorner(pose(-4, -1, 30)));
    assertVelocity(1, 2, 3, custom.toFieldCenterVelocity(new ChassisVelocities(1, 2, 3)));
  }

  @ParameterizedTest
  @EnumSource(CenterAxes.class)
  void posesRoundTrip(CenterAxes axes) {
    var t = new QuestNavFrameTransform(LENGTH, WIDTH, axes);
    var flat = pose(3.2, 6.7, -123);
    var tilted = new Pose3d(new Translation3d(3.2, 6.7, 0.4), new Rotation3d(0.1, -0.2, 2.5));
    assertPose(flat, t.toBlueCorner(t.toFieldCenter(flat)));
    assertPose(tilted, t.toBlueCorner(t.toFieldCenter(tilted)));
  }

  @Test
  void converts3dPoseKeepingHeightRollAndPitch() {
    var blue = new Pose3d(new Translation3d(1, 2, 0.5), new Rotation3d(0.1, 0.2, 0.3));
    var expected =
        new Pose3d(
            new Translation3d(LENGTH / 2 - 1, WIDTH / 2 - 2, 0.5),
            new Rotation3d(0.1, 0.2, 0.3 + Math.PI));
    assertPose(expected, transform.toFieldCenter(blue));
  }

  @Test
  void convertsVelocitiesWithoutTheOriginOffset() {
    var blue = new ChassisVelocities(1.5, -2.0, 0.7);
    assertVelocity(-1.5, 2.0, 0.7, transform.toFieldCenterVelocity(blue));
    assertVelocity(
        1.5, -2.0, 0.7, transform.toBlueCornerVelocity(transform.toFieldCenterVelocity(blue)));

    var vector = transform.toFieldCenterVelocity(new Translation2d(1.5, -2.0));
    assertEquals(-1.5, vector.getX(), EPS);
    assertEquals(2.0, vector.getY(), EPS);
    var back = transform.toBlueCornerVelocity(vector);
    assertEquals(1.5, back.getX(), EPS);
    assertEquals(-2.0, back.getY(), EPS);
  }

  @Test
  void allianceFlipIsARotationalSymmetry() {
    var blue = pose(2, 1, 30);
    var red = transform.flipAllianceBlueCorner(blue);
    assertPose(pose(LENGTH - 2, WIDTH - 1, -150), red);
    assertPose(blue, transform.flipAllianceBlueCorner(red));
    // Flipping gives the same result whichever frame it is done in.
    assertPose(
        transform.toFieldCenter(red),
        transform.flipAllianceCenter(transform.toFieldCenter(blue)));
    assertVelocity(
        -1, -2, 3, transform.flipAllianceVelocity(new ChassisVelocities(1, 2, 3)));
  }

  @Test
  void allianceFlipIn3d() {
    var blue = new Pose3d(new Translation3d(2, 1, 0.3), new Rotation3d(0.1, 0.2, 0.3));
    var red = transform.flipAllianceBlueCorner(blue);
    assertPose(
        new Pose3d(
            new Translation3d(LENGTH - 2, WIDTH - 1, 0.3),
            new Rotation3d(0.1, 0.2, 0.3 + Math.PI)),
        red);
    assertPose(blue, transform.flipAllianceBlueCorner(red));
    assertPose(
        transform.toFieldCenter(red),
        transform.flipAllianceCenter(transform.toFieldCenter(blue)));
  }

  @Test
  void innovationIsMeasuredMinusPredicted() {
    var result =
        transform.velocityInnovation(
            new PoseSample(pose(1, 1, 0), 10.0, 4),
            new PoseSample(pose(1.2, 0.9, 9), 10.1, 4),
            new ChassisVelocities(1.5, -1.0, 1.0));
    assertTrue(result.accepted());
    assertVelocity(0.5, 0.0, Math.toRadians(90) - 1.0, result.innovation());
  }

  @Test
  void innovationWrapsHeading() {
    var result =
        transform.velocityInnovation(
            new PoseSample(pose(0, 0, 179), 1.0, 0),
            new PoseSample(pose(0, 0, -179), 1.1, 0),
            new ChassisVelocities(0, 0, 0));
    assertTrue(result.accepted());
    assertVelocity(0, 0, Math.toRadians(20), result.innovation());
  }

  @Test
  void resetEpochChangeSuppressesThePoseJumpOnce() {
    var zero = new ChassisVelocities(0, 0, 0);
    var before = new PoseSample(pose(1, 1, 0), 1.00, 0);
    var jumped = new PoseSample(pose(8, 4, 90), 1.01, 1);
    var after = new PoseSample(pose(8.01, 4, 90), 1.02, 1);

    var suppressed = transform.velocityInnovation(before, jumped, zero);
    assertFalse(suppressed.accepted());
    assertEquals(GateStatus.RESET_EPOCH_CHANGED, suppressed.status());
    assertVelocity(0, 0, 0, suppressed.innovation());

    var next = transform.velocityInnovation(jumped, after, zero);
    assertTrue(next.accepted());
    assertVelocity(1.0, 0, 0, next.innovation());
  }

  @Test
  void suppressesBadTimeStepsAndNonFiniteValues() {
    var zero = new ChassisVelocities(0, 0, 0);
    var start = new PoseSample(pose(1, 1, 0), 5.0, 0);
    for (double time : new double[] {5.0, 4.9, 5.00001, 6.0}) {
      assertEquals(
          GateStatus.INVALID_TIME_STEP,
          transform
              .velocityInnovation(start, new PoseSample(pose(1, 1, 0), time, 0), zero)
              .status());
    }
    assertEquals(
        GateStatus.NON_FINITE,
        transform
            .velocityInnovation(start, new PoseSample(pose(1, 1, 0), Double.NaN, 0), zero)
            .status());
    assertEquals(
        GateStatus.NON_FINITE,
        transform
            .velocityInnovation(start, new PoseSample(pose(Double.NaN, 1, 0), 5.02, 0), zero)
            .status());
    assertEquals(
        GateStatus.NON_FINITE,
        transform
            .velocityInnovation(
                start,
                new PoseSample(pose(1, 1, 0), 5.02, 0),
                new ChassisVelocities(Double.POSITIVE_INFINITY, 0, 0))
            .status());
  }
}
