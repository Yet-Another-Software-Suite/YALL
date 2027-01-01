package yall;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import yall.filter.VisionPoseFilter;
import yall.results.VisionPoseEstimate;

class VisionPoseFilterFieldCenterAndDuplicateTagsTest {

  private static final double NOW = 100.0;
  private static final double LENGTH = 16.541;
  private static final double WIDTH = 8.069;

  private static Field nativeFieldCenterField() {
    return new Field(
        "2027-centered-test",
        "2027",
        "Rebuilt",
        null,
        LENGTH,
        WIDTH,
        "frc",
        List.of(
            new FieldTag(1, new Pose3d(-6.0, -3.0, 1.0, Rotation3d.ZERO)),
            new FieldTag(2, new Pose3d(6.0, 3.0, 1.0, Rotation3d.ZERO))));
  }

  private static VisionPoseEstimate estimate(Pose3d pose, List<Integer> tagIds) {
    return VisionPoseEstimate.unfiltered("test", pose, NOW - 0.02, tagIds, 2.0, 0.05, false);
  }

  @Test
  void fieldCenterAcceptsAllFourQuadrantsAndRejectsOutOfBounds() {
    Field centered = nativeFieldCenterField();
    var filter = new VisionPoseFilter(); // default 0.5 m margin
    double halfL = LENGTH / 2.0;
    double halfW = WIDTH / 2.0;

    // All 4 quadrants well inside [-L/2, +L/2] x [-W/2, +W/2]
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(3.0, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-3.0, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-3.0, -2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(3.0, -2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));

    // Inside default 0.5 m margin on negative and positive edges
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-halfL - 0.4, -halfW - 0.4, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(halfL + 0.4, halfW + 0.4, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));

    // checkWithoutTags shares the same FIELD_CENTER bounds
    assertEquals(
        Optional.empty(),
        filter.checkWithoutTags(
            estimate(new Pose3d(-4.0, -2.5, 0.0, Rotation3d.ZERO), List.of()), centered, NOW));

    // Out-of-bounds beyond all 4 edges (including +X poses that were valid under [0, L])
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(halfL + 0.6, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(-halfL - 0.6, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(0.0, halfW + 0.6, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(0.0, -halfW - 0.6, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
  }

  @Test
  void fieldCenterShiftedToBlueOrRedWallEnforcesZeroToDimensionsBounds() {
    var filter = new VisionPoseFilter().withFieldBounds(Meters.of(0.0));

    // WPILib 2027.1-1.0-beta BLUE_ALLIANCE_WALL_RIGHT_SIDE origin on a native FIELD_CENTER layout
    Field blueShifted = nativeFieldCenterField();
    blueShifted.setOrigin(
        new Pose3d(LENGTH / 2.0, WIDTH / 2.0, 0.0, new Rotation3d(0.0, 0.0, Math.PI)));

    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(0.0, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(LENGTH, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(LENGTH, WIDTH, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(-0.1, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(LENGTH + 0.1, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));

    // WPILib 2027.1-1.0-beta RED_ALLIANCE_WALL_RIGHT_SIDE origin on a native FIELD_CENTER layout
    Field redShifted = nativeFieldCenterField();
    redShifted.setOrigin(new Pose3d(-LENGTH / 2.0, -WIDTH / 2.0, 0.0, Rotation3d.ZERO));

    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(12.0, 6.0, 0.0, Rotation3d.ZERO), List.of(1)),
            redShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(-0.1, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            redShifted,
            NOW,
            Double.NaN));
  }

  @Test
  void blueWallBackwardsCompatibilityAndCustomCenterOriginWork() {
    Field blueField = Field.loadField(Fields.DEFAULT_FIELD);
    var filter = new VisionPoseFilter(); // default 0.5 m margin
    double len = blueField.getFieldLength();
    double wid = blueField.getFieldWidth();

    // Default BLUE_WALL: [0, L] x [0, W]
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(0.2, 0.2, 0.0, Rotation3d.ZERO), List.of(1)),
            blueField,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(len - 0.2, wid - 0.2, 0.0, Rotation3d.ZERO), List.of(1)),
            blueField,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(-0.6, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            blueField,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(len + 0.6, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            blueField,
            NOW,
            Double.NaN));

    // RED_ALLIANCE_WALL_RIGHT_SIDE keeps [0, L] x [0, W]
    Field redWallField = Field.loadField(Fields.DEFAULT_FIELD);
    redWallField.setOrigin(Field.OriginPosition.RED_ALLIANCE_WALL_RIGHT_SIDE);
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(len - 1.0, wid - 1.0, 0.0, Rotation3d.ZERO), List.of(1)),
            redWallField,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(-0.6, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            redWallField,
            NOW,
            Double.NaN));

    // Legacy BLUE_WALL layout shifted to center via setOrigin(Pose3d(L/2, W/2, 0, 0))
    Field shiftedCenter = Field.loadField(Fields.DEFAULT_FIELD);
    shiftedCenter.setOrigin(new Pose3d(len / 2.0, wid / 2.0, 0.0, Rotation3d.ZERO));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-3.0, -2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            shiftedCenter,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(len / 2.0 + 0.6, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            shiftedCenter,
            NOW,
            Double.NaN));
  }

  @Test
  void rejectsDuplicateTagIdsInASingleFrame() {
    Field field = Field.loadField(Fields.DEFAULT_FIELD);
    var filter = new VisionPoseFilter();
    var pose = new Pose3d(5.0, 4.0, 0.0, Rotation3d.ZERO);

    assertEquals(
        Optional.of("duplicate tag IDs"),
        filter.check(estimate(pose, List.of(7, 7)), field, NOW, Double.NaN));
    assertEquals(
        Optional.of("duplicate tag IDs"),
        filter.check(estimate(pose, List.of(1, 2, 1)), field, NOW, Double.NaN));
    assertEquals(
        Optional.of("duplicate tag IDs"),
        filter.check(estimate(pose, List.of(4, 9, 12, 9)), field, NOW, Double.NaN));

    // Still rejected even when acceptAll() disables optional filters
    assertEquals(
        Optional.of("duplicate tag IDs"),
        VisionPoseFilter.acceptAll().check(estimate(pose, List.of(3, 3)), field, NOW, Double.NaN));

    // Distinct single-tag and multi-tag frames pass
    assertEquals(
        Optional.empty(), filter.check(estimate(pose, List.of(7)), field, NOW, Double.NaN));
    assertEquals(
        Optional.empty(), filter.check(estimate(pose, List.of(1, 2, 3)), field, NOW, Double.NaN));
  }

  @Test
  void fieldCenterExactBoundariesAllFourCornersMarginsAndCheckWithoutTags() {
    Field centered = nativeFieldCenterField();
    double margin = 0.5;
    double halfL = LENGTH / 2.0;
    double halfW = WIDTH / 2.0;
    double maxX = halfL + margin;
    double maxY = halfW + margin;
    double eps = 1e-6;
    var filter = new VisionPoseFilter(); // default 0.5 m margin

    // All 4 corners on exact expanded boundary [-L/2 - m, +L/2 + m] x [-W/2 - m, +W/2 + m]
    double[][] exactCorners = {
      {maxX, maxY},
      {-maxX, maxY},
      {-maxX, -maxY},
      {maxX, -maxY}
    };
    for (double[] c : exactCorners) {
      var p = new Pose3d(c[0], c[1], 0.0, Rotation3d.ZERO);
      assertEquals(Optional.empty(), filter.check(estimate(p, List.of(1)), centered, NOW, Double.NaN));
      assertEquals(Optional.empty(), filter.checkWithoutTags(estimate(p, List.of()), centered, NOW));
    }

    // Just outside each of the 4 edges (both check and checkWithoutTags must reject)
    double[][] outsideEdges = {
      {maxX + eps, 0.0},
      {-maxX - eps, 0.0},
      {0.0, maxY + eps},
      {0.0, -maxY - eps}
    };
    for (double[] pt : outsideEdges) {
      var p = new Pose3d(pt[0], pt[1], 0.0, Rotation3d.ZERO);
      assertEquals(
          Optional.of("off the field"),
          filter.check(estimate(p, List.of(1)), centered, NOW, Double.NaN));
      assertEquals(
          Optional.of("off the field"),
          filter.checkWithoutTags(estimate(p, List.of()), centered, NOW));
    }

    // Custom margin (1.25 m) expands symmetrically on all 4 sides
    var wideFilter = new VisionPoseFilter().withFieldBounds(Meters.of(1.25));
    assertEquals(
        Optional.empty(),
        wideFilter.check(
            estimate(new Pose3d(-halfL - 1.25, halfW + 1.25, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        wideFilter.check(
            estimate(new Pose3d(-halfL - 1.26, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            centered,
            NOW,
            Double.NaN));
  }

  @Test
  void shiftedOriginsEnforceAllFourEdgesMarginsAndRotatedOrigins() {
    var filter = new VisionPoseFilter(); // default 0.5 m margin

    // Native FIELD_CENTER shifted to BLUE_WALL (L/2, W/2, yaw=pi) with 0.5 m margin
    Field blueShifted = nativeFieldCenterField();
    blueShifted.setOrigin(
        new Pose3d(LENGTH / 2.0, WIDTH / 2.0, 0.0, new Rotation3d(0.0, 0.0, Math.PI)));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-0.5, -0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(0.0, WIDTH + 0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(LENGTH + 0.5, WIDTH + 0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(2.0, -0.51, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(2.0, WIDTH + 0.51, 0.0, Rotation3d.ZERO), List.of(1)),
            blueShifted,
            NOW,
            Double.NaN));

    // Native FIELD_CENTER shifted to RED_WALL (-L/2, -W/2, yaw=0) with 0.5 m margin
    Field redShifted = nativeFieldCenterField();
    redShifted.setOrigin(new Pose3d(-LENGTH / 2.0, -WIDTH / 2.0, 0.0, Rotation3d.ZERO));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-0.5, WIDTH + 0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            redShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(LENGTH + 0.5, -0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            redShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(LENGTH + 0.51, 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            redShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(2.0, -0.51, 0.0, Rotation3d.ZERO), List.of(1)),
            redShifted,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(2.0, WIDTH + 0.51, 0.0, Rotation3d.ZERO), List.of(1)),
            redShifted,
            NOW,
            Double.NaN));

    // 90-degree rotated origin on FIELD_CENTER: user +X -> native +Y (width), user +Y -> native -X
    Field rot90 = nativeFieldCenterField();
    rot90.setOrigin(new Pose3d(0.0, 0.0, 0.0, new Rotation3d(0.0, 0.0, Math.PI / 2.0)));
    var tight = new VisionPoseFilter().withFieldBounds(Meters.of(0.0));
    // User (W/2, -L/2) maps to native (L/2, W/2) -> inside; user (L/2, 0) maps to native (0, L/2) -> outside Y
    assertEquals(
        Optional.empty(),
        tight.check(
            estimate(new Pose3d(WIDTH / 2.0, -LENGTH / 2.0, 0.0, Rotation3d.ZERO), List.of(1)),
            rot90,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        tight.check(
            estimate(new Pose3d(LENGTH / 2.0, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            rot90,
            NOW,
            Double.NaN));
  }

  @Test
  void smallBlueWallFieldAndMutableTagsClassifyProperly() {
    // Regression test: posThresholdX/Y must scale with length/width (not hardcoded +0.5 m)
    Field smallBlue =
        new Field(
            "small-blue-wall",
            "2027",
            "Bench",
            null,
            1.0,
            1.0,
            "frc",
            List.of(
                new FieldTag(1, new Pose3d(0.2, 0.2, 0.5, Rotation3d.ZERO)),
                new FieldTag(2, new Pose3d(0.8, 0.8, 0.5, Rotation3d.ZERO))));
    // Simulate JSON-deserialized Field with a mutable ArrayList in field.tags
    smallBlue.tags = new ArrayList<>(smallBlue.tags);
    var tight = new VisionPoseFilter().withFieldBounds(Meters.of(0.0));

    assertEquals(
        Optional.empty(),
        tight.check(
            estimate(new Pose3d(0.95, 0.95, 0.0, Rotation3d.ZERO), List.of(1)),
            smallBlue,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        tight.check(
            estimate(new Pose3d(-0.05, 0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            smallBlue,
            NOW,
            Double.NaN));

    // With a negative custom origin (-0.3, 0, 0), the tag heuristic alone MUST detect BLUE_WALL
    // (0.8 > L/2 + 0.1*L = 0.6) rather than falling through to the origin < -0.25*L fallback.
    // Under the old hardcoded L/2 + 0.5 = 1.0 threshold, this misclassified as FIELD_CENTER
    // and rejected nativeX = -0.3 + 1.2 = 0.9 (which is inside [0, 1.0]).
    smallBlue.setOrigin(new Pose3d(-0.3, 0.0, 0.0, Rotation3d.ZERO));
    assertEquals(
        Optional.empty(),
        tight.check(
            estimate(new Pose3d(1.2, 0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            smallBlue,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        tight.check(
            estimate(new Pose3d(0.2, 0.5, 0.0, Rotation3d.ZERO), List.of(1)),
            smallBlue,
            NOW,
            Double.NaN));
  }

  @Test
  void nullFieldNullOriginTaglessNonFiniteDimensionsAndZBoundsEdgeCases() {
    var filter = new VisionPoseFilter(); // 0.5 m field bounds, 0.5 m maxHeightError

    // Null field skips field bounds without NPE, still enforces Z bounds
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-50.0, -50.0, 0.0, Rotation3d.ZERO), List.of(1)),
            null,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the floor"),
        filter.check(
            estimate(new Pose3d(-50.0, -50.0, 0.6, Rotation3d.ZERO), List.of(1)),
            null,
            NOW,
            Double.NaN));

    // Null origin on FIELD_CENTER does not NPE and enforces FIELD_CENTER + Z bounds
    Field nullOriginCentered = nativeFieldCenterField();
    nullOriginCentered.setOrigin((Pose3d) null);
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-3.0, -2.0, 0.4, Rotation3d.ZERO), List.of(1)),
            nullOriginCentered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(-3.0, -2.0, -0.4, Rotation3d.ZERO), List.of(1)),
            nullOriginCentered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(LENGTH / 2.0 + 0.6, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            nullOriginCentered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the floor"),
        filter.check(
            estimate(new Pose3d(-3.0, -2.0, 0.6, Rotation3d.ZERO), List.of(1)),
            nullOriginCentered,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the floor"),
        filter.check(
            estimate(new Pose3d(-3.0, -2.0, -0.6, Rotation3d.ZERO), List.of(1)),
            nullOriginCentered,
            NOW,
            Double.NaN));

    // Null origin on BLUE_WALL does not NPE and keeps [0, L] x [0, W] bounds
    Field nullOriginBlue = Field.loadField(Fields.DEFAULT_FIELD);
    nullOriginBlue.setOrigin((Pose3d) null);
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(5.0, 4.0, -0.3, Rotation3d.ZERO), List.of(1)),
            nullOriginBlue,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(-0.6, 4.0, 0.0, Rotation3d.ZERO), List.of(1)),
            nullOriginBlue,
            NOW,
            Double.NaN));

    // Default-constructed Field (tags == null, length == 0, width == 0) does not NPE
    Field emptyField = new Field();
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(new Pose3d(0.2, -0.2, 0.0, Rotation3d.ZERO), List.of(1)),
            emptyField,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(0.8, 0.0, 0.0, Rotation3d.ZERO), List.of(1)),
            emptyField,
            NOW,
            Double.NaN));

    // Non-finite or negative field dimensions fail closed as "off the field"
    Field infField =
        new Field(
            "inf-field",
            "2027",
            "Test",
            null,
            Double.POSITIVE_INFINITY,
            WIDTH,
            "frc",
            List.of());
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(1.0, 1.0, 0.0, Rotation3d.ZERO), List.of(1)),
            infField,
            NOW,
            Double.NaN));

    Field nanField =
        new Field("nan-field", "2027", "Test", null, Double.NaN, WIDTH, "frc", List.of());
    assertEquals(
        Optional.of("off the field"),
        filter.check(
            estimate(new Pose3d(1.0, 1.0, 0.0, Rotation3d.ZERO), List.of(1)),
            nanField,
            NOW,
            Double.NaN));
  }

  @Test
  void duplicateTagCheckPreservesCallerCollectionAllowsMultiCameraOverlapAndHandlesLargeIds() {
    Field field = Field.loadField(Fields.DEFAULT_FIELD);
    var filter = new VisionPoseFilter();
    var pose = new Pose3d(5.0, 4.0, 0.0, Rotation3d.ZERO);

    // Caller's mutable list is never mutated by estimate creation or filter.check
    var callerDistinct = new ArrayList<>(List.of(9, 3, 7, 1));
    assertEquals(
        Optional.empty(), filter.check(estimate(pose, callerDistinct), field, NOW, Double.NaN));
    assertEquals(List.of(9, 3, 7, 1), callerDistinct);

    var callerDuplicate = new ArrayList<>(List.of(9, 3, 9, 1));
    assertEquals(
        Optional.of("duplicate tag IDs"),
        filter.check(estimate(pose, callerDuplicate), field, NOW, Double.NaN));
    assertEquals(List.of(9, 3, 9, 1), callerDuplicate);

    // Multi-camera frames seeing identical/overlapping distinct tags at the same timestamp pass
    var camFront =
        VisionPoseEstimate.unfiltered(
            "camFront", pose, NOW - 0.02, List.of(1, 2), 2.0, 0.0, false);
    var camBackSame =
        VisionPoseEstimate.unfiltered(
            "camBack", pose, NOW - 0.02, List.of(1, 2), 2.0, 0.0, false);
    var camSideOverlap =
        VisionPoseEstimate.unfiltered(
            "camSide", pose, NOW - 0.02, List.of(2, 3), 2.0, 0.0, false);
    assertEquals(Optional.empty(), filter.check(camFront, field, NOW, Double.NaN));
    assertEquals(Optional.empty(), filter.check(camBackSame, field, NOW, Double.NaN));
    assertEquals(Optional.empty(), filter.check(camSideOverlap, field, NOW, Double.NaN));

    // Tag IDs outside Java's [-128, 127] Integer cache compare by value, not identity
    assertEquals(
        Optional.of("duplicate tag IDs"),
        filter.check(
            estimate(pose, List.of(Integer.valueOf(200), Integer.valueOf(200))),
            field,
            NOW,
            Double.NaN));
    assertEquals(
        Optional.empty(),
        filter.check(
            estimate(pose, List.of(Integer.valueOf(200), Integer.valueOf(201))),
            field,
            NOW,
            Double.NaN));

    // Duplicate tag IDs cannot spoof minTagCount(2) or preEnableAlignment minTagCount(2)
    var twoTagFilter = new VisionPoseFilter().withMinTagCount(2);
    assertEquals(
        Optional.of("duplicate tag IDs"),
        twoTagFilter.check(estimate(pose, List.of(7, 7)), field, NOW, Double.NaN));

    var preEnableFilter =
        new VisionPoseFilter().withPreEnableAlignment(() -> false, 2, Degrees.of(2.0));
    assertEquals(
        Optional.of("duplicate tag IDs"),
        preEnableFilter.check(estimate(pose, List.of(7, 7)), field, NOW, Double.NaN));
  }
}
