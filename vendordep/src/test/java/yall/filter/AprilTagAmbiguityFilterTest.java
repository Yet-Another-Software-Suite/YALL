package yall.filter;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;

import java.util.List;
import java.util.Optional;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import yall.results.VisionPoseEstimate;

class AprilTagAmbiguityFilterTest {

  private static final double NOW = 100.0;
  private static final Pose3d VALID_POSE = new Pose3d(5.0, 4.0, 0.0, Rotation3d.ZERO);

  private static VisionPoseEstimate estimate(
      Pose3d pose,
      double timestamp,
      List<Integer> tags,
      double distance,
      double ambiguity,
      boolean headingAssisted) {
    return VisionPoseEstimate.unfiltered(
        "test", pose, timestamp, tags, distance, ambiguity, headingAssisted);
  }

  private static VisionPoseEstimate singleTag(double distance, double ambiguity) {
    return estimate(VALID_POSE, NOW, List.of(1), distance, ambiguity, false);
  }

  private static VisionPoseEstimate multiTag(double distance, double ambiguity) {
    return estimate(VALID_POSE, NOW, List.of(1, 2), distance, ambiguity, false);
  }

  @Test
  void filterIsStrictlyImmutableAcrossAllWithersAndMatrixBoundaries() {
    var base = AprilTagAmbiguityFilter.defaults();
    var tighterAmbiguity = base.withMaxAmbiguity(0.10);
    var rejectUnknown = base.withRejectUnknownAmbiguity(true);
    var shorterDistance = base.withMaxTagDistance(Meters.of(2.5), Meters.of(6.0));
    var headingTheta = base.withHeadingAssistedThetaStdDev(Radians.of(500.0));

    assertNotSame(base, tighterAmbiguity);
    assertNotSame(base, rejectUnknown);
    assertNotSame(base, shorterDistance);
    assertNotSame(base, headingTheta);

    // Original defaults remain untouched after every wither call.
    assertEquals(Optional.of(0.2), base.getMaxAmbiguity());
    assertFalse(base.isRejectUnknownAmbiguity());
    assertEquals(Optional.of(Meters.of(4.0)), base.getMaxSingleTagDistance());
    assertEquals(Optional.of(Meters.of(8.0)), base.getMaxMultiTagDistance());
    assertEquals(1e6, base.getHeadingAssistedThetaStdDev().in(Radians), 1e-9);

    assertEquals(Optional.of(0.10), tighterAmbiguity.getMaxAmbiguity());
    assertTrue(rejectUnknown.isRejectUnknownAmbiguity());
    assertEquals(Optional.of(Meters.of(2.5)), shorterDistance.getMaxSingleTagDistance());
    assertEquals(Optional.of(Meters.of(6.0)), shorterDistance.getMaxMultiTagDistance());
    assertEquals(500.0, headingTheta.getHeadingAssistedThetaStdDev().in(Radians), 1e-9);

    // Mutating caller-supplied matrices after withStdDevs() cannot mutate the filter.
    Matrix<N3, N1> singleInput = VecBuilder.fill(3.0, 3.5, 7.0);
    Matrix<N3, N1> multiInput = VecBuilder.fill(0.4, 0.6, 1.2);
    var custom = base.withStdDevs(singleInput, multiInput, 25.0);
    singleInput.set(0, 0, 999.0);
    multiInput.set(1, 0, 999.0);

    assertEquals(3.0, custom.getSingleTagStdDevs().get(0, 0), 1e-12);
    assertEquals(0.6, custom.getMultiTagStdDevs().get(1, 0), 1e-12);

    // Mutating returned matrices cannot mutate internal filter state.
    Matrix<N3, N1> returnedSingle = custom.getSingleTagStdDevs();
    returnedSingle.set(0, 0, 1234.0);
    assertEquals(3.0, custom.getSingleTagStdDevs().get(0, 0), 1e-12);

    Matrix<N3, N1> returnedMulti = custom.getMultiTagStdDevs();
    returnedMulti.set(2, 0, 5678.0);
    assertEquals(1.2, custom.getMultiTagStdDevs().get(2, 0), 1e-12);

    // Value equality holds for equivalent immutable configurations.
    var rebuilt = new AprilTagAmbiguityFilter().withMaxAmbiguity(0.10);
    assertEquals(tighterAmbiguity, rebuilt);
    assertEquals(tighterAmbiguity.hashCode(), rebuilt.hashCode());
    assertNotEquals(base, tighterAmbiguity);
    assertTrue(base.toString().contains("AprilTagAmbiguityFilter"));
  }

  @Test
  void rejectsHighAmbiguitySingleTagEstimatesAndRespectsThreshold() {
    var filter = new AprilTagAmbiguityFilter();

    // Below and at the 0.2 boundary are accepted.
    assertEquals(Optional.empty(), filter.check(singleTag(2.0, 0.0)));
    assertEquals(Optional.empty(), filter.check(singleTag(2.0, 0.15)));
    assertEquals(Optional.empty(), filter.check(singleTag(2.0, 0.2)));
    assertTrue(filter.accepts(singleTag(2.0, 0.2)));

    // Above the 0.2 boundary is rejected.
    var ambiguous = singleTag(2.0, 0.2001);
    assertEquals(Optional.of("ambiguous"), filter.check(ambiguous));
    assertFalse(filter.accepts(ambiguous));
    assertEquals(Optional.empty(), filter.filter(ambiguous));

    var veryAmbiguous = singleTag(2.0, 0.5);
    assertEquals(Optional.of("ambiguous"), filter.check(veryAmbiguous));

    // Raising the threshold or disabling it accepts the same estimate.
    assertEquals(Optional.empty(), filter.withMaxAmbiguity(0.6).check(veryAmbiguous));
    assertEquals(Optional.empty(), filter.withMaxAmbiguity(null).check(veryAmbiguous));

    // Negative and infinite ambiguity values on single-tag estimates are rejected.
    assertEquals(Optional.of("ambiguous"), filter.check(singleTag(2.0, -0.05)));
    assertEquals(
        Optional.of("ambiguous"), filter.check(singleTag(2.0, Double.POSITIVE_INFINITY)));
    assertEquals(
        Optional.of("ambiguous"), filter.check(singleTag(2.0, Double.NEGATIVE_INFINITY)));
  }

  @Test
  void acceptsMultiTagEstimatesRegardlessOfAmbiguityAndAppliesMultiTagLimits() {
    var filter = new AprilTagAmbiguityFilter().withRejectUnknownAmbiguity(true);

    // Multi-tag bypasses single-tag ambiguity checks, even with high or NaN ambiguity.
    assertEquals(Optional.empty(), filter.check(multiTag(2.0, 0.85)));
    assertEquals(Optional.empty(), filter.check(multiTag(2.0, Double.NaN)));
    assertTrue(filter.filter(multiTag(2.0, 0.85)).isPresent());

    var threeTags = estimate(VALID_POSE, NOW, List.of(1, 2, 3), 6.0, 0.99, false);
    assertEquals(Optional.empty(), filter.check(threeTags));

    // Distance limits differ between single-tag (4 m) and multi-tag (8 m).
    assertEquals(Optional.of("tags too far"), filter.check(singleTag(5.0, 0.05)));
    assertEquals(Optional.empty(), filter.check(multiTag(5.0, 0.0)));
    assertEquals(Optional.of("tags too far"), filter.check(multiTag(8.5, 0.0)));

    // Single-tag and multi-tag distance limits toggle off independently.
    var singleOff = filter.withMaxTagDistance(null, Meters.of(8.0));
    assertEquals(Optional.empty(), singleOff.check(singleTag(5.0, 0.05)));
    assertEquals(Optional.of("tags too far"), singleOff.check(multiTag(9.0, 0.0)));

    var multiOff = filter.withMaxTagDistance(Meters.of(4.0), null);
    assertEquals(Optional.of("tags too far"), multiOff.check(singleTag(5.0, 0.05)));
    assertEquals(Optional.empty(), multiOff.check(multiTag(15.0, 0.0)));
  }

  @Test
  void rejectsZeroTagEstimatesEvenWithAcceptAll() {
    var noTags = estimate(VALID_POSE, NOW, List.of(), 2.0, 0.0, false);
    assertEquals(Optional.of("no tags"), new AprilTagAmbiguityFilter().check(noTags));
    assertEquals(Optional.of("no tags"), AprilTagAmbiguityFilter.acceptAll().check(noTags));
    assertEquals(Optional.empty(), AprilTagAmbiguityFilter.acceptAll().filter(noTags));

    // acceptAll still accepts high-ambiguity, distant single-tag estimates.
    var wild = singleTag(20.0, 0.95);
    assertEquals(Optional.empty(), AprilTagAmbiguityFilter.acceptAll().check(wild));
  }

  @Test
  void scalesStdDevsQuadraticallyWithDistanceAndMatchesVisionPoseFilter() {
    var ambiguityFilter =
        new AprilTagAmbiguityFilter()
            .withStdDevs(VecBuilder.fill(4, 4, 8), VecBuilder.fill(1, 1, 2), 30.0);
    var visionPoseFilter =
        new VisionPoseFilter()
            .withStdDevs(VecBuilder.fill(4, 4, 8), VecBuilder.fill(1, 1, 2), 30.0);

    var zeroDist = singleTag(0.0, 0.05);
    var nearSingle = singleTag(2.0, 0.05);
    var farSingle = singleTag(3.0, 0.05);
    var nearMulti = multiTag(2.0, 0.0);

    var zeroWeighted = ambiguityFilter.applyStdDevs(zeroDist);
    assertEquals(4.0, zeroWeighted.stdDevs().get(0, 0), 1e-12);
    assertEquals(4.0, zeroWeighted.stdDevs().get(1, 0), 1e-12);
    assertEquals(8.0, zeroWeighted.stdDevs().get(2, 0), 1e-12);

    var nearWeighted = ambiguityFilter.applyStdDevs(nearSingle);
    double expectedScale2m = 1.0 + 4.0 / 30.0;
    assertEquals(4.0 * expectedScale2m, nearWeighted.stdDevs().get(0, 0), 1e-12);
    assertEquals(4.0 * expectedScale2m, nearWeighted.stdDevs().get(1, 0), 1e-12);
    assertEquals(8.0 * expectedScale2m, nearWeighted.stdDevs().get(2, 0), 1e-12);

    var farWeighted = ambiguityFilter.applyStdDevs(farSingle);
    assertTrue(farWeighted.stdDevs().get(0, 0) > nearWeighted.stdDevs().get(0, 0));
    assertTrue(farWeighted.stdDevs().get(1, 0) > nearWeighted.stdDevs().get(1, 0));
    assertTrue(farWeighted.stdDevs().get(2, 0) > nearWeighted.stdDevs().get(2, 0));

    var multiWeighted = ambiguityFilter.applyStdDevs(nearMulti);
    assertEquals(1.0 * expectedScale2m, multiWeighted.stdDevs().get(0, 0), 1e-12);
    assertEquals(1.0 * expectedScale2m, multiWeighted.stdDevs().get(1, 0), 1e-12);
    assertEquals(2.0 * expectedScale2m, multiWeighted.stdDevs().get(2, 0), 1e-12);

    // Exact parity with VisionPoseFilter.applyStdDevs().
    for (var sample : List.of(zeroDist, nearSingle, farSingle, nearMulti)) {
      Matrix<N3, N1> expected = visionPoseFilter.applyStdDevs(sample).stdDevs();
      Matrix<N3, N1> actual = ambiguityFilter.computeStdDevs(sample);
      for (int row = 0; row < 3; row++) {
        assertEquals(expected.get(row, 0), actual.get(row, 0), 1e-12);
      }
    }

    // Heading-assisted estimates scale X/Y by distance but use headingAssistedThetaStdDev for theta.
    var headingAssisted = estimate(VALID_POSE, NOW, List.of(1), 2.0, 0.05, true);
    var headingFilter = ambiguityFilter.withHeadingAssistedThetaStdDev(Radians.of(123.0));
    var headingWeighted = headingFilter.applyStdDevs(headingAssisted);
    assertEquals(4.0 * expectedScale2m, headingWeighted.stdDevs().get(0, 0), 1e-12);
    assertEquals(4.0 * expectedScale2m, headingWeighted.stdDevs().get(1, 0), 1e-12);
    assertEquals(123.0, headingWeighted.stdDevs().get(2, 0), 1e-12);
  }

  @Test
  void handlesNaNAndNonFiniteInputsSafelyWithoutPropagatingNaN() {
    var filter = new AprilTagAmbiguityFilter();

    // Non-finite pose translation, rotation, or timestamp is rejected as "non-finite pose".
    var nanX =
        estimate(
            new Pose3d(new Translation3d(Double.NaN, 1.0, 0.0), Rotation3d.ZERO),
            NOW,
            List.of(1, 2),
            2.0,
            0.0,
            false);
    var infZ =
        estimate(
            new Pose3d(new Translation3d(2.0, 1.0, Double.POSITIVE_INFINITY), Rotation3d.ZERO),
            NOW,
            List.of(1, 2),
            2.0,
            0.0,
            false);
    var nanRot =
        estimate(
            new Pose3d(new Translation3d(2.0, 1.0, 0.0), new Rotation3d(0.0, Double.NaN, 0.0)),
            NOW,
            List.of(1, 2),
            2.0,
            0.0,
            false);
    var nanTimestamp = estimate(VALID_POSE, Double.NaN, List.of(1, 2), 2.0, 0.0, false);

    assertEquals(Optional.of("non-finite pose"), filter.check(nanX));
    assertEquals(Optional.of("non-finite pose"), filter.check(infZ));
    assertEquals(Optional.of("non-finite pose"), filter.check(nanRot));
    assertEquals(Optional.of("non-finite pose"), filter.check(nanTimestamp));

    // Single-tag NaN ambiguity is accepted by default (matching VisionPoseFilter) and rejected
    // when rejectUnknownAmbiguity is enabled.
    var unknownAmbiguity = singleTag(2.0, Double.NaN);
    assertEquals(Optional.empty(), filter.check(unknownAmbiguity));
    assertEquals(
        Optional.of("ambiguous"),
        filter.withRejectUnknownAmbiguity(true).check(unknownAmbiguity));
    // Turning maxAmbiguity off overrides rejectUnknownAmbiguity.
    assertEquals(
        Optional.empty(),
        filter.withRejectUnknownAmbiguity(true).withMaxAmbiguity(null).check(unknownAmbiguity));

    // NaN tag distance passes check (unknown distance) and falls back to scale = 1.0 in std-devs.
    var nanDistance = singleTag(Double.NaN, 0.05);
    assertEquals(Optional.empty(), filter.check(nanDistance));
    var nanDistanceStdDevs = filter.computeStdDevs(nanDistance);
    assertEquals(4.0, nanDistanceStdDevs.get(0, 0), 1e-12);
    assertEquals(4.0, nanDistanceStdDevs.get(1, 0), 1e-12);
    assertEquals(8.0, nanDistanceStdDevs.get(2, 0), 1e-12);

    // Infinite or negative tag distances are rejected by check() and never poison computeStdDevs().
    var infDistance = singleTag(Double.POSITIVE_INFINITY, 0.05);
    assertEquals(Optional.of("tags too far"), filter.check(infDistance));
    var infStdDevs = filter.computeStdDevs(infDistance);
    assertEquals(4.0, infStdDevs.get(0, 0), 1e-12);

    var negativeDistance = singleTag(-1.5, 0.05);
    assertEquals(Optional.of("invalid tag distance"), filter.check(negativeDistance));
    var negStdDevs = filter.computeStdDevs(negativeDistance);
    assertEquals(4.0, negStdDevs.get(0, 0), 1e-12);

    var negInfDistance = singleTag(Double.NEGATIVE_INFINITY, 0.05);
    assertEquals(Optional.of("invalid tag distance"), filter.check(negInfDistance));
  }

  @Test
  void rejectsInvalidConfigurationParametersWithClearExceptions() {
    var filter = new AprilTagAmbiguityFilter();

    assertThrows(IllegalArgumentException.class, () -> filter.withMaxAmbiguity(Double.NaN));
    assertThrows(
        IllegalArgumentException.class, () -> filter.withMaxAmbiguity(Double.POSITIVE_INFINITY));
    assertThrows(IllegalArgumentException.class, () -> filter.withMaxAmbiguity(-0.01));
    assertThrows(IllegalArgumentException.class, () -> filter.withMaxAmbiguity(1.01));

    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withMaxTagDistance(Meters.of(Double.NaN), Meters.of(8.0)));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withMaxTagDistance(Meters.of(4.0), Meters.of(-1.0)));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withMaxTagDistance(Meters.of(Double.POSITIVE_INFINITY), null));

    assertThrows(
        NullPointerException.class,
        () -> filter.withStdDevs(null, VecBuilder.fill(1, 1, 1), 30.0));
    assertThrows(
        NullPointerException.class,
        () -> filter.withStdDevs(VecBuilder.fill(1, 1, 1), null, 30.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withStdDevs(VecBuilder.fill(Double.NaN, 1, 1), VecBuilder.fill(1, 1, 1), 30));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withStdDevs(VecBuilder.fill(1, 1, 1), VecBuilder.fill(0, 1, 1), 30));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withStdDevs(VecBuilder.fill(1, 1, 1), VecBuilder.fill(1, 1, 1), Double.NaN));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withStdDevs(VecBuilder.fill(1, 1, 1), VecBuilder.fill(1, 1, 1), 0.0));

    assertThrows(
        NullPointerException.class, () -> filter.withHeadingAssistedThetaStdDev(null));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withHeadingAssistedThetaStdDev(Radians.of(Double.NaN)));
    assertThrows(
        IllegalArgumentException.class,
        () -> filter.withHeadingAssistedThetaStdDev(Radians.of(0.0)));

    assertThrows(NullPointerException.class, () -> filter.check(null));
    assertThrows(NullPointerException.class, () -> filter.accepts(null));
    assertThrows(NullPointerException.class, () -> filter.computeStdDevs(null));
    assertThrows(NullPointerException.class, () -> filter.applyStdDevs(null));
    assertThrows(NullPointerException.class, () -> filter.filter(null));
  }

  @Test
  void seededPropertyFuzzVerifiesMonotonicityFinitenessAndVisionPoseFilterParity() {
    var rng = new SplittableRandom(20270415L);
    var ambiguityFilter = AprilTagAmbiguityFilter.defaults();
    var visionPoseFilter = new VisionPoseFilter();

    for (int i = 0; i < 1_000; i++) {
      int tagCount = rng.nextInt(1, 5);
      List<Integer> tagIds =
          switch (tagCount) {
            case 1 -> List.of(1);
            case 2 -> List.of(1, 2);
            case 3 -> List.of(1, 2, 3);
            default -> List.of(1, 2, 3, 4);
          };
      double distNear = rng.nextDouble(0.1, 3.5);
      double distFar = distNear + rng.nextDouble(0.1, 4.0);
      double ambiguity = rng.nextDouble(0.0, 0.9);
      boolean headingAssisted = rng.nextBoolean();

      var eNear = estimate(VALID_POSE, NOW, tagIds, distNear, ambiguity, headingAssisted);
      var eFar = estimate(VALID_POSE, NOW, tagIds, distFar, ambiguity, headingAssisted);

      // filter() and check()/accepts() always agree.
      assertEquals(ambiguityFilter.check(eNear).isEmpty(), ambiguityFilter.accepts(eNear));
      assertEquals(ambiguityFilter.accepts(eNear), ambiguityFilter.filter(eNear).isPresent());

      Matrix<N3, N1> stdNear = ambiguityFilter.computeStdDevs(eNear);
      Matrix<N3, N1> stdFar = ambiguityFilter.computeStdDevs(eFar);
      Matrix<N3, N1> vpfNear = visionPoseFilter.applyStdDevs(eNear).stdDevs();

      for (int row = 0; row < 3; row++) {
        assertTrue(Double.isFinite(stdNear.get(row, 0)) && stdNear.get(row, 0) > 0.0);
        assertTrue(Double.isFinite(stdFar.get(row, 0)) && stdFar.get(row, 0) > 0.0);
        assertEquals(vpfNear.get(row, 0), stdNear.get(row, 0), 1e-12);
      }

      // Distance scaling is strictly monotonic for X and Y (and theta when not heading-assisted).
      assertTrue(stdFar.get(0, 0) > stdNear.get(0, 0));
      assertTrue(stdFar.get(1, 0) > stdNear.get(1, 0));
      if (headingAssisted) {
        assertEquals(stdNear.get(2, 0), stdFar.get(2, 0), 1e-12);
      } else {
        assertTrue(stdFar.get(2, 0) > stdNear.get(2, 0));
      }

      // Multi-tag estimates always get tighter X/Y std-devs than single-tag at the same distance.
      if (tagCount > 1) {
        var singleAtSameDist =
            estimate(VALID_POSE, NOW, List.of(1), distNear, 0.05, headingAssisted);
        Matrix<N3, N1> singleStd = ambiguityFilter.computeStdDevs(singleAtSameDist);
        assertTrue(stdNear.get(0, 0) < singleStd.get(0, 0));
        assertTrue(stdNear.get(1, 0) < singleStd.get(1, 0));
      }
    }
  }
}
