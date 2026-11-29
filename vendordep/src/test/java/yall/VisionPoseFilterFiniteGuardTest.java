package yall;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import yall.filter.VisionPoseFilter;
import yall.results.VisionPoseEstimate;

class VisionPoseFilterFiniteGuardTest {

  @Test
  void rejectsNonFinitePoseCoordinatesAndTimestamps() {
    VisionPoseFilter filter = VisionPoseFilter.defaults();
    var nanPose =
        VisionPoseEstimate.unfiltered(
            "cam",
            new Pose3d(new Translation3d(Double.NaN, 1.0, 0.0), new Rotation3d()),
            1.0,
            List.of(1, 2),
            2.0,
            0.0,
            false);
    assertTrue(filter.check(nanPose, null, 1.02, 0.0).isPresent());

    var nanTimestamp =
        VisionPoseEstimate.unfiltered(
            "cam",
            new Pose3d(new Translation3d(2.0, 2.0, 0.0), new Rotation3d()),
            Double.NaN,
            List.of(1, 2),
            2.0,
            0.0,
            false);
    assertTrue(filter.check(nanTimestamp, null, 1.02, 0.0).isPresent());
  }
}
