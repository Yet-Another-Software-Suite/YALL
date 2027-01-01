package yall;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;

class VendordepManifestTest {

  private static final Pattern WPILIB_YEAR = Pattern.compile("\"wpilibYear\"\\s*:\\s*\"([^\"]+)\"");

  /**
   * GradleRIO refuses a vendordep whose wpilibYear isn't exactly its own. It has already accepted
   * photonlib.json by the time this test runs, so yall.json needs the same year.
   */
  @Test
  void yallJsonHasTheWpilibYearGradleRioAccepts() throws IOException {
    assertEquals(wpilibYear(Path.of("vendordeps/photonlib.json")), wpilibYear(Path.of("yall.json")));
  }

  private static String wpilibYear(Path vendordep) throws IOException {
    Matcher matcher = WPILIB_YEAR.matcher(Files.readString(vendordep));
    assertTrue(matcher.find(), vendordep + " has no wpilibYear");
    return matcher.group(1);
  }
}
