package frc.robot;

import org.junit.jupiter.api.Test;

public class RobotTest {
  @Test
  public void itRuns() {
    try (var robot = new Robot()) {
    } catch (Exception ex) {
      System.err.println(ex);
      throw ex;
    }
  }
}
