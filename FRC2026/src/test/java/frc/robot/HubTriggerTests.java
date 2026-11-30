package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.Optional;
import org.junit.jupiter.api.Test;

public class HubTriggerTests {
  @Test
  public void testIsAutonWinner() {
    var hubTriggers = new HubTrigger();

    assertFalse(hubTriggers.isAutonWinner(Optional.empty(), Optional.of(Alliance.Blue)));
    assertFalse(hubTriggers.isAutonWinner(Optional.empty(), Optional.of(Alliance.Red)));
    assertTrue(hubTriggers.isAutonWinner(Optional.empty(), Optional.empty()));
    assertTrue(hubTriggers.isAutonWinner(Optional.of(Alliance.Blue), Optional.empty()));
    assertFalse(hubTriggers.isAutonWinner(Optional.of(Alliance.Blue), Optional.of(Alliance.Red)));
    assertTrue(hubTriggers.isAutonWinner(Optional.of(Alliance.Blue), Optional.of(Alliance.Blue)));
  }

  @Test
  public void testGameData() {
    var hubTriggers = new HubTrigger();
    assertEquals(Optional.of(Alliance.Blue), hubTriggers.getAutonWinner("B"));
    assertEquals(Optional.of(Alliance.Red), hubTriggers.getAutonWinner("R"));
    assertEquals(Optional.empty(), hubTriggers.getAutonWinner("NOT AN ALLIANCE"));
    assertEquals(Optional.empty(), hubTriggers.getAutonWinner(""));
    assertEquals(Optional.empty(), hubTriggers.getAutonWinner(null));
  }

  @Test
  public void testIsHubActive() {
    var hubTriggers = new HubTrigger();
    // Auton case
    assertTrue(hubTriggers.isHubActive(true, Alliance.Blue, "", 0));

    // Transition case
    assertTrue(hubTriggers.isHubActive(false, Alliance.Blue, "", 135));

    // Shift one case
    assertTrue(hubTriggers.isHubActive(false, Alliance.Blue, "R", 125));
    assertFalse(hubTriggers.isHubActive(false, Alliance.Red, "R", 125));

    // Shift two case
    assertTrue(hubTriggers.isHubActive(false, Alliance.Blue, "B", 100));
    assertFalse(hubTriggers.isHubActive(false, Alliance.Red, "B", 100));

    // Shift three case
    assertTrue(hubTriggers.isHubActive(false, Alliance.Blue, "R", 75));
    assertFalse(hubTriggers.isHubActive(false, Alliance.Red, "R", 75));

    // Shift four case
    assertTrue(hubTriggers.isHubActive(false, Alliance.Blue, "B", 50));
    assertFalse(hubTriggers.isHubActive(false, Alliance.Red, "B", 50));

    // Endgame case
    assertTrue(hubTriggers.isHubActive(false, Alliance.Blue, "B", 10));
    assertTrue(hubTriggers.isHubActive(false, Alliance.Blue, "R", 10));
  }
}
