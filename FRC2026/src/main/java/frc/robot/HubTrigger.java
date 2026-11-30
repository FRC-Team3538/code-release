package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.util.Color;
import java.util.Optional;

/**
 * HubTrigger manages the active state of the hub based on match timing and alliance performance.
 * The hub's availability alternates between alliances during teleop based on autonomous results,
 * with both hubs becoming active during endgame.
 */
public class HubTrigger {

  /** Teleop period start timestamp in seconds. */
  private static final double teleopStart = 140;

  /** Transition period end timestamp in seconds. */
  private static final double shiftOneStart = 130;

  /** First shift timestamp in seconds. */
  private static final double shiftTwoStart = 105;

  /** Second shift timestamp in seconds. */
  private static final double shiftThreeStart = 80;

  /** Third shift timestamp in seconds. */
  private static final double shiftFourStart = 55;

  /** Fourth shift timestamp in seconds. */
  private static final double endGameStart = 30;

  private static final double hub_inactive_delay = 3;

  /** Timer used to track elapsed time during the match. */
  private CountdownTimer teleopTimer = new CountdownTimer(teleopStart);

  private StickyOptional<DriverStation.Alliance> allianceProvider =
      new StickyOptional<>(DriverStation::getAlliance, Alliance.Blue);
  private StickyNullable<String> gameDataProvider =
      new StickyNullable<>(DriverStation::getGameSpecificMessage);

  /**
   * Initializes and starts the match timer. This MUST be called at the beginning of teleop.
   *
   * @param timerStart the initial timestamp value to start counting down from
   */
  public void StartTimer(double timerStart) {
    this.teleopTimer = new CountdownTimer(timerStart);
    this.teleopTimer.start();
  }

  /**
   * Checks if the hub is currently active for the robot's alliance. Automatically retrieves current
   * match state from DriverStation.
   *
   * @return true if the hub is active, false otherwise
   */
  public boolean isHubActive(double lag_constant, double time_of_flight, double time_in_hub) {
    var isAuton = DriverStation.isAutonomousEnabled();
    var alliance = allianceProvider.get();
    var gameData = gameDataProvider.get();

    var time_scored = teleopTimer.get() - lag_constant - time_of_flight - time_in_hub;

    return isHubActive(isAuton, alliance, gameData, time_scored);
  }

  private boolean wonAutonSchedule(double time) {
    return (time > shiftOneStart - hub_inactive_delay)
        || (shiftTwoStart > time && time > shiftThreeStart - hub_inactive_delay)
        || (shiftFourStart > time);
  }

  private boolean lostAutonSchedule(double time) {
    return (time > shiftTwoStart - hub_inactive_delay)
        || (shiftThreeStart > time && time > shiftFourStart - hub_inactive_delay)
        || (endGameStart > time);
  }

  /**
   * Determines if the given alliance won the autonomous period.
   *
   * @param alliance the alliance to check
   * @param autonWinner the alliance that won autonomous, or empty if no winner
   * @return true if the alliance won autonomous or if there was no autonomous winner, false
   *     otherwise
   */
  public boolean isAutonWinner(
      Optional<DriverStation.Alliance> alliance, Optional<DriverStation.Alliance> autonWinner) {
    return alliance.isPresent() && alliance.equals(autonWinner) || autonWinner.isEmpty();
  }

  /**
   * Determines if the hub is active based on match state and timing. During autonomous, the hub is
   * always active. During teleop, hub availability alternates between alliances based on autonomous
   * results. During endgame, both hubs are always active.
   *
   * @param isAuton true if currently in autonomous mode
   * @param alliance the current alliance
   * @param gameData the game-specific data string from FMS
   * @param time_scored the teleop timestamp in which fuel is scored
   * @return true if the hub is active for the given alliance, false otherwise
   */
  public boolean isHubActive(
      boolean isAuton, DriverStation.Alliance alliance, String gameData, double time_scored) {
    var winner = getAutonWinner(gameData);

    if (isAuton || winner.isEmpty()) {
      return true;
    }

    if (winner.get() == alliance) {
      return wonAutonSchedule(time_scored);
    }

    return lostAutonSchedule(time_scored);
  }

  /**
   * Parses the game data string to determine which alliance won autonomous. Expects first character
   * to be 'B' for Blue alliance or 'R' for Red alliance.
   *
   * @param gameData the game-specific data string from FMS
   * @return Optional containing the winning alliance, or empty if no winner or invalid data
   */
  public Optional<DriverStation.Alliance> getAutonWinner(String gameData) {
    if (gameData != null && gameData.length() > 0) {
      switch (gameData.charAt(0)) {
        case 'B':
          return Optional.of(Alliance.Blue);
        case 'R':
          return Optional.of(Alliance.Red);
        default:
          return Optional.empty();
      }
    } else {
      return Optional.empty();
    }
  }

  public double getShiftRemainingTime() {
    var time = DriverStation.getMatchTime();

    if (DriverStation.isAutonomous()) {
      return time;
    }

    if (time > shiftOneStart) {
      return time - shiftOneStart;
    }

    if (time > shiftTwoStart) {
      return time - shiftTwoStart;
    }

    if (time > shiftThreeStart) {
      return time - shiftThreeStart;
    }

    if (time > shiftFourStart) {
      return time - shiftFourStart;
    }

    if (time > endGameStart) {
      return time - endGameStart;
    }

    return time;
  }

  public String getCurrentShift() {
    if (DriverStation.isAutonomous()) {
      return "Auton";
    }

    var time = DriverStation.getMatchTime();

    if (time > shiftOneStart) {
      return "Transition Period";
    }

    if (time > shiftTwoStart) {
      return "Shift One";
    }

    if (time > shiftThreeStart) {
      return "Shift Two";
    }

    if (time > shiftFourStart) {
      return "Shift Three";
    }

    if (time > endGameStart) {
      return "Shift Four";
    }

    return "Endgame";
  }

  public String scoreOrFeedShift() {
    var isAuton = DriverStation.isAutonomous();
    var time = DriverStation.getMatchTime();
    var alliance = DriverStation.getAlliance();
    var gameData = DriverStation.getGameSpecificMessage();

    var winner = getAutonWinner(gameData);

    if (alliance.isEmpty() || winner.isEmpty()) {
      return "Unknown";
    }

    if (isHubActive(isAuton, alliance.get(), gameData, time)) {
      return "Score";
    }

    return "Feed";
  }

  public Color scoreOrFeedShiftColor() {
    var isAuton = DriverStation.isAutonomous();
    var time = DriverStation.getMatchTime();
    var alliance = DriverStation.getAlliance();
    var gameData = DriverStation.getGameSpecificMessage();

    var winner = getAutonWinner(gameData);

    if (alliance.isEmpty() || winner.isEmpty()) {
      return Color.kGray;
    }

    if (isHubActive(isAuton, alliance.get(), gameData, time)) {
      return Color.kGreen;
    }

    return Color.kRed;
  }
}
