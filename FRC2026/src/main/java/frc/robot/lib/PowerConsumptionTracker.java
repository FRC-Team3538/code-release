package frc.robot.lib;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.CanBusManager;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Tracks power consumption (P = V × I) for groups of CTRE TalonFX motors.
 *
 * <p>Register motor groups with voltage and torque current signals, poll them in update(), and log
 * per-motor and aggregate power consumption.
 *
 * <p>Usage:
 *
 * <pre>{@code
 * PowerConsumptionTracker tracker = new PowerConsumptionTracker(canBusManager);
 * tracker.registerGroup("Shooter", config.LeftMotorID().bus(), leftMotor, rightMotor);
 * // In periodic:
 * tracker.update();
 * tracker.log();
 * }</pre>
 */
public class PowerConsumptionTracker {

  private final CanBusManager canBusManager;

  private static final String LOG_PREFIX = "PowerConsumption";

  private static class MotorEntry {
    final int deviceId;
    final StatusSignal<Voltage> voltageSignal;
    final StatusSignal<Current> torqueCurrentSignal;
    double powerWatts;
    double wattHours;

    MotorEntry(
        int deviceId,
        StatusSignal<Voltage> voltageSignal,
        StatusSignal<Current> torqueCurrentSignal) {
      this.deviceId = deviceId;
      this.voltageSignal = voltageSignal;
      this.torqueCurrentSignal = torqueCurrentSignal;
      this.powerWatts = 0;
      this.wattHours = 0;
    }
  }

  private static class MotorGroup {
    final String id;
    final List<MotorEntry> motors = new ArrayList<>();

    MotorGroup(String id) {
      this.id = id;
    }
  }

  private final Map<String, MotorGroup> groups = new HashMap<>();

  private double lastUpdateTimeSeconds = Double.NaN;

  /**
   * Creates a tracker that registers signals with the given CanBusManager for batch refreshing.
   *
   * <p>Ensure {@link CanBusManager#refreshAll()} is called each cycle (e.g. in Robot.robotPeriodic)
   * before calling {@link #update()}.
   *
   * @param canBusManager the CAN bus manager used to batch-refresh signals
   */
  public PowerConsumptionTracker(CanBusManager canBusManager) {
    this.canBusManager = canBusManager;
  }

  /**
   * Registers a group of TalonFX motors under the given identifier.
   *
   * <p>All motors in a group must be on the same CAN bus. Voltage and torque current signals are
   * stored and registered with the CanBusManager for efficient batch refresh.
   *
   * @param identifier unique name for this motor group (e.g. "Shooter", "Intake")
   * @param bus the CAN bus shared by all motors in this group
   * @param motors the TalonFX motors to track
   */
  public void registerGroup(String identifier, CANBus bus, TalonFX... motors) {
    var group = new MotorGroup(identifier);
    var signalsToRegister = new ArrayList<BaseStatusSignal>();
    for (var motor : motors) {
      var voltageSignal = motor.getMotorVoltage();
      var torqueCurrentSignal = motor.getTorqueCurrent(false);
      signalsToRegister.add(voltageSignal);
      signalsToRegister.add(torqueCurrentSignal);
      group.motors.add(new MotorEntry(motor.getDeviceID(), voltageSignal, torqueCurrentSignal));
    }
    canBusManager.signalsFor(bus).register(signalsToRegister.toArray(BaseStatusSignal[]::new));
    groups.put(identifier, group);
  }

  /**
   * Polls all registered voltage and torque current signals, computes power (P = V × I) per motor,
   * and integrates power over time into watt-hours.
   *
   * <p>Call this after signals have been refreshed (e.g. after CanBusManager.refreshAll()). Cached
   * power and energy values are used by {@link #log()}.
   */
  public void update() {
    double now = Timer.getFPGATimestamp();
    double dtSeconds = Double.isFinite(lastUpdateTimeSeconds) ? now - lastUpdateTimeSeconds : 0;
    lastUpdateTimeSeconds = now;

    for (var group : groups.values()) {
      for (var entry : group.motors) {
        var voltage = entry.voltageSignal.getValue();
        var current = entry.torqueCurrentSignal.getValue();
        entry.powerWatts = voltage.in(Volts) * current.in(Amps);
        entry.wattHours += entry.powerWatts * dtSeconds / 3600.0;
      }
    }
  }

  /**
   * Logs watt-hours and watts for each motor (within its group) and aggregate totals per group and
   * across all motors.
   *
   * <p>Log keys: {@code PowerConsumption/<groupId>/Motor-<deviceId>} and {@code
   * .../Motor-<deviceId>Watts} for per-motor, {@code PowerConsumption/<groupId>/TotalWattHours} and
   * {@code .../TotalWatts} for each group, and {@code PowerConsumption/TotalWattHours} and {@code
   * PowerConsumption/TotalWatts} for the aggregate.
   */
  public void log() {
    double grandTotalWattHours = 0;
    double grandTotalWatts = 0;
    for (var group : groups.values()) {
      double totalWattHours = 0;
      double totalWatts = 0;
      for (var entry : group.motors) {
        var baseKey = String.format("%s/%s/Motor-%d", LOG_PREFIX, group.id, entry.deviceId);
        RJLog.log(baseKey, entry.wattHours);
        // SmartDashboard.putNumber(baseKey, entry.wattHours);
        RJLog.log(baseKey + "Watts", entry.powerWatts);
        // SmartDashboard.putNumber(baseKey + "Watts", entry.powerWatts);
        totalWattHours += entry.wattHours;
        totalWatts += entry.powerWatts;
      }
      var groupTotalWattHoursKey = String.format("%s/%s/TotalWattHours", LOG_PREFIX, group.id);
      RJLog.log(groupTotalWattHoursKey, totalWattHours);
      // SmartDashboard.putNumber(groupTotalWattHoursKey, totalWattHours);
      var groupTotalWattsKey = String.format("%s/%s/TotalWatts", LOG_PREFIX, group.id);
      RJLog.log(groupTotalWattsKey, totalWatts);
      // SmartDashboard.putNumber(groupTotalWattsKey, totalWatts);
      grandTotalWattHours += totalWattHours;
      grandTotalWatts += totalWatts;
    }
    RJLog.log(LOG_PREFIX + "/TotalWattHours", grandTotalWattHours);
    // SmartDashboard.putNumber(LOG_PREFIX + "/TotalWattHours", grandTotalWattHours);
    RJLog.log(LOG_PREFIX + "/TotalWatts", grandTotalWatts);
    // SmartDashboard.putNumber(LOG_PREFIX + "/TotalWatts", grandTotalWatts);
  }
}
