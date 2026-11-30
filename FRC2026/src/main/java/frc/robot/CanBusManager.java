package frc.robot;

import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignalCollection;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.lib.RJLog;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;

/**
 * Manages CAN bus signals for Phoenix 6 devices, organizing them by CAN bus name.
 *
 * <p>This class provides a centralized way to register and refresh status signals from Phoenix 6
 * devices (such as TalonFX motors, Pigeon IMUs, etc.) grouped by their CAN bus. Refreshing signals
 * in batches improves performance compared to refreshing individual signals.
 *
 * <p>Usage example:
 *
 * <pre>{@code
 * CanBusManager manager = new CanBusManager();
 * CANBusSignals rioSignals = manager.signalsFor(CANBus.roboRIO());
 * rioSignals.register(motor1.getPosition(), motor1.getVelocity());
 * rioSignals.refresh(); // Refresh all signals for the roboRIO bus
 * }</pre>
 */
public class CanBusManager {
  /** Map of CAN bus names to their associated signals */
  private final Map<String, CANBusSignals> signals = new HashMap<>();

  /**
   * Gets or creates a CANBusSignals container for the specified CAN bus.
   *
   * <p>If no signals container exists for the given bus, a new one is created and stored.
   * Subsequent calls with the same bus will return the same container.
   *
   * @param bus The CAN bus to get signals for
   * @return The CANBusSignals container for the specified bus
   */
  public CANBusSignals signalsFor(CANBus bus) {
    return signals.computeIfAbsent(bus.getName(), k -> new CANBusSignals(bus.getName()));
  }

  /**
   * Performs an action for each CAN bus and its associated signals.
   *
   * @param consumer A function that accepts the CAN bus name and its CANBusSignals container
   */
  public void forEach(BiConsumer<String, CANBusSignals> consumer) {
    signals.entrySet().forEach(entry -> consumer.accept(entry.getKey(), entry.getValue()));
  }

  /**
   * Refreshes all signals across all registered CAN buses.
   *
   * <p>This method iterates through all CAN buses and refreshes their signals. This is useful for
   * refreshing all signals in the robot at once, typically called once per robot loop cycle.
   */
  public void refreshAll() {
    forEach((bus, signals) -> signals.refresh());
  }

  /**
   * Container for managing a collection of BaseStatusSignals for a specific CAN bus.
   *
   * <p>This inner class provides methods to register signals and refresh them all at once, which is
   * more efficient than refreshing signals individually.
   */
  public static class CANBusSignals {
    /** The name of the CAN bus this container manages signals for */
    private final String name;

    /** Collection of registered status signals for this CAN bus */
    private final StatusSignalCollection signals = new StatusSignalCollection();

    /** Log key for refresh status */
    private final String refreshStatusKey;

    /** Log key for refresh warnings */
    private final String refreshWarningKey;

    /** Log key for refresh errors */
    private final String refreshErrorKey;

    /** Log key for set frequency status */
    private final String setFrequencyKey;

    /** Log key for set frequency warnings */
    private final String setFrequencyWarningKey;

    /** Log key for set frequency errors */
    private final String setFrequencyErrorKey;

    /** Log key for await status */
    private final String awaitKey;

    /** Log key for await warnings */
    private final String awaitWarningKey;

    /** Log key for await errors */
    private final String awaitErrorKey;

    /**
     * Constructs a new CANBusSignals container for the specified CAN bus.
     *
     * @param name The name of the CAN bus (e.g., "rio" or "3538_Robot")
     */
    public CANBusSignals(String name) {
      this.name = name;

      refreshStatusKey = "CANBus/%s/Status".formatted(name);
      refreshWarningKey = "%s Warning".formatted(name);
      refreshErrorKey = "%s Error".formatted(name);
      setFrequencyKey = "%s Set Frequency".formatted(name);
      setFrequencyWarningKey = "%s Set Frequency Warning".formatted(name);
      setFrequencyErrorKey = "%s Set Frequency Error".formatted(name);
      awaitKey = "%s Await".formatted(name);
      awaitWarningKey = "%s Await Warning".formatted(name);
      awaitErrorKey = "%s Await Error".formatted(name);
    }

    /**
     * Checks a StatusCode for errors and warnings, logging them appropriately.
     *
     * <p>This method logs the status code, and if it indicates an error or warning, creates
     * appropriate fault alerts. If the status is clear, it clears any existing faults.
     *
     * @param status The StatusCode to check
     * @param statusKey The log key for the status value
     * @param errorKey The log key for error faults
     * @param warningKey The log key for warning faults
     */
    private void checkError(
        StatusCode status, String statusKey, String errorKey, String warningKey) {
      RJLog.log(statusKey, status);

      if (status.isError()) {
        RJLog.logFault(errorKey, AlertType.kError);
      } else {
        RJLog.clearFault(errorKey);
      }

      if (status.isWarning()) {
        RJLog.logFault(warningKey, AlertType.kWarning);
      } else {
        RJLog.clearFault(warningKey);
      }
    }

    /**
     * Registers a single status signal to be managed by this container.
     *
     * @param signal The BaseStatusSignal to register
     */
    public void register(BaseStatusSignal signal) {
      signals.addSignals(signal);
    }

    /**
     * Registers multiple status signals to be managed by this container.
     *
     * @param signals Variable number of BaseStatusSignals to register
     */
    public void register(BaseStatusSignal... signals) {
      this.signals.addSignals(signals);
    }

    /**
     * Refreshes all registered signals for this CAN bus.
     *
     * <p>This method calls refreshAll() on the signal collection, which updates their values from
     * the CAN bus in a single batch operation. This should typically be called once per robot loop
     * cycle.
     */
    public void refresh() {
      checkError(signals.refreshAll(), refreshStatusKey, refreshErrorKey, refreshWarningKey);
    }

    /**
     * Sets the update frequency for all registered signals on this CAN bus.
     *
     * <p>This configures how often the signals should be updated from the CAN bus. Higher
     * frequencies provide more up-to-date data but increase CAN bus utilization.
     *
     * @param frequency The desired update frequency for all signals
     */
    public void setFrequency(Frequency frequency) {
      checkError(
          signals.setUpdateFrequencyForAll(frequency),
          setFrequencyKey,
          setFrequencyErrorKey,
          setFrequencyWarningKey);
    }

    /**
     * Waits for all registered signals to be synchronized with the CAN bus.
     *
     * <p>This method blocks until all signals have been synchronized or the timeout expires. This
     * is typically called during robot initialization to ensure all signals are ready before the
     * robot begins operation.
     *
     * @param timeout The maximum time to wait for synchronization
     */
    public void await(Time timeout) {
      checkError(signals.waitForAll(timeout.in(Seconds)), awaitKey, awaitErrorKey, awaitWarningKey);
    }
  }
}
