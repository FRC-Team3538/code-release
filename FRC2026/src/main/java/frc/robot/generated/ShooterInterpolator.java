package frc.robot.generated;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Shooter;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;

import java.util.Map;

/**
 * Shooter parameter interpolator generated from optimization results.
 *
 * <p>Provides linear interpolation using InterpolatingDoubleTreeMap for:
 * <ul>
 *   <li>Launch Velocity: optimal launch velocity (m/s) for given distance</li>
 *   <li>Hood Angle: optimal hood angle (degrees) for given distance</li>
 *   <li>Time of Flight: average time to target (seconds) for given distance</li>
 *   <li>Feed Rate: optimal balls per second (BPS) for given horizontal velocity</li>
 * </ul>
 *
 * <p>Generated from non-grid optimization results where each point has a unique distance.
 * Uses linear interpolation between data points. Returns the limits if the result falls outside interpolation.
 *
 * @see <a href="https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/math/interpolation/InterpolatingDoubleTreeMap.html">InterpolatingDoubleTreeMap</a>
 */
public record ShooterInterpolator(InterpolatingDoubleTreeMap launchVelocityMap, InterpolatingDoubleTreeMap hoodAngleMap, InterpolatingDoubleTreeMap timeOfFlightMap, InterpolatingDoubleTreeMap feedRateMap) {

    /** Creates a ShooterInterpolator with hub lookup tables */
    public static ShooterInterpolator HubConfig() {
        // Initialize distance -> launch velocity map
        // Base entries are y = 4.62 + 0.71x
        return new ShooterInterpolator(
        InterpolatingDoubleTreeMap.ofEntries(
          // Map.entry(0.0, 0.0)

          // Calibrated
          
          Map.entry(1.0, 6.0),
          Map.entry(2.0, 6.15),
          Map.entry(3.0, 6.7),
          Map.entry(4.0, 7.7),
          Map.entry(5.0, 8.45),
          Map.entry(6.0, 9.15),
          Map.entry(7.0, 9.9)
        ),

        // Initialize distance -> hood angle map
        InterpolatingDoubleTreeMap.ofEntries(
          // Map.entry(0.0, 55.0)

          // Calibrated
          Map.entry(1.0, 80.0),
          Map.entry(2.0, 68.0),
          Map.entry(3.0, 62.0),
          Map.entry(4.0, 62.0),
          Map.entry(5.0, 60.0),
          Map.entry(6.0, 58.0),
          Map.entry(7.0, 58.0)

          // Constant @55deg at this point
        ),

        // Initialize distance -> time of flight map
        InterpolatingDoubleTreeMap.ofEntries(
          // Map.entry(0.0, 0.0)

          // Calibrated
          Map.entry(1.0, 0.933),
          Map.entry(2.0, 0.896),
          Map.entry(3.0, 0.938),
          Map.entry(4.0, 1.126),  // redo
          Map.entry(5.0, 1.21),   // redo
          Map.entry(6.0, 1.249),  // redo
          Map.entry(7.0, 1.369)   // redo
        ),

        // Initialize horizontal velocity -> feed rate map
        InterpolatingDoubleTreeMap.ofEntries(
                    Map.entry(0.000000, 0.00),
                    Map.entry(1.020876,  4.16),
                    Map.entry(1.877991,  8.40),
                    Map.entry(2.559681, 11.48),
                    Map.entry(3.032247, 13.70),
                    Map.entry(3.564419, 15.86),
                    Map.entry(3.860285, 17.02),
                    Map.entry(4.104331, 17.39),
                    Map.entry(4.416041, 18.76),
                    Map.entry(4.557169, 19.73),
                    Map.entry(4.660214, 20.00)
                    // I don't think we will need to / be able to feed faster
        ));
    }

    /** Creates a ShooterInterpolator with the feed lookup tables */
    public static ShooterInterpolator FeedConfig() {
      // Initialize distance -> launch velocity map
      return new ShooterInterpolator(
      InterpolatingDoubleTreeMap.ofEntries(
        // Only use 0 to build the table
        // Map.entry(0.0, 0.0)
        
        Map.entry(2.5, 5.1),
        Map.entry(3.5, 6.0),
        Map.entry(4.5, 6.8),
        Map.entry(5.5, 7.7),
        Map.entry(6.5, 8.2),
        Map.entry(7.5, 9.0),
        Map.entry(8.0, 9.6),
        Map.entry(10.0, 11.9),
        Map.entry(11.0, 12.8),
        Map.entry(12.0, 14.2)
      ),

      // Initialize distance -> hood angle map
      InterpolatingDoubleTreeMap.ofEntries(
        // It's just 50deg
        Map.entry(1.00, 55.00)
      ),

      // Initialize distance -> time of flight map
      InterpolatingDoubleTreeMap.ofEntries(
        // Map.entry(0.0, 0.0)

        Map.entry(2.5, 0.944),
        Map.entry(3.5, 1.115),
        Map.entry(4.5, 1.261),
        Map.entry(5.5, 1.357),
        Map.entry(6.5, 1.453),
        Map.entry(7.5, 1.551),
        Map.entry(8.0, 1.583),
        Map.entry(10.0, 1.793),
        Map.entry(11.0, 1.863),
        Map.entry(12.0, 2.008)
      ),

      // Initialize horizontal velocity -> feed rate map
      InterpolatingDoubleTreeMap.ofEntries(
        Map.entry(0.000000, 0.00),
        Map.entry(1.020876,  4.16),
        Map.entry(1.877991,  8.40),
        Map.entry(2.559681, 11.48),
        Map.entry(3.032247, 13.70),
        Map.entry(3.564419, 15.86),
        Map.entry(3.860285, 17.02),
        Map.entry(4.104331, 17.39),
        Map.entry(4.416041, 18.76),
        Map.entry(4.557169, 19.73),
        Map.entry(4.660214, 20.00)
              // I don't think we will need to / be able to feed faster
      ));
  }

    /**
     * Gets the optimal launch velocity for the given distance.
     *
     * @param distance Target distance in meters
     * @return Optimal launch velocity in m/s
     */
    private double getLaunchVelocity(double distance) {
        return launchVelocityMap.get(distance);
    }

    /**
     * Gets the optimal hood angle for the given distance.
     *
     * @param distance Target distance in meters
     * @return Optimal hood angle in degrees
     */
    private double getHoodAngle(double distance) {
        return hoodAngleMap.get(distance);
    }

    /**
     * Gets the average time of flight to target for the given distance.
     *
     * @param distance Target distance in meters
     * @return Average time of flight in seconds
     */
    private double getTimeOfFlight(double distance) {
        return timeOfFlightMap.get(distance);
    }

    /**
     * Gets the optimal feed rate (balls per second) for the given horizontal velocity.
     *
     * @param horizontalVelocity Horizontal component of launch velocity in m/s
     * @return Optimal feed rate in balls per second
     */
    public Frequency getFeedRate(LinearVelocity horizontalVelocity) {
        return Hertz.of(feedRateMap.get(horizontalVelocity.in(MetersPerSecond)));
    }

    public record ShotConfiguration(LinearVelocity launch_velocity, Angle pitch, Time time_of_flight) {
      public LinearVelocity floor_speed() {
        return launch_velocity.times(Math.cos(pitch.in(Radians)));
      }

      public boolean withinLimits(Shooter shooter, Hood hood) {
        return launch_velocity.lte(shooter.MaxLaunchSpeed()) && pitch.gte(hood.MinAngle()) && pitch.lte(hood.MaxAngle());
      }
    }

    /**
     * Gets launch velocity, hood angle, and time of flight in a single call.
     *
     * @param distance_measure Target distance in meters
     * @return ShotConfiguration for the target distance
     */
    public ShotConfiguration getShooterParameters(Distance distance_measure) {
      var distance = distance_measure.in(Meters);
        return new ShotConfiguration(
            MetersPerSecond.of(getLaunchVelocity(distance)),
            Degrees.of(getHoodAngle(distance)),
            Seconds.of(getTimeOfFlight(distance))
        );
    }
}
