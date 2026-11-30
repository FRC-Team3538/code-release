package frc.robot.sim;

import edu.wpi.first.math.Pair;

public class FourBarLinkage {

  /**
   * Solves for output angles of a 4-bar linkage.
   *
   * @param groundLink Ground link length
   * @param crankLink Input link (crank) length
   * @param couplerLink Coupler link length
   * @param outputLink Output link (follower) length
   * @param angle Input angle in Degrees
   * @param openMode True for open configuration, false for crossed
   */
  public static Pair<Double, Double> solveLinkage(
      double groundLink,
      double crankLink,
      double couplerLink,
      double outputLink,
      double angle,
      boolean openMode) {
    // Convert input angle to radians
    double t2Rad = Math.toRadians(angle);

    // 1. Calculate the diagonal 's' using Law of Cosines
    // s is the distance between the end of the crank and the ground pivot of the follower
    double s =
        Math.sqrt(
            Math.pow(groundLink, 2)
                + Math.pow(crankLink, 2)
                - 2 * groundLink * crankLink * Math.cos(t2Rad));

    // Check if the linkage can actually reach this position
    if (s > (couplerLink + outputLink) || s < Math.abs(couplerLink - outputLink)) {
      System.out.println("Error: Linkage cannot reach this position (Geometry violation).");
      return Pair.of(0.0, 0.0);
    }

    // 2. Calculate the angle of the diagonal 's' from the ground link (phi)
    double phi = Math.atan2(crankLink * Math.sin(t2Rad), crankLink * Math.cos(t2Rad) - groundLink);

    // 3. Calculate interior angle alpha between 's' and coupler link couplerLink
    double cosAlpha =
        (Math.pow(couplerLink, 2) + Math.pow(s, 2) - Math.pow(outputLink, 2))
            / (2 * couplerLink * s);
    double alpha = Math.acos(cosAlpha);

    // 4. Calculate interior angle beta between 's' and follower link outputLink
    double cosBeta =
        (Math.pow(outputLink, 2) + Math.pow(s, 2) - Math.pow(couplerLink, 2))
            / (2 * outputLink * s);
    double beta = Math.acos(cosBeta);

    // 5. Final angles based on configuration
    double theta3, theta4;
    if (openMode) {
      theta3 = phi - alpha;
      theta4 = phi - Math.PI + beta;
    } else {
      theta3 = phi + alpha;
      theta4 = phi - Math.PI - beta;
    }

    //    System.out.printf(
    //        "Results for Theta2 = %.2f° (%s configuration):%n", angle, openMode ? "Open" :
    // "Crossed");
    //    System.out.printf("Coupler Angle (Theta3): %.2f°%n", Math.toDegrees(theta3));
    //    System.out.printf("Follower Angle (Theta4): %.2f°%n", Math.toDegrees(theta4));
    return Pair.of(Math.toDegrees(theta3), Math.toDegrees(theta4));
  }
}
