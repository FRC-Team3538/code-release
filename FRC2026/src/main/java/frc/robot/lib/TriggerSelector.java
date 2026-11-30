package frc.robot.lib;

import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.Collection;
import java.util.LinkedList;

public class TriggerSelector<T> {
  public record Entry<T>(Trigger trigger, T choice) {}

  private final Collection<Entry<T>> entries;
  // Front = oldest, Back = most recent
  private final LinkedList<Entry<T>> activeStack = new LinkedList<>();

  public TriggerSelector(Collection<Entry<T>> entries) {
    this.entries = entries;
  }

  public void update() {
    for (var entry : entries) {
      boolean isActive = entry.trigger().getAsBoolean();
      boolean isTracked = activeStack.contains(entry);

      if (isActive && !isTracked) {
        activeStack.addLast(entry);
      } else if (!isActive && isTracked) {
        activeStack.remove(entry);
      }
    }
  }

  public T get() {
    if (activeStack.isEmpty()) return null;
    return activeStack.getLast().choice();
  }
}
