package frc.robot;

import java.util.function.Supplier;

public class StickyNullable<T> {
  private final Supplier<T> supplier;
  private T value = null;

  public StickyNullable(Supplier<T> supplier) {
    this.supplier = supplier;
  }

  public T get() {
    var measured = supplier.get();
    if (value == null || (measured != null && value != measured)) {
      value = measured;
    }

    return value;
  }
}
