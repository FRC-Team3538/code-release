package frc.robot;

import java.util.Optional;
import java.util.function.Supplier;

public class StickyOptional<T> {
  private final Supplier<Optional<T>> supplier;
  private T value;

  public StickyOptional(Supplier<Optional<T>> supplier, T defaultValue) {
    this.supplier = supplier;
    value = defaultValue;
  }

  public T get() {
    var measured = supplier.get();
    if (measured.isPresent() && value != measured.get()) {
      value = measured.get();
    }

    return value;
  }
}
