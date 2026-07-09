"""Propulsion & endurance model.

Reproduces the calculations in Section 12 of the design report: total weight,
required thrust at a 2:1 thrust-to-weight ratio, power draw, current, and flight
time across throttle modes. Running this module prints a table that matches the
report's Table 12.1.
"""

from __future__ import annotations

from dataclasses import dataclass

G = 9.8  # m/s^2, gravity as used in the report


@dataclass
class DroneSpec:
    # Subsystem masses (grams) from Section 12.
    mechanical_g: float = 350.0
    avionics_g: float = 1150.0
    gripper_g: float = 200.0

    thrust_to_weight: float = 2.0
    num_motors: int = 4

    # Battery (3S 4500 mAh, 35C) from Section 10.
    nominal_voltage: float = 11.1
    full_voltage: float = 12.6
    capacity_ah: float = 4.5
    discharge_c: float = 35.0

    # Powertrain efficiency divisor used in the report's power formula.
    efficiency: float = 0.8

    # Usable battery fraction assumed for endurance (80%).
    usable_fraction: float = 0.8

    @property
    def total_weight_g(self) -> float:
        return self.mechanical_g + self.avionics_g + self.gripper_g

    @property
    def total_weight_kg(self) -> float:
        return self.total_weight_g / 1000.0


def required_thrust_n(spec: DroneSpec) -> float:
    """Total thrust needed for the target thrust-to-weight ratio, in newtons."""
    thrust_kg = spec.thrust_to_weight * spec.total_weight_kg
    return thrust_kg * G


def thrust_per_motor_n(spec: DroneSpec) -> float:
    return required_thrust_n(spec) / spec.num_motors


def power_consumption_w(thrust_n: float, voltage: float, spec: DroneSpec) -> float:
    """Report formula: P = (Thrust * Battery voltage) / efficiency."""
    return thrust_n * voltage / spec.efficiency


def current_drawn_a(power_w: float, voltage: float) -> float:
    return power_w / voltage


def flight_time_min(spec: DroneSpec, current_a: float) -> float:
    """Endurance = capacity(Ah) * usable_fraction * 60 / current(A)."""
    return spec.capacity_ah * spec.usable_fraction * 60.0 / current_a


def discharge_rate_a(spec: DroneSpec) -> float:
    """Max sustained current the pack can deliver = C-rating * capacity."""
    return spec.discharge_c * spec.capacity_ah


@dataclass
class ModeResult:
    name: str
    thrust_fraction: float
    power_w: float
    current_a: float
    flight_time_min: float


# Throttle modes as fractions of the full required thrust. The report evaluates
# power at the nominal pack voltage (11.1 V) — e.g. average mode is
# 11.1 V x 33.32 A = 369.852 W — and the three modes scale as 5:4:3, giving the
# 462.315 / 369.852 / 277.389 W figures in Table 12.1.
THROTTLE_MODES = {
    "Maximum throttle": 1.00,
    "Average mode": 0.80,
    "Hover mode": 0.60,
}


def evaluate_modes(spec: DroneSpec) -> list[ModeResult]:
    """Compute power/current/endurance for the report's three throttle modes.

    Reproduces Table 12.1: power = thrust_fraction * full_thrust * V / eta,
    evaluated at nominal pack voltage, with current = power / voltage.
    """
    full_thrust = required_thrust_n(spec)
    voltage = spec.nominal_voltage
    results = []
    for name, frac in THROTTLE_MODES.items():
        thrust = frac * full_thrust
        power = power_consumption_w(thrust, voltage, spec)
        current = current_drawn_a(power, voltage)
        endurance = flight_time_min(spec, current)
        results.append(ModeResult(name, frac, power, current, endurance))
    return results


def _report() -> None:
    spec = DroneSpec()
    print("=" * 62)
    print("MEDICAL DELIVERY DRONE - PERFORMANCE MODEL (Section 12)")
    print("=" * 62)
    print(f"Total weight        : {spec.total_weight_g:.0f} g "
          f"({spec.total_weight_kg:.2f} kg)")
    print(f"Required thrust     : {required_thrust_n(spec):.2f} N "
          f"(T/W = {spec.thrust_to_weight}:1)")
    print(f"Thrust per motor    : {thrust_per_motor_n(spec):.2f} N")
    print(f"Pack discharge limit: {discharge_rate_a(spec):.1f} A "
          f"({spec.discharge_c:.0f}C x {spec.capacity_ah} Ah)")
    print(f"Nominal pack voltage: {spec.nominal_voltage} V")
    print("-" * 62)
    print(f"{'Mode':<18}{'Power (W)':>12}{'Current (A)':>14}{'Time (min)':>14}")
    print("-" * 62)
    for r in evaluate_modes(spec):
        print(f"{r.name:<18}{r.power_w:>12.3f}{r.current_a:>14.2f}"
              f"{r.flight_time_min:>14.2f}")
    print("=" * 62)


if __name__ == "__main__":
    _report()
