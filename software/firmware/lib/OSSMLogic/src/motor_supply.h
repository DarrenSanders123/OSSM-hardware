#pragma once

// Motor supply window for decisions based on the AIM drive's measured
// voltage. The drive raises its own alarm on a real undervoltage; this only
// rejects a missing or failing supply. The floor leaves room for a 20 V
// supply that reads or sags slightly below its nominal voltage.
namespace motor_supply {

constexpr float minimumVolts = 18.0f;
constexpr float maximumVolts = 36.0f;

inline bool healthy(float volts) { return volts >= minimumVolts && volts <= maximumVolts; }

}  // namespace motor_supply
