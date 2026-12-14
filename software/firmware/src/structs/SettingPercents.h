#ifndef SOFTWARE_SETTINGPERCENTS_H
#define SOFTWARE_SETTINGPERCENTS_H

#include <optional>

enum class StrokePatterns {
    SimpleStroke,
    TeasingPounding,
    RoboStroke,
    HalfnHalf,
    Deeper,
    StopNGo,
    Insist,
};

struct SettingPercents {
    float speed;
    float stroke;
    float sensation;
    float depth;
    float buffer;
    StrokePatterns pattern;
    float speedKnob;
    std::optional<float> speedBLE = std::nullopt;
    // Force Limit, 0-100 %; 100 is off. Needs an OSSM HAT (services/forceLimit.h).
    float force = 100.0f;
};

#endif  // SOFTWARE_SETTINGPERCENTS_H
