#pragma once

#include <stddef.h>
#include <stdint.h>

constexpr size_t kSampleRateHz = 50;
constexpr uint32_t kSamplePeriodMs = 1000 / kSampleRateHz;
constexpr size_t kWindowSamples = 3 * kSampleRateHz;

struct ImuSample {
    int16_t axes[6];
};

class MotionDetector {
public:
    bool addSample(const ImuSample& sample);
    void discardWindow();
    void copyWindow(ImuSample (&destination)[kWindowSamples]) const;

private:
    const ImuSample& sampleAt(size_t offset) const;
    bool hasRhythmicMotion() const;
    bool hasRegularCycles(size_t axis, float mean, float gate) const;

    ImuSample samples[kWindowSamples]{};
    size_t nextSample = 0;
    size_t sampleCount = 0;
    size_t samplesSinceCheck = 0;
    size_t cooldownSamples = 0;
    unsigned matchingWindows = 0;
    unsigned quietWindows = 0;
    bool latched = false;
};
