#include "MotionDetector.h"

#include <math.h>

namespace {

constexpr size_t kSampleStep = kSampleRateHz / 2;
constexpr size_t kCooldownSamples = 10 * kSampleRateHz;
constexpr unsigned kWindowsToTrigger = 3;
constexpr unsigned kWindowsToRearm = 2;

constexpr float kAccelGPerCount = 0.000122f;
constexpr float kGyroDpsPerCount = 0.035f;
constexpr float kMinimumAccelRmsG = 0.23f;
constexpr float kMinimumGyroRmsDps = 70.0f;

constexpr int kMinimumPeriod = (kSampleRateHz + 7 / 2) / 7;
constexpr int kMaximumPeriod = (kSampleRateHz + 3 / 2) / 3;
constexpr int kMinimumRhythmSpan = 2 * kSampleRateHz;

}

bool MotionDetector::addSample(const ImuSample& sample) {
    samples[nextSample] = sample;
    nextSample = (nextSample + 1) % kWindowSamples;
    if (sampleCount < kWindowSamples) {
        ++sampleCount;
    }
    if (cooldownSamples > 0) {
        --cooldownSamples;
    }

    if (++samplesSinceCheck < kSampleStep) {
        return false;
    }
    samplesSinceCheck = 0;
    if (sampleCount < kWindowSamples) {
        return false;
    }

    if (!hasRhythmicMotion()) {
        matchingWindows = 0;
        if (latched && ++quietWindows >= kWindowsToRearm) {
            latched = false;
        }
        return false;
    }

    quietWindows = 0;
    if (matchingWindows < kWindowsToTrigger) {
        ++matchingWindows;
    }
    if (latched || cooldownSamples > 0 || matchingWindows < kWindowsToTrigger) {
        return false;
    }

    latched = true;
    cooldownSamples = kCooldownSamples;
    return true;
}

void MotionDetector::discardWindow() {
    nextSample = 0;
    sampleCount = 0;
    samplesSinceCheck = 0;
    matchingWindows = 0;
    quietWindows = 0;
}

void MotionDetector::copyWindow(ImuSample (&destination)[kWindowSamples]) const {
    for (size_t i = 0; i < kWindowSamples; ++i) {
        destination[i] = sampleAt(i);
    }
}

const ImuSample& MotionDetector::sampleAt(size_t offset) const {
    return samples[(nextSample + offset) % kWindowSamples];
}

bool MotionDetector::hasRhythmicMotion() const {
    for (size_t axis = 0; axis < 6; ++axis) {
        float sum = 0.0f;
        float sumSquares = 0.0f;
        for (size_t i = 0; i < kWindowSamples; ++i) {
            const float value = sampleAt(i).axes[axis];
            sum += value;
            sumSquares += value * value;
        }

        const float mean = sum / kWindowSamples;
        const float variance = sumSquares / kWindowSamples - mean * mean;
        const float minimumRms = axis < 3
            ? kMinimumAccelRmsG / kAccelGPerCount
            : kMinimumGyroRmsDps / kGyroDpsPerCount;

        if (variance >= minimumRms * minimumRms &&
            hasRegularCycles(axis, mean, 0.35f * sqrtf(variance))) {
            return true;
        }
    }
    return false;
}

bool MotionDetector::hasRegularCycles(size_t axis, float mean, float gate) const {
    bool belowGate = false;
    int lastCrossing = -1;
    int runStart = -1;
    unsigned regularPeriods = 0;

    for (int i = 0; i < static_cast<int>(kWindowSamples); ++i) {
        const float value = sampleAt(i).axes[axis] - mean;
        if (value <= -gate) {
            belowGate = true;
        }
        if (!belowGate || value < gate) {
            continue;
        }

        belowGate = false;
        const int period = i - lastCrossing;
        if (lastCrossing >= 0 && period >= kMinimumPeriod && period <= kMaximumPeriod) {
            ++regularPeriods;
            if (regularPeriods >= 6 && i - runStart >= kMinimumRhythmSpan) {
                return true;
            }
        } else {
            runStart = i;
            regularPeriods = 0;
        }
        lastCrossing = i;
    }
    return false;
}
