// pedal-dsp — combined transpose and MOMMY pitch stage
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Tre Suite puts the ±12-semitone transpose and the expression MOMMY pedal
// through one SOLA stage, so the front of the chain pays one ~50 ms latency
// instead of two.  FATTY sweeps 0…-12 with a dry/wet mix, RAZOR 1 sweeps
// 0…+12 and RAZOR 2 0…+24.
//
// The shifter is always running, including in bypass, at unison.  That keeps
// the latency constant when the pedal or mode changes; the host compensates
// one fixed value.

#pragma once

#include <algorithm>
#include <cmath>

#include "pitch_tracker.hpp"
#include "sola.hpp"

namespace stomp::modules {

namespace mommydetail {
inline float clamp01(float x) noexcept {
  return std::min(std::max(x, 0.0f), 1.0f);
}
constexpr int kFatty = 0;
constexpr int kRazor1 = 1;
constexpr int kRazor2 = 2;
} // namespace mommydetail

struct PitchMommyControls {
  int transpose = 0;   // -12…+12 semitones
  int mode = 0;        // FATTY, RAZOR 1, RAZOR 2
  float pedal = 0.0f;  // expression treadle, 0…1
  float mix = 0.5f;    // FATTY dry/wet; ignored by the RAZOR modes
  float glide = 0.15f; // 5…300 ms
  bool bypass = false;
};

class PitchMommy {
public:
  void prepare(float sampleRate) noexcept {
    sr_ = sampleRate > 0.0f ? sampleRate : 48000.0f;
    // 50 ms read window, 4 ms minimum delay, 6 ms raised-cosine splice fade.
    shifter_.prepare(sr_, 50.0f, 4.0f, 6.0f);
    // The dry side of FATTY must line up with the wet latency; otherwise the
    // mix is a slapback rather than a detune.
    shifter_.setDryDelaySamples(shifter_.maxDelaySamples());
    tracker_.prepare(sr_, 40.0f, 500.0f);
    c_ = PitchMommyControls{};
    dirty_ = true;
    reset();
  }

  void setControls(const PitchMommyControls& c) noexcept {
    c_ = c;
    dirty_ = true;
  }

  inline void process(float& l, float& r) noexcept {
    update();

    tracker_.process(0.5f * (l + r));
    if (!c_.bypass && tracker_.valid()) {
      const float period = tracker_.periodSamples();
      // Whole-period splices keep low notes from beating.  The correlation
      // pass still refines the jump inside that window.
      shifter_.setPeriodSamples(period);
      shifter_.setSpliceSamples(period);
    } else {
      shifter_.setPeriodSamples(0.0f);
      shifter_.setSpliceSamples(sr_ * 0.010f);
    }

    const float dryL = shifter_.dryLeft();
    const float dryR = shifter_.dryRight();
    shifter_.process(l, r);
    const float mix = c_.bypass ? 1.0f : mix_;
    if (mix < 0.999f) {
      l = dryL + (l - dryL) * mix;
      r = dryR + (r - dryR) * mix;
    }
  }

  void reset() noexcept {
    tracker_.reset();
    shifter_.reset();
    dirty_ = true;
  }

  int latencySamples() const noexcept { return shifter_.latencySamples(); }

  // Current total interval, for the UI and tests.
  float intervalSemitones() const noexcept {
    return static_cast<float>(c_.transpose) + interval_;
  }

  int mode() const noexcept { return c_.mode; }
  bool bypassed() const noexcept { return c_.bypass; }

private:
  void update() noexcept {
    if (!dirty_) return;
    dirty_ = false;

    const float pedal = mommydetail::clamp01(c_.pedal);
    float semis = static_cast<float>(c_.transpose);
    float mix = mommydetail::clamp01(c_.mix);

    switch (std::clamp(c_.mode, mommydetail::kFatty,
                       mommydetail::kRazor2)) {
      case mommydetail::kRazor1:
        semis += 12.0f * pedal;
        mix = 1.0f;
        break;
      case mommydetail::kRazor2:
        semis += 24.0f * pedal;
        mix = 1.0f;
        break;
      case mommydetail::kFatty:
      default:
        semis += -12.0f * pedal;
        break;
    }
    if (c_.bypass) {
      // Pedal bypass kills the expression interval only.  The global
      // transpose stays in circuit so the header knob keeps working with the
      // MOMMY switched off.
      semis = static_cast<float>(c_.transpose);
      mix = 1.0f;
    }

    interval_ = semis - static_cast<float>(c_.transpose);
    mix_ = mix;

    const float ratio =
        std::pow(2.0f, std::max(-24.0f, std::min(24.0f, semis)) / 12.0f);
    const float glideSeconds =
        0.005f + 0.295f * mommydetail::clamp01(c_.glide);
    shifter_.setRatio(ratio, glideSeconds);
  }

  float sr_ = 48000.0f;
  bool dirty_ = true;
  float interval_ = 0.0f;
  float mix_ = 0.5f;
  PitchMommyControls c_;
  SolaShifter shifter_;
  PitchTracker tracker_;
};

} // namespace stomp::modules
