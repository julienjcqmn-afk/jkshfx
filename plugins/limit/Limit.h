// JKSH Limit: lookahead brickwall limiter with true-peak detection and loudness metering.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/limiter.h"

namespace jksh::lim {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::limiter::Params params() const;

  MinMeter gr;
  // loudness of the output (LUFS) and its highest true peak (dBTP), updated every block
  std::atomic<float> momentary{-100}, short_term{-100}, integrated{-100}, max_tp{-100};
  std::atomic<bool> reset_loudness{false};

 private:
  jfx::limiter::Engine engine_;
  jfx::limiter::Loudness loud_;
  jfx::limiter::TruePeak tp_meter_;
  float tp_max_ = 0;
};

}  // namespace jksh::lim
