// JKSH Gate: gate, expander and ducker with hold, hysteresis, lookahead, sidechain filters and external sidechain.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/gate.h"

namespace jksh::gte {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::gate::Params params() const;
  MinMeter gr;           // deepest gain change since the editor last looked (dB)
  Meter det_peak;        // detector level (linear)
  std::atomic<bool> open{false};

 private:
  jfx::gate::Engine engine_;
};

}  // namespace jksh::gte
