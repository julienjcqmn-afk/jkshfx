// JKSH Verb: algorithmic reverb (room, hall, plate).
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/verb.h"

namespace jksh::rvb {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::verb::Params params() const;

 private:
  jfx::verb::Engine engine_;
};

}  // namespace jksh::rvb
