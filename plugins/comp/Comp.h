// JKSH Comp: compressor with five characters, sidechain input and filter, lookahead, parallel mix.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/comp.h"

namespace jksh::cmp {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::comp::Params params() const;
  MinMeter gr;  // deepest gain reduction since the editor last looked (dB)

 private:
  jfx::comp::Engine engine_;
};

}  // namespace jksh::cmp
