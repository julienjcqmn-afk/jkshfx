// JKSH DeEss: de-esser. Split or wideband, high-pass or band detection, absolute or relative threshold, lookahead,
// listen to what the detector hears.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/deess.h"

namespace jksh::des {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::deess::Params params() const;
  MinMeter gr;  // deepest reduction since the editor last looked (dB)

 private:
  jfx::deess::Engine engine_;
};

}  // namespace jksh::des
