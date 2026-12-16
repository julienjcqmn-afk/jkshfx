// JKSH DeEss: de-esser. Split or wideband, high-pass or band detection, absolute or relative threshold, lookahead,
// listen to what the detector hears. For the stage: Live (no latency), auto threshold, auto frequency, bleed guard,
// presets and a big reduction readout.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/deess.h"

namespace jksh::des {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  void setStateInformation(const void*, int) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::deess::Params params() const;
  MinMeter gr;  // deepest reduction since the editor last looked (dB)
  std::atomic<float> freq_now{6000}, thr_now{-30};  // what the engine uses right now (auto modes move them)

 private:
  jfx::deess::Engine engine_;
};

}  // namespace jksh::des
