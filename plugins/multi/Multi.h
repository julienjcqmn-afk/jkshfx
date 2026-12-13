// JKSH MultiComp: multiband compressor, up to 4 bands with draggable crossovers, per-band compression, solo and
// bypass, external sidechain.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/multiband.h"

namespace jksh::mbc {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::mb::Params params() const;
  MinMeter gr[jfx::mb::kMaxBands];  // deepest gain reduction per band since the editor last looked (dB)
  double rate() const { return rate_; }

 private:
  jfx::mb::Engine engine_;
  double rate_ = 48000;
  // per band: thr, ratio, att, rel, gain, bypass, solo (raw parameter values, read on the audio thread)
  std::atomic<float>* raw_[jfx::mb::kMaxBands][7] = {};
};

}  // namespace jksh::mbc
