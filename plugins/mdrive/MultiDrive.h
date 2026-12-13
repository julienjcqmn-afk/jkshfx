// JKSH MultiDrive: multiband saturation, up to 4 bands, a character and amount per band, 4x oversampled.
#pragma once
#include <juce_dsp/juce_dsp.h>
#include "../../common/Fx.h"
#include "../../dsp/multidrive.h"

namespace jksh::mdr {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::mdrive::Params params() const;

 private:
  std::unique_ptr<juce::dsp::Oversampling<float>> os_;
  jfx::mdrive::Engine engine_;
  int max_block_ = 512;
  // per band: style, drive, mix, level, bypass, solo (raw parameter values, read on the audio thread)
  std::atomic<float>* raw_[jfx::mdrive::kMaxBands][6] = {};
};

}  // namespace jksh::mdr
