// JKSH Drive: saturation (tube, tape, transistor, fuzz), 4x oversampled.
#pragma once
#include <juce_dsp/juce_dsp.h>
#include "../../common/Fx.h"
#include "../../dsp/drive.h"

namespace jksh::drv {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::drive::Params params() const;

 private:
  std::unique_ptr<juce::dsp::Oversampling<float>> os_;
  jfx::drive::Shaper shaper_;
  jfx::drive::Tone tone_;
  void process_chunk(float* const* out, int nch, int n, const jfx::drive::Params&);
  juce::AudioBuffer<float> dry_;      // delay line for the dry signal (mix), as long as the oversampling latency
  juce::AudioBuffer<float> dry_now_;  // the delayed dry signal of the current chunk
  int dry_len_ = 1, dry_w_ = 0, latency_ = 0, max_block_ = 512;
  jfx::Smoothed gain_, mix_;
  int last_style_ = -1;
  double last_drive_ = -1, comp_ = 1;
  bool first_ = true;
};

}  // namespace jksh::drv
