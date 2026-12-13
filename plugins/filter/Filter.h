// JKSH Filter: resonant filter (low-pass, high-pass, band-pass, notch, peak) moved by an LFO (free or synced to the
// song) and an envelope follower.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/filter.h"

namespace jksh::flt {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::filt::Params params() const;
  std::atomic<float> cutoff_now[2];  // Hz, for the display
  double rate() const { return rate_; }
  static double beats_per_cycle(int note);  // the synced LFO lengths, in quarter notes

 private:
  jfx::filt::Engine engine_;
  double rate_ = 48000;
  std::atomic<double> bpm_{120};  // from the host (audio thread), read by the display too
};

}  // namespace jksh::flt
