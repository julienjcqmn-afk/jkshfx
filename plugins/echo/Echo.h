// JKSH Echo: tape-style delay with tempo sync, wow and flutter, darkening and saturating repeats, ping-pong, ducking.
#pragma once
#include "../../common/Fx.h"
#include "../../dsp/echo.h"

namespace jksh::ech {

class Processor : public FxProcessor {
 public:
  Processor();
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::echo::Params params(double bpm) const;
  std::atomic<float> time_now{375}, bpm_now{120};  // what the delay actually uses (for the display)

 private:
  jfx::echo::Engine engine_;
  double bpm_ = 120;
};

}  // namespace jksh::ech
