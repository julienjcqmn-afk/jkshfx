// JKSH EQ: 24-band equalizer with a live spectrum; bands are added and shaped on the curve.
#pragma once
#include <juce_dsp/juce_dsp.h>
#include "../../common/Fx.h"
#include "../../dsp/eq.h"
#include "../../dsp/eqmatch.h"

namespace jksh::eqp {

// the newest audio, for the spectrum display (written by the audio thread, read by the editor)
struct Tap {
  static constexpr int kSize = 1 << 14;
  std::array<float, kSize> buf{};
  std::atomic<uint32_t> written{0};
  void push(const float* l, const float* r, int n) {
    uint32_t w = written.load(std::memory_order_relaxed);
    for (int i = 0; i < n; ++i) buf[(w + uint32_t(i)) & (kSize - 1)] = r ? 0.5f * (l[i] + r[i]) : l[i];
    written.store(w + uint32_t(n), std::memory_order_release);
  }
  // copies the last n samples (n <= kSize)
  void latest(float* out, int n) const {
    const uint32_t w = written.load(std::memory_order_acquire);
    for (int i = 0; i < n; ++i) out[i] = buf[(w - uint32_t(n) + uint32_t(i)) & (kSize - 1)];
  }
};

juce::String band_id(int band, const char* what);  // band 0..23 -> "b1_freq" etc.

class Processor : public FxProcessor, private juce::Timer {
 public:
  Processor();
  ~Processor() override { stopTimer(); }
  void prepareToPlay(double sr, int block) override;
  void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;
  juce::AudioProcessorEditor* createEditor() override;
  jfx::eq::BandParams band(int i) const;
  double rate() const { return rate_; }
  Tap pre, post, sc;                // spectra: before / after the EQ, and the sidechain (EQ match reference)
  std::atomic<bool> matching{false};  // EQ match is listening: keep the "before" spectrum coming
  std::array<std::atomic<float>, jfx::eq::kBands> moved{};
  std::atomic<int> listen{-1};      // band being listened to on its own (set by the editor; not saved)
  std::atomic<float> auto_db{0};    // auto gain's correction right now  // each band's dynamic move right now (dB), for the display

 private:
  void timerCallback() override;  // starts linear phase's design thread when it's chosen (message thread)
  jfx::eq::Engine engine_;
  double rate_ = 48000;
  static constexpr size_t kRaw = 14;  // on, type, freq, gain, q, slope, place, dyn, spec, src, range, thr, att, rel
  std::array<std::array<std::atomic<float>*, kRaw>, jfx::eq::kBands> raw_{};
  std::atomic<float>* scale_ = nullptr;
};

}  // namespace jksh::eqp
