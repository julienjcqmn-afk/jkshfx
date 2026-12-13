// JKSH Filter engine: a resonant filter whose cutoff moves with an LFO and with the input's loudness.
// - Filter: low-pass, high-pass, band-pass, notch or peak; 12 or 24 dB/oct; resonance; drive before the filter.
// - LFO: sine, triangle, saw up, saw down, square, random (smooth steps); rate in Hz (the plug-in turns tempo-synced
//   note lengths into Hz); depth in octaves; the right channel's LFO can run ahead (stereo phase).
// - Envelope follower: louder input moves the cutoff up (or down, with a negative amount), attack and release.
// The cutoff is updated every 16 samples (the filter is a state-variable filter, smooth when retuned).
#pragma once
#include "util.h"

namespace jfx::filt {

enum Type { LowPass, HighPass, BandPass, Notch, Peak };
enum Shape { Sine, Triangle, SawUp, SawDown, Square, Random };

struct Params {
  int type = LowPass, shape = Sine;
  bool steep = true;  // 24 dB/oct (two sections) instead of 12
  double cutoff = 1000, reso = 0.3, drive_db = 0, peak_db = 9;
  double lfo_hz = 1, lfo_depth_oct = 0, lfo_phase_deg = 0;
  double env_depth_oct = 0, env_att_ms = 10, env_rel_ms = 200;
  double mix = 1, output_db = 0;
};

inline double lfo_value(int shape, double ph, double rnd_now) {  // ph 0..1 -> -1..1
  switch (shape) {
    case Triangle: return ph < 0.5 ? 4 * ph - 1 : 3 - 4 * ph;
    case SawUp: return 2 * ph - 1;
    case SawDown: return 1 - 2 * ph;
    case Square: return ph < 0.5 ? 1 : -1;
    case Random: return rnd_now;
    default: return std::sin(2 * kPi * ph);
  }
}

class Engine {
 public:
  static constexpr int kStep = 16;
  void prepare(double sr) {
    sr_ = sr;
    mix_.setup(20, sr); out_.setup(20, sr); drive_.setup(20, sr);
    base_.setup(30, sr / kStep);  // stepped once per retune (every kStep samples)
    reset();
  }
  void reset() {
    for (auto& ch : f_) for (auto& s : ch) s.reset();
    phase_ = 0; env_ = 0; cnt_ = 0;
    rnd_[0] = rnd_[1] = rnd_to_[0] = rnd_to_[1] = 0;
    prev_ph_[0] = prev_ph_[1] = 1;  // so the first retune counts as a new cycle: the random LFO starts moving at once
    first_ = true;
  }
  void set(const Params& p) {
    p_ = p;
    mix_.set(std::clamp(p.mix, 0.0, 1.0));
    out_.set(db_to_gain(p.output_db));
    drive_.set(db_to_gain(std::max(0.0, p.drive_db)));
    base_.set(std::log2(std::clamp(p.cutoff, 20.0, 20000.0)));
    env_att_ = smooth_coef(std::max(0.1, p.env_att_ms), sr_);
    env_rel_ = smooth_coef(std::max(1.0, p.env_rel_ms), sr_);
  }
  // restart the LFO at a phase (0..1), e.g. to line it up with the song position
  void sync_phase(double ph) { phase_ = ph - std::floor(ph); }
  // the cutoff right now per channel (Hz), for the display
  double cutoff_now(int c) const { return now_[c]; }

  void process(float* const* ch, int nch, int n) {
    nch = std::min(nch, 2);
    if (first_) { mix_.reset(mix_.target); out_.reset(out_.target); drive_.reset(drive_.target); base_.reset(base_.target); first_ = false; }
    const double inc = std::max(0.0, p_.lfo_hz) / sr_;
    for (int i = 0; i < n; ++i) {
      if (cnt_ == 0) retune(nch);
      cnt_ = (cnt_ + 1) % kStep;
      // envelope follower on the louder channel
      double lv = 0;
      for (int c = 0; c < nch; ++c) lv = std::max(lv, double(std::abs(ch[c][i])));
      env_ = lv + (env_ - lv) * (lv > env_ ? env_att_ : env_rel_);
      phase_ += inc;
      if (phase_ >= 1) phase_ -= 1;
      const double dr = drive_.next(), mx = mix_.next(), og = out_.next();
      for (int c = 0; c < nch; ++c) {
        const float x = ch[c][i];
        double v = x;
        if (dr > 1.0001) v = std::tanh(v * dr) / dr;  // drive into the filter: quiet parts keep their level, loud ones bend
        v = f_[c][0].tick(float(v), 0);
        if (p_.steep) v = f_[c][1].tick(float(v), 0);
        ch[c][i] = float((x + mx * (v - x)) * og);
      }
    }
  }

 private:
  void retune(int nch) {
    const double b = base_.next();
    const double env_amt = std::clamp((gain_to_db(env_) + 60) / 60, 0.0, 1.0);  // -60..0 dBFS -> 0..1
    for (int c = 0; c < nch; ++c) {
      double ph = phase_ + (c == 1 ? p_.lfo_phase_deg / 360.0 : 0);
      ph -= std::floor(ph);
      // each channel takes its next random value when its own cycle starts again (also after a tempo-sync jump)
      // (a real wrap jumps back by most of a cycle; turning the stereo phase down only moves it a little)
      if (prev_ph_[c] - ph > 0.5) { rnd_[c] = rnd_to_[c]; rnd_to_[c] = rng_.next(); }
      prev_ph_[c] = ph;
      // random: glide from the last value to the next over the first quarter of each cycle (no clicks)
      double rnd = rnd_to_[c];
      if (p_.shape == Random) { const double t = std::min(1.0, ph * 4); rnd = rnd_[c] + (rnd_to_[c] - rnd_[c]) * t; }
      const double oct = lfo_value(p_.shape, ph, rnd) * p_.lfo_depth_oct + env_amt * p_.env_depth_oct;
      const double f = std::clamp(std::exp2(b + oct), 20.0, sr_ * 0.45);
      now_[c] = f;
      const double q = 0.5 + 19.5 * std::pow(std::clamp(p_.reso, 0.0, 1.0), 2.0);  // 0.5 .. 20
      const double q1 = p_.steep && (p_.type == LowPass || p_.type == HighPass) ? std::max(0.54, q * 0.6) : q;
      switch (p_.type) {
        case HighPass: f_[c][0].set(Svf::HighPass, f, q1, 0, sr_); f_[c][1].set(Svf::HighPass, f, 0.54, 0, sr_); break;
        case BandPass: f_[c][0].set(Svf::BandPass, f, std::max(0.5, q), 0, sr_); f_[c][1].set(Svf::BandPass, f, std::max(0.5, q * 0.7), 0, sr_); break;
        case Notch: f_[c][0].set(Svf::Notch, f, std::max(0.5, q * 0.5), 0, sr_); f_[c][1].set(Svf::Notch, f, std::max(0.5, q * 0.5), 0, sr_); break;
        case Peak: f_[c][0].set(Svf::Bell, f, std::max(0.5, q), p_.peak_db, sr_); f_[c][1].set(Svf::Bell, f, 1, 0, sr_); break;
        default: f_[c][0].set(Svf::LowPass, f, q1, 0, sr_); f_[c][1].set(Svf::LowPass, f, 0.54, 0, sr_);
      }
    }
  }
  double sr_ = 48000;
  Params p_;
  Svf f_[2][2];
  Smoothed mix_, out_, drive_, base_;
  Rng rng_{7};
  double phase_ = 0, env_ = 0, env_att_ = 0, env_rel_ = 0, rnd_[2] = {0, 0}, rnd_to_[2] = {0, 0}, prev_ph_[2] = {0, 0}, now_[2] = {1000, 1000};
  int cnt_ = 0;
  bool first_ = true;
};

}  // namespace jfx::filt
