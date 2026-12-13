// JKSH EQ engine: up to 24 bands, each a bell, shelf, cut, notch, band pass or tilt, on stereo / left / right /
// mid / side. Changes glide (no clicks); a band turned on or off fades in 10 ms.
// Dynamic bands (bell, shelves, tilt) move their gain with the level in the band (or in the sidechain), up to
// their range. In spectral mode (bell and shelves) that movement happens per frequency slice instead (spectral.h).
#pragma once
#include "util.h"
#include "spectral.h"

namespace jfx::eq {

constexpr int kBands = 24;
enum Type { Bell, LowShelf, HighShelf, LowCut, HighCut, Notch, BandPass, Tilt, AllPass, kTypes };  // new types: at the end
enum Place { Stereo, Left, Right, Mid, Side, kPlaces };
constexpr int kSlopes[] = {6, 12, 18, 24, 36, 48, 72, 96, 192};  // dB per octave, for the cuts; 192 = "Brickwall"
constexpr int kNumSlopes = 9;

struct BandParams {
  bool on = false;
  int type = Bell;
  double freq = 1000, gain = 0, q = 0.7071;
  int slope = 1;  // index in kSlopes
  int place = Stereo;
  // dynamics
  bool dyn = false, spec = false, sidechain = false;
  double range = -6, thr = -30, att = 10, rel = 100;  // dB, dB, ms, ms
  bool operator==(const BandParams& o) const {
    return on == o.on && type == o.type && freq == o.freq && gain == o.gain && q == o.q && slope == o.slope &&
           place == o.place;
  }
};

inline bool can_dyn(int type) { return type == Bell || type == LowShelf || type == HighShelf || type == Tilt; }
inline bool can_spec(int type) { return type == Bell || type == LowShelf || type == HighShelf; }

// the filters of one band (a steep cut is several sections)
struct BandFilter {
  int nsec = 0;
  bool first = false;  // an extra 6 dB/oct section
  FirstOrder op;
  Svf sec[16];
  double out_gain = 1;

  void design(int type, double freq, double gain, double q, int slope, double sr, const FitGrid* grid = nullptr) {
    first = false; nsec = 0; out_gain = 1;
    switch (type) {
      // every section follows the analog curve up to the top of the range (set_matched: no cramping)
      case Bell: set_matched(sec[0], Svf::Bell, freq, q, gain, sr, grid); nsec = 1; break;
      case LowShelf: set_matched(sec[0], Svf::LowShelf, freq, q, gain, sr, grid); nsec = 1; break;
      case HighShelf: set_matched(sec[0], Svf::HighShelf, freq, q, gain, sr, grid); nsec = 1; break;
      case Notch: set_matched(sec[0], Svf::Notch, freq, q, 0, sr, grid); nsec = 1; break;
      case BandPass: set_matched(sec[0], Svf::BandPass, freq, q, 0, sr, grid); nsec = 1; break;
      case AllPass:  // only the phase turns (the bilinear all-pass is exactly flat)
        sec[0].set(Svf::AllPass, freq, q, 0, sr); nsec = 1; break;
      case Tilt:  // +gain/2 above, -gain/2 below the frequency
        set_matched(sec[0], Svf::HighShelf, freq, q, gain, sr, grid); nsec = 1; out_gain = db_to_gain(-gain / 2); break;
      case LowCut: case HighCut: {
        const int order = kSlopes[std::clamp(slope, 0, kNumSlopes - 1)] / 6;
        const bool hp = type == LowCut;
        if (order % 2) { first = true; op.set(hp, freq, sr); }
        nsec = order / 2;
        // Butterworth sections; the user's Q (0.707 = flat) sets the resonance of the sharpest section
        for (int i = 0; i < nsec; ++i) {
          const double theta = kPi * (2.0 * (i + 1) - 1) / (2.0 * order);
          double qi = order == 1 ? 0.7071 : 1.0 / (2.0 * std::cos(theta));
          if (i == nsec - 1) qi *= q / 0.7071;
          set_matched(sec[i], hp ? Svf::HighPass : Svf::LowPass, freq, qi, 0, sr, grid);
        }
        break;
      }
      default: break;
    }
  }
  inline float tick(float x, int c) {
    if (first) x = op.tick(x, c);
    for (int i = 0; i < nsec; ++i) x = sec[i].tick(x, c);
    return float(x * out_gain);
  }
  void reset() { op.reset(); for (auto& s : sec) s.reset(); }
  std::complex<double> response(double f, double sr) const {
    std::complex<double> h = out_gain;
    if (first) h *= op.response(f, sr);
    for (int i = 0; i < nsec; ++i) h *= sec[i].response(f, sr);
    return h;
  }
};

// response of one band with these settings (for the display)
inline std::complex<double> band_response(const BandParams& b, double f, double sr) {
  BandFilter bf;
  bf.design(b.type, b.freq, b.gain, b.q, b.slope, sr);
  return bf.response(f, sr);
}

}  // namespace jfx::eq
#include "linphase.h"
namespace jfx::eq {

class Engine {
 public:
  void prepare(double sr) {
    sr_ = sr;
    if (lin_.started() && lin_.rate() != sr) lin_.stop();  // made for another rate: started again when needed
    grid_.init(sr);
    for (auto& b : bands_) {
      b.lfreq.setup(25, sr / kStep); b.gain.setup(25, sr / kStep); b.lq.setup(25, sr / kStep);
      b.mix.setup(10, sr);
      b.ready = false;
    }
    stage_.prepare(sr);
    stage_on_ = false; sel_ = 0; warm_ = 0;
    out_.setup(20, sr);
    if (!started_) out_.reset(out_.target ? out_.target : 1.0);
    reset();
  }
  void reset() {
    for (auto& b : bands_) {
      b.filt.reset();
      b.det.reset(); b.det_sc.reset(); b.det2.reset(); b.det_sc2.reset();
      b.env = 0; b.dyn_db = 0;
    }
    stage_.reset();
    if (lin_.started()) lin_.reset();
  }
  // call after prepare() and the first set_band()s: a spectral band that is already on starts in the spectral path
  // right away (at playback start the host compensates the latency, so no switch-over fade is wanted)
  void settle() {
    if (any_spec()) { stage_.reset(); stage_on_ = true; sel_ = 1; warm_ = 0; }
    else { stage_on_ = false; sel_ = 0; warm_ = 0; }
    // linear phase that is already chosen starts right away, with filters for the current curve
    if (want_mode_ > 0 && lin_.started()) {
      lin_.reset();
      wanted_bands(req_);
      lin_.design_now(req_, lin::taps_for(sr_, want_mode_));
      req_taps_ = lin::taps_for(sr_, want_mode_);
      eff_mode_ = want_mode_;
    } else {
      eff_mode_ = 0;
    }
    switching_ = false; mfade_ = 1;
  }
  // phase mode: 0 zero latency (analog-matched filters), 1 linear phase (low latency), 2 linear phase (high quality)
  void set_phase_mode(int m) { want_mode_ = std::clamp(m, 0, 2); }
  int phase_mode() const { return eff_mode_; }
  // starts linear phase's design thread (allocates: call from prepare or the message thread, never from process)
  void start_linear() { if (!lin_.started() || lin_.rate() != sr_) lin_.start(sr_); }
  // latency the host should compensate: one spectral frame while any band is spectral
  int latency() const {
    return (eff_mode_ > 0 ? lin_.latency(lin::taps_for(sr_, eff_mode_)) : 0) + (any_spec() ? stage_.latency() : 0);
  }
  // how far a band is moved by its dynamics right now (dB; for the display)
  double moved_db(int i) const {
    const Band& b = bands_[size_t(i)];
    if (!b.want.on || !b.want.dyn) return 0;
    return b.want.spec && can_spec(b.want.type) ? stage_.moved_db(i) : b.dyn_db;
  }
  void set_band(int i, const BandParams& p) { bands_[i].want = p; }
  void set_output_db(double db) { user_out_db_ = db; out_.set(db_to_gain(db + auto_db_)); }
  // auto gain: the output follows the curve so the overall loudness stays about the same (dynamics excluded)
  void set_auto_gain(bool on) { auto_on_ = on; }
  double auto_gain_db() const { return auto_db_; }
  // listen to one band on its own (-1: off): what the band works on, filtered out of the result
  void set_listen(int band) { listen_ = band; }

  // channels: 1 or 2; processes in place; sc: the sidechain (null when there is none)
  void process(float* const* ch, int nch, int n, const float* const* sc = nullptr, int nsc = 0) {
    if (!started_) { out_.reset(out_.target); started_ = true; }
    phase_switch_check();
    if (eff_mode_ > 0) {  // linear phase: the static curve as one FIR; below, only the dynamic moves remain as filters
      const int taps = lin::taps_for(sr_, eff_mode_);
      BandParams now[kBands];
      wanted_bands(now);
      bool changed = taps != req_taps_;
      for (int i = 0; i < kBands && !changed; ++i) changed = !(now[i] == req_[i]);
      if (changed) { std::copy(now, now + kBands, req_); req_taps_ = taps; lin_.request(req_, taps); }
      lin_.process(ch[0], nch > 1 ? ch[1] : nullptr, n);
    }
    for (int pos = 0; pos < n; pos += kStep) {
      const int m = std::min(kStep, n - pos);
      update();
      for (auto& b : bands_) {
        if (!b.active()) continue;
        float* L = ch[0] + pos;
        float* R = nch > 1 ? ch[1] + pos : nullptr;
        const int place = b.cur.place;
        const bool dyn_iir = b.want.dyn && can_dyn(b.cur.type) && !(b.want.spec && can_spec(b.cur.type));
        if (dyn_iir)
          detect(b, L, R, sc && nsc > 0 ? sc[0] + pos : nullptr, sc && nsc > 1 ? sc[1] + pos : nullptr, m);
        else
          b.dyn_db = 0;
        if (eff_mode_ > 0 && !dyn_iir) continue;  // linear phase: the FIR already did this band
        for (int i = 0; i < m; ++i) {
          const double w = b.mix.next();
          if (!R) {  // mono: everything but side applies to the one channel
            if (place != Side) L[i] = float(L[i] + w * (b.filt.tick(L[i], 0) - L[i]));
            continue;
          }
          switch (place) {
            case Stereo:
              L[i] = float(L[i] + w * (b.filt.tick(L[i], 0) - L[i]));
              R[i] = float(R[i] + w * (b.filt.tick(R[i], 1) - R[i]));
              break;
            case Left: L[i] = float(L[i] + w * (b.filt.tick(L[i], 0) - L[i])); break;
            case Right: R[i] = float(R[i] + w * (b.filt.tick(R[i], 1) - R[i])); break;
            default: {
              double mid = 0.5 * (L[i] + R[i]), side = 0.5 * (L[i] - R[i]);
              if (place == Mid) mid += w * (b.filt.tick(float(mid), 0) - mid);
              else side += w * (b.filt.tick(float(side), 0) - side);
              L[i] = float(mid + side); R[i] = float(mid - side);
            }
          }
        }
      }
    }
    spectral(ch, nch, n, sc, nsc);
    listen(ch, nch, n);
    auto_gain(n);
    // output volume last (so it never changes what the dynamics hear)
    for (int c = 0; c < nch; ++c) {
      Smoothed o = out_;
      for (int i = 0; i < n; ++i) ch[c][i] *= float(o.next());
      if (c == nch - 1) out_ = o;
    }
    phase_switch_fade(ch, nch, n);
  }

 private:
  static constexpr int kStep = 16;  // coefficients are updated every 16 samples
  struct Band {
    BandParams want, cur;
    BandFilter filt;
    Smoothed lfreq, gain, lq, mix;
    bool ready = false;
    // dynamics: a detector filter at the band (own signal and sidechain), the level, the current move
    Svf det, det_sc, det2, det_sc2;  // band-pass detection runs through two sections (steeper: hears its own band)
    double env = 0, dyn_db = 0, designed_dyn = 0;
    bool active() const { return mix.value > 1e-6 || mix.target > 0; }
  };

  // the band's region as a filter, for listening to it
  void listen(float* const* ch, int nch, int n) {
    if (listen_ < 0 || listen_ >= kBands || !bands_[size_t(listen_)].want.on) { listening_ = -1; return; }
    const Band& b = bands_[size_t(listen_)];
    if (listening_ != listen_) { lf_[0].reset(); lf_[1].reset(); listening_ = listen_; }
    Svf::Type t = Svf::BandPass;
    double q = std::clamp(b.cur.q, 0.3, 12.0);
    switch (b.cur.type) {
      case LowShelf: case LowCut: t = Svf::LowPass; q = 0.7071; break;  // what it shapes / removes
      case HighShelf: case HighCut: t = Svf::HighPass; q = 0.7071; break;
      default: break;
    }
    for (auto& f : lf_) f.set(t, b.cur.freq, q, 0, sr_);
    for (int c = 0; c < nch; ++c)
      for (int i = 0; i < n; ++i) ch[c][i] = lf_[c == 0 ? 0 : 1].tick(ch[c][i], c);
  }

  // auto gain: pink-noise loudness of the static curve (48 points, 30 Hz - 16 kHz), re-measured every 1024 samples
  void auto_gain(int n) {
    if (!auto_on_) {
      if (auto_db_ != 0) { auto_db_ = 0; out_.set(db_to_gain(user_out_db_)); }
      return;
    }
    since_auto_ += n;
    if (since_auto_ < 1024 && auto_ready_) return;
    since_auto_ = 0;
    auto_ready_ = true;
    double sum_lin = 0;
    constexpr int kP = 48;
    BandFilter* bf = auto_bf_;
    int on[kBands], non = 0;
    for (int i = 0; i < kBands; ++i) {
      const Band& b = bands_[size_t(i)];
      if (!b.want.on || b.want.place == Side) continue;
      bf[non].design(b.want.type, b.want.freq, b.want.gain, b.want.q, b.want.slope, sr_, &grid_);
      on[non++] = i;
    }
    for (int k = 0; k < kP; ++k) {
      const double f = 30 * std::pow(16000.0 / 30, k / double(kP - 1));
      double db = 0;
      for (int j = 0; j < non; ++j) {
        const int pl = bands_[size_t(on[j])].want.place;
        db += (pl == Left || pl == Right ? 0.5 : 1.0) * gain_to_db(std::abs(bf[j].response(f, sr_)));
      }
      sum_lin += db_to_gain(2 * std::clamp(db, -60.0, 30.0));  // power
    }
    auto_db_ = std::clamp(-0.5 * gain_to_db(sum_lin / kP), -24.0, 24.0);
    out_.set(db_to_gain(user_out_db_ + auto_db_));
  }

  // switching phase mode while playing: fade out (5 ms), switch, fade back in (the delay changes in between)
  void phase_switch_check() {
    if (want_mode_ == eff_mode_ || switching_) return;
    if (want_mode_ > 0) {
      if (!lin_.started()) return;  // the design thread is being started (message thread)
      const int taps = lin::taps_for(sr_, want_mode_);
      if (!lin_.has(taps)) {
        if (req_taps_ != taps) { wanted_bands(req_); req_taps_ = taps; lin_.request(req_, taps); }
        return;  // wait for the filters
      }
    }
    switching_ = true;
  }
  void phase_switch_fade(float* const* ch, int nch, int n) {
    if (!switching_ && mfade_ >= 1) return;
    const double step = 1.0 / (0.005 * sr_);
    for (int i = 0; i < n; ++i) {
      mfade_ = switching_ ? std::max(0.0, mfade_ - step) : std::min(1.0, mfade_ + step);
      for (int c = 0; c < nch; ++c) ch[c][i] *= float(mfade_);
    }
    if (switching_ && mfade_ <= 0) {
      eff_mode_ = want_mode_;
      switching_ = false;
      if (eff_mode_ > 0) lin_.reset();
      for (auto& b : bands_) { b.filt.reset(); b.designed_dyn = 1e9; }  // redesign for the new mode
    }
  }
  void wanted_bands(BandParams* out) const {
    for (int i = 0; i < kBands; ++i) out[i] = bands_[size_t(i)].want;
  }

  bool any_spec() const {
    for (const auto& b : bands_)
      if (b.want.on && b.want.dyn && b.want.spec && can_spec(b.want.type)) return true;
    return false;
  }

  // the level in the band over this chunk -> how far the band moves (used from the next chunk on)
  void detect(Band& b, const float* L, const float* R, const float* sL, const float* sR, int m) {
    const BandParams& w = b.want;
    if (w.sidechain && !sL) { b.dyn_db = 0; b.env = 0; return; }  // no sidechain connected: the band rests
    const Svf::Type dt = b.cur.type == LowShelf ? Svf::LowPass : (b.cur.type == HighShelf || b.cur.type == Tilt) ? Svf::HighPass : Svf::BandPass;
    const double q = std::clamp(b.cur.q, 0.3, 10.0);
    Svf& d1 = w.sidechain ? b.det_sc : b.det;
    Svf& d2 = w.sidechain ? b.det_sc2 : b.det2;
    d1.set(dt, b.cur.freq, dt == Svf::BandPass ? q : 0.7071, 0, sr_);
    d2.set(dt, b.cur.freq, dt == Svf::BandPass ? q : 0.7071, 0, sr_);
    const bool two = dt == Svf::BandPass;
    struct D {
      Svf &a, &b; bool two;
      float tick(float x, int c) { const float y = a.tick(x, c); return two ? b.tick(y, c) : y; }
    } d{d1, d2, two};
    const double ac = smooth_coef(std::max(w.att, 0.05), sr_), rc = smooth_coef(std::max(w.rel, 1.0), sr_);
    const int place = b.cur.place;
    double env = b.env;
    for (int i = 0; i < m; ++i) {
      double lv;
      if (w.sidechain) {
        lv = std::abs(d.tick(sR ? 0.5f * (sL[i] + sR[i]) : sL[i], 0));
      } else if (!R) {
        lv = std::abs(d.tick(L[i], 0));
      } else {
        switch (place) {
          case Left: lv = std::abs(d.tick(L[i], 0)); break;
          case Right: lv = std::abs(d.tick(R[i], 0)); break;
          case Mid: lv = std::abs(d.tick(0.5f * (L[i] + R[i]), 0)); break;
          case Side: lv = std::abs(d.tick(0.5f * (L[i] - R[i]), 0)); break;
          default: lv = std::max(std::abs(d.tick(L[i], 0)), std::abs(d.tick(R[i], 1)));  // linked
        }
      }
      env = lv + (env - lv) * (lv > env ? ac : rc);
    }
    b.env = env < 1e-12 ? 0 : env;
    b.dyn_db = spec::dyn_move(gain_to_db(b.env), w.thr, w.range);
  }

  // the spectral stage: runs while any band is spectral; switching it on or off crossfades (5 ms) after it has
  // filled up, so there's no gap
  void spectral(float* const* ch, int nch, int n, const float* const* sc, int nsc) {
    const bool want = any_spec();
    for (int i = 0; i < eq::kBands; ++i) {
      const Band& b = bands_[size_t(i)];
      spec::BandSpec s;
      s.on = want && b.active() && b.want.dyn && b.want.spec && can_spec(b.cur.type);
      s.amount = b.mix.value;  // fades with the band when it's switched off or on
      s.shape = b.cur.type == LowShelf ? spec::LowShelf : b.cur.type == HighShelf ? spec::HighShelf : spec::Bell;
      s.place = b.cur.place; s.sidechain = b.want.sidechain;
      s.freq = b.cur.freq; s.q = b.cur.q; s.thr = b.want.thr; s.range = b.want.range;
      s.att_ms = b.want.att; s.rel_ms = b.want.rel;
      stage_.set_band(i, s);
    }
    if (want && !stage_on_) { stage_.reset(); stage_on_ = true; warm_ = stage_.latency(); }
    if (!stage_on_) return;
    const double step = 1.0 / (0.005 * sr_);
    float dl[256], dr[256];
    for (int pos = 0; pos < n; pos += 256) {
      const int m = std::min(256, n - pos);
      float* L = ch[0] + pos;
      float* R = nch > 1 ? ch[1] + pos : nullptr;
      std::copy(L, L + m, dl);
      if (R) std::copy(R, R + m, dr);
      stage_.process(L, R, sc && nsc > 0 ? sc[0] + pos : nullptr, sc && nsc > 1 ? sc[1] + pos : nullptr, m);
      for (int i = 0; i < m; ++i) {
        if (warm_ > 0) --warm_;
        else sel_ = want ? std::min(1.0, sel_ + step) : std::max(0.0, sel_ - step);
        if (sel_ < 1) {
          L[i] = float(sel_ * L[i] + (1 - sel_) * dl[i]);
          if (R) R[i] = float(sel_ * R[i] + (1 - sel_) * dr[i]);
        }
      }
    }
    if (!want && sel_ <= 0) stage_on_ = false;
  }
  void update() {
    for (auto& b : bands_) {
      const BandParams& w = b.want;
      if (!b.ready) {
        b.lfreq.reset(std::log(w.freq)); b.gain.reset(w.gain); b.lq.reset(std::log(w.q));
        b.mix.reset(w.on ? 1 : 0);
        b.cur = w;
        b.filt.design(w.type, w.freq, w.gain, w.q, w.slope, sr_, &grid_);
        b.designed_dyn = 0;
        b.ready = true;
        continue;
      }
      b.mix.set(w.on ? 1 : 0);
      if (!b.active()) {  // silent band: jump straight to the new settings
        if (!(b.cur == w)) {
          b.lfreq.reset(std::log(w.freq)); b.gain.reset(w.gain); b.lq.reset(std::log(w.q));
          b.cur = w; b.filt.reset();
          b.filt.design(w.type, w.freq, w.gain, w.q, w.slope, sr_, &grid_);
          b.dyn_db = b.designed_dyn = 0; b.env = 0;
        }
        continue;
      }
      const bool shape = w.type != b.cur.type || w.slope != b.cur.slope || w.place != b.cur.place;
      if (w.place != b.cur.place) b.filt.reset();
      b.cur.type = w.type; b.cur.slope = w.slope; b.cur.place = w.place; b.cur.on = w.on;
      b.lfreq.set(std::log(w.freq)); b.gain.set(w.gain); b.lq.set(std::log(w.q));
      const bool moving = !b.lfreq.settled() || !b.gain.settled() || !b.lq.settled();
      if (moving) { b.cur.freq = std::exp(b.lfreq.next()); b.cur.gain = b.gain.next(); b.cur.q = std::exp(b.lq.next()); }
      const double dyn = can_dyn(b.cur.type) ? b.dyn_db : 0;
      if (shape || moving || std::abs(dyn - b.designed_dyn) > 0.01) {
        // linear phase: the band's filter only carries its dynamic move (the FIR has the static curve)
        b.filt.design(b.cur.type, b.cur.freq, eff_mode_ > 0 ? dyn : b.cur.gain + dyn, b.cur.q, b.cur.slope, sr_, &grid_);
        b.designed_dyn = dyn;
      }
    }
  }
  double sr_ = 48000;
  bool started_ = false;
  Band bands_[kBands];
  Smoothed out_{1, 1, 0};
  double user_out_db_ = 0, auto_db_ = 0;
  bool auto_on_ = false, auto_ready_ = false;
  int since_auto_ = 0, listen_ = -1, listening_ = -1;
  Svf lf_[2];
  FitGrid grid_;
  lin::Stage lin_;
  int want_mode_ = 0, eff_mode_ = 0, req_taps_ = 0;
  bool switching_ = false;
  double mfade_ = 1;
  BandParams req_[kBands];
  BandFilter auto_bf_[kBands];
  spec::Stage stage_;
  bool stage_on_ = false;
  double sel_ = 0;  // 0 = straight output, 1 = through the spectral stage
  int warm_ = 0;
};

}  // namespace jfx::eq
