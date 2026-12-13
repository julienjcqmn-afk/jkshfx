// Spectral dynamics for JKSH EQ: a band in spectral mode works on every small slice of frequencies inside it
// separately (short-time Fourier transform, 75% overlap). Only the slices that rise above the threshold move, so a
// resonance is pushed down while the rest of the band is left alone. Detection comes from the track itself (on the
// band's channels: stereo, left, right, mid or side) or from the sidechain. Latency: one frame (1024 samples at
// 44.1/48 kHz, about 21-23 ms; the frame grows with the sample rate so the time stays the same).
#pragma once
#include "util.h"
#include <array>

namespace jfx::spec {

// how far a dynamic band moves for a level (dB) against its threshold: half of the overshoot (2:1), soft 6 dB knee,
// at most the range (negative range: cut when loud; positive: boost when loud)
inline double dyn_move(double level_db, double thr, double range) {
  const double over = level_db - thr, W = 6;
  double a = over <= -W / 2 ? 0 : over >= W / 2 ? over : (over + W / 2) * (over + W / 2) / (2 * W);
  a *= 0.5;
  return range < 0 ? -std::min(-range, a) : std::min(range, a);
}

// iterative radix-2 complex FFT (sizes set at prepare; no allocation while running)
class Fft {
 public:
  void setup(int n) {
    n_ = n;
    rev_.assign(size_t(n), 0);
    int bits = 0;
    while ((1 << bits) < n) ++bits;
    for (int i = 0; i < n; ++i) {
      int r = 0;
      for (int b = 0; b < bits; ++b) r |= ((i >> b) & 1) << (bits - 1 - b);
      rev_[size_t(i)] = r;
    }
    tw_.resize(size_t(n / 2));
    for (int i = 0; i < n / 2; ++i) tw_[size_t(i)] = std::polar(1.0, -2 * kPi * i / n);
  }
  // in place; inverse is unscaled (divide by n yourself)
  void run(std::complex<double>* x, bool inverse) const {
    for (int i = 0; i < n_; ++i)
      if (i < rev_[size_t(i)]) std::swap(x[i], x[rev_[size_t(i)]]);
    for (int len = 2; len <= n_; len <<= 1) {
      const int half = len / 2, step = n_ / len;
      for (int i = 0; i < n_; i += len)
        for (int j = 0; j < half; ++j) {
          std::complex<double> w = tw_[size_t(j * step)];
          if (inverse) w = std::conj(w);
          const std::complex<double> t = w * x[i + j + half];
          x[i + j + half] = x[i + j] - t;
          x[i + j] += t;
        }
    }
  }

 private:
  int n_ = 0;
  std::vector<int> rev_;
  std::vector<std::complex<double>> tw_;
};

enum Place { Stereo, Left, Right, Mid, Side };
enum Shape { Bell, LowShelf, HighShelf };

struct BandSpec {
  bool on = false;
  int shape = Bell, place = Stereo;
  bool sidechain = false;
  double freq = 1000, q = 1, thr = -30, range = -6, att_ms = 10, rel_ms = 100;
  double amount = 1;  // 0..1: the band fading in or out
};

class Stage {
 public:
  static constexpr int kMaxBands = 24;

  void prepare(double sr) {
    sr_ = sr;
    n_ = sr <= 50000 ? 1024 : sr <= 100000 ? 2048 : 4096;
    hop_ = n_ / 4;
    bins_ = n_ / 2 + 1;
    fft_.setup(n_);
    win_.resize(size_t(n_));
    double sum = 0;
    for (int i = 0; i < n_; ++i) {
      win_[size_t(i)] = std::sqrt(0.5 - 0.5 * std::cos(2 * kPi * i / n_));  // sqrt-Hann, analysis and synthesis
      sum += win_[size_t(i)];
    }
    level_norm_ = 2 / sum;  // a sine of amplitude A reads A in its bin
    for (auto* v : {&inL_, &inR_, &inS_, &outL_, &outR_}) v->assign(size_t(n_), 0.0);
    for (auto* v : {&qL_, &qR_, &qS_}) v->assign(size_t(hop_), 0.0);
    buf_.assign(size_t(n_), {});
    sbuf_.assign(size_t(n_), {});
    XL_.assign(size_t(bins_), {});
    XR_.assign(size_t(bins_), {});
    for (auto* v : {&gL_, &gR_, &gM_, &gS_, &tmp_}) v->assign(size_t(bins_), 0.0);
    for (auto& b : bands_) {
      b.env.assign(size_t(bins_), -120.0);
      b.weight.assign(size_t(bins_), 0.0);
      b.wfreq = -1;
    }
    reset();
  }
  void reset() {
    for (auto* v : {&inL_, &inR_, &inS_, &outL_, &outR_, &qL_, &qR_, &qS_}) std::fill(v->begin(), v->end(), 0.0);
    for (auto& b : bands_) { std::fill(b.env.begin(), b.env.end(), -120.0); b.moved = 0; }
    pos_ = 0;
  }
  int latency() const { return n_; }
  void set_band(int i, const BandSpec& s) { bands_[size_t(i)].want = s; }
  double moved_db(int i) const { return bands_[size_t(i)].moved; }  // the band's deepest move right now (display)

  // in place; R may be null (mono); sidechain channels may be null (no sidechain: those bands rest)
  void process(float* L, float* R, const float* scL, const float* scR, int n) {
    for (int i = 0; i < n; ++i) {
      const double yl = outL_[size_t(pos_)], yr = outR_[size_t(pos_)];
      qL_[size_t(pos_)] = L[i];
      qR_[size_t(pos_)] = R ? R[i] : 0.0f;
      qS_[size_t(pos_)] = scL ? (scR ? 0.5 * (scL[i] + scR[i]) : scL[i]) : 0.0;
      L[i] = float(yl);
      if (R) R[i] = float(yr);
      if (++pos_ == hop_) {
        has_sc_ = scL != nullptr;
        frame(R != nullptr);
        pos_ = 0;
      }
    }
  }

 private:
  struct Band {
    BandSpec want;
    std::vector<double> env, weight;  // per-bin level (dB) and how much of the band each bin is (0..1)
    double wfreq = -1, wq = -1;
    int wshape = -1;
    double moved = 0;
  };

  void frame(bool stereo) {
    auto slide = [&](std::vector<double>& in, const std::vector<double>& q) {
      std::copy(in.begin() + hop_, in.end(), in.begin());
      std::copy(q.begin(), q.end(), in.end() - hop_);
    };
    slide(inL_, qL_); slide(inR_, qR_); slide(inS_, qS_);
    // left + j*right in one transform
    for (int i = 0; i < n_; ++i) buf_[size_t(i)] = {inL_[size_t(i)] * win_[size_t(i)], inR_[size_t(i)] * win_[size_t(i)]};
    fft_.run(buf_.data(), false);
    for (int k = 0; k < bins_; ++k) {
      const auto a = buf_[size_t(k)], b = std::conj(buf_[size_t((n_ - k) % n_)]);
      XL_[size_t(k)] = 0.5 * (a + b);
      XR_[size_t(k)] = std::complex<double>(0, -0.5) * (a - b);
    }
    bool want_sc = false;
    for (const auto& b : bands_) want_sc |= b.want.on && b.want.sidechain;
    if (want_sc && has_sc_) {
      for (int i = 0; i < n_; ++i) sbuf_[size_t(i)] = {inS_[size_t(i)] * win_[size_t(i)], 0.0};
      fft_.run(sbuf_.data(), false);
    }
    std::fill(gL_.begin(), gL_.end(), 0.0); std::fill(gR_.begin(), gR_.end(), 0.0);
    std::fill(gM_.begin(), gM_.end(), 0.0); std::fill(gS_.begin(), gS_.end(), 0.0);
    bool ms = false;
    const double binhz = sr_ / n_;
    for (auto& b : bands_) {
      const BandSpec& s = b.want;
      if (!s.on || (s.sidechain && !has_sc_) || (!stereo && s.place == Side)) {  // resting band: let go of its levels
        if (b.moved != 0) { std::fill(b.env.begin(), b.env.end(), -120.0); b.moved = 0; }
        continue;
      }
      if (s.freq != b.wfreq || s.q != b.wq || s.shape != b.wshape) {  // which bins belong to the band
        const Svf::Type t = s.shape == LowShelf ? Svf::LowShelf : s.shape == HighShelf ? Svf::HighShelf : Svf::Bell;
        const Analog2 an = Analog2::make(t, s.freq, s.q, -12);
        for (int k = 0; k < bins_; ++k)
          b.weight[size_t(k)] = std::clamp(10 * std::log10(an.mag2(k * binhz)) / -12.0, 0.0, 1.0);
        b.wfreq = s.freq; b.wq = s.q; b.wshape = s.shape;
      }
      const double ac = std::exp(-hop_ / (std::max(s.att_ms, 0.1) * 0.001 * sr_));
      const double rc = std::exp(-hop_ / (std::max(s.rel_ms, 1.0) * 0.001 * sr_));
      std::vector<double>& g = !stereo ? gL_
                               : s.place == Left ? gL_ : s.place == Right ? gR_ : s.place == Mid ? gM_ : s.place == Side ? gS_ : gL_;
      if (stereo && (s.place == Mid || s.place == Side)) ms = true;
      double deepest = 0;
      for (int k = 0; k < bins_; ++k) {
        const double w = b.weight[size_t(k)];
        double& env = b.env[size_t(k)];
        if (w < 0.01) { env = -120; continue; }
        double mag;
        if (s.sidechain) mag = std::abs(sbuf_[size_t(k)]);
        else if (!stereo) mag = std::abs(XL_[size_t(k)]);
        else switch (s.place) {
          case Left: mag = std::abs(XL_[size_t(k)]); break;
          case Right: mag = std::abs(XR_[size_t(k)]); break;
          case Mid: mag = std::abs(0.5 * (XL_[size_t(k)] + XR_[size_t(k)])); break;
          case Side: mag = std::abs(0.5 * (XL_[size_t(k)] - XR_[size_t(k)])); break;
          default: mag = std::max(std::abs(XL_[size_t(k)]), std::abs(XR_[size_t(k)]));
        }
        const double lv = 20 * std::log10(std::max(mag * level_norm_, 1e-9));
        env = lv + (env - lv) * (lv > env ? ac : rc);
        const double m = s.amount * w * dyn_move(env, s.thr, s.range);
        g[size_t(k)] += m;
        if (s.place == Stereo && stereo) gR_[size_t(k)] += m;
        if (std::abs(m) > std::abs(deepest)) deepest = m;
      }
      b.moved = deepest;
    }
    // a tone spreads over a few bins: each bin takes the strongest move within 2 bins (so the whole tone moves),
    // then the moves are smoothed across neighbouring bins (fewer artefacts) and applied
    auto smooth = [&](std::vector<double>& g) {
      for (int k = 0; k < bins_; ++k) {
        double best = 0;
        for (int d = std::max(0, k - 2); d <= std::min(bins_ - 1, k + 2); ++d)
          if (std::abs(g[size_t(d)]) > std::abs(best)) best = g[size_t(d)];
        tmp_[size_t(k)] = best;
      }
      std::copy(tmp_.begin(), tmp_.end(), g.begin());
      tmp_[0] = g[0];
      for (int k = 1; k < bins_ - 1; ++k) tmp_[size_t(k)] = 0.25 * g[size_t(k - 1)] + 0.5 * g[size_t(k)] + 0.25 * g[size_t(k + 1)];
      tmp_[size_t(bins_ - 1)] = g[size_t(bins_ - 1)];
      std::copy(tmp_.begin(), tmp_.end(), g.begin());
    };
    smooth(gL_); smooth(gR_);
    if (ms) {
      smooth(gM_); smooth(gS_);
      for (int k = 0; k < bins_; ++k) {
        auto m = 0.5 * (XL_[size_t(k)] + XR_[size_t(k)]), sd = 0.5 * (XL_[size_t(k)] - XR_[size_t(k)]);
        m *= db_to_gain(gM_[size_t(k)]);
        sd *= db_to_gain(gS_[size_t(k)]);
        XL_[size_t(k)] = m + sd; XR_[size_t(k)] = m - sd;
      }
    }
    for (int k = 0; k < bins_; ++k) {
      if (gL_[size_t(k)] != 0) XL_[size_t(k)] *= db_to_gain(gL_[size_t(k)]);
      if (gR_[size_t(k)] != 0) XR_[size_t(k)] *= db_to_gain(gR_[size_t(k)]);
    }
    // back to sound: Y = XL + j*XR (both halves), inverse transform, window, overlap-add
    const std::complex<double> j(0, 1);
    for (int k = 0; k < bins_; ++k) buf_[size_t(k)] = XL_[size_t(k)] + j * XR_[size_t(k)];
    for (int k = bins_; k < n_; ++k) buf_[size_t(k)] = std::conj(XL_[size_t(n_ - k)]) + j * std::conj(XR_[size_t(n_ - k)]);
    fft_.run(buf_.data(), true);
    std::copy(outL_.begin() + hop_, outL_.end(), outL_.begin());
    std::copy(outR_.begin() + hop_, outR_.end(), outR_.begin());
    std::fill(outL_.end() - hop_, outL_.end(), 0.0);
    std::fill(outR_.end() - hop_, outR_.end(), 0.0);
    const double scale = 0.5 / n_;  // inverse FFT 1/n; sqrt-Hann squared at 75% overlap sums to 2
    for (int i = 0; i < n_; ++i) {
      outL_[size_t(i)] += buf_[size_t(i)].real() * win_[size_t(i)] * scale;
      outR_[size_t(i)] += buf_[size_t(i)].imag() * win_[size_t(i)] * scale;
    }
  }

  double sr_ = 48000, level_norm_ = 1;
  int n_ = 1024, hop_ = 256, bins_ = 513, pos_ = 0;
  bool has_sc_ = false;
  Fft fft_;
  std::vector<double> win_, inL_, inR_, inS_, outL_, outR_, qL_, qR_, qS_, gL_, gR_, gM_, gS_, tmp_;
  std::vector<std::complex<double>> buf_, sbuf_, XL_, XR_;
  std::array<Band, kMaxBands> bands_;
};

}  // namespace jfx::spec
