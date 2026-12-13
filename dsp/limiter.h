// JKSH Limit engine: lookahead brickwall limiter with optional true-peak (inter-sample) detection, and a loudness
// meter after ITU-R BS.1770 / EBU R128 (momentary, short-term, integrated LUFS).
//
// The gain that each sample needs is held for the lookahead time (sliding minimum) and then averaged over the same
// time (box filter): the gain ramps down smoothly and reaches the needed value exactly when the delayed peak
// arrives. Then a release lets it come back up.
#pragma once
#include "util.h"

namespace jfx::limiter {

struct Params {
  double input_db = 0, ceiling_db = -1, release_ms = 100, lookahead_ms = 1.5, link = 1;
  bool true_peak = true, auto_release = true;
};

// modified Bessel function I0 (for the Kaiser window; Apple's C++ library has no std::cyl_bessel_i)
inline double bessel_i0(double x) {
  double sum = 1, term = 1;
  for (int k = 1; k < 50; ++k) {
    term *= (x / (2 * k)) * (x / (2 * k));
    sum += term;
    if (term < sum * 1e-16) break;
  }
  return sum;
}

// 4x interpolation for true-peak detection: 64-tap Kaiser-windowed sinc filters for the 3 in-between points
// (sharp enough to see peaks of content up to ~21 kHz at 48 kHz)
class TruePeak {
 public:
  static constexpr int kTaps = 64, kDelay = 32, kPhases = 4;
  TruePeak() {
    const double beta = 7.0, i0b = bessel_i0(beta);
    for (int p = 1; p < kPhases; ++p) {
      double sum = 0;
      for (int j = 0; j < kTaps; ++j) {
        const double t = j - (kDelay - 1) - double(p) / kPhases;  // between x[m-kDelay] and the sample after it
        const double sinc = std::abs(t) < 1e-9 ? 1 : std::sin(kPi * t) / (kPi * t);
        const double r = t / kDelay;
        const double w = std::abs(r) < 1 ? bessel_i0(beta * std::sqrt(1 - r * r)) / i0b : 0;
        c_[p - 1][j] = sinc * w;
        sum += c_[p - 1][j];
      }
      for (int j = 0; j < kTaps; ++j) c_[p - 1][j] /= sum;
    }
    reset();
  }
  void reset() { for (auto& h : hist_) std::fill(std::begin(h), std::end(h), 0.0f); pos_[0] = pos_[1] = 0; }
  // push a sample; returns the peak (abs) around the sample kDelay samples ago
  float push(float x, int c, bool tp) {
    float* h = hist_[c];
    h[pos_[c]] = h[pos_[c] + kTaps] = x;  // mirrored ring: a contiguous window without wrapping
    if (++pos_[c] >= kTaps) pos_[c] = 0;
    const float* w = h + pos_[c];  // oldest .. newest
    float peak = std::abs(w[kTaps - 1 - kDelay]);
    if (tp)
      for (int p = 0; p < kPhases - 1; ++p) {
        double v = 0;
        for (int j = 0; j < kTaps; ++j) v += c_[p][j] * w[j];
        peak = std::max(peak, float(std::abs(v)));
      }
    return peak;
  }

 private:
  double c_[kPhases - 1][kTaps];
  float hist_[2][kTaps * 2];
  int pos_[2] = {0, 0};
};

class Engine {
 public:
  static constexpr double kMaxLookaheadMs = 10;
  void prepare(double sr) {
    sr_ = sr;
    cap_ = int(std::ceil(kMaxLookaheadMs * sr / 1000)) + 2;
    for (auto& d : delay_) d.assign(size_t(cap_ + TruePeak::kDelay + 2), 0.0f);
    need_.assign(size_t(cap_), 1.0);
    held_.assign(size_t(cap_), 1.0);
    dq_.assign(size_t(cap_ + 1), 0);
    input_.setup(20, sr);
    reset();
  }
  void reset() {
    for (auto& d : delay_) std::fill(d.begin(), d.end(), 0.0f);
    std::fill(need_.begin(), need_.end(), 1.0);
    std::fill(held_.begin(), held_.end(), 1.0);
    tp_.reset();
    t_ = 0; dq_head_ = dq_tail_ = 0; sum_ = n_; recount_ = 0; state_ = 1; avg_gr_ = 0; wpos_ = 0;
    first_ = true;
  }
  void set(const Params& p) {
    p_ = p;
    const int n = std::clamp(int(std::lround(p.lookahead_ms * sr_ / 1000)), 1, cap_ - 1);
    if (n != n_) { n_ = n; std::fill(held_.begin(), held_.end(), 1.0); sum_ = n_; dq_head_ = dq_tail_ = 0; }
    ceiling_ = db_to_gain(p.ceiling_db);
    input_.set(db_to_gain(p.input_db));
    rel_ = smooth_coef(std::max(1.0, p.release_ms), sr_);
    avg_coef_ = smooth_coef(1000, sr_);
  }
  // total delay of the audio (samples): the lookahead plus the true-peak detector's
  int latency() const { return n_ - 1 + TruePeak::kDelay; }

  // in place; returns the deepest gain reduction of the block (dB, <= 0)
  float process(float* const* ch, int nch, int n) {
    if (first_) { input_.reset(input_.target); first_ = false; }
    float deepest = 0;
    const int D = latency();
    const int dlen = int(delay_[0].size());
    for (int i = 0; i < n; ++i) {
      const double in = input_.next();
      // needed gain for the detector's current sample (linked across channels)
      double need = 1;
      float pk[2] = {0, 0};
      for (int c = 0; c < nch; ++c) {
        const float x = float(ch[c][i] * in);
        delay_[c][size_t(wpos_)] = x;
        pk[c] = tp_.push(x, c, p_.true_peak);
      }
      const float mx = nch > 1 ? std::max(pk[0], pk[1]) : pk[0];
      const float lv = float(p_.link * mx + (1 - p_.link) * (nch > 1 ? std::min(pk[0], pk[1]) : pk[0]));
      if (lv > ceiling_) need = ceiling_ / lv;
      // sliding minimum over n_ samples (monotonic queue of indices into need_)
      const int slot = int(t_ % n_);
      need_[size_t(slot)] = need;
      while (dq_tail_ != dq_head_) {
        const int back = (dq_tail_ - 1 + dq_cap()) % dq_cap();
        if (need_[size_t(dq_[size_t(back)] % n_)] >= need) dq_tail_ = back;
        else break;
      }
      dq_[size_t(dq_tail_)] = t_; dq_tail_ = (dq_tail_ + 1) % dq_cap();
      while (t_ - dq_[size_t(dq_head_)] >= n_) dq_head_ = (dq_head_ + 1) % dq_cap();
      const double hold = need_[size_t(dq_[size_t(dq_head_)] % n_)];
      // box average of the held minimum over n_ samples
      sum_ += hold - held_[size_t(slot)];
      held_[size_t(slot)] = hold;
      if (++recount_ >= 4096) { recount_ = 0; sum_ = 0; for (int k = 0; k < n_; ++k) sum_ += held_[size_t(k)]; }
      const double box = std::min(1.0, sum_ / n_);
      // release (only upwards); the auto release slows down while it is limiting a lot
      if (box < state_) state_ = box;
      else {
        double rc = rel_;
        if (p_.auto_release) rc = std::pow(rel_, 1 / (1 + 3 * std::clamp(avg_gr_ / 4.0, 0.0, 1.0)));
        state_ = box + (state_ - box) * rc;
      }
      const double gr_db = -gain_to_db(state_);
      avg_gr_ = gr_db + (avg_gr_ - gr_db) * avg_coef_;
      ++t_;
      // output: the delayed sample times the gain, never above the ceiling
      int rp = wpos_ - D; if (rp < 0) rp += dlen;
      for (int c = 0; c < nch; ++c) {
        const float y = float(delay_[c][size_t(rp)] * state_);
        ch[c][i] = std::clamp(y, -float(ceiling_), float(ceiling_));
      }
      if (++wpos_ >= dlen) wpos_ = 0;
      deepest = std::min(deepest, float(-gr_db));
    }
    return deepest;
  }

 private:
  int dq_cap() const { return int(dq_.size()); }
  double sr_ = 48000;
  Params p_;
  TruePeak tp_;
  std::vector<float> delay_[2];
  std::vector<double> need_, held_;
  std::vector<long long> dq_;  // sample counters, oldest first, needed gains increasing
  int cap_ = 1, n_ = 1, dq_head_ = 0, dq_tail_ = 0, recount_ = 0, wpos_ = 0;
  long long t_ = 0;
  double sum_ = 1, state_ = 1, ceiling_ = 1, rel_ = 0, avg_gr_ = 0, avg_coef_ = 0;
  Smoothed input_;
  bool first_ = true;
};

// ---------- loudness (ITU-R BS.1770-4) ----------
class Loudness {
 public:
  void prepare(double sr) {
    sr_ = sr;
    // K-weighting: high shelf (+4 dB above ~1.7 kHz) and high pass (~38 Hz), designed for this sample rate
    {
      const double f0 = 1681.974450955533, G = 3.999843853973347, Q = 0.7071752369554196;
      const double K = std::tan(kPi * f0 / sr), Vh = std::pow(10.0, G / 20), Vb = std::pow(Vh, 0.4996667741545416);
      const double a0 = 1 + K / Q + K * K;
      s1_ = {(Vh + Vb * K / Q + K * K) / a0, 2 * (K * K - Vh) / a0, (Vh - Vb * K / Q + K * K) / a0,
             2 * (K * K - 1) / a0, (1 - K / Q + K * K) / a0};
    }
    {
      const double f0 = 38.13547087602444, Q = 0.5003270373238773, K = std::tan(kPi * f0 / sr);
      const double a0 = 1 + K / Q + K * K;
      s2_ = {1, -2, 1, 2 * (K * K - 1) / a0, (1 - K / Q + K * K) / a0};
    }
    block_len_ = int(std::lround(sr * 0.1));
    reset();
  }
  void reset() {
    for (auto& z : z1_) z[0] = z[1] = 0;
    for (auto& z : z2_) z[0] = z[1] = 0;
    acc_ = 0; acc_n_ = 0; nblocks_ = 0;
    std::fill(std::begin(ring_), std::end(ring_), 0.0);
    std::fill(std::begin(hist_e_), std::end(hist_e_), 0.0);
    std::fill(std::begin(hist_n_), std::end(hist_n_), 0LL);
    momentary_ = short_ = integrated_ = -100;
  }
  void process(const float* const* ch, int nch, int n) {
    for (int i = 0; i < n; ++i) {
      double e = 0;
      for (int c = 0; c < nch && c < 2; ++c) {
        const double x = biquad(s2_, z2_[c], biquad(s1_, z1_[c], ch[c][i]));
        e += x * x;  // L and R weigh 1.0
      }
      acc_ += e;
      if (++acc_n_ >= block_len_) close_block();
    }
  }
  double momentary() const { return momentary_; }
  double short_term() const { return short_; }
  double integrated() const { return integrated_; }

 private:
  struct Bq { double b0, b1, b2, a1, a2; };
  static double biquad(const Bq& q, double* z, double x) {  // transposed direct form II
    const double y = q.b0 * x + z[0];
    z[0] = q.b1 * x - q.a1 * y + z[1];
    z[1] = q.b2 * x - q.a2 * y;
    if (std::abs(z[0]) < 1e-25) z[0] = 0;
    if (std::abs(z[1]) < 1e-25) z[1] = 0;
    return y;
  }
  static double lufs(double ms) { return -0.691 + 10 * std::log10(std::max(ms, 1e-20)); }
  void close_block() {
    ring_[nblocks_ % 30] = acc_ / acc_n_;
    ++nblocks_;
    acc_ = 0; acc_n_ = 0;
    const int m = int(std::min<long long>(nblocks_, 4)), s = int(std::min<long long>(nblocks_, 30));
    double em = 0, es = 0;
    for (int k = 0; k < s; ++k) {
      const double v = ring_[(nblocks_ - 1 - k) % 30];
      if (k < m) em += v;
      es += v;
    }
    momentary_ = nblocks_ >= 4 ? lufs(em / 4) : -100;
    short_ = nblocks_ >= 30 ? lufs(es / 30) : -100;
    // integrated: each 400 ms block (75% overlap) goes into a 0.1 LU histogram above the -70 LUFS gate
    if (nblocks_ >= 4) {
      const double lb = lufs(em / 4);
      if (lb > -70) {
        const int bin = std::clamp(int((lb + 70) * 10), 0, kBins - 1);
        hist_e_[bin] += em / 4; hist_n_[bin] += 1;
        double et = 0; long long nt = 0;
        for (int b = 0; b < kBins; ++b) { et += hist_e_[b]; nt += hist_n_[b]; }
        const double gate = lufs(et / double(nt)) - 10;
        double eg = 0; long long ng = 0;
        for (int b = std::clamp(int(std::ceil((gate + 70) * 10)), 0, kBins); b < kBins; ++b) { eg += hist_e_[b]; ng += hist_n_[b]; }
        integrated_ = ng ? lufs(eg / double(ng)) : -100;
      }
    }
  }
  static constexpr int kBins = 800;  // -70 .. +10 LUFS
  double sr_ = 48000;
  Bq s1_{}, s2_{};
  double z1_[2][2] = {}, z2_[2][2] = {};
  int block_len_ = 4800, acc_n_ = 0;
  double acc_ = 0;
  long long nblocks_ = 0;
  double ring_[30] = {};
  double hist_e_[kBins] = {};
  long long hist_n_[kBins] = {};
  double momentary_ = -100, short_ = -100, integrated_ = -100;
};

}  // namespace jfx::limiter
