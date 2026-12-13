// Linear-phase mode for JKSH EQ: the static curve becomes one long symmetric FIR filter (every frequency delayed the
// same, no phase shift), per channel role (left, right, mid, side combined into a 2x2 matrix of filters).
// - A background thread designs the filters whenever the curve changes (the audio thread never waits for it); new
//   filters crossfade in over one block.
// - Convolution: uniformly partitioned overlap-save (block B, FFT 2B), so the work per audio block stays small and
//   even (no big FFT every few thousand samples).
// - Latency: B + taps / 2. Taps: 4096 ("low latency") or 16384 ("high quality") at 44.1/48 kHz, scaled with the rate.
#pragma once
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

namespace jfx::lin {

using cd = std::complex<double>;

inline int block_for(double sr) { return sr <= 50000 ? 256 : sr <= 100000 ? 512 : 1024; }
inline int taps_for(double sr, int quality) {  // quality 1 = low latency, 2 = high quality
  const int m = sr <= 50000 ? 1 : sr <= 100000 ? 2 : 4;
  return (quality >= 2 ? 16384 : 4096) * m;
}

class Stage {
 public:
  ~Stage() { stop(); }

  // allocates everything and starts the design thread (not on the audio thread)
  void start(double sr) {
    stop();
    sr_ = sr;
    B_ = block_for(sr);
    bins_ = B_ + 1;
    pmax_ = taps_for(sr, 2) / B_;
    fft_.setup(2 * B_);
    wfft_.setup(2 * B_);
    for (auto& s : sets_) { for (auto& k : s.k) k.assign(size_t(pmax_) * size_t(bins_), cd()); s.taps = 0; s.P = 0; }
    fdlL_.assign(size_t(pmax_) * size_t(bins_), cd());
    fdlR_.assign(size_t(pmax_) * size_t(bins_), cd());
    buf_.assign(size_t(2 * B_), cd());
    inL_.assign(size_t(2 * B_), 0.0); inR_.assign(size_t(2 * B_), 0.0);
    outL_.assign(size_t(B_), 0.0); outR_.assign(size_t(B_), 0.0);
    YL_.assign(size_t(bins_), cd()); YR_.assign(size_t(bins_), cd());
    oL_.assign(size_t(B_), 0.0); oR_.assign(size_t(B_), 0.0);
    cur_.store(-1); prev_ = -1; pending_.store(-1);
    reset();
    running_.store(true);
    thread_ = std::thread([this] { loop(); });
    started_.store(true, std::memory_order_release);
  }
  void stop() {
    started_.store(false);
    running_.store(false);
    if (thread_.joinable()) thread_.join();
  }
  bool started() const { return started_.load(std::memory_order_acquire); }
  double rate() const { return sr_; }

  // audio thread: ask for filters for this curve (copied; the design thread picks it up)
  void request(const eq::BandParams* bands, int taps) {
    seq_.fetch_add(1, std::memory_order_acq_rel);  // odd: writing
    for (int i = 0; i < eq::kBands; ++i) req_.bands[i] = bands[i];
    req_.taps = taps;
    seq_.fetch_add(1, std::memory_order_acq_rel);  // even: done
  }
  // design right now on this thread (prepare: so playback starts with the right filters)
  void design_now(const eq::BandParams* bands, int taps) {
    Req r;
    for (int i = 0; i < eq::kBands; ++i) r.bands[i] = bands[i];
    r.taps = taps;
    std::lock_guard<std::mutex> lock(design_mutex_);  // never at the same time as the design thread
    design(r, 0);
    cur_.store(0); prev_ = -1; pending_.store(-1); prev_free_.store(true);
    done_seq_.store(seq_.load());
  }
  // filters for this length are in use (and not just being faded out)
  bool ready_for(int taps) const {
    const int c = cur_.load(std::memory_order_acquire);
    return c >= 0 && sets_[size_t(c)].taps == taps;
  }
  // filters for this length are in use or waiting to be picked up
  bool has(int taps) const {
    const int c = cur_.load(std::memory_order_acquire), p = pending_.load(std::memory_order_acquire);
    return (c >= 0 && sets_[size_t(c)].taps == taps) || (p >= 0 && sets_[size_t(p)].taps == taps);
  }
  int latency(int taps) const { return B_ + taps / 2; }
  void reset() {
    std::fill(fdlL_.begin(), fdlL_.end(), cd()); std::fill(fdlR_.begin(), fdlR_.end(), cd());
    std::fill(inL_.begin(), inL_.end(), 0.0); std::fill(inR_.begin(), inR_.end(), 0.0);
    std::fill(outL_.begin(), outL_.end(), 0.0); std::fill(outR_.begin(), outR_.end(), 0.0);
    pos_ = 0; head_ = 0;
  }

  // audio thread, in place; R may be null (mono)
  void process(float* L, float* R, int n) {
    for (int i = 0; i < n; ++i) {
      inL_[size_t(B_ + pos_)] = L[i];
      inR_[size_t(B_ + pos_)] = R ? R[i] : 0.0f;
      L[i] = float(outL_[size_t(pos_)]);
      if (R) R[i] = float(outR_[size_t(pos_)]);
      if (++pos_ == B_) { block(); pos_ = 0; }
    }
  }

 private:
  struct Req { eq::BandParams bands[eq::kBands]; int taps = 4096; };
  struct Set { std::vector<cd> k[4]; int taps = 0, P = 0; bool cross = false; };  // LL, LR, RL, RR

  void block() {
    // newest 2B samples -> spectrum (left + j right), into the frequency-domain delay line
    for (int i = 0; i < 2 * B_; ++i) buf_[size_t(i)] = {inL_[size_t(i)], inR_[size_t(i)]};
    fft_.run(buf_.data(), false);
    head_ = (head_ + 1) % pmax_;
    cd* xl = &fdlL_[size_t(head_) * size_t(bins_)];
    cd* xr = &fdlR_[size_t(head_) * size_t(bins_)];
    const int N = 2 * B_;
    for (int k = 0; k < bins_; ++k) {
      const cd a = buf_[size_t(k)], b = std::conj(buf_[size_t((N - k) % N)]);
      xl[k] = 0.5 * (a + b);
      xr[k] = cd(0, -0.5) * (a - b);
    }
    std::copy(inL_.begin() + B_, inL_.end(), inL_.begin());
    std::copy(inR_.begin() + B_, inR_.end(), inR_.begin());
    // new filters waiting? switch, and fade from the old ones over this block. The old set is marked busy before
    // the hand-over, so the design thread can't pick it to overwrite while it's still fading out.
    if (pending_.load(std::memory_order_acquire) >= 0) {
      prev_free_.store(false, std::memory_order_release);
      const int p = pending_.exchange(-1, std::memory_order_acq_rel);
      prev_ = cur_.load();
      cur_.store(p, std::memory_order_release);
      if (prev_ < 0) prev_free_.store(true, std::memory_order_release);
    }
    const int c = cur_.load();
    if (c < 0) { std::fill(outL_.begin(), outL_.end(), 0.0); std::fill(outR_.begin(), outR_.end(), 0.0); return; }
    convolve(sets_[size_t(c)], outL_, outR_);
    if (prev_ >= 0) {
      convolve(sets_[size_t(prev_)], oL_, oR_);
      for (int i = 0; i < B_; ++i) {
        const double t = (i + 1.0) / B_;
        outL_[size_t(i)] = oL_[size_t(i)] * (1 - t) + outL_[size_t(i)] * t;
        outR_[size_t(i)] = oR_[size_t(i)] * (1 - t) + outR_[size_t(i)] * t;
      }
      prev_ = -1;
      prev_free_.store(true, std::memory_order_release);
    }
  }
  void convolve(const Set& s, std::vector<double>& oL, std::vector<double>& oR) {
    std::fill(YL_.begin(), YL_.end(), cd()); std::fill(YR_.begin(), YR_.end(), cd());
    for (int q = 0; q < s.P; ++q) {
      const int slot = (head_ - q + pmax_) % pmax_;
      const cd* xl = &fdlL_[size_t(slot) * size_t(bins_)];
      const cd* xr = &fdlR_[size_t(slot) * size_t(bins_)];
      const cd* kll = &s.k[0][size_t(q) * size_t(bins_)];
      const cd* krr = &s.k[3][size_t(q) * size_t(bins_)];
      if (s.cross) {
        const cd* klr = &s.k[1][size_t(q) * size_t(bins_)];
        const cd* krl = &s.k[2][size_t(q) * size_t(bins_)];
        for (int k = 0; k < bins_; ++k) {
          YL_[size_t(k)] += kll[k] * xl[k] + klr[k] * xr[k];
          YR_[size_t(k)] += krl[k] * xl[k] + krr[k] * xr[k];
        }
      } else {
        for (int k = 0; k < bins_; ++k) { YL_[size_t(k)] += kll[k] * xl[k]; YR_[size_t(k)] += krr[k] * xr[k]; }
      }
    }
    const int N = 2 * B_;
    const cd j(0, 1);
    for (int k = 0; k < bins_; ++k) buf_[size_t(k)] = YL_[size_t(k)] + j * YR_[size_t(k)];
    for (int k = bins_; k < N; ++k) buf_[size_t(k)] = std::conj(YL_[size_t(N - k)]) + j * std::conj(YR_[size_t(N - k)]);
    fft_.run(buf_.data(), true);
    for (int i = 0; i < B_; ++i) {  // overlap-save: the second half is the valid output
      oL[size_t(i)] = buf_[size_t(B_ + i)].real() / N;
      oR[size_t(i)] = buf_[size_t(B_ + i)].imag() / N;
    }
  }

  // ---- design thread ----
  void loop() {
    while (running_.load()) {
      const unsigned s1 = seq_.load(std::memory_order_acquire);
      if (s1 % 2 == 0 && s1 != done_seq_.load()) {
        Req r = req_;  // seqlock read: kept only if no write happened meanwhile
        std::atomic_thread_fence(std::memory_order_acquire);
        if (seq_.load(std::memory_order_acquire) == s1) {
          std::lock_guard<std::mutex> lock(design_mutex_);
          const int w = free_set();
          if (w >= 0) {
            design(r, w);
            pending_.store(w, std::memory_order_release);
            done_seq_.store(s1);
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }
  }
  int free_set() {
    if (pending_.load() >= 0) return -1;  // the last one hasn't been picked up yet
    if (!prev_free_.load(std::memory_order_acquire)) return -1;  // a fade is still using the old one
    const int c = cur_.load(std::memory_order_acquire);      // can't change now: nothing is pending
    return c == 0 ? 1 : 0;
  }
  // the curve per channel role -> four FIRs -> partition spectra
  void design(const Req& r, int w) {
    Set& s = sets_[size_t(w)];
    const int T = std::min(r.taps, pmax_ * B_);
    constexpr int G = 512;
    std::vector<double> gf(G), dL(G, 0.0), dR(G, 0.0), dM(G, 0.0), dS(G, 0.0);
    for (int i = 0; i < G; ++i) gf[size_t(i)] = 5 * std::pow(sr_ / 2 / 5, i / double(G - 1));
    bool ms = false;
    FitGrid grid;
    grid.init(sr_);
    for (int b = 0; b < eq::kBands; ++b) {
      const eq::BandParams& bp = r.bands[b];
      if (!bp.on) continue;
      eq::BandFilter f;
      f.design(bp.type, bp.freq, bp.gain, bp.q, bp.slope, sr_, &grid);
      for (int i = 0; i < G; ++i) {
        const double db = gain_to_db(std::abs(f.response(gf[size_t(i)], sr_)));
        switch (bp.place) {
          case eq::Left: dL[size_t(i)] += db; break;
          case eq::Right: dR[size_t(i)] += db; break;
          case eq::Mid: dM[size_t(i)] += db; ms = true; break;
          case eq::Side: dS[size_t(i)] += db; ms = true; break;
          default: dL[size_t(i)] += db; dR[size_t(i)] += db;
        }
      }
    }
    auto at = [&](const std::vector<double>& d, double f) {  // interpolate on the log grid
      if (f <= gf[0]) return d[0];
      const double u = std::log(f / gf[0]) / std::log(gf[G - 1] / gf[0]) * (G - 1);
      const int i = std::min(G - 2, int(u));
      const double t = u - i;
      return d[size_t(i)] * (1 - t) + d[size_t(i + 1)] * t;
    };
    std::vector<double> mag[4];
    for (auto& m : mag) m.assign(size_t(T / 2 + 1), 0.0);
    for (int k = 0; k <= T / 2; ++k) {
      const double f = k * sr_ / T;
      const double hl = db_to_gain(at(dL, f)), hr = db_to_gain(at(dR, f));
      const double hm = db_to_gain(at(dM, f)), hs = db_to_gain(at(dS, f));
      mag[0][size_t(k)] = 0.5 * (hm + hs) * hl;  // L from L
      mag[1][size_t(k)] = 0.5 * (hm - hs) * hr;  // L from R
      mag[2][size_t(k)] = 0.5 * (hm - hs) * hl;  // R from L
      mag[3][size_t(k)] = 0.5 * (hm + hs) * hr;  // R from R
    }
    s.cross = ms;
    s.P = T / B_;
    s.taps = T;
    if (tfft_n_ != T) { tfft_.setup(T); tfft_n_ = T; }
    std::vector<cd> big(static_cast<size_t>(T)), part(static_cast<size_t>(2 * B_));
    std::vector<double> h(static_cast<size_t>(T));
    for (int m = 0; m < 4; ++m) {
      if (!ms && (m == 1 || m == 2)) continue;
      for (int k = 0; k < T; ++k) big[size_t(k)] = mag[m][size_t(k <= T / 2 ? k : T - k)];
      tfft_.run(big.data(), true);
      for (int i = 0; i < T; ++i) {  // centre it (symmetric = linear phase) and window it (Blackman)
        const double v = big[size_t((i + T / 2) % T)].real() / T;
        const double x = 2 * kPi * i / T;
        h[size_t(i)] = v * (0.42 - 0.5 * std::cos(x) + 0.08 * std::cos(2 * x));
      }
      for (int q = 0; q < s.P; ++q) {
        for (int i = 0; i < 2 * B_; ++i) part[size_t(i)] = i < B_ ? cd(h[size_t(q * B_ + i)], 0) : cd();
        wfft_.run(part.data(), false);
        std::copy(part.begin(), part.begin() + bins_, s.k[m].begin() + long(q) * bins_);
      }
    }
  }

  double sr_ = 48000;
  int B_ = 256, bins_ = 257, pmax_ = 64, pos_ = 0, head_ = 0, prev_ = -1, tfft_n_ = 0;
  spec::Fft fft_, wfft_, tfft_;  // audio thread / design thread / design thread (filter length)
  Set sets_[2];  // the one playing, and the one being designed (a design only starts once no fade uses the old one)
  std::vector<cd> fdlL_, fdlR_, buf_, YL_, YR_;
  std::vector<double> inL_, inR_, outL_, outR_, oL_, oR_;
  Req req_;
  std::atomic<unsigned> seq_{0};
  std::atomic<unsigned> done_seq_{0};
  std::mutex design_mutex_;  // design thread vs design_now (prepare); the audio thread never takes it
  std::atomic<int> cur_{-1}, pending_{-1};
  std::atomic<bool> prev_free_{true}, running_{false}, started_{false};
  std::thread thread_;
};

}  // namespace jfx::lin
