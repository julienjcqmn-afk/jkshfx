#include "Drive.h"

namespace jksh::drv {

using namespace jfx;

static Layout layout() {
  Layout l;
  add_choice(l, "style", "Style", {"Tube", "Tape", "Transistor", "Fuzz"}, 0);
  add_float(l, "drive", "Drive", {0, 36, 12}, 12, "dB");
  add_float(l, "tone", "Tone", {-6, 6, 0}, 0, "dB", 1);
  add_float(l, "low_cut", "Low cut", {20, 1000, 120}, 20, "Hz", 0,
            [](float v) { return v <= 20.5f ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_float(l, "high_cut", "High cut", {1000, 20000, 6000}, 20000, "Hz", 0,
            [](float v) { return v >= 19950 ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_float(l, "mix", "Mix", {0, 100, 0}, 100, "%", 0);
  add_float(l, "output", "Output", {-24, 12, 0}, 0, "dB");
  add_bool(l, "auto_gain", "Auto gain", true);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH Drive"}, layout()) {}

drive::Params Processor::params() const {
  drive::Params p;
  p.style = index("style");
  p.drive_db = value("drive");
  p.tone = value("tone");
  p.low_cut = value("low_cut");
  p.high_cut = value("high_cut");
  p.mix = value("mix") / 100.0;
  p.output_db = value("output");
  p.auto_gain = on("auto_gain");
  return p;
}

void Processor::prepareToPlay(double sr, int block) {
  // 4x, linear-phase half-band filters: a whole number of samples of latency, so the dry path lines up
  os_ = std::make_unique<juce::dsp::Oversampling<float>>(
      2, 2, juce::dsp::Oversampling<float>::filterHalfBandFIREquiripple, true, true);
  max_block_ = std::max(16, block);
  os_->initProcessing(size_t(max_block_));
  dry_now_.setSize(2, max_block_);
  latency_ = int(std::lround(os_->getLatencyInSamples()));
  setLatencySamples(latency_);
  shaper_.prepare(sr * 4);
  tone_.prepare(sr);
  dry_len_ = latency_ + 1;
  dry_.setSize(2, dry_len_);
  dry_.clear();
  dry_w_ = 0;
  gain_.setup(30, sr); mix_.setup(20, sr);
  first_ = true;
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  const int nch = std::min(2, main_out()), n = buffer.getNumSamples();
  if (!os_ || n == 0 || nch <= 0) return;
  for (int c = main_in(); c < nch; ++c) buffer.copyFrom(c, 0, buffer, 0, 0, n);
  meter_in(buffer, nch);
  const auto p = params();
  // auto gain: keep the level of a -12 dBFS sine the same at any drive
  if (p.style != last_style_ || p.drive_db != last_drive_) {
    const double g = db_to_gain(p.drive_db);
    comp_ = g / std::max(1e-6, drive::curve_gain(p.style, g));
    last_style_ = p.style; last_drive_ = p.drive_db;
  }
  gain_.set(db_to_gain(p.output_db) * (p.auto_gain ? comp_ : 1.0));
  mix_.set(p.mix);
  if (first_) { gain_.reset(gain_.target); mix_.reset(mix_.target); first_ = false; }
  shaper_.set(p.style, p.drive_db);
  tone_.set(p);
  // hosts may send longer blocks than announced: work in pieces the oversampler was prepared for
  for (int pos = 0; pos < n; pos += max_block_) {
    float* out[2] = {buffer.getWritePointer(0) + pos, nch > 1 ? buffer.getWritePointer(1) + pos : nullptr};
    process_chunk(out, nch, std::min(max_block_, n - pos), p);
  }
  meter_out(buffer, nch);
}

void Processor::process_chunk(float* const* out, int nch, int n, const drive::Params&) {
  // keep the dry signal, delayed like the wet one
  for (int c = 0; c < nch; ++c) {
    float* ring = dry_.getWritePointer(c);
    int w = dry_w_;
    for (int i = 0; i < n; ++i) {
      int r = w - latency_; if (r < 0) r += dry_len_;
      const float x = out[c][i];
      ring[w] = x;
      dry_now_.setSample(c, i, ring[r]);
      if (++w >= dry_len_) w = 0;
    }
  }
  dry_w_ = (dry_w_ + n) % dry_len_;

  juce::dsp::AudioBlock<float> block(out, size_t(nch), size_t(n));
  auto up = os_->processSamplesUp(block);
  float* upch[2] = {up.getChannelPointer(0), nch > 1 ? up.getChannelPointer(1) : nullptr};
  shaper_.process(upch, nch, int(up.getNumSamples()));
  os_->processSamplesDown(block);
  tone_.process(out, nch, n);

  for (int i = 0; i < n; ++i) {
    const double g = gain_.next(), m = mix_.next();
    for (int c = 0; c < nch; ++c) {
      const float d = dry_now_.getSample(c, i);
      out[c][i] = float(d + m * (out[c][i] * g - d));
    }
  }
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH Drive", "saturation  ·  tube · tape · transistor · fuzz", juce::Colour(0xffff7a33), 820, 440),
        p_(p),
        style_(choice("style", "Style")),
        drive_(knob("drive", "Drive")),
        tone_(knob("tone", "Tone")),
        low_(knob("low_cut", "Low cut")),
        high_(knob("high_cut", "High cut")),
        mix_(knob("mix", "Mix")),
        out_(knob("output", "Output")),
        auto_(toggle("auto_gain", "Auto gain")),
        in_l_(meter()), in_r_(meter()), out_l_(meter()), out_r_(meter()) {
    layout_content();
  }

 protected:
  void layout_content() override {
    curve_ = {16, 70, 330, 354};
    controls_ = {358, 70, 362, 354};
    meters_ = {732, 70, 72, 354};
    auto c = controls_.reduced(14, 0).withTrimmedTop(14).withTrimmedBottom(8);
    auto top = c.removeFromTop(124);
    style_.setBounds(top.removeFromLeft(150).withSizeKeepingCentre(150, 48));
    drive_.setBounds(top.withSizeKeepingCentre(130, 124));
    c.removeFromTop(6);
    auto r1 = c.removeFromTop(92);
    row(r1, {&tone_, &low_, &high_});
    c.removeFromTop(6);
    auto r2 = c.removeFromTop(92);
    row(r2, {&mix_, &out_, &auto_});
    auto m = meters_.reduced(12, 0).withTrimmedTop(32).withTrimmedBottom(26);
    const int w = 10;
    in_l_.setBounds(m.getX(), m.getY(), w, m.getHeight());
    in_r_.setBounds(m.getX() + w + 2, m.getY(), w, m.getHeight());
    out_l_.setBounds(m.getRight() - 2 * w - 2, m.getY(), w, m.getHeight());
    out_r_.setBounds(m.getRight() - w, m.getY(), w, m.getHeight());
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, curve_, "CURVE");
    section(g, controls_, "");
    section(g, meters_, "LEVEL");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    g.drawText("IN", meters_.getX() + 8, meters_.getBottom() - 22, 28, 14, juce::Justification::centred);
    g.drawText("OUT", meters_.getRight() - 36, meters_.getBottom() - 22, 28, 14, juce::Justification::centred);
    // transfer curve of the current style and drive (with auto gain)
    const auto area = curve_.reduced(18).withTrimmedTop(18).toFloat();
    const auto sq = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight()), std::min(area.getWidth(), area.getHeight()));
    g.setColour(grid);
    for (int k = 1; k < 4; ++k) {
      const float x = sq.getX() + sq.getWidth() * float(k) / 4, y = sq.getY() + sq.getHeight() * float(k) / 4;
      g.drawLine(x, sq.getY(), x, sq.getBottom(), 1);
      g.drawLine(sq.getX(), y, sq.getRight(), y, 1);
    }
    g.setColour(track);
    g.drawLine(sq.getX(), sq.getBottom(), sq.getRight(), sq.getY(), 1);  // no saturation
    const auto pr = p_.params();
    const double gd = db_to_gain(pr.drive_db);
    const double comp = pr.auto_gain ? gd / std::max(1e-6, drive::curve_gain(pr.style, gd)) : 1.0;
    juce::Path curve;
    for (int i = 0; i <= 200; ++i) {
      const double x = -1 + 2.0 * i / 200;
      const double y = std::clamp(drive::shape(pr.style, x * gd) / gd * comp * db_to_gain(pr.output_db), -1.0, 1.0);
      const float px = sq.getX() + float((x + 1) / 2) * sq.getWidth(), py = sq.getBottom() - float((y + 1) / 2) * sq.getHeight();
      if (i == 0) curve.startNewSubPath(px, py); else curve.lineTo(px, py);
    }
    g.setColour(look_.accent);
    g.strokePath(curve, juce::PathStrokeType(2.5f));
    // where the input sits right now
    const float lvl = std::min(1.0f, level_);
    if (lvl > 0.001f) {
      const double y = std::clamp(drive::shape(pr.style, lvl * gd) / gd * comp * db_to_gain(pr.output_db), -1.0, 1.0);
      const float px = sq.getX() + (lvl + 1) / 2 * sq.getWidth(), py = sq.getBottom() - float((y + 1) / 2) * sq.getHeight();
      g.setColour(text);
      g.fillEllipse(px - 5, py - 5, 10, 10);
    }
  }
  void tick() override {
    const float il = p_.in_peak[0].take(), ir = p_.in_peak[1].take();
    in_l_.set(float(gain_to_db(il))); in_r_.set(float(gain_to_db(ir)));
    out_l_.set(float(gain_to_db(p_.out_peak[0].take()))); out_r_.set(float(gain_to_db(p_.out_peak[1].take())));
    const float lv = std::max(il, ir);
    level_ = lv > level_ ? lv : level_ * 0.85f;
    refresh(curve_);
  }

 private:
  Processor& p_;
  Choice& style_;
  Knob &drive_, &tone_, &low_, &high_, &mix_, &out_;
  Toggle& auto_;
  MeterBar &in_l_, &in_r_, &out_l_, &out_r_;
  juce::Rectangle<int> curve_, controls_, meters_;
  float level_ = 0;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::drv
