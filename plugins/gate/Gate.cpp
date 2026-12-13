#include "Gate.h"

namespace jksh::gte {

using namespace jfx;

static juce::String hz(float v) { return v >= 999.5f ? juce::String(v / 1000, v < 9995 ? 2 : 1) + " kHz" : juce::String(v, 0) + " Hz"; }

static Layout layout() {
  Layout l;
  add_choice(l, "mode", "Mode", {"Gate", "Expander", "Ducker"}, 0);
  add_float(l, "threshold", "Threshold", {-80, 0, 0}, -40, "dB");
  add_float(l, "range", "Range", {0, 80, 0}, 40, "dB", 1);
  add_float(l, "ratio", "Ratio (expander)", {1, 10, 3}, 2, "", 1, [](float v) { return "1 : " + juce::String(v, 1); });
  add_float(l, "attack", "Attack", {0.01, 100, 2}, 0.5, "ms", 2,
            [](float v) { return format_value(v, "ms", v < 1 ? 2 : v < 10 ? 1 : 0); });
  add_float(l, "hold", "Hold", {0, 500, 50}, 20, "ms", 0);
  add_float(l, "release", "Release", {5, 2000, 150}, 100, "ms", 0);
  add_float(l, "hyst", "Hysteresis", {0, 12, 0}, 3, "dB");
  add_float(l, "lookahead", "Lookahead", {0, 10, 2}, 0, "ms", 1);
  add_float(l, "sc_low", "Detector low cut", {20, 2000, 150}, 20, "Hz", 0,
            [](float v) { return v <= 20.5f ? juce::String("Off") : hz(v); });
  add_float(l, "sc_high", "Detector high cut", {500, 20000, 4000}, 20000, "Hz", 0,
            [](float v) { return v >= 19500 ? juce::String("Off") : hz(v); });
  add_bool(l, "sc_ext", "External sidechain", false);
  add_bool(l, "listen", "Listen to the detector", false);
  add_float(l, "link", "Stereo link", {0, 100, 0}, 100, "%", 0);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH Gate", false, true}, layout()) {}

gate::Params Processor::params() const {
  gate::Params p;
  p.mode = index("mode");
  p.threshold = value("threshold");
  p.range_db = value("range");
  p.ratio = value("ratio");
  p.attack_ms = value("attack");
  p.hold_ms = value("hold");
  p.release_ms = value("release");
  p.hyst_db = value("hyst");
  p.lookahead_ms = value("lookahead");
  p.sc_low_hz = value("sc_low");
  p.sc_high_hz = value("sc_high");
  p.link = value("link") / 100.0;
  p.listen = on("listen");
  return p;
}

void Processor::prepareToPlay(double sr, int) {
  engine_.prepare(sr);
  engine_.set(params());
  setLatencySamples(engine_.latency());
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  auto main = getBusBuffer(buffer, true, 0);
  const int nch = std::min(2, main.getNumChannels()), n = buffer.getNumSamples();
  if (n == 0 || nch == 0) return;
  meter_in(main, nch);
  engine_.set(params());
  if (engine_.latency() != getLatencySamples()) setLatencySamples(engine_.latency());
  const float* side[2] = {nullptr, nullptr};
  int sch = 0;
  if (on("sc_ext") && getBusCount(true) > 1 && getBus(true, 1)->isEnabled()) {
    auto sc = getBusBuffer(buffer, true, 1);
    sch = std::min(2, sc.getNumChannels());
    for (int c = 0; c < sch; ++c) { side[c] = sc.getReadPointer(c); det_peak.push(sc.getMagnitude(c, 0, n)); }
  } else {
    for (int c = 0; c < nch; ++c) det_peak.push(main.getMagnitude(c, 0, n));
  }
  float* ch[2] = {main.getWritePointer(0), nch > 1 ? main.getWritePointer(1) : nullptr};
  gr.push(engine_.process(ch, nch, n, sch ? side : nullptr, sch));
  open.store(engine_.is_open(), std::memory_order_relaxed);
  meter_out(main, nch);
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH Gate", "gate  ·  expander  ·  ducker", juce::Colour(0xff7ee081), 960, 580),
        p_(p),
        mode_(choice("mode", "Mode")),
        thr_(knob("threshold", "Threshold")), range_(knob("range", "Range")), ratio_(knob("ratio", "Ratio")),
        att_(knob("attack", "Attack")), hold_(knob("hold", "Hold")), rel_(knob("release", "Release")),
        hyst_(knob("hyst", "Hysteresis")), la_(knob("lookahead", "Lookahead")),
        lo_(knob("sc_low", "Low cut")), hi_(knob("sc_high", "High cut")), link_(knob("link", "Link")),
        ext_(toggle("sc_ext", "External SC")), listen_(toggle("listen", "Listen")),
        in_(meter()), grm_(meter(MeterBar::Reduction)), out_(meter()) {
    levels_.assign(240, -100.0f);
    gains_.assign(240, 0.0f);
    layout_content();
  }

 protected:
  void layout_content() override {
    hist_ = {16, 66, 760, 250};
    meters_ = {788, 66, 156, 250};
    main_ = {16, 328, 620, 240};
    side_ = {648, 328, 296, 240};
    mode_.setBounds(hist_.getRight() - 170, hist_.getY() + 6, 158, 40);
    auto r = main_.reduced(10, 0).withTrimmedTop(24).withTrimmedBottom(6);
    row(r.removeFromTop(r.getHeight() / 2), {&thr_, &range_, &ratio_, &hyst_});
    row(r, {&att_, &hold_, &rel_, &la_});
    auto s = side_.reduced(10, 0).withTrimmedTop(24).withTrimmedBottom(6);
    auto t = s.removeFromBottom(30);
    row(s, {&lo_, &hi_, &link_});
    row(t, {&ext_, &listen_});
    auto m = meters_.reduced(30, 0).withTrimmedTop(34).withTrimmedBottom(28);
    const int w = 14, gap = (m.getWidth() - 3 * w) / 2;
    in_.setBounds(m.getX(), m.getY(), w, m.getHeight());
    grm_.setBounds(m.getX() + w + gap, m.getY(), w, m.getHeight());
    out_.setBounds(m.getRight() - w, m.getY(), w, m.getHeight());
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, hist_, "LEVEL AND GATE");
    section(g, meters_, "");
    section(g, main_, "GATE");
    section(g, side_, "DETECTOR");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    const int mx = meters_.getX() + 30, mw = meters_.getWidth() - 60;
    g.drawText("IN", mx - 6, meters_.getBottom() - 24, 26, 14, juce::Justification::centred);
    g.drawText("GAIN", mx + mw / 2 - 16, meters_.getBottom() - 24, 32, 14, juce::Justification::centred);
    g.drawText("OUT", mx + mw - 20, meters_.getBottom() - 24, 26, 14, juce::Justification::centred);
    const bool open = p_.open.load(std::memory_order_relaxed);
    const int mode = p_.index("mode");
    const bool shut = mode == gate::Duck ? open : !open;
    g.setColour(shut ? dim : look_.accent);
    g.setFont(juce::FontOptions(13.0f, juce::Font::bold));
    g.drawText(mode == gate::Duck ? (open ? "DUCKING" : "-") : (open ? "OPEN" : "CLOSED"), meters_.getX(), meters_.getY() + 10,
               meters_.getWidth(), 16, juce::Justification::centred);
    // detector level (grey, -80..0 dB) and the gain (accent line, 0 dB at the top), last 8 seconds; threshold dashed
    const auto h = hist_.reduced(14).withTrimmedTop(36).toFloat();
    auto ly = [&](float db) { return h.getBottom() - h.getHeight() * juce::jlimit(0.0f, 1.0f, (db + 80) / 80); };
    g.setFont(juce::FontOptions(11.0f));
    for (int d = -60; d < 0; d += 20) {
      g.setColour(grid);
      g.drawLine(h.getX(), ly(float(d)), h.getRight(), ly(float(d)));
      g.setColour(dim);
      g.drawText(juce::String(d) + " dB", int(h.getRight()) - 46, int(ly(float(d))) - 14, 44, 12, juce::Justification::right);
    }
    const int N = int(levels_.size());
    juce::Path lv, gn;
    lv.startNewSubPath(h.getX(), h.getBottom());
    for (int i = 0; i < N; ++i) {
      const float x = h.getX() + h.getWidth() * float(i) / float(N - 1);
      const int k = (pos_ + i) % N;
      lv.lineTo(x, ly(levels_[size_t(k)]));
      const float gy = h.getY() + h.getHeight() * juce::jlimit(0.0f, 1.0f, -gains_[size_t(k)] / 80);
      if (i == 0) gn.startNewSubPath(x, gy); else gn.lineTo(x, gy);
    }
    lv.lineTo(h.getRight(), h.getBottom()); lv.closeSubPath();
    g.setColour(track.withAlpha(0.95f));
    g.fillPath(lv);
    g.setColour(look_.accent);
    g.strokePath(gn, juce::PathStrokeType(2.0f));
    juce::Path tl, dashed;
    const float ty = ly(p_.value("threshold"));
    tl.startNewSubPath(h.getX(), ty); tl.lineTo(h.getRight(), ty);
    const float dash[] = {6, 5};
    juce::PathStrokeType(1.2f).createDashedStroke(dashed, tl, dash, 2);
    g.setColour(text.withAlpha(0.7f));
    g.fillPath(dashed);
    g.drawText("threshold", int(h.getX()) + 4, int(ty) - 14, 70, 12, juce::Justification::left);
    g.setColour(dim);
    g.drawText("grey: detector level   |   line: gain (top = open)", hist_.getX() + 16, hist_.getY() + 26, 400, 14,
               juce::Justification::left);
  }
  void tick() override {
    const float gdb = p_.gr.take();
    const float det = float(gain_to_db(p_.det_peak.take()));
    in_.set(float(gain_to_db(std::max(p_.in_peak[0].take(), p_.in_peak[1].take()))));
    out_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    grm_.set(gdb);
    levels_[size_t(pos_)] = det;
    gains_[size_t(pos_)] = gdb;
    pos_ = (pos_ + 1) % int(levels_.size());
    const bool exp = p_.index("mode") == gate::Expand;
    if (ratio_.isEnabled() != exp) { ratio_.setEnabled(exp); ratio_.setAlpha(exp ? 1.0f : 0.4f); }
    refresh(hist_);
    refresh(meters_.withHeight(34));
  }

 private:
  Processor& p_;
  Choice& mode_;
  Knob &thr_, &range_, &ratio_, &att_, &hold_, &rel_, &hyst_, &la_, &lo_, &hi_, &link_;
  Toggle &ext_, &listen_;
  MeterBar &in_, &grm_, &out_;
  juce::Rectangle<int> hist_, meters_, main_, side_;
  std::vector<float> levels_, gains_;
  int pos_ = 0;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::gte
