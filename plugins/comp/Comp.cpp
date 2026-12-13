#include "Comp.h"

namespace jksh::cmp {

using namespace jfx;

static Layout layout() {
  Layout l;
  add_choice(l, "style", "Style", {"Clean", "Punch", "Glue", "Opto", "Vintage"}, 0);
  add_float(l, "threshold", "Threshold", {-60, 0, 0}, -18, "dB");
  add_float(l, "ratio", "Ratio", {1, 20, 4}, 4, "", 1, [](float v) { return juce::String(v, v < 10 ? 1 : 0) + " : 1"; });
  add_float(l, "attack", "Attack", {0.05, 250, 10}, 10, "ms", 2,
            [](float v) { return format_value(v, "ms", v < 1 ? 2 : v < 10 ? 1 : 0); });
  add_float(l, "release", "Release", {5, 2500, 150}, 150, "ms", 0);
  add_float(l, "knee", "Knee", {0, 24, 0}, 6, "dB");
  add_float(l, "makeup", "Makeup", {-12, 24, 0}, 0, "dB");
  add_bool(l, "auto_makeup", "Auto makeup", false);
  add_float(l, "mix", "Mix", {0, 100, 0}, 100, "%", 0);
  add_float(l, "sc_hpf", "Sidechain low cut", {20, 500, 100}, 20, "Hz", 0,
            [](float v) { return v <= 20.5f ? juce::String("Off") : format_value(v, "Hz", 0); });
  add_bool(l, "sc_ext", "External sidechain", false);
  add_float(l, "link", "Stereo link", {0, 100, 0}, 100, "%", 0);
  add_float(l, "lookahead", "Lookahead", {0, 10, 2}, 0, "ms", 1);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH Comp", false, true}, layout()) {}

comp::Params Processor::params() const {
  comp::Params p;
  p.style = index("style");
  p.threshold = value("threshold");
  p.ratio = value("ratio");
  p.attack_ms = value("attack");
  p.release_ms = value("release");
  p.knee_db = value("knee");
  p.makeup_db = value("makeup");
  p.auto_makeup = on("auto_makeup");
  p.mix = value("mix") / 100.0;
  p.sc_hpf_hz = value("sc_hpf") <= 20.5f ? 0 : value("sc_hpf");
  p.link = value("link") / 100.0;
  p.lookahead_ms = value("lookahead");
  return p;
}

void Processor::prepareToPlay(double sr, int block) {
  engine_.prepare(sr, block);
  engine_.set(params());
  setLatencySamples(engine_.latency());
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  auto main = getBusBuffer(buffer, true, 0);
  const int nch = std::min(2, main.getNumChannels()), n = buffer.getNumSamples();
  if (n == 0 || nch == 0) return;
  meter_in(main, nch);
  const auto p = params();
  engine_.set(p);
  if (engine_.latency() != getLatencySamples()) setLatencySamples(engine_.latency());
  const float* side[2] = {nullptr, nullptr};
  int sch = 0;
  if (on("sc_ext") && getBusCount(true) > 1 && getBus(true, 1)->isEnabled()) {
    auto sc = getBusBuffer(buffer, true, 1);
    sch = std::min(2, sc.getNumChannels());
    for (int c = 0; c < sch; ++c) side[c] = sc.getReadPointer(c);
  }
  float* ch[2] = {main.getWritePointer(0), nch > 1 ? main.getWritePointer(1) : nullptr};
  gr.push(engine_.process(ch, nch, sch ? side : nullptr, sch, n));
  meter_out(main, nch);
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH Comp", "compressor  ·  clean · punch · glue · opto · vintage", juce::Colour(0xffffb347), 940, 480),
        p_(p),
        style_(choice("style", "Style")),
        thr_(knob("threshold", "Threshold")),
        ratio_(knob("ratio", "Ratio")),
        att_(knob("attack", "Attack")),
        rel_(knob("release", "Release")),
        knee_(knob("knee", "Knee")),
        makeup_(knob("makeup", "Makeup")),
        mix_(knob("mix", "Mix")),
        hpf_(knob("sc_hpf", "SC low cut")),
        link_(knob("link", "Link")),
        la_(knob("lookahead", "Lookahead")),
        auto_(toggle("auto_makeup", "Auto gain")),
        ext_(toggle("sc_ext", "External SC")),
        in_(meter()), grm_(meter(MeterBar::Reduction)), out_(meter()) {
    history_.assign(240, 0.0f);
    layout_content();
  }

 protected:
  void layout_content() override {
    curve_ = {16, 70, 250, 250};
    hist_ = {278, 70, 560, 250};
    meters_ = {850, 70, 74, 396};
    main_ = {16, 332, 560, 134};
    side_ = {588, 332, 250, 134};
    style_.setBounds(hist_.getRight() - 170, hist_.getY() + 6, 158, 40);
    auto r = main_.reduced(10, 0).withTrimmedTop(24).withTrimmedBottom(6);
    row(r, {&thr_, &ratio_, &att_, &rel_, &knee_, &makeup_, &mix_});
    auto s = side_.reduced(10, 0).withTrimmedTop(24).withTrimmedBottom(6);
    auto toggles = s.removeFromBottom(26);
    row(s, {&hpf_, &link_, &la_});
    row(toggles, {&auto_, &ext_});
    auto m = meters_.reduced(10, 0).withTrimmedTop(30).withTrimmedBottom(26);
    const int w = 14, gap = (m.getWidth() - 3 * w) / 2;
    in_.setBounds(m.getX(), m.getY(), w, m.getHeight());
    grm_.setBounds(m.getX() + w + gap, m.getY(), w, m.getHeight());
    out_.setBounds(m.getRight() - w, m.getY(), w, m.getHeight());
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, curve_, "CURVE");
    section(g, hist_, "GAIN REDUCTION");
    section(g, meters_, "");
    section(g, main_, "COMPRESSOR");
    section(g, side_, "DETECTOR");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    const int mx = meters_.getX() + 10, mw = meters_.getWidth() - 20;
    g.drawText("IN", mx - 6, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("GR", mx + mw / 2 - 13, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("OUT", mx + mw - 20, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText(juce::String(gr_now_, 1) + " dB", meters_.getX(), meters_.getY() + 8, meters_.getWidth(), 14,
               juce::Justification::centred);

    const auto pr = p_.params();
    // static curve: input dB (x) -> output dB (y), -60 .. 0
    const auto a = curve_.reduced(16).withTrimmedTop(14).toFloat();
    auto px = [&](double db) { return a.getX() + float((db + 60) / 60) * a.getWidth(); };
    auto py = [&](double db) { return a.getBottom() - float((db + 60) / 60) * a.getHeight(); };
    g.setColour(grid);
    for (int d = -48; d < 0; d += 12) { g.drawLine(px(d), a.getY(), px(d), a.getBottom()); g.drawLine(a.getX(), py(d), a.getRight(), py(d)); }
    g.setColour(track);
    g.drawLine(px(-60), py(-60), px(0), py(0));
    const double makeup = pr.makeup_db + (pr.auto_makeup ? comp::auto_makeup_db(pr) : 0);
    juce::Path c;
    for (int i = 0; i <= 120; ++i) {
      const double x = -60 + 60.0 * i / 120;
      const double y = std::clamp(x + comp::static_gain(x, pr.threshold, pr.ratio, pr.knee_db) + makeup, -60.0, 0.0);
      if (i == 0) c.startNewSubPath(px(x), py(y)); else c.lineTo(px(x), py(y));
    }
    g.setColour(look_.accent);
    g.strokePath(c, juce::PathStrokeType(2.5f));
    g.setColour(dim.withAlpha(0.6f));
    g.drawLine(px(pr.threshold), a.getY(), px(pr.threshold), a.getBottom(), 1);
    if (level_db_ > -60) {
      const double y = std::clamp(level_db_ + comp::static_gain(level_db_, pr.threshold, pr.ratio, pr.knee_db) + makeup, -60.0, 0.0);
      g.setColour(text);
      g.fillEllipse(px(level_db_) - 5, py(y) - 5, 10, 10);
    }
    // history: input level (grey) and gain reduction (from the top), last 8 seconds
    const auto h = hist_.reduced(14).withTrimmedTop(40).toFloat();
    g.setColour(grid);
    for (int d = 6; d < 24; d += 6) {
      const float y = h.getY() + h.getHeight() * float(d) / 24;
      g.drawLine(h.getX(), y, h.getRight(), y);
      g.setColour(dim);
      g.drawText("-" + juce::String(d), int(h.getRight()) - 26, int(y) - 14, 24, 12, juce::Justification::right);
      g.setColour(grid);
    }
    const int N = int(history_.size());
    juce::Path lv, grp;
    lv.startNewSubPath(h.getX(), h.getBottom());
    grp.startNewSubPath(h.getX(), h.getY());
    for (int i = 0; i < N; ++i) {
      const float x = h.getX() + h.getWidth() * float(i) / float(N - 1);
      const float l = levels_[size_t((pos_ + i) % N)], r = history_[size_t((pos_ + i) % N)];
      lv.lineTo(x, h.getBottom() - h.getHeight() * juce::jlimit(0.0f, 1.0f, (l + 60) / 60));
      grp.lineTo(x, h.getY() + h.getHeight() * juce::jlimit(0.0f, 1.0f, -r / 24));
    }
    lv.lineTo(h.getRight(), h.getBottom()); lv.closeSubPath();
    grp.lineTo(h.getRight(), h.getY()); grp.closeSubPath();
    g.setColour(track.withAlpha(0.9f));
    g.fillPath(lv);
    g.setColour(look_.accent.withAlpha(0.35f));
    g.fillPath(grp);
    g.setColour(look_.accent);
    g.strokePath(grp, juce::PathStrokeType(1.5f));
  }
  void tick() override {
    const float il = p_.in_peak[0].take(), ir = p_.in_peak[1].take();
    const float lin = std::max(il, ir);
    const float g = p_.gr.take();
    in_.set(float(gain_to_db(lin)));
    out_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    grm_.set(g);
    gr_now_ = g;
    const float ldb = float(gain_to_db(lin));
    level_db_ = ldb > level_db_ ? ldb : std::max(ldb, level_db_ - 1.5f);
    if (levels_.empty()) levels_.assign(history_.size(), -100.0f);
    history_[size_t(pos_)] = g;
    levels_[size_t(pos_)] = ldb;
    pos_ = (pos_ + 1) % int(history_.size());
    refresh(curve_);
    refresh(hist_);
    refresh(meters_.withHeight(30));
  }

 private:
  Processor& p_;
  Choice& style_;
  Knob &thr_, &ratio_, &att_, &rel_, &knee_, &makeup_, &mix_, &hpf_, &link_, &la_;
  Toggle &auto_, &ext_;
  MeterBar &in_, &grm_, &out_;
  juce::Rectangle<int> curve_, hist_, meters_, main_, side_;
  std::vector<float> history_, levels_;
  int pos_ = 0;
  float gr_now_ = 0, level_db_ = -100;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::cmp
