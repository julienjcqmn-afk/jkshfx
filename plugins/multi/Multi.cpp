#include "Multi.h"

namespace jksh::mbc {

using namespace jfx;
constexpr int kB = mb::kMaxBands;

static juce::String bid(int b, const char* what) { return "b" + juce::String(b + 1) + "_" + what; }
static const char* kWhat[7] = {"thr", "ratio", "att", "rel", "gain", "bypass", "solo"};

static Layout layout() {
  Layout l;
  add_choice(l, "bands", "Bands", {"1", "2", "3", "4"}, 2);
  const double xdef[3] = {120, 1000, 6000};
  for (int s = 0; s < 3; ++s)
    add_float(l, "x" + juce::String(s + 1), "Crossover " + juce::String(s + 1), {20, 20000, 1000}, xdef[s], "Hz", 0,
              [](float v) { return v >= 1000 ? juce::String(v / 1000, v < 10000 ? 2 : 1) + " kHz" : juce::String(v, 0) + " Hz"; });
  for (int b = 0; b < kB; ++b) {
    const juce::String n = "Band " + juce::String(b + 1) + " ";
    add_float(l, bid(b, "thr"), n + "threshold", {-60, 0, 0}, -20, "dB");
    add_float(l, bid(b, "ratio"), n + "ratio", {1, 20, 4}, 2, "", 1, [](float v) { return juce::String(v, v < 10 ? 1 : 0) + " : 1"; });
    add_float(l, bid(b, "att"), n + "attack", {0.05, 250, 10}, 10, "ms", 2,
              [](float v) { return format_value(v, "ms", v < 1 ? 2 : v < 10 ? 1 : 0); });
    add_float(l, bid(b, "rel"), n + "release", {5, 2500, 150}, 150, "ms", 0);
    add_float(l, bid(b, "gain"), n + "gain", {-24, 24, 0}, 0, "dB");
    add_bool(l, bid(b, "bypass"), n + "bypass", false);
    add_bool(l, bid(b, "solo"), n + "solo", false);
  }
  add_float(l, "knee", "Knee", {0, 24, 0}, 6, "dB");
  add_float(l, "mix", "Mix", {0, 100, 0}, 100, "%", 0);
  add_float(l, "output", "Output", {-24, 24, 0}, 0, "dB");
  add_float(l, "link", "Stereo link", {0, 100, 0}, 100, "%", 0);
  add_choice(l, "detect", "Detection", {"Peak", "RMS"}, 0);
  add_bool(l, "sc_ext", "External sidechain", false);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH MultiComp", false, true}, layout()) {
  for (int b = 0; b < kB; ++b)
    for (int k = 0; k < 7; ++k) raw_[b][k] = apvts.getRawParameterValue(bid(b, kWhat[k]));
}

mb::Params Processor::params() const {
  mb::Params p;
  p.bands = index("bands") + 1;
  p.xover[0] = value("x1"); p.xover[1] = value("x2"); p.xover[2] = value("x3");
  for (int b = 0; b < kB; ++b) {
    auto& bp = p.band[b];
    const auto& r = raw_[b];
    bp.threshold = r[0]->load(); bp.ratio = r[1]->load(); bp.attack_ms = r[2]->load(); bp.release_ms = r[3]->load();
    bp.gain_db = r[4]->load(); bp.bypass = r[5]->load() > 0.5f; bp.solo = r[6]->load() > 0.5f;
  }
  p.knee_db = value("knee");
  p.mix = value("mix") / 100.0;
  p.output_db = value("output");
  p.link = value("link") / 100.0;
  p.rms = index("detect") == 1;
  p.sidechain = on("sc_ext");
  return p;
}

void Processor::prepareToPlay(double sr, int) {
  rate_ = sr;
  engine_.prepare(sr);
  engine_.set(params());
  setLatencySamples(0);
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  auto main = getBusBuffer(buffer, true, 0);
  const int nch = std::min(2, main.getNumChannels()), n = buffer.getNumSamples();
  if (n == 0 || nch == 0) return;
  meter_in(main, nch);
  engine_.set(params());
  const float* side[2] = {nullptr, nullptr};
  int sch = 0;
  if (on("sc_ext") && getBusCount(true) > 1 && getBus(true, 1)->isEnabled()) {
    auto sc = getBusBuffer(buffer, true, 1);
    sch = std::min(2, sc.getNumChannels());
    for (int c = 0; c < sch; ++c) side[c] = sc.getReadPointer(c);
  }
  float* ch[2] = {main.getWritePointer(0), nch > 1 ? main.getWritePointer(1) : nullptr};
  engine_.process(ch, nch, n, sch ? side : nullptr, sch);
  for (int b = 0; b < kB; ++b) gr[b].push(float(engine_.gr_db(b)));
  meter_out(main, nch);
}

// ---------- editor ----------
static const char* band_name(int b, int nb) {
  static const char* names[4][4] = {{"FULL RANGE"}, {"LOW", "HIGH"}, {"LOW", "MID", "HIGH"}, {"LOW", "LOW MID", "HIGH MID", "HIGH"}};
  return names[nb - 1][b];
}
static juce::Colour band_colour(int b) {
  static const juce::uint32 c[4] = {0xffff6b6b, 0xffffc145, 0xff4fd1a5, 0xff5aa9ff};
  return juce::Colour(c[b]);
}
static juce::String hz(double f) { return f >= 999.5 ? juce::String(f / 1000, f < 9995 ? 2 : 1) + " kHz" : juce::String(f, 0) + " Hz"; }
static const juce::String kDot = juce::String(juce::CharPointer_UTF8("  \xc2\xb7  ")), kDash = juce::String(juce::CharPointer_UTF8(" \xe2\x80\x93 "));

// the band display: frequency regions, crossovers to drag, live gain reduction per band
class Display : public juce::Component {
 public:
  explicit Display(Processor& p) : p_(p) {}
  float gr[kB] = {0, 0, 0, 0};  // shown gain reduction (dB, smoothed by the editor)

  float x_of(double f) const {
    return float(std::log(f / 20.0) / std::log(1000.0)) * float(getWidth());
  }
  double f_of(float x) const { return 20.0 * std::pow(1000.0, double(x) / getWidth()); }

  void paint(juce::Graphics& g) override {
    using namespace colours;
    const auto pr = p_.params();
    const int nb = pr.bands;
    const float h = float(getHeight()), w = float(getWidth());
    g.setColour(bg.brighter(0.02f));
    g.fillRoundedRectangle(getLocalBounds().toFloat(), 6);
    // grid: decades and dB lines for the reduction (0 .. -24 dB from the top)
    g.setFont(juce::FontOptions(11.0f));
    const std::pair<double, const char*> marks[] = {{50, "50"}, {100, "100"}, {200, "200"}, {500, "500"}, {1000, "1k"},
                                                    {2000, "2k"}, {5000, "5k"}, {10000, "10k"}};
    for (const auto& [f, name] : marks) {
      g.setColour(grid);
      g.drawVerticalLine(int(x_of(f)), 0, h);
      g.setColour(dim);
      g.drawText(name, int(x_of(f)) + 3, int(h) - 16, 40, 14, juce::Justification::left);
    }
    for (int d = 6; d <= 18; d += 6) {
      const float y = h * float(d) / 24;
      g.setColour(grid);
      g.drawHorizontalLine(int(y), 0, w);
      g.setColour(dim);
      g.drawText("-" + juce::String(d) + " dB", int(w) - 46, int(y) - 14, 42, 12, juce::Justification::right);
    }
    bool any_solo = false;
    for (int b = 0; b < nb; ++b) any_solo |= pr.band[b].solo;
    for (int b = 0; b < nb; ++b) {
      const float x0 = b == 0 ? 0 : x_of(pr.xover[b - 1]), x1 = b == nb - 1 ? w : x_of(pr.xover[b]);
      const auto& bp = pr.band[b];
      const bool heard = !any_solo || bp.solo;
      const auto col = band_colour(b);
      g.setColour(col.withAlpha(heard ? 0.10f : 0.03f));
      g.fillRect(x0, 0.0f, x1 - x0, h);
      // threshold-ish level of the band's makeup gain: a line at its gain (dB, 0 in the middle)
      if (!bp.bypass) {
        const float depth = juce::jlimit(0.0f, 1.0f, -gr[b] / 24.0f);
        g.setColour(col.withAlpha(heard ? 0.55f : 0.2f));
        g.fillRect(x0 + 6, 0.0f, x1 - x0 - 12, h * depth);
        g.setColour(col);
        g.fillRect(x0 + 6, h * depth - 1.5f, x1 - x0 - 12, 3.0f);
      }
      g.setColour(heard ? text : dim);
      g.setFont(juce::FontOptions(13.0f, juce::Font::bold));
      const auto label = juce::Rectangle<float>(x0, h * 0.42f, x1 - x0, 18);
      g.drawText(band_name(b, nb), label, juce::Justification::centred);
      g.setFont(juce::FontOptions(12.0f));
      g.setColour(dim);
      juce::String st = bp.bypass ? "bypassed" : (gr[b] < -0.05f ? juce::String(gr[b], 1) + " dB" : "0.0 dB");
      if (bp.solo) st += kDot + "solo";
      g.drawText(st, label.translated(0, 18), juce::Justification::centred);
    }
    // crossovers
    for (int s = 0; s < nb - 1; ++s) {
      const float x = x_of(pr.xover[s]);
      g.setColour(s == drag_ || s == hover_ ? text : dim);
      g.fillRect(x - 1.5f, 0.0f, 3.0f, h);
      const auto pill = juce::Rectangle<float>(x - 34, h - 44, 68, 18);
      g.setColour(bg.withAlpha(0.9f));
      g.fillRoundedRectangle(pill, 4);
      g.setColour(s == drag_ || s == hover_ ? text : dim);
      g.setFont(juce::FontOptions(12.0f, juce::Font::bold));
      g.drawText(hz(pr.xover[s]), pill, juce::Justification::centred);
    }
  }

  void mouseMove(const juce::MouseEvent& e) override {
    const int h = hit(float(e.x));
    if (h != hover_) { hover_ = h; repaint(); }
    setMouseCursor(h >= 0 ? juce::MouseCursor::LeftRightResizeCursor : juce::MouseCursor::NormalCursor);
  }
  void mouseExit(const juce::MouseEvent&) override { hover_ = -1; repaint(); }
  void mouseDown(const juce::MouseEvent& e) override {
    drag_ = hit(float(e.x));
    if (drag_ >= 0) if (auto* prm = param(drag_)) prm->beginChangeGesture();
  }
  void mouseDrag(const juce::MouseEvent& e) override {
    if (drag_ < 0) return;
    const auto pr = p_.params();
    double f = f_of(float(e.x));
    const double lo = drag_ > 0 ? pr.xover[drag_ - 1] * 1.26 : 20, hi = drag_ < pr.bands - 2 ? pr.xover[drag_ + 1] / 1.26 : 20000;
    f = juce::jlimit(lo, std::max(lo, hi), f);
    if (auto* prm = param(drag_)) prm->setValueNotifyingHost(prm->convertTo0to1(float(f)));
    repaint();
  }
  void mouseUp(const juce::MouseEvent&) override {
    if (drag_ >= 0) if (auto* prm = param(drag_)) prm->endChangeGesture();
    drag_ = -1;
    repaint();
  }
  void mouseDoubleClick(const juce::MouseEvent& e) override {  // back to the default position
    const int s = hit(float(e.x));
    if (s < 0) return;
    if (auto* prm = param(s)) {
      prm->beginChangeGesture(); prm->setValueNotifyingHost(prm->getDefaultValue()); prm->endChangeGesture();
    }
  }

 private:
  juce::RangedAudioParameter* param(int s) { return p_.apvts.getParameter("x" + juce::String(s + 1)); }
  int hit(float x) const {
    const auto pr = p_.params();
    for (int s = 0; s < pr.bands - 1; ++s) if (std::abs(x - x_of(pr.xover[s])) < 7) return s;
    return -1;
  }
  Processor& p_;
  int drag_ = -1, hover_ = -1;
};

class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH MultiComp", "multiband compressor  ·  up to 4 bands", juce::Colour(0xff4fd1a5), 1000, 710),
        p_(p), display_(p),
        bands_(choice("bands", "Bands")), knee_(knob("knee", "Knee")), mix_(knob("mix", "Mix")),
        out_(knob("output", "Output")), link_(knob("link", "Link")), detect_(choice("detect", "Detection")),
        ext_(toggle("sc_ext", "External SC")), in_m_(meter()), out_m_(meter()) {
    add(display_);
    for (int b = 0; b < kB; ++b) {
      auto& u = ui_[b];
      u.thr = &knob(bid(b, "thr"), "Threshold");
      u.ratio = &knob(bid(b, "ratio"), "Ratio");
      u.gain = &knob(bid(b, "gain"), "Gain");
      u.att = &knob(bid(b, "att"), "Attack");
      u.rel = &knob(bid(b, "rel"), "Release");
      u.solo = &toggle(bid(b, "solo"), "Solo");
      u.bypass = &toggle(bid(b, "bypass"), "Bypass");
    }
    layout_content();
  }

 protected:
  void layout_content() override {
    display_.setBounds(16, 66, 900, 250);
    meters_ = {928, 66, 56, 250};
    in_m_.setBounds(meters_.getX() + 10, meters_.getY() + 30, 14, meters_.getHeight() - 56);
    out_m_.setBounds(meters_.getRight() - 24, meters_.getY() + 30, 14, meters_.getHeight() - 56);
    const int w = (968 - 3 * 10) / 4;
    for (int b = 0; b < kB; ++b) {
      auto& u = ui_[b];
      u.area = {16 + b * (w + 10), 328, w, 236};
      auto r = u.area.reduced(8, 0).withTrimmedTop(26).withTrimmedBottom(6);
      row(r.removeFromTop(100), {u.thr, u.ratio, u.gain});
      auto r2 = r.removeFromTop(100);
      auto t = r2.removeFromRight(r2.getWidth() * 2 / 5);
      row(r2, {u.att, u.rel});
      t = t.withSizeKeepingCentre(t.getWidth(), 60);
      u.solo->setBounds(t.removeFromTop(28));
      t.removeFromTop(4);
      u.bypass->setBounds(t.removeFromTop(28));
    }
    global_ = {16, 576, 968, 120};
    auto g = global_.reduced(10, 0).withTrimmedTop(22).withTrimmedBottom(18);
    auto ext = g.removeFromRight(150);
    row(g, {&bands_, &knee_, &mix_, &out_, &link_, &detect_});
    ext_.setBounds(ext.withSizeKeepingCentre(ext.getWidth(), 28));
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, meters_, "");
    const int nb = p_.index("bands") + 1;
    const auto pr = p_.params();
    for (int b = 0; b < kB; ++b) {
      const auto& u = ui_[b];
      juce::String title = "BAND " + juce::String(b + 1);
      if (b < nb) {
        const double lo = b == 0 ? 20 : pr.xover[b - 1], hi = b == nb - 1 ? 20000 : pr.xover[b];
        title += kDot + hz(lo) + kDash + hz(hi);
      } else {
        title += kDot + "off (set Bands below)";
      }
      section(g, u.area, title);
      g.setColour(band_colour(b).withAlpha(b < nb ? 1.0f : 0.3f));
      g.fillRect(u.area.getX() + 1, u.area.getY() + 1, 4, 20);
    }
    section(g, global_, "GLOBAL");
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    g.drawText("Drag the lines between the bands to move the crossovers (double-click: back to default).  Solo: hear one band.",
               global_.reduced(12, 4), juce::Justification::bottomLeft);
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.0f));
    g.drawText("IN", in_m_.getX() - 6, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("OUT", out_m_.getX() - 6, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
  }
  void tick() override {
    const int nb = p_.index("bands") + 1;
    for (int b = 0; b < kB; ++b) {
      const float v = p_.gr[b].take();
      display_.gr[b] = v < display_.gr[b] ? v : display_.gr[b] + (v - display_.gr[b]) * 0.25f;
      auto& u = ui_[b];
      const bool en = b < nb;
      if (u.thr->isEnabled() != en) {
        for (juce::Component* c : {(juce::Component*)u.thr, (juce::Component*)u.ratio, (juce::Component*)u.gain,
                                   (juce::Component*)u.att, (juce::Component*)u.rel, (juce::Component*)u.solo,
                                   (juce::Component*)u.bypass}) {
          c->setEnabled(en);
          c->setAlpha(en ? 1.0f : 0.35f);
        }
        refresh(u.area);
      }
    }
    in_m_.set(float(gain_to_db(std::max(p_.in_peak[0].take(), p_.in_peak[1].take()))));
    out_m_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    display_.repaint();
    // band titles show the crossover frequencies: refresh them when those move
    const auto pr = p_.params();
    const double key = pr.xover[0] + pr.xover[1] * 3 + pr.xover[2] * 7 + nb;
    if (key != last_key_) { last_key_ = key; for (auto& u : ui_) refresh(u.area.withHeight(24)); }
  }

 private:
  struct BandUi { Knob *thr, *ratio, *gain, *att, *rel; Toggle *solo, *bypass; juce::Rectangle<int> area; };
  Processor& p_;
  Display display_;
  Choice& bands_;
  Knob &knee_, &mix_, &out_, &link_;
  Choice& detect_;
  Toggle& ext_;
  MeterBar &in_m_, &out_m_;
  BandUi ui_[kB];
  juce::Rectangle<int> meters_, global_;
  double last_key_ = 0;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::mbc
