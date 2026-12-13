#include "MultiDrive.h"

namespace jksh::mdr {

using namespace jfx;
constexpr int kB = mdrive::kMaxBands;

static juce::String bid(int b, const char* what) { return "b" + juce::String(b + 1) + "_" + what; }
static const char* kWhat[6] = {"style", "drive", "mix", "level", "bypass", "solo"};
static const juce::StringArray kStyles{"Tube", "Tape", "Transistor", "Fuzz"};
static juce::String hz(double f) { return f >= 999.5 ? juce::String(f / 1000, f < 9995 ? 2 : 1) + " kHz" : juce::String(f, 0) + " Hz"; }
static const juce::String kDot = juce::String(juce::CharPointer_UTF8("  \xc2\xb7  ")), kDash = juce::String(juce::CharPointer_UTF8(" \xe2\x80\x93 "));

static Layout layout() {
  Layout l;
  add_choice(l, "bands", "Bands", {"1", "2", "3", "4"}, 2);
  const double xdef[3] = {150, 1500, 7000};
  for (int s = 0; s < 3; ++s)
    add_float(l, "x" + juce::String(s + 1), "Crossover " + juce::String(s + 1), {20, 20000, 1000}, xdef[s], "Hz", 0,
              [](float v) { return hz(v); });
  const int sdef[4] = {drive::Tube, drive::Tape, drive::Tube, drive::Transistor};
  for (int b = 0; b < kB; ++b) {
    const juce::String n = "Band " + juce::String(b + 1) + " ";
    add_choice(l, bid(b, "style"), n + "style", kStyles, sdef[b]);
    add_float(l, bid(b, "drive"), n + "drive", {0, 36, 0}, 6, "dB");
    add_float(l, bid(b, "mix"), n + "mix", {0, 100, 0}, 100, "%", 0);
    add_float(l, bid(b, "level"), n + "level", {-24, 24, 0}, 0, "dB");
    add_bool(l, bid(b, "bypass"), n + "bypass", false);
    add_bool(l, bid(b, "solo"), n + "solo", false);
  }
  add_float(l, "mix", "Mix", {0, 100, 0}, 100, "%", 0);
  add_float(l, "output", "Output", {-24, 24, 0}, 0, "dB");
  add_bool(l, "auto_gain", "Auto gain", true);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH MultiDrive"}, layout()) {
  for (int b = 0; b < kB; ++b)
    for (int k = 0; k < 6; ++k) raw_[b][k] = apvts.getRawParameterValue(bid(b, kWhat[k]));
}

mdrive::Params Processor::params() const {
  mdrive::Params p;
  p.bands = index("bands") + 1;
  p.xover[0] = value("x1"); p.xover[1] = value("x2"); p.xover[2] = value("x3");
  for (int b = 0; b < kB; ++b) {
    auto& bp = p.band[b];
    const auto& r = raw_[b];
    bp.style = int(std::lround(r[0]->load())); bp.drive_db = r[1]->load(); bp.mix = r[2]->load() / 100.0;
    bp.level_db = r[3]->load(); bp.bypass = r[4]->load() > 0.5f; bp.solo = r[5]->load() > 0.5f;
  }
  p.mix = value("mix") / 100.0;
  p.output_db = value("output");
  p.auto_gain = on("auto_gain");
  return p;
}

void Processor::prepareToPlay(double sr, int block) {
  // 4x, linear-phase half-band filters, like JKSH Drive
  os_ = std::make_unique<juce::dsp::Oversampling<float>>(
      2, 2, juce::dsp::Oversampling<float>::filterHalfBandFIREquiripple, true, true);
  max_block_ = std::max(16, block);
  os_->initProcessing(size_t(max_block_));
  setLatencySamples(int(std::lround(os_->getLatencyInSamples())));
  engine_.prepare(sr * 4, max_block_ * 4);
  engine_.set(params());
}

void Processor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer&) {
  juce::ScopedNoDenormals nd;
  const int nch = std::min(2, main_out()), n = buffer.getNumSamples();
  if (!os_ || n == 0 || nch <= 0) return;
  for (int c = main_in(); c < nch; ++c) buffer.copyFrom(c, 0, buffer, 0, 0, n);
  meter_in(buffer, nch);
  engine_.set(params());
  // hosts may send longer blocks than announced: work in pieces the oversampler was prepared for
  for (int pos = 0; pos < n; pos += max_block_) {
    const int m = std::min(max_block_, n - pos);
    float* out[2] = {buffer.getWritePointer(0) + pos, nch > 1 ? buffer.getWritePointer(1) + pos : nullptr};
    juce::dsp::AudioBlock<float> block(out, size_t(nch), size_t(m));
    auto up = os_->processSamplesUp(block);
    float* upch[2] = {up.getChannelPointer(0), nch > 1 ? up.getChannelPointer(1) : nullptr};
    engine_.process(upch, nch, int(up.getNumSamples()));
    os_->processSamplesDown(block);
  }
  meter_out(buffer, nch);
}

// ---------- editor ----------
static const char* band_name(int b, int nb) {
  static const char* names[4][4] = {{"FULL RANGE"}, {"LOW", "HIGH"}, {"LOW", "MID", "HIGH"}, {"LOW", "LOW MID", "HIGH MID", "HIGH"}};
  return names[nb - 1][b];
}
static juce::Colour band_colour(int b) {
  static const juce::uint32 c[4] = {0xffff8a4c, 0xffffc145, 0xffff5f7e, 0xffc77dff};
  return juce::Colour(c[b]);
}

// the band display: frequency regions, crossovers to drag, each band's drive as a bar from the bottom
class Display : public juce::Component {
 public:
  explicit Display(Processor& p) : p_(p) {}
  float x_of(double f) const { return float(std::log(f / 20.0) / std::log(1000.0)) * float(getWidth()); }
  double f_of(float x) const { return 20.0 * std::pow(1000.0, double(x) / getWidth()); }

  void paint(juce::Graphics& g) override {
    using namespace colours;
    const auto pr = p_.params();
    const int nb = pr.bands;
    const float h = float(getHeight()), w = float(getWidth());
    g.setColour(bg.brighter(0.02f));
    g.fillRoundedRectangle(getLocalBounds().toFloat(), 6);
    g.setFont(juce::FontOptions(11.0f));
    const std::pair<double, const char*> marks[] = {{50, "50"}, {100, "100"}, {200, "200"}, {500, "500"}, {1000, "1k"},
                                                    {2000, "2k"}, {5000, "5k"}, {10000, "10k"}};
    for (const auto& [f, name] : marks) {
      g.setColour(grid);
      g.drawVerticalLine(int(x_of(f)), 0, h);
      g.setColour(dim);
      g.drawText(name, int(x_of(f)) + 3, int(h) - 16, 40, 14, juce::Justification::left);
    }
    bool any_solo = false;
    for (int b = 0; b < nb; ++b) any_solo |= pr.band[b].solo;
    for (int b = 0; b < nb; ++b) {
      const float x0 = b == 0 ? 0 : x_of(pr.xover[b - 1]), x1 = b == nb - 1 ? w : x_of(pr.xover[b]);
      const auto& bp = pr.band[b];
      const bool heard = !any_solo || bp.solo;
      const auto col = band_colour(b);
      g.setColour(col.withAlpha(heard ? 0.08f : 0.03f));
      g.fillRect(x0, 0.0f, x1 - x0, h);
      if (!bp.bypass) {  // drive 0..36 dB as a bar from the bottom
        const float hh = (h - 30) * float(bp.drive_db / 36.0) * float(0.3 + 0.7 * bp.mix);
        g.setColour(col.withAlpha(heard ? 0.5f : 0.18f));
        g.fillRect(x0 + 6, h - 20 - hh, x1 - x0 - 12, hh);
        g.setColour(col);
        g.fillRect(x0 + 6, h - 21.5f - hh, x1 - x0 - 12, 3.0f);
      }
      const auto label = juce::Rectangle<float>(x0, 26, x1 - x0, 18);
      g.setColour(heard ? text : dim);
      g.setFont(juce::FontOptions(13.0f, juce::Font::bold));
      g.drawText(band_name(b, nb), label, juce::Justification::centred);
      g.setFont(juce::FontOptions(12.0f));
      g.setColour(dim);
      juce::String st = bp.bypass ? juce::String("bypassed") : kStyles[bp.style] + kDot + "+" + juce::String(bp.drive_db, 1) + " dB";
      if (bp.solo) st += kDot + "solo";
      g.drawText(st, label.translated(0, 18), juce::Justification::centred);
    }
    for (int s = 0; s < nb - 1; ++s) {
      const float x = x_of(pr.xover[s]);
      g.setColour(s == drag_ || s == hover_ ? text : dim);
      g.fillRect(x - 1.5f, 0.0f, 3.0f, h);
      const auto pill = juce::Rectangle<float>(x - 34, 6, 68, 18);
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
    const double lo = drag_ > 0 ? pr.xover[drag_ - 1] * 1.26 : 20, hi = drag_ < pr.bands - 2 ? pr.xover[drag_ + 1] / 1.26 : 20000;
    const double f = juce::jlimit(lo, std::max(lo, hi), f_of(float(e.x)));
    if (auto* prm = param(drag_)) prm->setValueNotifyingHost(prm->convertTo0to1(float(f)));
    repaint();
  }
  void mouseUp(const juce::MouseEvent&) override {
    if (drag_ >= 0) if (auto* prm = param(drag_)) prm->endChangeGesture();
    drag_ = -1;
    repaint();
  }
  void mouseDoubleClick(const juce::MouseEvent& e) override {
    const int s = hit(float(e.x));
    if (s < 0) return;
    if (auto* prm = param(s)) { prm->beginChangeGesture(); prm->setValueNotifyingHost(prm->getDefaultValue()); prm->endChangeGesture(); }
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
      : FxEditor(p, "JKSH MultiDrive", "multiband saturation  ·  up to 4 bands", juce::Colour(0xffff8a4c), 1000, 730),
        p_(p), display_(p),
        bands_(choice("bands", "Bands")), mix_(knob("mix", "Mix")), out_(knob("output", "Output")),
        auto_(toggle("auto_gain", "Auto gain")), in_m_(meter()), out_m_(meter()) {
    add(display_);
    for (int b = 0; b < kB; ++b) {
      auto& u = ui_[b];
      u.style = &choice(bid(b, "style"), "Style");
      u.drive = &knob(bid(b, "drive"), "Drive");
      u.mix = &knob(bid(b, "mix"), "Mix");
      u.level = &knob(bid(b, "level"), "Level");
      u.solo = &toggle(bid(b, "solo"), "Solo");
      u.bypass = &toggle(bid(b, "bypass"), "Bypass");
    }
    layout_content();
  }

 protected:
  void layout_content() override {
    display_.setBounds(16, 66, 900, 240);
    meters_ = {928, 66, 56, 240};
    in_m_.setBounds(meters_.getX() + 10, meters_.getY() + 30, 14, meters_.getHeight() - 56);
    out_m_.setBounds(meters_.getRight() - 24, meters_.getY() + 30, 14, meters_.getHeight() - 56);
    const int w = (968 - 3 * 10) / 4;
    for (int b = 0; b < kB; ++b) {
      auto& u = ui_[b];
      u.area = {16 + b * (w + 10), 318, w, 236};
      auto r = u.area.reduced(8, 0).withTrimmedTop(26).withTrimmedBottom(6);
      auto top = r.removeFromTop(52);
      auto tg = top.removeFromRight(top.getWidth() * 2 / 5);
      u.style->setBounds(top);
      u.solo->setBounds(tg.removeFromTop(26));
      u.bypass->setBounds(tg.removeFromTop(26));
      r.removeFromTop(6);
      row(r, {u.drive, u.mix, u.level});
    }
    global_ = {16, 566, 968, 152};
    auto g = global_.reduced(10, 0).withTrimmedTop(22).withTrimmedBottom(18);
    auto t = g.removeFromRight(180);
    row(g.removeFromLeft(560), {&bands_, &mix_, &out_});
    auto_.setBounds(t.withSizeKeepingCentre(t.getWidth(), 28));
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
    g.drawText("Drag the lines between the bands to move the crossovers (double-click: back to default).  Auto gain keeps each band's level while you push the drive.",
               global_.reduced(12, 4), juce::Justification::bottomLeft);
    g.drawText("IN", in_m_.getX() - 6, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("OUT", out_m_.getX() - 6, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
  }
  void tick() override {
    const int nb = p_.index("bands") + 1;
    for (int b = 0; b < kB; ++b) {
      auto& u = ui_[b];
      const bool en = b < nb;
      if (u.drive->isEnabled() != en) {
        for (juce::Component* c : {(juce::Component*)u.style, (juce::Component*)u.drive, (juce::Component*)u.mix,
                                   (juce::Component*)u.level, (juce::Component*)u.solo, (juce::Component*)u.bypass}) {
          c->setEnabled(en);
          c->setAlpha(en ? 1.0f : 0.35f);
        }
        refresh(u.area);
      }
    }
    in_m_.set(float(gain_to_db(std::max(p_.in_peak[0].take(), p_.in_peak[1].take()))));
    out_m_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    const auto pr = p_.params();
    double key = nb;
    for (int b = 0; b < kB; ++b) key += pr.band[b].drive_db * (b + 2) + pr.band[b].style * 1000 * (b + 1) + pr.band[b].mix * 7 + pr.band[b].solo * 13 + pr.band[b].bypass * 17;
    for (double x : pr.xover) key += x * 3;
    if (key != last_key_) {
      last_key_ = key;
      display_.repaint();
      for (auto& u : ui_) refresh(u.area.withHeight(24));
    }
  }

 private:
  struct BandUi { Choice* style; Knob *drive, *mix, *level; Toggle *solo, *bypass; juce::Rectangle<int> area; };
  Processor& p_;
  Display display_;
  Choice& bands_;
  Knob &mix_, &out_;
  Toggle& auto_;
  MeterBar &in_m_, &out_m_;
  BandUi ui_[kB];
  juce::Rectangle<int> meters_, global_;
  double last_key_ = -1;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::mdr
