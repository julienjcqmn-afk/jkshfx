#include "DeEss.h"

namespace jksh::des {

using namespace jfx;

static juce::String khz(float v) { return juce::String(v / 1000, v < 9995 ? 2 : 1) + " kHz"; }

static Layout layout() {
  Layout l;
  add_float(l, "freq", "Frequency", {2000, 16000, 6000}, 6000, "Hz", 0, khz);
  add_float(l, "threshold", "Threshold", {-60, 0, 0}, -30, "dB");
  add_float(l, "range", "Range", {0, 24, 0}, 8, "dB");
  add_float(l, "release", "Release", {10, 500, 80}, 60, "ms", 0);
  add_float(l, "lookahead", "Lookahead", {0, 10, 2}, 1, "ms", 1);
  add_float(l, "link", "Stereo link", {0, 100, 0}, 100, "%", 0);
  add_choice(l, "mode", "Mode", {"Split (highs only)", "Wideband"}, 0);
  add_choice(l, "detect", "Detection", {"High-pass", "Band"}, 0);
  add_bool(l, "relative", "Relative threshold", false);
  add_bool(l, "listen", "Listen", false);
  // stage features (added later: an older project without them loads with them off, see setStateInformation)
  add_bool(l, "live", "Live (no latency)", true);
  add_bool(l, "auto_thr", "Auto threshold", true);
  add_float(l, "sens", "Sensitivity", {0, 100, 0}, 50, "%", 0);
  add_bool(l, "auto_freq", "Auto frequency", true);
  add_float(l, "guard", "Bleed guard", {0, 100, 0}, 50, "%", 0);
  return l;
}

Processor::Processor() : FxProcessor({"JKSH DeEss"}, layout()) {}

deess::Params Processor::params() const {
  deess::Params p;
  p.freq = value("freq");
  p.threshold = value("threshold");
  p.range_db = value("range");
  p.release_ms = value("release");
  p.lookahead_ms = value("lookahead");
  p.link = value("link") / 100.0;
  p.split = index("mode") == 0;
  p.band = index("detect") == 1;
  p.relative = on("relative");
  p.listen = on("listen");
  p.live = on("live");
  p.auto_threshold = on("auto_thr");
  p.sensitivity = value("sens");
  p.auto_freq = on("auto_freq");
  p.guard = value("guard") / 100.0;
  return p;
}

void Processor::setStateInformation(const void* data, int size) {
  // projects saved before the stage features keep sounding the way they did: those switches are written into the
  // saved settings as off before they load (no extra automation events, nothing changes after loading)
  auto xml = getXmlFromBinary(data, size);
  if (xml && xml->hasTagName(apvts.state.getType()) && !xml->getChildByAttribute("id", "live")
      && xml->getStringAttribute("plugin", getName()) == getName()) {
    for (const char* id : {"live", "auto_thr", "auto_freq", "guard"}) {
      if (xml->getChildByAttribute("id", id)) continue;
      auto* prm = xml->createNewChildElement("PARAM");
      prm->setAttribute("id", id);
      prm->setAttribute("value", 0.0);
    }
    juce::MemoryBlock fixed;
    copyXmlToBinary(*xml, fixed);
    FxProcessor::setStateInformation(fixed.getData(), int(fixed.getSize()));
    return;
  }
  FxProcessor::setStateInformation(data, size);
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
  float* ch[2] = {main.getWritePointer(0), nch > 1 ? main.getWritePointer(1) : nullptr};
  gr.push(engine_.process(ch, nch, n));
  freq_now.store(float(engine_.frequency()), std::memory_order_relaxed);
  thr_now.store(float(engine_.threshold()), std::memory_order_relaxed);
  meter_out(main, nch);
}

// ---------- presets ----------
struct Preset { const char* name; std::vector<std::pair<const char*, float>> values; };
static const std::vector<Preset>& presets() {
  // every preset sets the whole de-esser, so the result never depends on what was set before
  static const std::vector<Preset> list = {
      {"Live vocal (all-round)", {{"live", 1}, {"auto_thr", 1}, {"sens", 50}, {"auto_freq", 1}, {"guard", 50}, {"freq", 6000},
                                  {"range", 8}, {"release", 60}, {"link", 100}, {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
      {"Male vocal", {{"live", 1}, {"auto_thr", 1}, {"sens", 50}, {"auto_freq", 0}, {"guard", 50}, {"freq", 4500},
                      {"range", 8}, {"release", 60}, {"link", 100}, {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
      {"Female vocal", {{"live", 1}, {"auto_thr", 1}, {"sens", 50}, {"auto_freq", 0}, {"guard", 50}, {"freq", 6500},
                        {"range", 8}, {"release", 60}, {"link", 100}, {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
      {"Rap / spoken word", {{"live", 1}, {"auto_thr", 1}, {"sens", 60}, {"auto_freq", 1}, {"guard", 50}, {"freq", 5500},
                             {"range", 10}, {"release", 40}, {"link", 100}, {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
      {"Handheld mic, sung close", {{"live", 1}, {"auto_thr", 1}, {"sens", 45}, {"auto_freq", 1}, {"guard", 60}, {"freq", 6000},
                                    {"range", 10}, {"release", 60}, {"link", 100}, {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
      {"Headset mic", {{"live", 1}, {"auto_thr", 1}, {"sens", 55}, {"auto_freq", 1}, {"guard", 30}, {"freq", 6000},
                       {"range", 6}, {"release", 50}, {"link", 100}, {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
      {"Gentle", {{"live", 1}, {"auto_thr", 1}, {"sens", 30}, {"auto_freq", 1}, {"guard", 50}, {"freq", 6000},
                  {"range", 5}, {"release", 90}, {"link", 100}, {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
      {"Studio (lookahead, manual)", {{"live", 0}, {"auto_thr", 0}, {"sens", 50}, {"auto_freq", 0}, {"guard", 0}, {"lookahead", 2},
                                      {"threshold", -30}, {"freq", 6000}, {"range", 8}, {"release", 60}, {"link", 100},
                                      {"mode", 0}, {"detect", 0}, {"relative", 0}, {"listen", 0}}},
  };
  return list;
}

// ---------- editor ----------
class Editor : public FxEditor {
 public:
  explicit Editor(Processor& p)
      : FxEditor(p, "JKSH DeEss", "de-esser  ·  made for the stage", juce::Colour(0xffb48cff), 960, 580),
        p_(p),
        freq_(knob("freq", "Frequency")), thr_(knob("threshold", "Threshold")), sens_(knob("sens", "Sensitivity")),
        range_(knob("range", "Range")), rel_(knob("release", "Release")), la_(knob("lookahead", "Lookahead")),
        link_(knob("link", "Link")), guard_(knob("guard", "Bleed guard")),
        mode_(choice("mode", "Mode")), detect_(choice("detect", "Detection")),
        live_(toggle("live", "Live (no latency)")), auto_thr_(toggle("auto_thr", "Auto threshold")),
        auto_freq_(toggle("auto_freq", "Auto frequency")), relative_(toggle("relative", "Relative")),
        listen_(toggle("listen", "Listen")), in_(meter()), grm_(meter(MeterBar::Reduction)), out_(meter()) {
    history_.assign(240, 0.0f);
    preset_.setTextWhenNothingSelected("Presets");
    int id = 1;
    for (const auto& pr : presets()) preset_.addItem(pr.name, id++);
    preset_.onChange = [this] { apply(preset_.getSelectedId() - 1); };
    add(preset_);
    layout_content();
  }

 protected:
  void apply(int which) {
    if (which < 0 || which >= int(presets().size())) return;
    for (const auto& [id, v] : presets()[size_t(which)].values)
      if (auto* prm = p_.apvts.getParameter(id)) {
        prm->beginChangeGesture();
        prm->setValueNotifyingHost(prm->convertTo0to1(v));
        prm->endChangeGesture();
      }
    p_.history_commit();
    update_buttons();
  }
  void layout_content() override {
    hist_ = {16, 66, 700, 270};
    meters_ = {728, 66, 216, 270};
    main_ = {16, 348, 928, 220};
    listen_.setBounds(hist_.getRight() - 96, hist_.getY() + 6, 86, 24);
    auto r = main_.reduced(12, 0).withTrimmedTop(30).withTrimmedBottom(10);
    auto top = r.removeFromTop(30);
    preset_.setBounds(top.removeFromLeft(240));
    top.removeFromLeft(16);
    row(top, {&live_, &auto_freq_, &auto_thr_, &relative_}, 8);
    r.removeFromTop(10);
    auto right = r.removeFromRight(200);
    row(r, {&freq_, &thr_, &sens_, &range_, &rel_, &la_, &link_, &guard_}, 4);
    right.removeFromLeft(12);
    row(right.removeFromTop(right.getHeight() / 2), {&mode_});
    row(right, {&detect_});
    auto m = meters_.reduced(46, 0).withTrimmedTop(92).withTrimmedBottom(26);
    const int w = 14, gap = (m.getWidth() - 3 * w) / 2;
    in_.setBounds(m.getX(), m.getY(), w, m.getHeight());
    grm_.setBounds(m.getX() + w + gap, m.getY(), w, m.getHeight());
    out_.setBounds(m.getRight() - w, m.getY(), w, m.getHeight());
  }
  void paint_content(juce::Graphics& g) override {
    using namespace colours;
    section(g, hist_, "REDUCTION");
    section(g, meters_, "");
    section(g, main_, "DE-ESSER");
    // big readout for the stage: readable from a distance, coloured by how hard it works
    const float shown = gr_hold_;
    const auto c = shown > -0.5f ? dim : shown > -6.0f ? look_.accent : juce::Colour(0xffff7a59);
    g.setColour(c);
    g.setFont(juce::FontOptions(44.0f, juce::Font::bold));
    g.drawText(shown > -0.05f ? juce::String("0.0") : juce::String(shown, 1), meters_.getX(), meters_.getY() + 10,
               meters_.getWidth(), 48, juce::Justification::centred);
    g.setColour(dim);
    g.setFont(juce::FontOptions(12.0f));
    g.drawText("dB reduction", meters_.getX(), meters_.getY() + 58, meters_.getWidth(), 16, juce::Justification::centred);
    g.setFont(juce::FontOptions(11.0f));
    const int mx = meters_.getX() + 46, mw = meters_.getWidth() - 92;
    g.drawText("IN", mx - 6, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("GR", mx + mw / 2 - 13, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    g.drawText("OUT", mx + mw - 20, meters_.getBottom() - 22, 26, 14, juce::Justification::centred);
    // status line: delay, the frequency and threshold in use
    const bool live = p_.on("live");
    const auto dot = juce::String::fromUTF8("  \xc2\xb7  ");
    juce::String status = live ? "LIVE" + dot + "0 ms delay"
                               : "STUDIO" + dot + juce::String(p_.getLatencySamples() * 1000.0 / std::max(1.0, p_.getSampleRate()), 1) + " ms delay";
    status << dot << juce::String(freq_shown_ / 1000, 1) << " kHz" << (p_.on("auto_freq") ? " (auto)" : "");
    if (p_.on("auto_thr")) status << dot << "threshold " << juce::String(juce::roundToInt(thr_shown_)) << " dB (auto)";
    g.setColour(live ? look_.accent : dim);
    g.setFont(juce::FontOptions(12.0f, juce::Font::bold));
    g.drawText(status, hist_.getX() + 110, hist_.getY() + 7, hist_.getWidth() - 220, 14, juce::Justification::left);
    // reduction over the last 8 seconds, from the top; the range as a dashed limit
    const auto h = hist_.reduced(14).withTrimmedTop(32).toFloat();
    const float scale = 24;
    g.setFont(juce::FontOptions(11.0f));
    for (int d = 6; d < 24; d += 6) {
      const float y = h.getY() + h.getHeight() * float(d) / scale;
      g.setColour(grid);
      g.drawLine(h.getX(), y, h.getRight(), y);
      g.setColour(dim);
      g.drawText("-" + juce::String(d) + " dB", int(h.getRight()) - 44, int(y) - 14, 42, 12, juce::Justification::right);
    }
    const float ry = h.getY() + h.getHeight() * juce::jlimit(0.0f, 1.0f, p_.value("range") / scale);
    juce::Path lim;
    lim.startNewSubPath(h.getX(), ry); lim.lineTo(h.getRight(), ry);
    juce::Path dashed;
    const float dash[] = {6, 5};
    juce::PathStrokeType(1.2f).createDashedStroke(dashed, lim, dash, 2);
    g.setColour(look_.accent.withAlpha(0.6f));
    g.fillPath(dashed);
    g.drawText("range", int(h.getX()) + 4, int(ry) + 2, 60, 12, juce::Justification::left);
    const int N = int(history_.size());
    juce::Path grp;
    grp.startNewSubPath(h.getX(), h.getY());
    for (int i = 0; i < N; ++i) {
      const float x = h.getX() + h.getWidth() * float(i) / float(N - 1);
      grp.lineTo(x, h.getY() + h.getHeight() * juce::jlimit(0.0f, 1.0f, -history_[size_t((pos_ + i) % N)] / scale));
    }
    grp.lineTo(h.getRight(), h.getY()); grp.closeSubPath();
    g.setColour(look_.accent.withAlpha(0.35f));
    g.fillPath(grp);
    g.setColour(look_.accent);
    g.strokePath(grp, juce::PathStrokeType(1.5f));
    if (p_.on("listen")) {
      g.setColour(look_.accent);
      g.setFont(juce::FontOptions(12.0f, juce::Font::bold));
      g.drawText("LISTENING TO THE DETECTOR", hist_.reduced(16, 10).withTrimmedTop(20), juce::Justification::topLeft);
    }
  }
  void tick() override {
    const float g = p_.gr.take();
    in_.set(float(gain_to_db(std::max(p_.in_peak[0].take(), p_.in_peak[1].take()))));
    out_.set(float(gain_to_db(std::max(p_.out_peak[0].take(), p_.out_peak[1].take()))));
    grm_.set(g);
    // the big number holds the deepest value for half a second so it can be read
    if (g <= gr_hold_ || ++gr_age_ > 15) { gr_hold_ = g; gr_age_ = 0; }
    freq_shown_ = p_.freq_now.load(std::memory_order_relaxed);
    thr_shown_ = p_.thr_now.load(std::memory_order_relaxed);
    history_[size_t(pos_)] = g;
    pos_ = (pos_ + 1) % int(history_.size());
    // controls an automatic mode takes over are dimmed
    dim_if(thr_, p_.on("auto_thr"));
    dim_if(sens_, !p_.on("auto_thr"));
    dim_if(relative_, p_.on("auto_thr"));
    dim_if(freq_, p_.on("auto_freq"));
    dim_if(la_, p_.on("live"));
    refresh(hist_);
    refresh(meters_.withHeight(80));
  }

 private:
  static void dim_if(juce::Component& c, bool off) {
    if (c.isEnabled() == !off) return;
    c.setEnabled(!off);
    c.setAlpha(off ? 0.35f : 1.0f);
  }
  Processor& p_;
  Knob &freq_, &thr_, &sens_, &range_, &rel_, &la_, &link_, &guard_;
  Choice &mode_, &detect_;
  Toggle &live_, &auto_thr_, &auto_freq_, &relative_, &listen_;
  MeterBar &in_, &grm_, &out_;
  juce::ComboBox preset_;
  juce::Rectangle<int> hist_, meters_, main_;
  std::vector<float> history_;
  int pos_ = 0, gr_age_ = 0;
  float gr_hold_ = 0, freq_shown_ = 6000, thr_shown_ = -30;
};

juce::AudioProcessorEditor* Processor::createEditor() { return new Editor(*this); }

}  // namespace jksh::des
