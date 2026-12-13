#include "Fx.h"

namespace jksh {

// ---------- parameters ----------
juce::String format_value(float v, const juce::String& unit, int decimals) {
  if (unit == "Hz" && v >= 1000) return juce::String(v / 1000.0f, v >= 10000 ? 1 : 2) + " kHz";
  if (unit == "ms" && v >= 1000) return juce::String(v / 1000.0f, 2) + " s";
  if (std::abs(v) < 0.5f * std::pow(10.0f, float(-decimals))) v = 0;  // no "-0.0"
  const juce::String n = juce::String(v, decimals);
  return unit.isEmpty() ? n : n + " " + unit;
}

void add_float(Layout& layout, const juce::String& id, const juce::String& name, Range r, double def,
               const juce::String& unit, int decimals, std::function<juce::String(float)> text) {
  juce::NormalisableRange<float> range(float(r.lo), float(r.hi));
  if (r.centre > r.lo && r.centre < r.hi) range.setSkewForCentre(float(r.centre));
  auto to_text = [unit, decimals, text](float v, int) { return text ? text(v) : format_value(v, unit, decimals); };
  auto from_text = [](const juce::String& s) {
    const auto t = s.trim();
    float v = t.getFloatValue();
    if (t.containsIgnoreCase("k")) v *= 1000.0f;
    return v;
  };
  layout.add(std::make_unique<juce::AudioParameterFloat>(
      juce::ParameterID{id, 1}, name, range, float(def),
      juce::AudioParameterFloatAttributes().withLabel(unit).withStringFromValueFunction(to_text).withValueFromStringFunction(from_text)));
}

void add_choice(Layout& layout, const juce::String& id, const juce::String& name, const juce::StringArray& items, int def) {
  layout.add(std::make_unique<juce::AudioParameterChoice>(juce::ParameterID{id, 1}, name, items, def));
}

void add_bool(Layout& layout, const juce::String& id, const juce::String& name, bool def) {
  layout.add(std::make_unique<juce::AudioParameterBool>(juce::ParameterID{id, 1}, name, def));
}

// ---------- processor ----------
juce::AudioProcessor::BusesProperties FxProcessor::buses(const Options& o) {
  auto b = BusesProperties()
               .withInput("Input", juce::AudioChannelSet::stereo(), true)
               .withOutput("Output", juce::AudioChannelSet::stereo(), true);
  if (o.sidechain) b = b.withInput("Sidechain", juce::AudioChannelSet::stereo(), false);
  return b;
}

FxProcessor::FxProcessor(const Options& o, Layout layout)
    : juce::AudioProcessor(buses(o)), apvts(*this, nullptr, "STATE", std::move(layout)), opts_(o) {
  for (auto* p : getParameters())
    if (auto* r = dynamic_cast<juce::RangedAudioParameter*>(p))
      params_[r->getParameterID().toStdString()] = apvts.getRawParameterValue(r->getParameterID());
}

// ---------- undo / redo, A / B ----------
void FxProcessor::history_commit() {
  auto now = apvts.copyState();
  auto& h = hist_[ab_];
  int& pos = hist_pos_[ab_];
  if (pos >= 0 && h[size_t(pos)].isEquivalentTo(now)) return;
  h.resize(size_t(pos + 1));  // a new change drops the redo steps
  h.push_back(now);
  if (h.size() > 100) h.erase(h.begin());
  pos = int(h.size()) - 1;
}
void FxProcessor::load_state(const juce::ValueTree& t) { apvts.replaceState(t.createCopy()); }
void FxProcessor::undo() {
  history_commit();  // a change not yet remembered becomes the step you can redo
  if (!can_undo()) return;
  load_state(hist_[ab_][size_t(--hist_pos_[ab_])]);
}
void FxProcessor::redo() {
  if (!can_redo()) return;
  load_state(hist_[ab_][size_t(++hist_pos_[ab_])]);
}
void FxProcessor::ab_switch(int slot) {
  if (slot < 0 || slot > 1 || slot == ab_) return;
  history_commit();  // the slot you leave remembers its last change
  slot_[ab_] = apvts.copyState();
  if (!slot_[slot].isValid()) slot_[slot] = apvts.copyState();
  load_state(slot_[slot]);
  ab_ = slot;
  history_commit();
}
void FxProcessor::ab_copy() { slot_[1 - ab_] = apvts.copyState(); }

bool FxProcessor::isBusesLayoutSupported(const BusesLayout& l) const {
  const auto in = l.getMainInputChannelSet(), out = l.getMainOutputChannelSet();
  const bool ok_out = out == juce::AudioChannelSet::mono() || out == juce::AudioChannelSet::stereo();
  if (!ok_out) return false;
  if (in != out && !(opts_.mono_to_stereo && in == juce::AudioChannelSet::mono() && out == juce::AudioChannelSet::stereo()))
    return false;
  if (l.inputBuses.size() > 1) {
    const auto sc = l.getChannelSet(true, 1);
    if (!sc.isDisabled() && sc != juce::AudioChannelSet::mono() && sc != juce::AudioChannelSet::stereo()) return false;
  }
  return true;
}

void FxProcessor::getStateInformation(juce::MemoryBlock& dest) {
  auto state = apvts.copyState();
  auto xml = state.createXml();
  xml->setAttribute("plugin", opts_.name);
  xml->setAttribute("format", 1);
  copyXmlToBinary(*xml, dest);
}

void FxProcessor::setStateInformation(const void* data, int size) {
  const auto xml = getXmlFromBinary(data, size);
  if (!xml || !xml->hasTagName(apvts.state.getType())) return;  // not ours: keep the current settings
  if (xml->hasAttribute("plugin") && xml->getStringAttribute("plugin") != opts_.name) return;  // another JKSH plug-in's
  apvts.replaceState(juce::ValueTree::fromXml(*xml));
}

void FxProcessor::meter_in(const juce::AudioBuffer<float>& b, int nch) {
  for (int c = 0; c < std::min(nch, 2); ++c) in_peak[c].push(b.getMagnitude(c, 0, b.getNumSamples()));
  if (nch == 1) in_peak[1].push(b.getMagnitude(0, 0, b.getNumSamples()));
}
void FxProcessor::meter_out(const juce::AudioBuffer<float>& b, int nch) {
  for (int c = 0; c < std::min(nch, 2); ++c) out_peak[c].push(b.getMagnitude(c, 0, b.getNumSamples()));
  if (nch == 1) out_peak[1].push(b.getMagnitude(0, 0, b.getNumSamples()));
}

// ---------- look ----------
Look::Look(juce::Colour a) : accent(a) {
  using namespace colours;
  setColour(juce::ResizableWindow::backgroundColourId, bg);
  setColour(juce::Slider::textBoxTextColourId, text);
  setColour(juce::Slider::textBoxOutlineColourId, juce::Colours::transparentBlack);
  setColour(juce::Slider::textBoxBackgroundColourId, juce::Colours::transparentBlack);
  setColour(juce::Slider::textBoxHighlightColourId, accent.withAlpha(0.4f));
  setColour(juce::TextEditor::textColourId, text);
  setColour(juce::TextEditor::backgroundColourId, track);
  setColour(juce::CaretComponent::caretColourId, text);
  setColour(juce::TextButton::buttonColourId, track);
  setColour(juce::TextButton::buttonOnColourId, accent);
  setColour(juce::TextButton::textColourOffId, text);
  setColour(juce::TextButton::textColourOnId, bg);
  setColour(juce::Label::textColourId, text);
  setColour(juce::Label::outlineColourId, juce::Colours::transparentBlack);
  setColour(juce::Label::outlineWhenEditingColourId, accent);
  setColour(juce::ToggleButton::textColourId, text);
  setColour(juce::ToggleButton::tickColourId, accent);
  setColour(juce::ComboBox::backgroundColourId, track);
  setColour(juce::ComboBox::textColourId, text);
  setColour(juce::ComboBox::arrowColourId, dim);
  setColour(juce::ComboBox::outlineColourId, juce::Colours::transparentBlack);
  setColour(juce::PopupMenu::backgroundColourId, panel);
  setColour(juce::PopupMenu::textColourId, text);
  setColour(juce::PopupMenu::highlightedBackgroundColourId, accent.withAlpha(0.85f));
  setColour(juce::PopupMenu::highlightedTextColourId, bg);
}

void Look::drawRotarySlider(juce::Graphics& g, int x, int y, int w, int h, float pos, float start, float end, juce::Slider& s) {
  using namespace colours;
  const auto r = juce::Rectangle<float>(float(x), float(y), float(w), float(h)).reduced(3);
  const float radius = std::min(r.getWidth(), r.getHeight()) / 2, cx = r.getCentreX(), cy = r.getCentreY();
  const float angle = start + pos * (end - start);
  const float thick = std::max(3.0f, radius * 0.11f);
  juce::Path bgArc, valArc;
  bgArc.addCentredArc(cx, cy, radius - thick, radius - thick, 0, start, end, true);
  g.setColour(track);
  g.strokePath(bgArc, juce::PathStrokeType(thick, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
  const double lo = s.getMinimum(), hi = s.getMaximum();
  const float from = (lo < 0 && hi > 0) ? start + float(s.valueToProportionOfLength(0)) * (end - start) : start;
  valArc.addCentredArc(cx, cy, radius - thick, radius - thick, 0, std::min(from, angle), std::max(from, angle), true);
  g.setColour(s.isEnabled() ? accent : dim);
  g.strokePath(valArc, juce::PathStrokeType(thick, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
  const float inner = radius - thick * 2.4f;
  g.setColour(panel.brighter(0.18f));
  g.fillEllipse(cx - inner, cy - inner, inner * 2, inner * 2);
  juce::Path needle;
  needle.addRoundedRectangle(-1.5f, -inner + 2, 3.0f, inner * 0.5f, 1.5f);
  g.setColour(text);
  g.fillPath(needle, juce::AffineTransform::rotation(angle).translated(cx, cy));
}

void Look::drawButtonBackground(juce::Graphics& g, juce::Button& b, const juce::Colour& c, bool over, bool down) {
  auto r = b.getLocalBounds().toFloat().reduced(0.5f);
  auto col = b.getToggleState() ? accent : c;
  if (down) col = col.brighter(0.2f);
  else if (over) col = col.brighter(0.08f);
  g.setColour(col);
  g.fillRoundedRectangle(r, 5);
}

void Look::drawToggleButton(juce::Graphics& g, juce::ToggleButton& b, bool over, bool) {
  using namespace colours;
  const auto r = b.getLocalBounds().toFloat();
  const auto box = juce::Rectangle<float>(r.getX() + 2, r.getCentreY() - 9, 34, 18);
  g.setColour(b.getToggleState() ? accent : track.brighter(over ? 0.1f : 0.0f));
  g.fillRoundedRectangle(box, 9);
  g.setColour(text);
  const float kx = b.getToggleState() ? box.getRight() - 16 : box.getX() + 2;
  g.fillEllipse(kx, box.getY() + 2, 14, 14);
  g.setFont(juce::FontOptions(13.0f));
  g.drawText(b.getButtonText(), r.withTrimmedLeft(44), juce::Justification::centredLeft);
}

void Look::drawComboBox(juce::Graphics& g, int w, int h, bool, int, int, int, int, juce::ComboBox& box) {
  using namespace colours;
  const auto r = juce::Rectangle<float>(0, 0, float(w), float(h)).reduced(0.5f);
  g.setColour(box.isMouseOver(true) ? track.brighter(0.08f) : track);
  g.fillRoundedRectangle(r, 5);
  juce::Path arrow;
  const float ax = float(w) - 14, ay = float(h) * 0.5f;
  arrow.addTriangle(ax - 4, ay - 2, ax + 4, ay - 2, ax, ay + 3);
  g.setColour(dim);
  g.fillPath(arrow);
}

juce::Label* Look::createSliderTextBox(juce::Slider& s) {
  auto* l = LookAndFeel_V4::createSliderTextBox(s);
  l->setFont(juce::FontOptions(12.0f));
  l->setJustificationType(juce::Justification::centred);
  return l;
}

// ---------- controls ----------
Knob::Knob(FxProcessor& p, const juce::String& id, const juce::String& text) {
  slider.setSliderStyle(juce::Slider::RotaryHorizontalVerticalDrag);
  slider.setTextBoxStyle(juce::Slider::TextBoxBelow, false, 80, 18);
  slider.setRotaryParameters(juce::MathConstants<float>::pi * 1.25f, juce::MathConstants<float>::pi * 2.75f, true);
  label.setText(text, juce::dontSendNotification);
  label.setJustificationType(juce::Justification::centred);
  label.setFont(juce::FontOptions(12.5f));
  label.setColour(juce::Label::textColourId, colours::dim);
  addAndMakeVisible(slider);
  addAndMakeVisible(label);
  attach_ = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(p.apvts, id, slider);
  if (auto* prm = p.apvts.getParameter(id))
    slider.setDoubleClickReturnValue(true, prm->convertFrom0to1(prm->getDefaultValue()));
}
void Knob::resized() {
  auto r = getLocalBounds();
  label.setBounds(r.removeFromTop(16));
  slider.setTextBoxStyle(juce::Slider::TextBoxBelow, false, r.getWidth(), 18);
  slider.setBounds(r);
}

Choice::Choice(FxProcessor& p, const juce::String& id, const juce::String& text) {
  if (auto* prm = dynamic_cast<juce::AudioParameterChoice*>(p.apvts.getParameter(id))) box.addItemList(prm->choices, 1);
  label.setText(text, juce::dontSendNotification);
  label.setJustificationType(juce::Justification::centred);
  label.setFont(juce::FontOptions(12.5f));
  label.setColour(juce::Label::textColourId, colours::dim);
  addAndMakeVisible(box);
  if (text.isNotEmpty()) addAndMakeVisible(label);
  attach_ = std::make_unique<juce::AudioProcessorValueTreeState::ComboBoxAttachment>(p.apvts, id, box);
}
void Choice::resized() {
  auto r = getLocalBounds();
  if (label.isVisible()) label.setBounds(r.removeFromTop(16));
  box.setBounds(r.withSizeKeepingCentre(r.getWidth(), std::min(r.getHeight(), 26)));
}

Toggle::Toggle(FxProcessor& p, const juce::String& id, const juce::String& text) {
  button.setButtonText(text);
  addAndMakeVisible(button);
  attach_ = std::make_unique<juce::AudioProcessorValueTreeState::ButtonAttachment>(p.apvts, id, button);
}

void MeterBar::set(float db) {
  if (kind_ == Level) {
    shown_ = db > shown_ ? db : std::max(db, shown_ - 1.2f);  // falls ~36 dB/s
    if (db >= hold_) { hold_ = db; hold_age_ = 0; }
    else if (hold_age_ > 45) hold_ = std::max(shown_, hold_ - 1.0f);
    else ++hold_age_;
  } else {
    shown_ = db < shown_ ? db : std::min(0.0f, shown_ + 0.6f);
  }
}
void MeterBar::paint(juce::Graphics& g) {
  using namespace colours;
  const auto r = getLocalBounds().toFloat();
  g.setColour(track);
  g.fillRoundedRectangle(r, 2);
  auto* look = dynamic_cast<Look*>(&getLookAndFeel());
  const auto acc = look ? look->accent : juce::Colours::white;
  if (kind_ == Level) {
    auto y_of = [&](float db) { return r.getBottom() - r.getHeight() * juce::jlimit(0.0f, 1.0f, (db + 60) / 66); };
    const float top = y_of(shown_);
    g.setColour(shown_ > -0.1f ? juce::Colour(0xffff5c5c) : acc);
    g.fillRoundedRectangle(r.withTop(top), 2);
    if (hold_ > -59) {
      g.setColour(text);
      g.fillRect(r.getX(), y_of(hold_) - 1, r.getWidth(), 2.0f);
    }
  } else {
    const float h = r.getHeight() * juce::jlimit(0.0f, 1.0f, -shown_ / 24);
    g.setColour(juce::Colour(0xffff8a5c));
    g.fillRoundedRectangle(r.withHeight(h), 2);
  }
}

// ---------- editor ----------
FxEditor::FxEditor(FxProcessor& p, const char* title, const char* subtitle, juce::Colour accent, int w, int h)
    : juce::AudioProcessorEditor(p), proc_(p), look_(accent), title_(juce::String::fromUTF8(title)),
      subtitle_(juce::String::fromUTF8(subtitle)), design_w_(w), design_h_(h) {
  setLookAndFeel(&look_);
  addAndMakeVisible(content_);
  content_.setBounds(0, 0, w, h);
  setResizable(true, true);
  setResizeLimits(w * 3 / 4, h * 3 / 4, w * 2, h * 2);
  if (auto* c = getConstrainer()) c->setFixedAspectRatio(double(w) / h);
  // header buttons: undo / redo, A / B / copy
  copy_.setButtonText(juce::String::fromUTF8("Copy to B"));
  int x = w - 20;
  for (auto* bt : {&copy_, &b_, &a_, &redo_, &undo_}) {
    const int bw = bt == &copy_ ? 78 : (bt == &a_ || bt == &b_) ? 30 : 52;
    x -= bw;
    bt->setBounds(x, 15, bw, 24);
    x -= bt == &a_ ? 14 : 4;
    content_.addAndMakeVisible(*bt);
  }
  undo_.setTooltip("Undo (your last change in this window)");
  undo_.onClick = [this] { proc_.undo(); update_buttons(); };
  redo_.onClick = [this] { proc_.redo(); update_buttons(); };
  a_.onClick = [this] { proc_.ab_switch(0); update_buttons(); };
  b_.onClick = [this] { proc_.ab_switch(1); update_buttons(); };
  copy_.onClick = [this] { proc_.ab_copy(); update_buttons(); };
  content_.addMouseListener(this, true);  // a click or scroll anywhere -> an undo step once it settles
  proc_.history_commit();
  update_buttons();
  setSize(w, h);
  startTimerHz(30);
}

void FxEditor::timerCallback() {
  tick();
  for (auto& m : meters_) m->repaint();
  if (commit_in_ > 0 && --commit_in_ == 0 && !juce::ModifierKeys::currentModifiers.isAnyMouseButtonDown()) {
    proc_.history_commit();
    update_buttons();
  } else if (commit_in_ == 0 && juce::ModifierKeys::currentModifiers.isAnyMouseButtonDown()) {
    commit_in_ = 1;  // still dragging: wait
  }
}

void FxEditor::update_buttons() {
  undo_.setEnabled(proc_.can_undo());
  redo_.setEnabled(proc_.can_redo());
  a_.setToggleState(proc_.ab() == 0, juce::dontSendNotification);
  b_.setToggleState(proc_.ab() == 1, juce::dontSendNotification);
  copy_.setButtonText(proc_.ab() == 0 ? "Copy to B" : "Copy to A");
}
FxEditor::~FxEditor() {
  stopTimer();
  content_.removeMouseListener(this);
  proc_.history_commit();
  setLookAndFeel(nullptr);
}
void FxEditor::paint(juce::Graphics& g) { g.fillAll(colours::bg); }
void FxEditor::resized() {
  const float s = float(getWidth()) / float(design_w_);
  content_.setTransform(juce::AffineTransform::scale(s));
}

void FxEditor::Content::paint(juce::Graphics& g) {
  using namespace colours;
  g.fillAll(bg);
  // header: brand, title, subtitle
  g.setColour(panel);
  g.fillRect(0, 0, getWidth(), kHeader);
  g.setColour(e_.look_.accent);
  g.fillRect(0, kHeader - 2, getWidth(), 2);
  g.setColour(dim);
  g.setFont(juce::FontOptions(12.0f, juce::Font::bold));
  g.drawText("JKSH FX", 20, 10, 120, 14, juce::Justification::left);
  g.setColour(text);
  g.setFont(juce::FontOptions(22.0f, juce::Font::bold));
  g.drawText(e_.title_, 20, 22, 300, 26, juce::Justification::left);
  g.setColour(dim);
  g.setFont(juce::FontOptions(13.0f));
  g.drawText(e_.subtitle_, 180, 22, getWidth() - 480, 26, juce::Justification::right);  // ends before the header buttons
  e_.paint_content(g);
}

Knob& FxEditor::knob(const juce::String& id, const juce::String& label) {
  auto k = std::make_unique<Knob>(proc_, id, label);
  auto& ref = *k;
  content_.addAndMakeVisible(ref);
  owned_.push_back(std::move(k));
  return ref;
}
Choice& FxEditor::choice(const juce::String& id, const juce::String& label) {
  auto c = std::make_unique<Choice>(proc_, id, label);
  auto& ref = *c;
  content_.addAndMakeVisible(ref);
  owned_.push_back(std::move(c));
  return ref;
}
Toggle& FxEditor::toggle(const juce::String& id, const juce::String& label) {
  auto t = std::make_unique<Toggle>(proc_, id, label);
  auto& ref = *t;
  content_.addAndMakeVisible(ref);
  owned_.push_back(std::move(t));
  return ref;
}
MeterBar& FxEditor::meter(MeterBar::Kind k) {
  auto m = std::make_unique<MeterBar>(k);
  auto& ref = *m;
  content_.addAndMakeVisible(ref);
  meters_.push_back(&ref);
  owned_.push_back(std::move(m));
  return ref;
}
void FxEditor::section(juce::Graphics& g, juce::Rectangle<int> r, const juce::String& title) const {
  using namespace colours;
  g.setColour(panel);
  g.fillRoundedRectangle(r.toFloat(), 8);
  if (title.isNotEmpty()) {
    g.setColour(dim);
    g.setFont(juce::FontOptions(11.5f, juce::Font::bold));
    g.drawText(title, r.getX() + 12, r.getY() + 7, r.getWidth() - 24, 14, juce::Justification::left);
  }
}
void FxEditor::row(juce::Rectangle<int> area, std::initializer_list<juce::Component*> items, int gap) {
  const int n = int(items.size());
  if (!n) return;
  const int w = (area.getWidth() - gap * (n - 1)) / n;
  int x = area.getX();
  for (auto* c : items) {
    if (c) c->setBounds(x, area.getY(), w, area.getHeight());
    x += w + gap;
  }
}

}  // namespace jksh
