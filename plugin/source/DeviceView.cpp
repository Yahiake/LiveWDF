#include "DeviceView.h"
#include "gui/DevicePicture.h"

#include <algorithm>

namespace livewdf {
namespace Picture = editor::DevicePicture;
namespace {

/// The panel draws the knob; the slider only takes the gestures.
struct FacelessSlider final : juce::Slider {
    void paint(juce::Graphics&) override {}
};

int groupNamed(const std::vector<wdf::LiveControlGroup>& groups, const juce::var& name) {
    const auto found = std::ranges::find_if(groups, [&](const auto& group) { return name.toString().equalsIgnoreCase(juce::String(group.name)); });
    return found == groups.end() ? -1 : static_cast<int>(found - groups.begin());
}

juce::StringArray stepsOf(const wdf::LiveWDFDocument& doc, const wdf::LiveControlGroup& group) {
    const auto part = std::ranges::find(doc.components, group.members.front().id, &wdf::SchematicComponent::id);
    return part != doc.components.end() && part->properties.contains("steps")
        ? juce::StringArray::fromTokens(juce::String(part->properties.at("steps")), "|", "") : juce::StringArray{"Off", "On"};
}

}  // namespace

bool DeviceView::show(const juce::String& name, const LiveWDFPluginProcessor& circuit, const wdf::LiveWDFDocument& doc,
                      juce::AudioProcessorValueTreeState& parameters) {
    clear();
    look_ = Picture::playableLook(name);
    const auto* items = look_["items"].getArray();
    if (items == nullptr)
        return false;
    const auto pots = circuit.getPotGroups(), switches = circuit.getSwitchGroups();
    for (const auto& item : *items) {
        Control control;
        control.item = item;
        control.type = item["t"].toString();
        const auto& named = item["control"];
        control.caption = item.getProperty("label", named.isArray() ? named[0] : named).toString();
        const bool turns = control.type == "knob" || control.type == "slider" || control.type == "wheel";
        if (turns) {
            control.pot = groupNamed(pots, named);
            control.bend = control.pot < 0 && std::ranges::any_of(doc.components, [&](const auto& part) {
                return part.type == "src" && part.properties.contains("cv") && part.properties.at("cv") == "bend"
                    && part.properties.contains("label") && named.toString().equalsIgnoreCase(juce::String(part.properties.at("label")));
            });
        }
        if (control.pot < 0 && !control.bend)
            for (const auto& one : named.isArray() ? *named.getArray() : juce::Array<juce::var>{named})
                if (const int group = groupNamed(switches, one); group >= 0)
                    control.switches.push_back(group);
        if (!control.switches.empty()) {
            control.throws = circuit.getSwitchGroupThrowCount(control.switches.front());
            control.steps = stepsOf(doc, switches[static_cast<size_t>(control.switches.front())]);
            control.flip = Picture::runsBack(look_, item, control.steps);
        }
        if (const auto* sets = item["sets"].getDynamicObject())
            for (const auto& set : sets->getProperties())
                if (const int group = groupNamed(switches, set.name.toString()); group >= 0)
                    if (const int position = stepsOf(doc, switches[static_cast<size_t>(group)]).indexOf(set.value.toString()); position >= 0) {
                        control.sets.emplace_back(group, position);
                        if (control.caption.isEmpty())
                            control.caption = set.name.toString() + ": " + set.value.toString();
                    }
        // A switch of two positions flips on a click.
        if (control.pot >= 0 || control.bend || (turns && !control.switches.empty() && control.throws > 2))
            addKnob(control, circuit, parameters);
        const bool played = control.type == "keys" || item["key"].isInt();
        if (!control.knob && control.switches.empty() && control.sets.empty() && !played) {
            if (turns || juce::StringArray{"toggle", "button", "rocker", "pad"}.contains(control.type))
                item.getDynamicObject()->setProperty("idle", true);
            continue;
        }
        controls_.push_back(std::move(control));
    }
    refresh();
    resized();
    repaint();
    return true;
}

void DeviceView::addKnob(Control& control, const LiveWDFPluginProcessor& circuit, juce::AudioProcessorValueTreeState& parameters) {
    control.knob = std::make_unique<FacelessSlider>();
    auto& slider = *control.knob;
    slider.setSliderStyle(control.type == "knob" ? juce::Slider::RotaryVerticalDrag
                          : control.item["horizontal"] ? juce::Slider::LinearHorizontal : juce::Slider::LinearVertical);
    slider.setTextBoxStyle(juce::Slider::NoTextBox, true, 0, 0);
    slider.setSliderSnapsToMousePosition(false);
    slider.setPopupDisplayEnabled(true, true, this);
    slider.setTitle(control.caption);
    if (control.pot >= 0) {
        control.attachment = std::make_unique<juce::AudioProcessorValueTreeState::SliderAttachment>(
            parameters, circuit.potParameterId(control.pot), slider);
    } else if (control.bend) {
        slider.setRange(-1.0, 1.0);
        slider.textFromValueFunction = [caption = control.caption](double value) { return caption + "  " + juce::String(value, 2); };
        slider.onValueChange = [this, &slider] {
            if (midi != nullptr)
                midi->push(juce::MidiMessage::pitchWheel(1, juce::jlimit(0, 16383, 8192 + juce::roundToInt(slider.getValue() * 8192.0))));
        };
        slider.onDragEnd = [&slider] { slider.setValue(0.0, juce::sendNotificationSync); };
    } else {
        slider.setRange(0.0, control.throws - 1, 1.0);
        const auto position = [last = control.throws - 1, flip = control.flip](double value) {
            return flip ? last - juce::roundToInt(value) : juce::roundToInt(value);
        };
        slider.textFromValueFunction = [caption = control.caption, steps = control.steps, position](double value) {
            return caption + "  " + steps[position(value)];
        };
        slider.onValueChange = [this, &slider, groups = control.switches, position] {
            for (const int group : groups)
                throwSwitch(group, position(slider.getValue()));
        };
    }
    addAndMakeVisible(slider);
}

void DeviceView::clear() {
    releaseNote();
    controls_.clear();
    look_ = juce::var();
}

bool DeviceView::placesPot(int group) const { return std::ranges::find(controls_, group, &Control::pot) != controls_.end(); }

bool DeviceView::placesSwitch(int group) const {
    return std::ranges::any_of(controls_, [&](const Control& control) {
        return std::ranges::find(control.switches, group) != control.switches.end()
            || std::ranges::find(control.sets, group, &std::pair<int, int>::first) != control.sets.end();
    });
}

void DeviceView::readAs(int pot, const juce::Slider& card) {
    for (auto& control : controls_)
        if (control.pot == pot) {
            control.knob->textFromValueFunction = [caption = control.caption, text = card.textFromValueFunction](double value) {
                return caption + "  " + (text ? text(value) : juce::String(value, 2));
            };
            control.knob->setDoubleClickReturnValue(true, card.getDoubleClickReturnValue());
        }
}

void DeviceView::showPreset(int index) {
    if (const auto* items = look_["items"].getArray())
        for (const auto& item : *items)
            if (item["preset"]) {
                // Eight patches to a bank, and a second group of eight banks counts from 11 again.
                const auto number = index < 0 ? juce::String() : juce::String((index / 8 % 8 + 1) * 10 + index % 8 + 1);
                if (item["s"].toString() == number)
                    continue;
                item.getDynamicObject()->setProperty("s", number);
                repaint(Picture::itemBounds(getLocalBounds().toFloat(), look_, item).getSmallestIntegerContainer());
            }
}

bool DeviceView::met(const Control& control) const {
    return std::ranges::all_of(control.sets, [&](const auto& set) { return switchPosition(set.first) == set.second; });
}

void DeviceView::set(Control& control, const char* property, const juce::var& value) {
    if (control.item.hasProperty(property) && control.item[property] == value)
        return;
    control.item.getDynamicObject()->setProperty(property, value);
    repaint(boundsOf(control).getSmallestIntegerContainer().expanded(2));
}

void DeviceView::refresh() {
    for (auto& control : controls_) {
        const int position = control.switches.empty() ? 0 : control.place(switchPosition(control.switches.front()));
        if (control.knob && !control.switches.empty() && !control.knob->isMouseButtonDown())
            control.knob->setValue(position, juce::dontSendNotification);
        const double turn = control.knob ? control.knob->valueToProportionOfLength(control.knob->getValue())
                            : !control.sets.empty() ? static_cast<double>(met(control))
                            : static_cast<double>(position) / (control.throws - 1);
        if (control.type == "knob")
            set(control, "v", 10.0 * turn);
        else if (control.type == "slider" || control.type == "wheel")
            set(control, "v", 2.0 * turn - 1.0);
        else if (control.type == "led")
            set(control, "lit", turn > 0.0);
        else if (control.type == "rocker")
            set(control, "on", turn > 0.5);
        else if (control.type == "toggle")
            set(control, "down", turn <= 0.5);
        else if (control.type == "jack")
            set(control, "plugged", turn > 0.5);
        else if (control.type == "button")
            set(control, "pressed", static_cast<int>(control.item["n"]) > 1 ? position : turn > 0.5 ? 0 : -1);
    }
}

juce::Rectangle<float> DeviceView::boundsOf(const Control& control) const {
    return Picture::itemBounds(getLocalBounds().toFloat(), look_, control.item);
}

DeviceView::Control* DeviceView::controlAt(juce::Point<float> at) {
    for (auto control = controls_.rbegin(); control != controls_.rend(); ++control)
        if (!control->knob && boundsOf(*control).contains(at))
            return &*control;
    return nullptr;
}

void DeviceView::paint(juce::Graphics& g) { Picture::drawPanel(g, getLocalBounds().toFloat(), look_); }

void DeviceView::resized() {
    for (auto& control : controls_)
        if (control.knob) {
            const auto bounds = boundsOf(control).getSmallestIntegerContainer();
            control.knob->setBounds(bounds);
            // A switch's handle stays under the finger.
            if (control.type == "slider" && !control.switches.empty())
                control.knob->setMouseDragSensitivity(std::max(1, juce::roundToInt(
                    std::max(bounds.getWidth(), bounds.getHeight())
                    * (1.0 - static_cast<double>(control.item.getProperty("h", 7.0)) / static_cast<double>(control.item.getProperty("len", 25.0))))));
        }
}

void DeviceView::mouseDown(const juce::MouseEvent& event) {
    auto* control = controlAt(event.position);
    if (control == nullptr)
        return;
    if (control->type == "keys")
        return playNote(*control, Picture::keyAt(boundsOf(*control), control->item, event.position));
    if (control->item["key"].isInt())
        return playNote(*control, control->item["key"]);
    const bool release = !control->sets.empty() && met(*control);
    for (const auto& [group, position] : control->sets)
        throwSwitch(group, release ? 0 : position);
    if (!control->switches.empty()) {
        const auto row = boundsOf(*control);
        const int n = control->item["n"];
        const int next = n > 1 ? static_cast<int>((event.position.x - row.getX()) / row.getWidth() * static_cast<float>(n))
                               : switchPosition(control->switches.front()) + 1;
        for (const int group : control->switches)
            throwSwitch(group, next % control->throws);
    }
    refresh();
}

void DeviceView::mouseDrag(const juce::MouseEvent& event) {
    if (auto* control = controlAt(event.position); note_ >= 0 && control != nullptr && control->type == "keys")
        playNote(*control, Picture::keyAt(boundsOf(*control), control->item, event.position));
}

void DeviceView::playNote(Control& control, int note) {
    if (note == note_ || note < 0 || midi == nullptr)
        return;
    releaseNote();
    note_ = note;
    midi->push(juce::MidiMessage::noteOn(1, note, static_cast<juce::uint8>(100)));
    set(control, "held", note);
}

void DeviceView::releaseNote() {
    if (note_ < 0)
        return;
    midi->push(juce::MidiMessage::noteOff(1, std::exchange(note_, -1)));
    for (auto& control : controls_)
        if (control.item.hasProperty("held"))
            set(control, "held", -1);
}

juce::String DeviceView::getTooltip() {
    const auto* control = controlAt(getMouseXYRelative().toFloat());
    return control == nullptr ? juce::String() : control->switches.empty() ? control->caption
        : control->caption + "  " + control->steps[switchPosition(control->switches.front())];
}

}  // namespace livewdf
