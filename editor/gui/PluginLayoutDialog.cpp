#include "PluginLayoutDialog.h"
#include "Fonts.h"
#include "glow/Glow.h"

namespace livewdf::editor {

void PluginLayoutDialog::Column::fill(const std::vector<wdf::LiveControlGroup>& groups) {
    items.clear();
    for (const auto& group : groups) {
        Item item{group.name, {}};
        for (size_t m = 0; m < group.members.size(); ++m)
            item.memberInfo += (m > 0 ? ", " : "") + group.members[m].id;
        if (group.members.size() > 1)
            item.memberInfo += " (Ganged)";
        items.push_back(std::move(item));
    }
    list.updateContent();
}

void PluginLayoutDialog::Column::move(int delta) {
    const int n = getNumRows();
    const int from = list.getSelectedRow();
    const int to = from + delta;
    if (!juce::isPositiveAndBelow(from, n) || !juce::isPositiveAndBelow(to, n)) return;
    std::swap(items[static_cast<size_t>(from)], items[static_cast<size_t>(to)]);
    list.updateContent();
    list.selectRow(to);
}

std::vector<std::string> PluginLayoutDialog::Column::order() const {
    std::vector<std::string> names;
    names.reserve(items.size());
    for (const auto& item : items)
        names.push_back(item.name);
    return names;
}

void PluginLayoutDialog::Column::paintListBoxItem(int row, juce::Graphics& g, int width, int height, bool sel) {
    if (!juce::isPositiveAndBelow(row, getNumRows())) return;
    if (sel) {
        g.setColour(glow::getColourAccent().withAlpha(0.20f));
        g.fillRect(0, 0, width, height);
        g.setColour(glow::getColourAccent());
        g.drawRect(0, 0, width, height, 1);
    }
    const auto& item = items[static_cast<size_t>(row)];
    g.setFont(Fonts::semiBold(13.0f));
    g.setColour(sel ? juce::Colour(0xFFFFFFFF) : juce::Colour(0xFFCBD5E1));
    const juce::String title = juce::String(row + 1) + ".  " + juce::String(item.name).toUpperCase();
    g.drawText(title, 10, 0, width - 110, height, juce::Justification::centredLeft);

    if (!item.memberInfo.empty()) {
        g.setFont(Fonts::monoSemiBold(11.0f));
        g.setColour(sel ? glow::getColourAccent() : juce::Colour(0xFF8B9BB4));
        g.drawText(item.memberInfo, width - 105, 0, 95, height, juce::Justification::centredRight);
    }
}

void PluginLayoutDialog::Column::place(int x, int y, int width, int height) {
    list.setBounds(x, y, width - 70, height);
    up.setBounds(x + width - 65, y + 80, 60, 32);
    down.setBounds(x + width - 65, y + 125, 60, 32);
}

PluginLayoutDialog::PluginLayoutDialog(const wdf::LiveWDFDocument& doc) {
    for (auto* column : {&pots_, &switches_}) {
        column->list.setModel(column);
        column->list.setRowHeight(30);
        column->list.setColour(juce::ListBox::backgroundColourId, juce::Colour(0xFF0F1217));
        column->list.setColour(juce::ListBox::outlineColourId, juce::Colour(0xFF262E3B));
        column->up.onClick = [column] { column->move(-1); };
        column->down.onClick = [column] { column->move(+1); };
        addAndMakeVisible(column->list);
        addAndMakeVisible(column->up);
        addAndMakeVisible(column->down);
    }
    pots_.fill(wdf::potControlGroups(doc));
    switches_.fill(wdf::switchControlGroups(doc));

    applyBtn_.setColour(juce::TextButton::buttonColourId, juce::Colour(0xFF382914));
    applyBtn_.setColour(juce::TextButton::textColourOffId, glow::getColourAccent());
    applyBtn_.onClick = [this] {
        if (onApply)
            onApply(pots_.order(), switches_.order());
        close();
    };
    addAndMakeVisible(applyBtn_);

    resetBtn_.onClick = [this, doc] {
        wdf::LiveWDFDocument copy = doc;
        copy.potOrder.clear();
        copy.switchOrder.clear();
        pots_.fill(wdf::potControlGroups(copy));
        switches_.fill(wdf::switchControlGroups(copy));
    };
    addAndMakeVisible(resetBtn_);

    closeBtn_.onClick = [this] { close(); };
    addAndMakeVisible(closeBtn_);
}

void PluginLayoutDialog::paint(juce::Graphics& g) {
    paintCard(g);

    const int pad = 24;
    g.setFont(Fonts::bold(18.0f));
    g.setColour(juce::Colour(0xFFFFFFFF));
    g.drawText("PLUGIN LAYOUT // CONTROL ORDER", cardBounds_.getX() + pad, cardBounds_.getY() + 18,
               cardBounds_.getWidth() - 2 * pad, 24, juce::Justification::left);

    g.setFont(Fonts::medium(12.5f));
    g.setColour(juce::Colour(0xFF8B9BB4));
    g.drawText("Reorder knobs and switches for the audio plugin. Parts with identical labels form one ganged group.",
               cardBounds_.getX() + pad, cardBounds_.getY() + 44,
               cardBounds_.getWidth() - 2 * pad, 18, juce::Justification::left);

    const int colW = (cardBounds_.getWidth() - 2 * pad - 20) / 2;
    const int colY = cardBounds_.getY() + 72;

    g.setFont(Fonts::semiBold(12.5f));
    g.setColour(glow::getColourAccent());
    g.drawText("KNOBS & POTENTIOMETERS", cardBounds_.getX() + pad, colY, colW, 18, juce::Justification::left);
    g.drawText("SWITCHES (SPDT)", cardBounds_.getX() + pad + colW + 20, colY, colW, 18, juce::Justification::left);
}

void PluginLayoutDialog::resized() {
    placeCard(640, 470);

    const int pad = 24;
    const int colW = (cardBounds_.getWidth() - 2 * pad - 20) / 2;
    const int listY = cardBounds_.getY() + 96;
    pots_.place(cardBounds_.getX() + pad, listY, colW, 270);
    switches_.place(cardBounds_.getX() + pad + colW + 20, listY, colW, 270);

    const int btnY = cardBounds_.getBottom() - 48;
    applyBtn_.setBounds(cardBounds_.getRight() - pad - 140, btnY, 140, 32);
    resetBtn_.setBounds(cardBounds_.getRight() - pad - 275, btnY, 125, 32);
    closeBtn_.setBounds(cardBounds_.getX() + pad, btnY, 90, 32);
}

}  // namespace livewdf::editor
