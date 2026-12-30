#include "PresetLibraryPanel.h"
#include "gui/glow/LoadGlyphs.h"

#include "FactorySchematics.h"
#include "gui/Fonts.h"
#include "gui/glow/Glow.h"
#include "gui/DevicePicture.h"
#include "gui/UiLookAndFeel.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace livewdf::editor {

namespace {
constexpr int kRowH = 24;
constexpr int kSearchH = 26;
constexpr int kFilterH = 24;
constexpr int kPad = Ui::gap;
constexpr int kMaxFiles = 2000;
constexpr int kBudgetH = 18;
constexpr int kCardW = 168;
constexpr int kCardH = 116;
constexpr int kGap = Ui::gap;
constexpr const char* kOverBudget = "OVER CPU BUDGET";

/** Natural order: "Bass 9" before "Bass 10". */
void sortFiles(juce::Array<juce::File>& files, const juce::File& root) {
    std::sort(files.begin(), files.end(), [&root](const juce::File& a, const juce::File& b) {
        const auto relativeA = a.getRelativePathFrom(root);
        const auto relativeB = b.getRelativePathFrom(root);
        const auto order = relativeA.compareNatural(relativeB);
        return order != 0 ? order < 0 : relativeA < relativeB;
    });
}

// A card's star, in its top right corner, big enough for a finger.
juce::Rectangle<int> starArea(juce::Rectangle<int> card) { return card.removeFromTop(30).removeFromRight(30); }

int phraseMatch(const juce::String& name, const juce::String& phrase) {
    if (name.equalsIgnoreCase(phrase))
        return 3;
    if (name.startsWithIgnoreCase(phrase))
        return 2;
    return name.containsIgnoreCase(phrase) ? 1 : 0;
}

}  // namespace

class PresetLibraryPanel::Grid : public juce::Component, public juce::TooltipClient {
public:
    explicit Grid(PresetLibraryPanel& panel) : panel_(panel) {}

    void relayout() {
        const int width = panel_.viewport_.getWidth() - panel_.viewport_.getScrollBarThickness();
        if (width <= 0)
            return;
        // Two across even a phone, their pictures taller there.
        const int columns = std::max(2, (width + kGap) / (kCardW + kGap));
        const int cardW = (width - (columns - 1) * kGap) / columns, cardH = cardW < kCardW ? kCardH + 24 : kCardH;
        int column = 0, y = 0;
        rects_.clear();
        for (const auto& entry : panel_.shown_) {
            if (entry.kind == Kind::File) {
                rects_.push_back({column * (cardW + kGap), y, cardW, cardH});
                if (++column == columns) {
                    column = 0;
                    y += cardH + kGap;
                }
                continue;
            }
            if (column > 0)
                y += cardH + kGap;
            column = 0;
            rects_.push_back({0, y, width, kRowH});
            y += kRowH;
        }
        setSize(width, y + (column > 0 ? cardH : 0));
        repaint();
    }

    void paint(juce::Graphics& g) override {
        for (size_t i = 0; i < rects_.size(); ++i) {
            const auto r = rects_[i];
            if (!r.intersects(g.getClipBounds()))
                continue;
            const juce::Graphics::ScopedSaveState state(g);
            g.setOrigin(r.getPosition());
            g.reduceClipRegion(0, 0, r.getWidth(), r.getHeight());
            if (panel_.isRowFile(static_cast<int>(i)))
                panel_.paintCard(g, static_cast<int>(i), {r.getWidth(), r.getHeight()});
            else
                panel_.paintListBoxItem(static_cast<int>(i), g, r.getWidth(), r.getHeight(), false);
        }
    }

    void mouseMove(const juce::MouseEvent& e) override { hover(e); }
    void mouseDown(const juce::MouseEvent& e) override { hover(e); }
    void mouseExit(const juce::MouseEvent&) override { panel_.setHovered(-1); }
    juce::String getTooltip() override {
        const auto mouse = getMouseXYRelative();
        const int row = rowAt(mouse);
        const bool onCpuBar = panel_.cost && panel_.isRowFile(row) && mouse.y >= rects_[static_cast<size_t>(row)].getBottom() - 22;
        const auto reason = panel_.getTooltipForRow(row);
        return reason.isNotEmpty() || !onCpuBar ? reason : "CPU: share of one core's time per audio block; red = would not fit";
    }
    void mouseUp(const juce::MouseEvent& e) override {
        if (!e.mouseWasClicked())
            return;
        const int row = rowAt(e.getPosition());
        if (panel_.favouritesKey.isNotEmpty() && panel_.isRowFile(row) && starArea(rects_[static_cast<size_t>(row)]).contains(e.getPosition()))
            return panel_.toggleFavourite(row);
        panel_.chooseRow(row);
    }

private:
    int rowAt(juce::Point<int> point) const {
        const auto found = std::find_if(rects_.begin(), rects_.end(), [point](const auto& r) { return r.contains(point); });
        return found == rects_.end() ? -1 : static_cast<int>(found - rects_.begin());
    }
    void hover(const juce::MouseEvent& e) {
        const int row = rowAt(e.getPosition());
        panel_.setHovered(panel_.isRowFile(row) ? row : -1);
    }

    PresetLibraryPanel& panel_;
    std::vector<juce::Rectangle<int>> rects_;
};

FactoryPresetStepper::FactoryPresetStepper(juce::Component& parent, juce::Label& name)
    : name_(name) {
    UiLookAndFeel::setLevel(previous_, UiLookAndFeel::ButtonLevel::device);
    UiLookAndFeel::setLevel(next_, UiLookAndFeel::ButtonLevel::device);
    previous_.setTitle("Previous factory preset");
    next_.setTitle("Next factory preset");
    previous_.setTooltip(previous_.getTitle());
    next_.setTooltip(next_.getTitle());
    previous_.onClick = [this] { step(-1); };
    next_.onClick = [this] { step(1); };
    parent.addChildComponent(previous_);
    parent.addChildComponent(next_);
}

void FactoryPresetStepper::setFactoryFolder(const juce::File& folder) {
    factoryFolder_ = folder;
    browseOrder_.clear();
    defaultOrder_.clear();
    defaultOrderLoaded_ = false;
    updateButtons();
}

void FactoryPresetStepper::setCurrentFile(const juce::File& file) {
    if (currentFile_ == file)
        return;
    currentFile_ = file;
    updateButtons();
}

void FactoryPresetStepper::setBrowseOrder(Order order) {
    browseOrder_ = std::move(order);
    updateButtons();
}

void FactoryPresetStepper::setName(const juce::String& name) {
    name_.setText(name, juce::dontSendNotification);
    setBounds(bounds_);
}

void FactoryPresetStepper::setBounds(juce::Rectangle<int> bounds) {
    bounds_ = bounds;
    if (previous_.isVisible()) {
        const int arrowWidth = juce::jmin(buttonWidth, bounds.getWidth() / 4);
        const auto nameWidth = juce::roundToInt(
            juce::GlyphArrangement::getStringWidth(name_.getFont(), name_.getText()))
                             + name_.getBorderSize().getLeftAndRight() + 4;
        const int width = juce::jmin(bounds.getWidth(), nameWidth + 2 * arrowWidth);
        bounds = name_.getJustificationType().testFlags(juce::Justification::right)
                   ? bounds.removeFromRight(width) : bounds.removeFromLeft(width);
        previous_.setBounds(bounds.removeFromLeft(arrowWidth).reduced(1, 0));
        next_.setBounds(bounds.removeFromRight(arrowWidth).reduced(1, 0));
    }
    name_.setBounds(bounds);
}

void FactoryPresetStepper::updateButtons() {
    const bool inFactory = factoryFolder_ != juce::File() && currentFile_ != juce::File()
                        && currentFile_.isAChildOf(factoryFolder_);
    if (inFactory && !defaultOrderLoaded_
        && std::find(browseOrder_.begin(), browseOrder_.end(), currentFile_) == browseOrder_.end()) {
        auto presets = FactorySchematics::list(factoryFolder_);
        std::stable_partition(presets.begin(), presets.end(),
                              [](const auto& preset) { return preset.featured; });
        for (const auto& preset : presets)
            defaultOrder_.push_back(preset.file);
        defaultOrderLoaded_ = true;
    }
    const auto containsCurrent = [this](const Order& order) {
        return std::find(order.begin(), order.end(), currentFile_) != order.end();
    };
    const bool visible = inFactory && (containsCurrent(browseOrder_) || containsCurrent(defaultOrder_));
    previous_.setVisible(visible);
    next_.setVisible(visible);
    previous_.setEnabled(visible && adjacent(-1) != juce::File());
    next_.setEnabled(visible && adjacent(1) != juce::File());
    setBounds(bounds_);
}

juce::File FactoryPresetStepper::adjacent(int offset) const {
    const auto browsePosition = std::find(browseOrder_.begin(), browseOrder_.end(), currentFile_);
    const bool inView = browsePosition != browseOrder_.end();
    const auto& order = inView ? browseOrder_ : defaultOrder_;
    const auto current = inView ? browsePosition : std::find(order.begin(), order.end(), currentFile_);
    if (current == order.end())
        return {};
    for (auto index = current - order.begin() + offset;
         index >= 0 && index < order.end() - order.begin(); index += offset) {
        const auto& file = order[static_cast<size_t>(index)];
        if (file.existsAsFile() && !(skips && skips(file)))
            return file;
    }
    return {};
}

void FactoryPresetStepper::step(int offset) {
    if (!previous_.isVisible())
        return;
    const auto file = adjacent(offset);
    if (file != juce::File() && onPresetChosen)
        onPresetChosen(file);
    else
        updateButtons();
}

PresetLibraryPanel::PresetLibraryPanel(Mode mode) : mode_(mode) {
    setOpaque(false);
    setInterceptsMouseClicks(true, true);

    search_.setFont(Fonts::mono(12.0f));
    search_.setJustification(juce::Justification::centredLeft);
    search_.setBorder(juce::BorderSize<int>(0));
    search_.setIndents(9, 0);
    search_.setTextToShowWhenEmpty(mode_ == Mode::Factory ? "Search devices..." : "Search presets...", glow::getColourTextSecondary());
    search_.setTitle(mode_ == Mode::Factory ? "Search devices" : "Search presets");
    search_.setColour(juce::TextEditor::backgroundColourId, glow::getColourBackground());
    search_.setColour(juce::TextEditor::textColourId, glow::getColourTextPrimary());
    search_.setColour(juce::TextEditor::outlineColourId, glow::getColourBorder());
    search_.setColour(juce::TextEditor::focusedOutlineColourId, glow::getColourAccent());
    search_.setColour(juce::TextEditor::highlightColourId,
                      glow::getColourAccent().withAlpha(0.35f));
    search_.onTextChange = [this] {
        searchText_ = search_.getText().trim();
        applyFilter();
    };
    search_.onEscapeKey = [this] {
        if (onDismiss)
            onDismiss();
    };
    search_.onReturnKey = [this] { chooseFirstMatch(); };
    addAndMakeVisible(search_);

    effectSelector_.setTitle("Effect type");
    effectSelector_.setColour(juce::ComboBox::backgroundColourId, glow::getColourBackground());
    effectSelector_.setColour(juce::ComboBox::outlineColourId, glow::getColourBorder());
    effectSelector_.setColour(juce::ComboBox::textColourId, glow::getColourTextPrimary());
    effectSelector_.setColour(juce::ComboBox::arrowColourId, glow::getColourTextSecondary());
    effectSelector_.onChange = [this] { applyFilter(); };
    addAndMakeVisible(effectSelector_);

    for (size_t i = 0; i < kScopes.size(); ++i) {
        const auto scope = kScopes[i];
        if (scope == Scope::User && mode_ == Mode::Factory)
            continue;
        auto& button = scopeButtons_[i];
        button.setButtonText(scopeName(scope));
        UiLookAndFeel::setLevel(button, UiLookAndFeel::ButtonLevel::section);
        button.onClick = [this, scope] { selectScope(scope); };
        button.setToggleState(scope == scope_, juce::dontSendNotification);
        addAndMakeVisible(button);
    }

    list_.setModel(this);
    list_.setRowHeight(kRowH);
    list_.setMultipleSelectionEnabled(false);
    list_.setClickingTogglesRowSelection(false);
    list_.setOutlineThickness(0);
    list_.setColour(juce::ListBox::backgroundColourId, juce::Colours::transparentBlack);
    list_.setColour(juce::ListBox::outlineColourId, juce::Colours::transparentBlack);
    addAndMakeVisible(list_);
    if (mode_ == Mode::Factory) {
        grid_ = std::make_unique<Grid>(*this);
        viewport_.setViewedComponent(grid_.get(), false);
        viewport_.setScrollBarsShown(true, false);
        viewport_.setScrollOnDragMode(juce::Viewport::ScrollOnDragMode::all);
        addChildComponent(viewport_);
    }

    rebuild();
}

PresetLibraryPanel::~PresetLibraryPanel() = default;

void PresetLibraryPanel::setHovered(int row) {
    if (row == hovered_)
        return;
    hovered_ = row;
    grid_->repaint();
    repaint(budgetBounds_);
}

juce::File PresetLibraryPanel::favouritesFile() const {
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("LiveWDF")
        .getChildFile("favourites-" + favouritesKey + ".txt");
}

void PresetLibraryPanel::toggleFavourite(int row) {
    const auto name = shown_[static_cast<size_t>(row)].file.getFileNameWithoutExtension();
    if (favourites_.contains(name))
        favourites_.removeString(name);
    else
        favourites_.add(name);
    favouritesFile().getParentDirectory().createDirectory();
    favouritesFile().replaceWithText(favourites_.joinIntoString("\n"));
    const auto position = viewport_.getViewPosition();
    applyFilter();
    viewport_.setViewPosition(position);
}

void PresetLibraryPanel::setFolder(const juce::File& folder) {
    folder_ = folder;
    rescan();
}

void PresetLibraryPanel::setFactoryFolder(const juce::File& folder) {
    factoryFolder_ = folder;
    rescan();
}

juce::File PresetLibraryPanel::factoryFolder() const {
    if (factoryFolder_ != juce::File())
        return factoryFolder_;
    return folder_ == juce::File() ? juce::File() : folder_.getChildFile("Factory");
}

void PresetLibraryPanel::setCurrentFile(const juce::File& file) {
    currentFile_ = file;
    list_.repaint();
}

FactoryPresetStepper::Order PresetLibraryPanel::visibleFactoryOrder() const {
    FactoryPresetStepper::Order files;
    for (const auto& entry : shown_)
        if (entry.kind == Kind::File && entry.scope != Scope::User)
            files.push_back(entry.file);
    return files;
}

PresetLibraryPanel::View PresetLibraryPanel::view() const {
    return {scope_, effectSelector_.getText(), searchText_};
}

void PresetLibraryPanel::setView(const View& view) {
    const auto scope = std::find(kScopes.begin(), kScopes.end(), view.scope);
    if (scope != kScopes.end()) {
        const auto& button = scopeButtons_[static_cast<size_t>(scope - kScopes.begin())];
        if (button.isVisible() && button.isEnabled())
            selectScope(view.scope);
    }
    for (int i = 0; i < effectSelector_.getNumItems(); ++i) {
        if (effectSelector_.getItemText(i) == view.effect) {
            effectSelector_.setSelectedItemIndex(i, juce::dontSendNotification);
            break;
        }
    }
    setSearchText(view.search);
}

void PresetLibraryPanel::rescan() {
    rebuild();
}

void PresetLibraryPanel::setSearchText(const juce::String& text) {
    search_.setText(text, juce::dontSendNotification);
    searchText_ = search_.getText().trim();
    applyFilter();
}

void PresetLibraryPanel::focusSearch() {
    search_.grabKeyboardFocus();
    search_.selectAll();
}

void PresetLibraryPanel::chooseFirstMatch() {
    // **Return with nothing typed must not load the first row.** The first row
    // is "New empty sheet", and a stray Return would throw away the sheet the
    // user opened the library to browse away from.
    if (searchText_.isEmpty())
        return;

    for (int i = 0; i < static_cast<int>(shown_.size()); ++i)
        if (shown_[static_cast<size_t>(i)].kind != Kind::Section &&
            shown_[static_cast<size_t>(i)].kind != Kind::Note && shown_[static_cast<size_t>(i)].kind != Kind::LoadFile) {
            chooseRow(i);
            return;
        }
}

int PresetLibraryPanel::getNumRows() {
    return static_cast<int>(shown_.size());
}

int PresetLibraryPanel::getRowCount() const {
    return static_cast<int>(shown_.size());
}

juce::String PresetLibraryPanel::getRowText(int row) const {
    if (row < 0 || row >= static_cast<int>(shown_.size()))
        return {};
    return shown_[static_cast<size_t>(row)].label;
}

bool PresetLibraryPanel::isRowFile(int row) const {
    if (row < 0 || row >= static_cast<int>(shown_.size()))
        return false;
    return shown_[static_cast<size_t>(row)].kind == Kind::File;
}

juce::File PresetLibraryPanel::getRowFile(int row) const {
    if (row < 0 || row >= static_cast<int>(shown_.size()))
        return {};
    return shown_[static_cast<size_t>(row)].file;
}

bool PresetLibraryPanel::isRowCurrent(int row) const {
    if (row < 0 || row >= static_cast<int>(shown_.size()))
        return false;
    const auto& entry = shown_[static_cast<size_t>(row)];
    return entry.kind == Kind::File && currentFile_ != juce::File() &&
           entry.file == currentFile_;
}

void PresetLibraryPanel::chooseRow(int row) {
    if (row < 0 || row >= static_cast<int>(shown_.size()))
        return;

    const auto entry = shown_[static_cast<size_t>(row)];   // copy: callbacks may rebuild

    switch (entry.kind) {
    case Kind::NewSheet:
        if (onNewSheet) onNewSheet();
        break;
    case Kind::Starter:
        if (onStarterChosen) onStarterChosen();
        break;
    case Kind::File:
        if (onPresetChosen) onPresetChosen(entry.file);
        break;
    case Kind::ChooseFolder:
        if (onChooseFolder) onChooseFolder();
        break;
    case Kind::SaveCurrent:
        if (onSaveCurrent) onSaveCurrent();
        break;
    case Kind::OpenFactoryFolder:
        factoryFolder().revealToUser();
        if (onDismiss) onDismiss();
        break;
    case Kind::LoadFile:
        if (onLoadFile) onLoadFile();
        break;
    case Kind::Section:
    case Kind::Note:
        break;
    }

    list_.deselectAllRows();
}

juce::String PresetLibraryPanel::scopeName(Scope scope) {
    using Collection = FactorySchematics::Collection;
    switch (scope) {
        case Scope::All: return "All";
        case Scope::Featured: return "Featured";
        case Scope::User: return "My presets";
        case Scope::Pedals: return FactorySchematics::collectionName(Collection::Pedals);
        case Scope::Studio: return FactorySchematics::collectionName(Collection::Studio);
        case Scope::Amps: return FactorySchematics::collectionName(Collection::Amps);
        case Scope::Synths: return FactorySchematics::collectionName(Collection::Synths);
        case Scope::Other: return FactorySchematics::collectionName(Collection::Other);
    }
    return {};
}

void PresetLibraryPanel::rebuild() {
    files_.clear();
    favourites_.clear();
    if (favouritesKey.isNotEmpty())
        favourites_.addLines(favouritesFile().loadFileAsString());
    if (renamed)
        for (auto& name : favourites_)
            name = renamed(name);
    favourites_.removeEmptyStrings();
    const auto factoryRoot = factoryFolder();
    if (mode_ == Mode::Editor && folder_.isDirectory()) {
        juce::Array<juce::File> presets;

        for (const auto& entry : juce::RangedDirectoryIterator(
                 folder_, true, "*.livewdf", juce::File::findFiles)) {
            const auto file = entry.getFile();
            if (file.getFileName().startsWithChar('.') || file.isAChildOf(factoryRoot)
                || file.isAChildOf(folder_.getChildFile("Factory"))) // the factory folder of older builds
                continue;
            presets.add(file);
            if (presets.size() >= kMaxFiles)
                break;
        }
        sortFiles(presets, folder_);
        for (const auto& file : presets) {
            const auto parent = file.getParentDirectory();
            files_.push_back({Kind::File, file.getFileNameWithoutExtension(), file,
                              parent == folder_ ? juce::String() : parent.getRelativePathFrom(folder_),
                              Scope::User, {}, false});
        }
    }

    for (const auto& preset : FactorySchematics::list(factoryRoot)) {
        using Collection = FactorySchematics::Collection;
        const auto scope = preset.collection == Collection::Pedals ? Scope::Pedals
                         : preset.collection == Collection::Studio ? Scope::Studio
                         : preset.collection == Collection::Amps ? Scope::Amps
                         : preset.collection == Collection::Synths ? Scope::Synths : Scope::Other;
        files_.push_back({Kind::File, preset.file.getFileNameWithoutExtension(), preset.file,
                          {}, scope, preset.effect, featured ? featured(preset.file) : preset.featured});
    }
    if (cost)
        std::ranges::stable_sort(files_, {}, [this](const Entry& entry) {
            return std::pair{entry.scope, entry.scope == Scope::User ? 0.0f : cost(entry.file)[0]};
        });
    auto availableScope = scope_;
    for (size_t i = 0; i < kScopes.size(); ++i) {
        const auto scope = kScopes[i];
        const auto hasPresets = std::any_of(files_.begin(), files_.end(), [scope](const Entry& entry) {
            return scope == Scope::Featured ? entry.featured : entry.scope == scope;
        });
        const auto enabled = scope == Scope::All || scope == Scope::User || hasPresets;
        scopeButtons_[i].setEnabled(enabled);
        if (!enabled && scope == scope_)
            availableScope = Scope::All;
    }
    selectScope(availableScope);
}

void PresetLibraryPanel::selectScope(Scope scope) {
    scope_ = scope;
    for (size_t i = 0; i < kScopes.size(); ++i)
        scopeButtons_[i].setToggleState(kScopes[i] == scope_, juce::dontSendNotification);
    updateEffects();
    applyFilter();
}

bool PresetLibraryPanel::matchesScope(const Entry& entry) const {
    if (accepts && !accepts(entry.file))
        return false;
    if (scope_ == Scope::Featured)
        return entry.featured;
    return scope_ == Scope::All || entry.scope == scope_;
}

void PresetLibraryPanel::updateEffects() {
    juce::StringArray effects;
    for (const auto& entry : files_)
        if (matchesScope(entry) && entry.effect.isNotEmpty())
            effects.addIfNotAlreadyThere(entry.effect, true);
    effects.sortNatural();

    const auto selectedEffect = effectSelector_.getText();
    effectSelector_.clear(juce::dontSendNotification);
    effectSelector_.addItem("All types", 1);
    effectSelector_.addItemList(effects, 2);
    effectSelector_.setSelectedId(effects.indexOf(selectedEffect, true) + 2,
                                  juce::dontSendNotification);
    effectSelector_.setEnabled(!effects.isEmpty());
}

void PresetLibraryPanel::applyFilter() {
    shown_.clear();
    const bool allEffects = effectSelector_.getSelectedId() == 1;
    const bool browsingAll = scope_ == Scope::All && allEffects && searchText_.isEmpty();
    const auto words = juce::StringArray::fromTokens(searchText_, true);
    const auto addRow = [this](Kind kind, juce::String label) {
        shown_.push_back({kind, std::move(label), {}, {}, Scope::User, {}, false});
    };

    if (onLoadFile && mode_ == Mode::Factory)
        addRow(Kind::LoadFile, "Load from file...");
    if (browsingAll && mode_ == Mode::Editor) {
        addRow(Kind::NewSheet, "New empty sheet");
        addRow(Kind::Starter, "Starter: RC lowpass");
    }
    const auto beforeFiles = shown_.size();
    std::vector<Entry> over;
    const auto setAside = [&](const Entry& entry) {
        const bool aside = overBudget && overBudget(entry.file);
        if (aside)
            over.push_back(entry);
        return aside;
    };

    if (browsingAll)
        for (const bool favourites : {true, false}) {
            bool any = false;
            for (const auto& entry : files_) {
                if ((favourites ? !favourite(entry) : !entry.featured || favourite(entry)) || (accepts && !accepts(entry.file)) || setAside(entry))
                    continue;
                if (!any)
                    addRow(Kind::Section, favourites ? "FAVOURITES" : "FEATURED");
                any = true;
                shown_.push_back(entry);
            }
        }

    auto lastScope = Scope::All;
    for (const auto& entry : files_) {
        if (!matchesScope(entry) || (browsingAll && (entry.featured || favourite(entry)))
            || (!allEffects && !entry.effect.equalsIgnoreCase(effectSelector_.getText())))
            continue;

        const auto searchable = entry.label + " " + entry.detail + " " + entry.effect
                              + " " + scopeName(entry.scope);
        if (!std::all_of(words.begin(), words.end(), [&searchable](const juce::String& word) {
                return searchable.containsIgnoreCase(word);
            }))
            continue;
        if (setAside(entry))
            continue;

        if (browsingAll && entry.scope != lastScope) {
            addRow(Kind::Section, scopeName(entry.scope).toUpperCase());
            lastScope = entry.scope;
        }
        shown_.push_back(entry);
    }

    const auto fitting = static_cast<std::ptrdiff_t>(shown_.size());
    if (!over.empty()) {
        addRow(Kind::Section, kOverBudget);
        shown_.insert(shown_.end(), over.begin(), over.end());
    }

    if (!words.isEmpty()) {
        const auto phrase = words.joinIntoString(" ");
        const auto rank = [&phrase, &words](const Entry& entry) {
            const auto nameHits = std::count_if(words.begin(), words.end(), [&entry](const auto& word) {
                return entry.label.containsIgnoreCase(word);
            });
            return std::pair{phraseMatch(entry.label, phrase), nameHits};
        };
        const auto byRank = [&rank](const Entry& a, const Entry& b) { return rank(a) > rank(b); };
        std::stable_sort(shown_.begin(), shown_.begin() + fitting, byRank);
        if (!over.empty())
            std::stable_sort(shown_.begin() + fitting + 1, shown_.end(), byRank);
    }

    if (shown_.size() == beforeFiles) {
        if (searchText_.isNotEmpty())
            addRow(Kind::Note, "No presets match \"" + searchText_ + "\"");
        else if (scope_ == Scope::User || (browsingAll && mode_ == Mode::Editor))
            addRow(Kind::Note, "No user presets yet");
        else
            addRow(Kind::Note, "No factory presets found");
    }

    if (searchText_.isEmpty() && allEffects) {
        if (mode_ == Mode::Editor && (scope_ == Scope::All || scope_ == Scope::User)) {
            addRow(Kind::Section, "LIBRARY");
            addRow(Kind::ChooseFolder, "Choose preset folder...");
            addRow(Kind::SaveCurrent, "Save current as preset...");
        } else if (mode_ == Mode::Factory && scope_ == Scope::All && factoryFolder().isDirectory()) {
            addRow(Kind::OpenFactoryFolder, "Open factory folder...");
        }
    }

    list_.deselectAllRows();
    list_.updateContent();
    list_.scrollToEnsureRowIsOnscreen(0);
    list_.repaint();
    if (grid_) {
        hovered_ = -1;
        grid_->relayout();
        viewport_.setViewPosition(0, 0);
    }
    repaint();
}

void PresetLibraryPanel::paint(juce::Graphics& g) {
    auto bounds = getLocalBounds().toFloat().reduced(0.5f);

    g.setColour(glow::getColourPanel());
    g.fillRoundedRectangle(bounds, Ui::corner);

    g.setColour(glow::getColourBorder());
    g.drawRoundedRectangle(bounds, Ui::corner, 1.0f);

    // A tiny pointer notch toward the toolbar button would be nice, but the
    // panel is anchored under it and a notch that misses by two pixels is worse
    // than none. The border is enough.

    if (!chainLoad)
        return;
    const auto next = chainLoad(hovered_ >= 0 ? &shown_[static_cast<size_t>(hovered_)].file : nullptr);
    auto strip = budgetBounds_.toFloat();
    g.setFont(Fonts::semiBold(9.0f));
    g.setColour(glow::getColourTextSecondary());
    glow::drawChip(g, strip.removeFromLeft(12.0f), glow::getColourTextSecondary());
    g.drawText("CPU PER CORE", strip.removeFromLeft(72.0f).withTrimmedLeft(4.0f), juce::Justification::centredLeft);
    const float width = strip.getWidth() / static_cast<float>(next.size());
    for (size_t i = 0; i < next.size(); ++i) {
        const auto bar = strip.removeFromLeft(width).reduced(2.0f, 1.0f);
        g.setColour(glow::getColourBorder());
        g.fillRect(bar);
        const float rest = bar.getWidth() * std::min(1.0f, next[i].load - next[i].own);
        g.setColour(next[i].load > 1.0f ? glow::getColourBudget(next[i].load) : glow::getColourCpu(0.0f));
        g.fillRect(bar.withWidth(rest));
        g.setColour(glow::getColourAccent());
        g.fillRect(bar.withLeft(bar.getX() + rest).withWidth(bar.getWidth() * std::min(1.0f, next[i].load) - rest));
        g.setColour(glow::getColourTextPrimary());
        g.drawText(next[i].title, bar, juce::Justification::centred);
    }
}

juce::String PresetLibraryPanel::getTooltip() {
    return budgetBounds_.contains(getMouseXYRelative()) ? "CPU budget per core: how much of each core's audio time the chain needs; red = would not fit" : juce::String();
}

void PresetLibraryPanel::resized() {
    auto content = getLocalBounds().reduced(kPad);
    if (chainLoad) {
        budgetBounds_ = content.removeFromTop(kBudgetH);
        content.removeFromTop(5);
    }
    auto searchRow = content.removeFromTop(kSearchH);
    // A browser limited to one kind of circuit has no kinds to choose between.
    const bool filters = !accepts;
    effectSelector_.setVisible(filters);
    effectSelector_.setBounds(filters ? searchRow.removeFromRight(juce::jmin(210, searchRow.getWidth() / 2)) : juce::Rectangle<int>());
    search_.setBounds(searchRow.withTrimmedRight(5));
    content.removeFromTop(5);
    auto scopes = filters ? content.removeFromTop(kFilterH) : juce::Rectangle<int>();
    // A collection this app has nothing in gets no button.
    std::vector<juce::TextButton*> shownScopes;
    for (size_t i = 0; i < kScopes.size(); ++i) {
        scopeButtons_[i].setVisible(filters && scopeButtons_[i].isEnabled() && (mode_ == Mode::Editor || kScopes[i] != Scope::User));
        if (scopeButtons_[i].isVisible())
            shownScopes.push_back(&scopeButtons_[i]);
    }
    constexpr int gap = 4;
    const int count = static_cast<int>(shownScopes.size());
    const int buttonWidth = (scopes.getWidth() - gap * (count - 1)) / std::max(1, count);
    for (auto* button : shownScopes) {
        button->setBounds(scopes.removeFromLeft(button == shownScopes.back() ? scopes.getWidth() : buttonWidth));
        scopes.removeFromLeft(gap);
    }
    content.removeFromTop(5);
    list_.setBounds(content);
    if (grid_) {
        viewport_.setBounds(content);
        list_.setVisible(!cardsShown());
        viewport_.setVisible(cardsShown());
        grid_->relayout();
    }
}

bool PresetLibraryPanel::keyPressed(const juce::KeyPress& key) {
    if (key == juce::KeyPress::escapeKey) {
        if (onDismiss)
            onDismiss();
        return true;
    }

    if (key == juce::KeyPress::returnKey) {
        chooseFirstMatch();
        return true;
    }

    return false;
}

void PresetLibraryPanel::paintListBoxItem(int row, juce::Graphics& g, int width, int height,
                                          bool selected) {
    if (row < 0 || row >= static_cast<int>(shown_.size()))
        return;

    const auto& entry = shown_[static_cast<size_t>(row)];
    const juce::Rectangle<int> area(0, 0, width, height);

    if (selected) {
        g.setColour(glow::getColourElevated());
        g.fillRect(area);
    }

    switch (entry.kind) {
    case Kind::Section: {
        int textX = 2;
        if (entry.label == kOverBudget) {
            const float middle = static_cast<float>(height) * 0.5f;
            juce::Path warning;
            warning.addTriangle(2.0f, middle + 4.0f, 6.0f, middle - 4.0f, 10.0f, middle + 4.0f);
            g.setColour(glow::getColourWarning());
            g.fillPath(warning);
            textX = 14;
        }
        g.setColour(glow::getColourTextSecondary().withAlpha(0.65f));
        g.setFont(Fonts::semiBold(9.0f));
        g.drawText(entry.label, area.withTrimmedLeft(textX), juce::Justification::centredLeft);

        const int textW = textX + static_cast<int>(
            juce::GlyphArrangement::getStringWidth(Fonts::semiBold(9.0f), entry.label));
        g.setColour(glow::getColourBorder());
        g.drawHorizontalLine(height / 2, static_cast<float>(textW + 8),
                             static_cast<float>(width - 4));
        break;
    }

    case Kind::Note:
        g.setColour(glow::getColourTextSecondary().withAlpha(0.7f));
        g.setFont(Fonts::mono(11.0f));
        g.drawText(entry.label, area.withTrimmedLeft(2).withTrimmedRight(4),
                   juce::Justification::centredLeft, true);
        break;

    case Kind::File: {
        const bool current = isRowCurrent(row);
        const int left = current ? 16 : 4;
        const auto& detail = entry.effect.isNotEmpty() ? entry.effect : entry.detail;

        if (current) {
            g.setColour(glow::getColourAccent());
            g.fillEllipse(4.0f, static_cast<float>(height) * 0.5f - 2.0f, 4.0f, 4.0f);
        }

        g.setColour(current ? glow::getColourAccent() : glow::getColourTextPrimary());
        g.setFont(Fonts::mono(12.0f));

        const int detailW =
            detail.isEmpty()
                ? 0
                : static_cast<int>(juce::jmin(
                      140.0f, juce::GlyphArrangement::getStringWidth(Fonts::mono(10.0f),
                                                                     detail) +
                                  8.0f));
        g.drawText(entry.label + (note ? note(entry.file) : juce::String()), area.withTrimmedLeft(left).withTrimmedRight(detailW + 8),
                   juce::Justification::centredLeft, true);

        if (detail.isNotEmpty()) {
            g.setColour(glow::getColourTextSecondary().withAlpha(0.7f));
            g.setFont(Fonts::mono(10.0f));
            g.drawText(detail, area.withTrimmedRight(6),
                       juce::Justification::centredRight, true);
        }
        break;
    }

    case Kind::NewSheet:
    case Kind::Starter:
    case Kind::ChooseFolder:
    case Kind::SaveCurrent:
    case Kind::OpenFactoryFolder:
    case Kind::LoadFile:
        g.setColour(entry.kind == Kind::NewSheet || entry.kind == Kind::LoadFile ? glow::getColourAccent()
                    : entry.kind == Kind::Starter    ? glow::getColourSignal()
                                                     : glow::getColourTextSecondary());
        g.setFont(Fonts::mono(12.0f));
        g.drawText(entry.label, area.withTrimmedLeft(4).withTrimmedRight(6),
                   juce::Justification::centredLeft, true);
        break;
    }
}

void PresetLibraryPanel::paintCard(juce::Graphics& g, int row, juce::Rectangle<int> area) {
    const auto& entry = shown_[static_cast<size_t>(row)];
    const bool current = isRowCurrent(row);
    auto card = area.toFloat();
    g.setColour(row == hovered_ ? glow::getColourElevated() : glow::getColourBackground());
    g.fillRoundedRectangle(card, Ui::corner);
    g.setColour(current ? glow::getColourAccent() : row == hovered_ ? glow::getColourTextSecondary() : glow::getColourBorder());
    g.drawRoundedRectangle(card.reduced(0.5f), Ui::corner, 1.0f);
    card.reduce(6.0f, 6.0f);

    auto bar = card.removeFromBottom(12.0f);
    if (lightOnly && lightOnly(entry.file)) {
        g.setColour(glow::getColourTextSecondary());
        g.setFont(Fonts::semiBold(8.0f));
        g.drawText("Lite only", card.removeFromBottom(10.0f), juce::Justification::centred);
    }
    g.setColour(current ? glow::getColourAccent() : glow::getColourTextPrimary());
    DevicePicture::drawName(g, entry.label + (note ? note(entry.file) : juce::String()), card.removeFromBottom(28.0f), 11.0f, 2,
                            juce::Justification::centredBottom);
    paintIcon(g, entry, card);
    if (favouritesKey.isNotEmpty()) {
        juce::Path star;
        star.addStar(starArea(area).toFloat().getCentre(), 5, 4.0f, 9.0f);
        g.setColour(favourite(entry) ? glow::getColourAccent() : glow::getColourBackground().withAlpha(0.6f));
        g.fillPath(star);
        g.setColour(favourite(entry) ? glow::getColourAccent() : glow::getColourTextSecondary());
        g.strokePath(star, juce::PathStrokeType(1.2f));
    }

    if (!cost)
        return;
    const auto share = cost(entry.file);
    auto weight = bar.removeFromBottom(10.0f);
    glow::drawChip(g, weight.removeFromLeft(10.0f), glow::getColourTextSecondary());
    g.setFont(Fonts::semiBold(8.0f));
    g.drawText("CPU", weight.removeFromLeft(18.0f).withTrimmedLeft(2.0f), juce::Justification::centredLeft);
    const size_t sections = hasLite && hasLite(entry.file) ? 2 : 1;
    for (size_t i = 2 - sections; i < 2; ++i) {
        const auto section = weight.removeFromLeft(weight.getWidth() / static_cast<float>(2 - i)).reduced(1.0f, 0.0f);
        g.setColour(glow::getColourBorder());
        g.fillRect(section);
        const auto fill = glow::getColourBudget(share[i]);
        g.setColour(fill);
        g.fillRect(section.withWidth(section.getWidth() * std::min(1.0f, share[i])));
        if (current && i == (sections == 2 && liteMode ? 0u : 1u)) {
            g.setColour(glow::getColourAccent());
            g.drawRect(section, 1.0f);
        }
        g.setColour(fill.getPerceivedBrightness() > .6f ? glow::getColourBackground() : glow::getColourTextPrimary());
        g.drawText(i == 0 ? "Lite" : "Full", section, juce::Justification::centred);
    }
}

void PresetLibraryPanel::paintIcon(juce::Graphics& g, const Entry& entry, juce::Rectangle<float> area) {
    DevicePicture::draw(g, area, entry.file.getFileNameWithoutExtension());
}

juce::String PresetLibraryPanel::getTooltipForRow(int row) {
    return overBudget && isRowFile(row) && overBudget(shown_[static_cast<size_t>(row)].file) ? "May crackle on this computer" : "";
}

void PresetLibraryPanel::listBoxItemClicked(int row, const juce::MouseEvent&) {
    chooseRow(row);
}

void PresetLibraryPanel::returnKeyPressed(int lastRowSelected) {
    if (lastRowSelected >= 0)
        chooseRow(lastRowSelected);
    else
        chooseFirstMatch();
}

}  // namespace livewdf::editor
