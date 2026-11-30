#include "PresetLibraryPanel.h"
#include "gui/glow/LoadGlyphs.h"

#include "FactorySchematics.h"
#include "gui/Fonts.h"
#include "gui/glow/Glow.h"

#include <BinaryData.h>

#include <algorithm>
#include <cmath>
#include <utility>

namespace livewdf::editor {

namespace {
constexpr int kRowH = 24;
constexpr int kSearchH = 26;
constexpr int kFilterH = 24;
constexpr int kPad = 9;
constexpr int kMaxFiles = 2000;
constexpr int kBudgetH = 18;
constexpr int kCardW = 168;
constexpr int kCardH = 122;
constexpr int kGap = 8;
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

int phraseMatch(const juce::String& name, const juce::String& phrase) {
    if (name.equalsIgnoreCase(phrase))
        return 3;
    if (name.startsWithIgnoreCase(phrase))
        return 2;
    return name.containsIgnoreCase(phrase) ? 1 : 0;
}

/** A device picture shipped as `<preset name>.png` among the editor's artwork, if there is one. */
juce::Image devicePicture(const juce::String& name) {
    for (int i = 0; i < ArtworkData::namedResourceListSize; ++i) {
        const auto* resource = ArtworkData::namedResourceList[i];
        int size = 0;
        if (name + ".png" == ArtworkData::getNamedResourceOriginalFilename(resource))
            if (const auto* data = ArtworkData::getNamedResource(resource, size))
                return juce::ImageFileFormat::loadFrom(data, static_cast<size_t>(size));
    }
    return {};
}
}  // namespace

class PresetLibraryPanel::Grid : public juce::Component, public juce::TooltipClient {
public:
    explicit Grid(PresetLibraryPanel& panel) : panel_(panel) {}

    void relayout() {
        const int width = panel_.viewport_.getWidth() - panel_.viewport_.getScrollBarThickness();
        if (width <= 0)
            return;
        const int columns = std::max(1, (width + kGap) / (kCardW + kGap));
        const int cardW = (width - (columns - 1) * kGap) / columns;
        int column = 0, y = 0;
        rects_.clear();
        for (const auto& entry : panel_.shown_) {
            if (entry.kind == Kind::File) {
                rects_.push_back({column * (cardW + kGap), y, cardW, kCardH});
                if (++column == columns) {
                    column = 0;
                    y += kCardH + kGap;
                }
                continue;
            }
            if (column > 0)
                y += kCardH + kGap;
            column = 0;
            rects_.push_back({0, y, width, kRowH});
            y += kRowH;
        }
        setSize(width, y + (column > 0 ? kCardH : 0));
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
        if (e.mouseWasClicked())
            panel_.chooseRow(rowAt(e.getPosition()));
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
        if (file.existsAsFile())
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
    search_.setTextToShowWhenEmpty("Search presets...", glow::getColourTextSecondary());
    search_.setTitle("Search presets");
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
        button.setColour(juce::TextButton::buttonColourId, glow::getColourBackground());
        button.setColour(juce::TextButton::buttonOnColourId, glow::getColourElevated());
        button.setColour(juce::TextButton::textColourOffId, glow::getColourTextSecondary());
        button.setColour(juce::TextButton::textColourOnId, glow::getColourAccent());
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

int PresetLibraryPanel::knobCount(const juce::File& file) {
    const auto [at, added] = knobs_.try_emplace(file.getFullPathName());
    if (added) {
        juce::StringArray labels;
        const auto document = juce::JSON::parse(file);
        if (const auto* parts = document.getProperty("components", {}).getArray())
            for (const auto& part : *parts)
                if (const auto type = part["type"].toString(); type == "pot" || type == "varres")
                    labels.addIfNotAlreadyThere(part["properties"]["label"].toString());
        at->second = juce::jlimit(1, 8, labels.size());
    }
    return at->second;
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
            shown_[static_cast<size_t>(i)].kind != Kind::Note) {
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
        case Scope::Other: return FactorySchematics::collectionName(Collection::Other);
    }
    return {};
}

void PresetLibraryPanel::rebuild() {
    files_.clear();
    const auto factoryRoot = factoryFolder();
    if (mode_ == Mode::Editor && folder_.isDirectory()) {
        juce::Array<juce::File> presets;

        for (const auto& entry : juce::RangedDirectoryIterator(
                 folder_, true, "*.livewdf", juce::File::findFiles)) {
            const auto file = entry.getFile();
            if (file.getFileName().startsWithChar('.') || file.isAChildOf(factoryRoot))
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
                         : preset.collection == Collection::Amps ? Scope::Amps : Scope::Other;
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

    if (browsingAll) {
        bool anyFeatured = false;
        for (const auto& entry : files_) {
            if (!entry.featured || (accepts && !accepts(entry.file)) || setAside(entry))
                continue;
            if (!anyFeatured)
                addRow(Kind::Section, "FEATURED");
            anyFeatured = true;
            shown_.push_back(entry);
        }
    }

    auto lastScope = Scope::All;
    for (const auto& entry : files_) {
        if (!matchesScope(entry) || (browsingAll && entry.featured)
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
    g.fillRoundedRectangle(bounds, 7.0f);

    g.setColour(glow::getColourBorder());
    g.drawRoundedRectangle(bounds, 7.0f, 1.0f);

    // A tiny pointer notch toward the toolbar button would be nice, but the
    // panel is anchored under it and a notch that misses by two pixels is worse
    // than none. The border is enough.

    if (!chainLoad)
        return;
    const auto now = chainLoad(nullptr);
    const auto next = hovered_ >= 0 ? chainLoad(&shown_[static_cast<size_t>(hovered_)].file) : now;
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
        g.setColour(glow::getColourCpu(next[i].second));
        g.fillRect(bar.withWidth(bar.getWidth() * std::min(1.0f, next[i].second)));
        if (i >= now.size() || next[i].second != now[i].second) {
            g.setColour(glow::getColourAccent());
            g.drawRect(bar, 1.0f);
        }
        g.setColour(glow::getColourTextPrimary());
        g.drawText(next[i].first, bar, juce::Justification::centred);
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
    const auto count = mode_ == Mode::Editor ? kScopes.size() : kScopes.size() - 1;
    constexpr int gap = 4;
    const int buttonWidth = (scopes.getWidth() - gap * static_cast<int>(count - 1))
                          / static_cast<int>(count);
    for (size_t i = 0; i < count; ++i) {
        scopeButtons_[i].setVisible(filters);
        scopeButtons_[i].setBounds(scopes.removeFromLeft(i + 1 == count ? scopes.getWidth() : buttonWidth));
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
        g.setColour(entry.kind == Kind::NewSheet     ? glow::getColourAccent()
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
    g.fillRoundedRectangle(card, 6.0f);
    g.setColour(current ? glow::getColourAccent() : glow::getColourBorder());
    g.drawRoundedRectangle(card.reduced(0.5f), 6.0f, 1.0f);
    card.reduce(6.0f, 6.0f);

    auto bar = card.removeFromBottom(16.0f);
    if (lightOnly && lightOnly(entry.file)) {
        g.setColour(glow::getColourTextSecondary());
        g.setFont(Fonts::semiBold(8.0f));
        g.drawText("Light only", card.removeFromBottom(10.0f), juce::Justification::centred);
    }
    g.setColour(current ? glow::getColourAccent() : glow::getColourTextPrimary());
    g.setFont(Fonts::mono(10.5f));
    g.drawFittedText(entry.label + (note ? note(entry.file) : juce::String()), card.removeFromBottom(28.0f).toNearestInt(),
                     juce::Justification::centred, 2, 0.9f);
    paintIcon(g, entry, card);

    if (!cost)
        return;
    const auto share = cost(entry.file);
    auto weight = bar.removeFromBottom(10.0f);
    glow::drawChip(g, weight.removeFromLeft(10.0f), glow::getColourTextSecondary());
    g.setFont(Fonts::semiBold(8.0f));
    g.drawText("CPU", weight.removeFromLeft(18.0f).withTrimmedLeft(2.0f), juce::Justification::centredLeft);
    const auto track = weight.reduced(3.0f, 2.0f);
    g.setColour(glow::getColourBorder());
    g.fillRect(track);
    g.setColour(glow::getColourCpu(share[0]));
    g.fillRect(track.withWidth(track.getWidth() * std::min(1.0f, share[1])));
    if (share[1] > share[0]) {
        g.setFont(Fonts::semiBold(8.0f));
        for (const auto& [at, label] : {std::pair{share[0], "Light"}, std::pair{share[1], "Full"}}) {
            const float x = track.getX() + track.getWidth() * std::min(1.0f, at);
            g.setColour(glow::getColourTextPrimary());
            g.fillRect(x - 1.0f, track.getY() - 2.0f, 2.0f, track.getHeight() + 2.0f);
            g.setColour(glow::getColourTextSecondary());
            g.drawText(label, juce::Rectangle<float>(40.0f, bar.getHeight()).withCentre({x, bar.getCentreY()}),
                       juce::Justification::centred);
        }
    }
}

// A picture when one ships for the circuit, else a generic drawing by kind and category, never a real product's.
void PresetLibraryPanel::paintIcon(juce::Graphics& g, const Entry& entry, juce::Rectangle<float> area) {
    const auto [picture, added] = pictures_.try_emplace(entry.file.getFileNameWithoutExtension());
    if (added)
        picture->second = devicePicture(picture->first);
    if (picture->second.isValid())
        return g.drawImage(picture->second, area, juce::RectanglePlacement::centred);

    const auto body = juce::Colour::fromHSV(static_cast<float>(std::abs(entry.effect.hashCode() % 360)) / 360.0f, 0.45f, 0.7f, 1.0f);
    const auto dark = juce::Colour(0xFF182128), pale = juce::Colour(0xFFEDF3F6);
    const int knobs = knobCount(entry.file);
    const auto knobRow = [&](juce::Rectangle<float> strip) {
        const float step = strip.getWidth() / static_cast<float>(knobs), radius = std::min(5.0f, step * 0.4f);
        for (int i = 0; i < knobs; ++i) {
            const juce::Point<float> centre{strip.getX() + step * (static_cast<float>(i) + 0.5f), strip.getCentreY()};
            const float angle = 1.2f * std::sin(static_cast<float>(i) * 2.1f);
            g.setColour(dark);
            g.fillEllipse(juce::Rectangle<float>(2.0f * radius, 2.0f * radius).withCentre(centre));
            g.setColour(pale);
            g.drawLine({centre, centre + juce::Point<float>(std::sin(angle), -std::cos(angle)) * radius}, 1.0f);
        }
    };

    if (entry.scope == Scope::Amps) {
        constexpr const char* heads[] = {"Marshall", "Orange", "ENGL", "Mesa", "Hiwatt"};
        const bool head = std::any_of(std::begin(heads), std::end(heads),
                                      [&entry](const char* brand) { return entry.label.startsWith(brand); });
        auto unit = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight() * 1.6f), area.getHeight());
        const auto speaker = [&](juce::Rectangle<float> grille) {
            g.setColour(dark.brighter(0.15f));
            g.fillRoundedRectangle(grille, 3.0f);
            g.setColour(dark);
            g.fillEllipse(grille.withSizeKeepingCentre(grille.getHeight() * 0.7f, grille.getHeight() * 0.7f));
        };
        g.setColour(body);
        if (head) {
            auto top = unit.removeFromTop(unit.getHeight() * 0.35f);
            g.fillRoundedRectangle(top.reduced(6.0f, 0.0f), 3.0f);
            knobRow(top.reduced(10.0f, 4.0f));
            g.fillRoundedRectangle(unit.reduced(0.0f, 2.0f), 3.0f);
            speaker(unit.reduced(5.0f, 6.0f));
        } else {
            g.fillRoundedRectangle(unit, 4.0f);
            knobRow(unit.removeFromTop(unit.getHeight() * 0.28f).reduced(8.0f, 3.0f));
            speaker(unit.reduced(5.0f, 4.0f));
        }
    } else if (entry.scope == Scope::Studio) {
        const bool compressor = entry.effect.containsIgnoreCase("compress");
        const auto unit = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight() * 3.0f),
                                                     area.getHeight() * (compressor ? 0.95f : 0.55f));
        g.setColour(body);
        g.fillRoundedRectangle(unit, 2.0f);
        g.setColour(dark);
        for (const float x : {unit.getX() + 4.0f, unit.getRight() - 4.0f})
            g.fillEllipse(juce::Rectangle<float>(4.0f, 4.0f).withCentre({x, unit.getCentreY()}));
        auto face = unit.reduced(10.0f, 4.0f);
        if (compressor) {
            const auto vu = face.removeFromLeft(face.getHeight() * 1.4f).reduced(0.0f, 2.0f);
            g.setColour(pale);
            g.fillRoundedRectangle(vu, 3.0f);
            juce::Path arc;
            arc.addCentredArc(vu.getCentreX(), vu.getBottom() - 3.0f, vu.getWidth() * 0.4f, vu.getHeight() * 0.7f, 0.0f, -0.9f, 0.9f, true);
            g.setColour(dark);
            g.strokePath(arc, juce::PathStrokeType(1.0f));
            g.drawLine(vu.getCentreX(), vu.getBottom() - 3.0f, vu.getX() + vu.getWidth() * 0.75f, vu.getY() + 4.0f, 1.5f);
        }
        knobRow(face);
    } else {
        const auto pedal = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight() * 1.25f), area.getHeight());
        g.setColour(body);
        g.fillRoundedRectangle(pedal, 5.0f);
        auto face = pedal.reduced(5.0f);
        knobRow(face.removeFromTop(face.getHeight() * 0.4f));
        g.setColour(dark);
        g.fillEllipse(juce::Rectangle<float>(12.0f, 12.0f).withCentre({pedal.getCentreX(), pedal.getBottom() - 12.0f}));
    }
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
