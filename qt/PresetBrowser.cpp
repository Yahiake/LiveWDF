#include "PresetBrowser.h"

#include "DevicePicker.h"
#include "iconbutton.h"
#include "theme.h"

#include <QHeaderView>
#include <QVBoxLayout>

#include <algorithm>

namespace livewdf::app {

MemoryPresets::MemoryPresets() {
    const std::vector<std::string> owners{"klon-centaur", "boss-ns-2-noise-suppressor", "boss-ds-1a-distortion", "marshall-jcm800-2203", "cabinet-marshall-4x12", "tape-echo-dsp", "teletronix-la-2a", "urei-1176ln-rev-d"};
    const std::vector<std::string> clean{"mxr-dyna-comp-ca3080", "fender-twin-reverb-ab763", "boss-ce-2-chorus", "tape-echo-dsp"};
    const std::vector<std::string> drive{"ibanez-ts-808", "marshall-jtm45", "cabinet-marshall-4x12", "teletronix-la-2a"};
    const std::vector<std::string> heavy{"boss-ns-2-noise-suppressor", "ibanez-ts-808", "mesa-boogie-dual-rectifier", "cabinet-4x12-black"};
    presets_ = {{"Gated lead, tape", "My rigs", "Lead", true, owners}, {"Singing sustain", "My rigs", "Lead", false, drive}, {"Glass chorus", "My rigs", "Clean", false, clean},
                {"Edge of breakup", "Factory", "Drive", false, drive}, {"Tape slap lead", "Factory", "Lead", true, owners}, {"Dry and close", "Factory", "Clean", false, clean},
                {"Boosted stack", "Factory", "Drive", false, heavy}, {"Clean chime", "Recent", "Clean", true, clean}, {"Tight rhythm", "Recent", "Drive", false, heavy}};
}

PresetBrowser::PresetBrowser(PresetModel& presets, QWidget* parent) : QWidget(parent), presets_(presets) {
    setFixedWidth(216);
    search_ = new QLineEdit;
    search_->setPlaceholderText("Search rigs");
    search_->setClearButtonEnabled(true);
    tags_ = new QButtonGroup(this);
    auto* chips = new QHBoxLayout;
    chips->setSpacing(4);
    for (const char* tag : {"All", "Clean", "Drive", "Lead"}) {
        auto* chip = makeChoice(tag);
        chip->setMinimumWidth(1);
        tags_->addButton(chip);
        chips->addWidget(chip);
    }
    tags_->buttons().front()->setChecked(true);
    tree_ = new QTreeWidget;
    tree_->setFrameShape(QFrame::NoFrame);
    tree_->setHeaderHidden(true);
    tree_->setColumnCount(2);
    tree_->setIndentation(12);
    tree_->setFocusPolicy(Qt::NoFocus);
    tree_->header()->setStretchLastSection(false);
    tree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    tree_->header()->setSectionResizeMode(1, QHeaderView::Fixed);
    tree_->header()->resizeSection(1, 28);

    auto* rows = new QVBoxLayout(this);
    rows->setContentsMargins(8, 9, 8, 8);
    rows->addWidget(search_);
    rows->addLayout(chips);
    rows->addWidget(tree_);
    connect(search_, &QLineEdit::textChanged, this, &PresetBrowser::fill);
    connect(tags_, &QButtonGroup::buttonClicked, this, &PresetBrowser::fill);
    connect(tree_, &QTreeWidget::itemClicked, this, [this](const QTreeWidgetItem* row, int column) {
        if (!row->parent())
            return;
        const int preset = row->data(0, Qt::UserRole).toInt();
        if (column == 0)
            return setCurrent(preset), Q_EMIT chosen(preset);
        presets_.setFavourite(preset, !presets_.presets()[std::size_t(preset)].favourite);
        // Not while the tree is still telling of the click.
        QMetaObject::invokeMethod(this, &PresetBrowser::fill, Qt::QueuedConnection);
    });
    fill();
}

void PresetBrowser::fill() {
    tree_->clear();
    shown_.clear();
    const QString tag = tags_->checkedButton()->text(), words = search_->text();
    QTreeWidgetItem* section = nullptr;
    for (int i = 0; i < int(presets_.presets().size()); ++i) {
        const Preset& preset = presets_.presets()[std::size_t(i)];
        if ((tag != "All" && preset.tag != tag) || !preset.name.contains(words, Qt::CaseInsensitive))
            continue;
        if (!section || section->text(0) != preset.section) {
            section = new QTreeWidgetItem(tree_, {preset.section});
            QFont bold = font();
            bold.setWeight(QFont::DemiBold);
            section->setFont(0, bold);
            section->setExpanded(true);
        }
        auto* row = new QTreeWidgetItem(section, {preset.name});
        row->setSizeHint(0, {0, theme().metric("size.browserRow")});
        row->setData(0, Qt::UserRole, i);
        row->setIcon(1, tintedIcon("favorite", 14, theme().color(preset.favourite ? "color.accent.default" : "color.border.strong"), devicePixelRatioF()));
        row->setToolTip(1, "Favourite");
        row->setSelected(i == current_);
        shown_.push_back(i);
    }
}

void PresetBrowser::setCurrent(int preset) {
    current_ = preset;
    for (QTreeWidgetItemIterator row(tree_); *row; ++row)
        (*row)->setSelected((*row)->parent() && (*row)->data(0, Qt::UserRole).toInt() == preset);
}

void PresetBrowser::go(int step) {
    if (shown_.empty())
        return;
    const auto at = std::ranges::find(shown_, current_);
    const int count = int(shown_.size()), to = at == shown_.end() ? 0 : (int(at - shown_.begin()) + step + count) % count;
    setCurrent(shown_[std::size_t(to)]);
    Q_EMIT chosen(current_);
}

}  // namespace livewdf::app
