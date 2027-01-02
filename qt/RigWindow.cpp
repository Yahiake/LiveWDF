#include "RigWindow.h"

#include "iconbutton.h"
#include "style.h"
#include "theme.h"

#include <QActionGroup>
#include <QKeyEvent>
#include <QMenu>
#include <QPainter>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>

namespace livewdf::app {

/// Lite, Auto or Full for the whole rig; none of them lit while the units differ.
class ModeSwitch final : public QWidget {
public:
    std::function<void(Mode)> chosen;

    ModeSwitch() { setFixedSize(138, 26); }
    void show(int mode) { mode_ = mode, update(); }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter g(this);
        drawSegmented(g, rect(), {"Lite", "Auto", "Full"}, mode_);
    }
    void mousePressEvent(QMouseEvent* event) override { chosen(Mode(std::clamp(int(event->position().x()) * 3 / width(), 0, 2))); }

private:
    int mode_ = -1;
};

class LevelMeter final : public QWidget {
public:
    LevelMeter() { setFixedSize(136, 26); }
    void show(double db) { db_ = db, update(); }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter g(this);
        constexpr double lowest = -60;
        const QRect bar(0, 9, 90, 8);
        const auto x = [&](double db) { return int(bar.width() * std::clamp(1 - db / lowest, 0., 1.)); };
        g.fillRect(bar, theme().color("color.meter.background"));
        for (const auto& [from, to, colour] : {std::tuple(lowest, -12., "color.meter.green"), std::tuple(-12., -3., "color.meter.yellow"), std::tuple(-3., 0., "color.meter.red")})
            g.fillRect(QRect(QPoint(x(from), bar.top()), QPoint(x(std::clamp(db_, from, to)) - 1, bar.bottom())), theme().color(colour));
        QFont value = font();
        value.setFamilies(theme().families("font.family.value"));
        g.setFont(value);
        g.setPen(theme().color("color.text.secondary"));
        g.drawText(rect(), Qt::AlignVCenter | Qt::AlignRight, db_ <= lowest ? "-inf" : QString::number(db_, 'f', 1));
    }

private:
    double db_ = -100;
};

RigWindow::~RigWindow() = default;

RigWindow::RigWindow(RigModel& rig, PresetModel& presets, RigLibrary& library, std::function<QWidget*()> makeSettings, QWidget* parent)
    : QWidget(parent), rig_(rig), presets_(presets), library_(library), makeSettings_(std::move(makeSettings)) {
    setWindowTitle("LiveWDF Rig");
    setFocusPolicy(Qt::StrongFocus);
    browser_ = new PresetBrowser(presets);
    strip_ = new ChainStrip(rig);
    scene_ = new view::RigView;
    empty_ = new QLabel("The chain is empty. Add a device with +.");
    empty_->setAlignment(Qt::AlignCenter);
    picker_ = new DevicePicker(library, this);

    auto* right = new QVBoxLayout;
    right->setSpacing(0);
    right->addWidget(strip_);
    right->addWidget(scene_, 1);
    right->addWidget(empty_, 1);
    auto* below = new QHBoxLayout;
    below->setSpacing(0);
    below->addWidget(browser_);
    below->addLayout(right, 1);
    auto* rows = new QVBoxLayout(this);
    rows->setContentsMargins({});
    rows->setSpacing(0);
    rows->addWidget(makeBar());
    rows->addLayout(below, 1);

    connect(&rig_, &RigModel::chainChanged, this, &RigWindow::rebuild);
    connect(&rig_, &RigModel::unitChanged, this, [this](int at) { showUnit(at), showTotals(); });
    connect(browser_, &PresetBrowser::chosen, this, &RigWindow::loadPreset);
    connect(strip_, &ChainStrip::chosen, this, &RigWindow::select);
    connect(strip_, &ChainStrip::addRequested, this, &RigWindow::openPicker);
    connect(scene_, &view::RigView::selected, this, &RigWindow::select);
    connect(picker_, &DevicePicker::picked, this, [this](const std::string& look) { rig_.insert(addAt_, look); });
    auto* meters = new QTimer(this);
    connect(meters, &QTimer::timeout, this, [this] { in_->show(rig_.levels().in), out_->show(rig_.levels().out); });
    meters->start(50);
    rebuild();
}

void RigWindow::resizeEvent(QResizeEvent*) {
    constexpr int roomy = 1500;  // below which the units need the presets' column
    picker_->hide();
    if (!browserChosen_)
        browser_->setVisible(width() >= roomy);
}

QWidget* RigWindow::makeBar() {
    auto* bar = new QWidget;
    bar->setFixedHeight(44);
    auto* row = new QHBoxLayout(bar);
    row->setContentsMargins(8, 0, 8, 0);
    row->setSpacing(8);
    const auto button = [&](const char* icon, const QString& hint, auto act) {
        auto* made = new IconButton(icon);
        made->setHint(hint);
        connect(made, &IconButton::clicked, this, act);
        row->addWidget(made);
        return made;
    };
    const auto text = [&](const QString& words, int width = 0, Qt::Alignment align = Qt::AlignVCenter) {
        auto* label = new QLabel(words);
        label->setAlignment(align | Qt::AlignVCenter);
        if (width > 0)
            label->setFixedWidth(width);
        row->addWidget(label);
        return label;
    };
    button("menu", "Show or hide the presets", [this] { browserChosen_ = true, browser_->setVisible(browser_->isHidden()); });
    button("previous", "Previous preset", [this] { browser_->go(-1); });
    preset_ = text("", 180, Qt::AlignHCenter);
    button("next", "Next preset", [this] { browser_->go(1); });
    row->addSpacing(16);
    text("Rig");
    row->addWidget(modes_ = new ModeSwitch);
    modes_->chosen = [this](Mode mode) { rig_.setAllModes(mode); };
    row->addSpacing(16);
    auto* tuner = new QPushButton("Tuner");
    tuner->setEnabled(false);
    tuner->setToolTip("Not there yet");
    row->addWidget(tuner);
    row->addSpacing(16);
    text("In");
    row->addWidget(in_ = new LevelMeter);
    row->addSpacing(8);
    text("Out");
    row->addWidget(out_ = new LevelMeter);
    row->addSpacing(16);
    reading_ = text("");
    row->addStretch(1);
    text("CPU");
    cpu_ = text("", 44, Qt::AlignRight);
    auto* menu = new QMenu(this);
    menu->addAction("Audio settings", this, [this] {
        if (!settings_)
            settings_.reset(makeSettings_());
        settings_->show();
        settings_->raise();
    });
    QMenu* board = menu->addMenu("Pedal board");
    auto* ways = new QActionGroup(board);
    for (const auto& [name, end] : {std::pair("Left to right", view::PedalEnd::Left), std::pair("Right to left", view::PedalEnd::Right)}) {
        QAction* way = board->addAction(name, this, [this, end] { scene_->setFirstPedalAt(end); });
        way->setCheckable(true), way->setChecked(end == view::PedalEnd::Left);
        ways->addAction(way);
    }
    IconButton* settings = button("properties", "Settings", [] {});
    connect(settings, &IconButton::clicked, menu, [=] { menu->popup(settings->mapToGlobal(QPoint(settings->width() - menu->sizeHint().width(), settings->height()))); });
    return bar;
}

void RigWindow::loadPreset(int preset) {
    const Preset& chosen = presets_.presets().at(std::size_t(preset));
    browser_->setCurrent(preset);
    preset_->setText(chosen.name);
    rig_.replace(chosen.looks);
}

int RigWindow::selected() const {
    const auto at = std::ranges::find(rig_.units(), selectedId_, &Unit::id);
    return at == rig_.units().end() ? -1 : int(at - rig_.units().begin());
}

void RigWindow::select(int at) {
    selectedId_ = at < 0 ? 0 : rig_.units().at(std::size_t(at)).id;
    strip_->select(at);
    scene_->select(at);
    setFocus();
}

void RigWindow::rebuild() {
    const auto& units = rig_.units();
    std::vector<view::RigDevice> chain;
    for (const Unit& unit : units)
        chain.push_back(library_.device(unit.look));
    scene_->setChain(std::move(chain));
    for (int i = 0; i < int(units.size()); ++i) {
        view::DeviceWidget& device = scene_->device(i);
        const auto name = [&device](int control) { return device.controls()[std::size_t(control)].name; };
        connect(&device, &view::DeviceWidget::started, this, [this, i, name](int c) { if (c >= 0) rig_.beginEdit(i, name(c)); });
        connect(&device, &view::DeviceWidget::edited, this, [this, i, name](int c, double to) { rig_.edit(i, name(c), to); });
        connect(&device, &view::DeviceWidget::finished, this, [this, i, name](int c) { if (c >= 0) rig_.endEdit(i, name(c)); });
        connect(&device, &view::DeviceWidget::hovered, this, [this, name](int c, const QString& value) { reading_->setText(c < 0 || name(c).starts_with('@') ? "" : QString::fromStdString(name(c)) + "  " + value); });
        device.change([](view::State& state) { state.meters["gain-reduction"] = 0; });
        showUnit(i);
    }
    scene_->setVisible(!units.empty()), empty_->setVisible(units.empty());

    // A unit that was not there before is the one to work on; else the selection stays, or falls to what took its place.
    std::vector<int> ids;
    for (const Unit& unit : units)
        ids.push_back(unit.id);
    const auto isNew = [&](int id) { return std::ranges::find(ids_, id) == ids_.end(); };
    const auto fresh = std::ranges::find_if(ids, isNew);
    const int before = int(std::ranges::find(ids_, selectedId_) - ids_.begin());
    const int at = fresh != ids.end() ? int(fresh - ids.begin()) : selected() >= 0 ? selected() : std::min(before, int(ids.size()) - 1);
    ids_ = std::move(ids);
    select(at);
    showTotals();
}

void RigWindow::showUnit(int at) {
    const Unit& unit = rig_.units()[std::size_t(at)];
    view::DeviceWidget& device = scene_->device(at);
    for (int c = 0; c < int(device.controls().size()); ++c) {
        const std::string& name = device.controls()[std::size_t(c)].name;
        if (const auto moved = unit.positions.find(name); name == "@bypass")
            device.setValue(c, unit.bypassed ? 0 : 1);
        else if (moved != unit.positions.end())
            device.setValue(c, moved->second);
    }
}

void RigWindow::showTotals() {
    double cost = 0;
    int mode = rig_.units().empty() ? -1 : int(rig_.units()[0].mode);
    for (const Unit& unit : rig_.units())
        cost += unit.bypassed ? 0 : unit.cost, mode = mode == int(unit.mode) ? mode : -1;
    cpu_->setText(QString("%1%").arg(cost * 100, 0, 'f', 0));
    modes_->show(mode);
}

void RigWindow::openPicker(int at) {
    addAt_ = at;
    picker_->open(strip_->mapTo(this, QPoint(strip_->partRect(ChainStrip::Part::Add, at).center().x(), strip_->height())));
}

void RigWindow::keyPressEvent(QKeyEvent* event) {
    const int at = selected(), last = int(rig_.units().size()) - 1;
    if (event->matches(QKeySequence::Undo))
        rig_.undo();
    else if (event->key() == Qt::Key_Delete && at >= 0)
        rig_.remove(at);
    else if (event->key() == Qt::Key_Left && at > 0)
        select(at - 1);
    else if (event->key() == Qt::Key_Right && at < last)
        select(at + 1);
    else
        QWidget::keyPressEvent(event);
}

}  // namespace livewdf::app
