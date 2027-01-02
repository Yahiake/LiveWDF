#include "PresetBrowser.h"
#include "RigWindow.h"
#include "iconbutton.h"
#include "theme.h"
#include "theme/skin.h"

#include <QApplication>
#include <QPushButton>
#include <QtTest>

using namespace livewdf::app;
using Part = ChainStrip::Part;

namespace {

struct Rig final : MemoryRig {
    using MemoryRig::MemoryRig;
    QStringList said;
    void beginEdit(int at, const std::string& control) override { said << "begin " + QString::fromStdString(control), MemoryRig::beginEdit(at, control); }
    void edit(int at, const std::string& control, double to) override { said << "edit", MemoryRig::edit(at, control, to); }
    void endEdit(int at, const std::string& control) override { said << "end", MemoryRig::endEdit(at, control); }
};

}  // namespace

class RigWindowTest : public QObject {
    Q_OBJECT

    RigLibrary library{LIVEWDF_ROOT, {}};
    Rig rig{{[this](const std::string& look) { return library.name(look); }, [this](const std::string& look, Mode mode) { return library.cost(look, mode); }}};
    MemoryPresets presets;
    std::unique_ptr<RigWindow> window;

    std::vector<std::string> looks() const {
        std::vector<std::string> ids;
        for (const Unit& unit : rig.units())
            ids.push_back(unit.look);
        return ids;
    }
    QPoint at(Part part, int unit) const { return window->strip().partRect(part, unit).center(); }

private Q_SLOTS:
    void init() {
        window = std::make_unique<RigWindow>(rig, presets, library, [] { return new QWidget; });
        window->resize(window->sizeHint());
        window->show();
        window->loadPreset(0);
        rig.said.clear();
    }

    void plusAddsWhereItStands() {
        QTest::mouseClick(window->strip().viewport(), Qt::LeftButton, {}, at(Part::Add, 2));
        QVERIFY(window->picker().isVisible());
        QTest::keyClick(&window->picker().devices(), Qt::Key_Right);
        QCOMPARE(window->picker().types().checkedId(), 1);
        QListWidget& devices = window->picker().devices();
        const auto found = devices.findItems("Ibanez TS_808", Qt::MatchExactly);
        QCOMPARE(found.size(), 1);
        devices.scrollToItem(found[0]);
        QTest::mouseClick(devices.viewport(), Qt::LeftButton, {}, devices.visualItemRect(found[0]).center());
        QVERIFY(!window->picker().isVisible());
        QCOMPARE(looks()[2], "ibanez-ts-808");
        QCOMPARE(rig.units().size(), 9u);
        QCOMPARE(window->scene().current(), 2);
        window->openPicker(0);
        QTest::keyClick(&devices, Qt::Key_Return);
        QCOMPARE(rig.units().size(), 10u);
    }

    void everyUnitCanBeBroughtIntoView() {
        QVERIFY(window->strip().viewport()->rect().contains(window->strip().partRect(Part::Add, 8)));
        for (int i = 0; i < 8; ++i) {
            window->select(i);
            constexpr int margin = int(livewdf::view::margin);
            QVERIFY(window->scene().rect().contains(window->scene().device(i).geometry().adjusted(margin, margin, -margin, -margin)));
        }
    }

    void aSmallLaptopNeedsNoSidewaysScroll() {
        const auto& browser = *window->findChild<PresetBrowser*>();
        QVERIFY(browser.isVisible());
        window->resize(1366, 768);
        QVERIFY(browser.isHidden());
        QTRY_COMPARE(window->scene().width(), 1366);
        QCOMPARE(window->scene().scene().back.furthest() + window->scene().scene().board.furthest(), 0.);
        const QRect strip = window->strip().viewport()->rect();
        for (int i = 0; i < 8; ++i) {
            constexpr int margin = int(livewdf::view::margin);
            QVERIFY(strip.contains(window->strip().partRect(Part::Chip, i)));
            window->select(i);
            QVERIFY(window->scene().rect().contains(window->scene().device(i).geometry().adjusted(margin, margin, -margin, -margin)));
            QVERIFY(window->scene().device(i).layout().crowded.empty());
            for (const Part part : {Part::Bypass, Part::Remove, Part::Mode})
                QVERIFY(window->strip().partRect(part, i).width() >= 24 && window->strip().partRect(part, i).height() >= 24);
        }
        QTest::mouseClick(window->findChild<IconButton*>(), Qt::LeftButton);
        window->resize(1300, 768);
        QVERIFY(browser.isVisible());
    }

    void theBoardTurnsRoundFromTheMenu() {
        const auto choose = [&](const QString& way) {
            for (QAction* action : window->findChildren<QAction*>())
                if (action->text() == way)
                    action->trigger();
        };
        const auto firstIsLeft = [&] { return window->scene().device(0).x() < window->scene().device(1).x(); };
        QVERIFY(firstIsLeft());
        choose("Right to left");
        QVERIFY(!firstIsLeft() && at(Part::Chip, 0).x() < at(Part::Chip, 1).x());
        choose("Left to right");
        QVERIFY(firstIsLeft());
    }

    void chipsReorderByDrag() {
        const auto before = looks();
        QWidget* strip = window->strip().viewport();
        QTest::mousePress(strip, Qt::LeftButton, {}, at(Part::Chip, 0) - QPoint(0, 24));
        QTest::mouseMove(strip, at(Part::Add, 2));
        QTest::mouseMove(strip, at(Part::Add, 3) - QPoint(4, 0));
        QCOMPARE(looks(), before);
        QTest::mouseRelease(strip, Qt::LeftButton, {}, at(Part::Add, 3) - QPoint(4, 0));
        QCOMPARE(looks()[2], before[0]);
        QCOMPARE(looks()[0], before[1]);
        QCOMPARE(window->selected(), 2);
        rig.undo();
        QCOMPARE(looks(), before);
    }

    void removedUnitsComeBack() {
        const auto before = looks();
        window->select(3);
        QTest::keyClick(window.get(), Qt::Key_Delete);
        QCOMPARE(looks().size(), before.size() - 1);
        QCOMPARE(window->selected(), 3);
        QTest::keyClick(window.get(), Qt::Key_Z, Qt::ControlModifier);
        QCOMPARE(looks(), before);
        QCOMPARE(window->selected(), 3);
        for (std::size_t left = before.size(); left > 0; --left)
            QTest::mouseClick(window->strip().viewport(), Qt::LeftButton, {}, at(Part::Remove, 0));
        QVERIFY(rig.units().empty() && window->scene().isHidden());
    }

    void selectionGoesBothWays() {
        QTest::mouseClick(window->strip().viewport(), Qt::LeftButton, {}, at(Part::Chip, 1) - QPoint(0, 24));
        QCOMPARE(window->scene().current(), 1);
        QTest::mouseClick(&window->scene().device(2), Qt::LeftButton, {}, window->scene().device(2).rect().center());
        QTRY_COMPARE(window->selected(), 2);
        QTest::keyClick(window.get(), Qt::Key_Left);
        QCOMPARE(window->scene().current(), 1);
    }

    void knobDragIsOneEdit() {
        auto& device = window->scene().device(0);
        const auto& look = library.device("klon-centaur").look;
        const auto knob = device.layout().toView.map(look.items[0].at);
        const QPoint from(qRound(knob.x), qRound(knob.y));
        QTest::mousePress(&device, Qt::LeftButton, {}, from);
        QTest::mouseMove(&device, from - QPoint(0, 20));
        QTest::mouseMove(&device, from - QPoint(0, 50));
        QTest::mouseRelease(&device, Qt::LeftButton, {}, from - QPoint(0, 50));
        QCOMPARE(rig.said, QStringList({"begin GAIN", "edit", "edit", "end"}));
        const double moved = rig.units()[0].positions.at("GAIN");
        QVERIFY(moved > 0.5);
        rig.move(0, 1);
        const auto& controls = window->scene().device(1).controls();
        const auto gain = std::ranges::find(controls, "GAIN", &livewdf::view::ControlInfo::name) - controls.begin();
        QCOMPARE(window->scene().device(1).state().position[std::size_t(gain)], moved);
    }
};

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    Skin::choose("flat");
    theme().apply(app);
    RigWindowTest test;
    return QTest::qExec(&test, argc, argv);
}

#include "test_rig_window.moc"
