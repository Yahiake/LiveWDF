#include "qt/RigView.h"

#include <QApplication>
#include <QSignalSpy>
#include <QtTest>

using namespace livewdf::view;

class RigTest : public QObject {
    Q_OBJECT

    static RigDevice unit(const char* id, const char* form, Size size) {
        RigDevice device;
        device.look.id = id, device.look.form = form, device.look.size = size;
        Item knob;
        knob.kind = Kind::Knob, knob.at = {size.w / 2, size.h * 0.3}, knob.d = 18, knob.controls = {"gain"};
        device.look.items = {knob};
        device.controls = {{.name = "gain", .rest = 0.25}};
        device.kind = rigKindOf(device.look);
        device.jacks = jacksOf(device.look, device.kind);
        return device;
    }
    /// Pedals on both sides of the amplifier, and more behind than fits.
    static std::vector<RigDevice> chain() {
        return {unit("drive", "boss", {73, 129}),     unit("head", "head", {740, 300}),        unit("cabinet", "combo", {760, 760}), unit("wide", "medium", {120, 105}), unit("echo", "medium", {280, 170}),
                unit("leveller", "rack", {483, 133}), unit("limiter", "rack", {483, 89}), unit("preamp", "rack", {483, 133}),   unit("gate", "small", {60, 112}),  unit("combo", "combo", {622, 445})};
    }

    /// Three pedals, a head on its cabinet and a rack, with names as long as the real ones, so that they can be read at much the same sizes.
    static std::vector<RigDevice> stage() {
        std::vector<RigDevice> units{unit("drive", "medium", {144, 131}), unit("gate", "boss", {73, 129}), unit("grit", "boss", {73, 129}), unit("head", "head", {740, 300}),
                                     unit("cabinet", "combo", {760, 760}), unit("echo", "medium", {280, 170}), unit("leveller", "rack", {483, 133}), unit("limiter", "rack", {483, 89})};
        for (RigDevice& device : units)
            if (const int knobs = device.kind == RigKind::Head ? 13 : device.kind == RigKind::Rack ? 12 : device.kind == RigKind::Other ? 5 : 0; knobs > 0) {
                const Item knob = device.look.items[0];
                device.look.items.clear();
                for (int i = 0; i < knobs; ++i) {
                    device.look.items.push_back(knob);
                    device.look.items.back().at.x = device.look.size.w * (i + 0.7) / (knobs + 0.4), device.look.items.back().label = "Gains";
                }
            }
        return units;
    }
    static void clearOfFaces(const RigScene& scene) {
        for (const auto& cable : scene.cables)
            for (std::size_t i = 1; i < cable.run.size(); ++i)
                for (int k = 0; k <= 8; ++k) {
                    const Point at = cable.run[i - 1] + (cable.run[i] - cable.run[i - 1]) * (k / 8.);
                    for (const auto& unit : scene.units)
                        QVERIFY(!unit.face.grown(-1, -1).contains(at));
                }
    }

private Q_SLOTS:
    void allOfItShowsWhereItCanBeRead() {
        RigView view;
        view.resize(1674, 868);
        view.setChain(stage());
        const RigScene& scene = view.scene();
        QCOMPARE(scene.height, 868.);
        for (std::size_t i = 0; i < scene.units.size(); ++i) {
            const double width = scene.units[i].face.w + 2 * margin, least = view.device(int(i)).minimumSizeHint().width();
            QVERIFY(QRect(0, 0, 1674, 868).contains(view.device(int(i)).geometry().adjusted(8, 8, -8, -8)));
            QVERIFY(width + 1 >= least);
        }
        QCOMPARE(scene.back.furthest() + scene.board.furthest(), 0.);
    }

    void aHeadStandsOnItsCabinet() {
        RigUnit head{RigKind::Head, {740, 180}, {555, 135}, {}}, cab{RigKind::Cab, {760, 760}, {144, 144}, {{true, 0.25}, {true, 0.6}}};
        const auto onIt = [&](double high) {
            const RigScene scene = placeRig({head, cab}, {760, high});
            return std::abs(scene.units[1].face.y - scene.units[0].face.bottom()) < 0.01 && scene.height <= high;
        };
        // 135 pixels of head, 342 of a cabinet at 60 % of its size, and the room round them at its snuggest.
        QVERIFY(onIt(135 + 342 + 48) && onIt(1000));
        QVERIFY(!onIt(135 + 342 + 44));
    }

    void aSmallViewIsTighterBeforeItScrolls() {
        const RigUnit rack{RigKind::Rack, {483, 133}, {480, 132}, {}, 0.5};
        const auto placed = [&](double high) { return placeRig({rack, rack, rack}, {700, high}); };
        const RigScene tight = placed(34 + 3 * 132 * tightest + 2 * 6 + 2 * 6 + 1);
        QCOMPARE(tight.back.extent, tight.units[0].face.w + 2 * 76);
        QVERIFY(tight.units[0].face.w >= 480 * tightest - 0.01 && tight.height < 400);
        // Lower still they go up beyond the view, at the size that is read with ease.
        const RigScene high = placed(300);
        QCOMPARE(high.units[2].face.w, 480.);
        QVERIFY(high.height > 400 && high.back.furthest() == 0);
    }

    void noCableLoopsRoundAPedal() {
        auto units = stage();
        for (RigDevice& unit : units)
            if (unit.kind == RigKind::Pedal)
                unit.jacks = {{true, 0.3}, {false, 0.3}};  // as on real ones
        RigView view;
        view.resize(1674, 868);
        view.setChain(units);
        for (const PedalEnd first : {PedalEnd::Left, PedalEnd::Right}) {
            view.setFirstPedalAt(first);
            const RigScene& scene = view.scene();
            clearOfFaces(scene);
            for (std::size_t i : {1, 2}) {
                const bool leftwards = first == PedalEnd::Right;
                const Rect &left = scene.units[leftwards ? i : i - 1].face, &right = scene.units[leftwards ? i - 1 : i].face;
                QVERIFY(left.right() < right.x);
                for (const Point at : scene.cables[i].run)
                    QVERIFY(at.x >= left.right() - 0.01 && at.x <= right.x + 0.01);
            }
        }
    }

    void lanesKeepTheOrderOfTheChain() {
        RigView view;
        view.resize(1600, 1000);
        view.setChain(chain());
        const auto& units = view.scene().units;
        const std::vector<bool> board{true, false, false, true, false, false, false, false, true, false};
        for (std::size_t i = 0; i < units.size(); ++i)
            QCOMPARE(units[i].onBoard, board[i]);
        QVERIFY(units[0].face.right() < units[3].face.x && units[3].face.right() < units[8].face.x);
        QCOMPARE(units[2].face.y, units[1].face.bottom());  // the head on its cabinet
        QVERIFY(units[2].face.right() < units[4].face.x && units[4].face.bottom() < units[5].face.y);
        QVERIFY(units[7].face.right() < units[9].face.x);
        for (std::size_t i = 0; i < units.size(); ++i)
            QVERIFY(units[i].face.w + 2 * margin + 1 >= view.device(int(i)).minimumSizeHint().width());
    }

    void aLowWindowScrollsInsteadOfCutting() {
        RigView view;
        view.resize(900, 300);
        view.setChain(chain());
        const RigScene& scene = view.scene();
        QVERIFY(scene.height > 300);
        for (std::size_t i = 0; i < scene.units.size(); ++i) {
            const Rect &face = scene.units[i].face, &lane = scene.units[i].onBoard ? scene.board.area : scene.back.area;
            QVERIFY(face.w + 2 * margin + 1 >= view.device(int(i)).minimumSizeHint().width());
            QVERIFY(face.y >= lane.y && face.bottom() <= lane.bottom());
        }
        view.select(8);
        QVERIFY(view.device(8).geometry().bottom() <= 300 + margin);
    }

    void cablesPassOverNothing() {
        RigView view;
        view.setChain(chain());
        for (const QSize size : {QSize(1600, 1000), QSize(1100, 800)}) {
            view.resize(size);
            view.show();
            for (const int chosen : {0, 9, 4}) {
                view.select(chosen);
                const RigScene& scene = view.scene();
                QCOMPARE(scene.cables.size(), scene.units.size());
                clearOfFaces(scene);
            }
        }
    }

    void devicesStillWork() {
        RigView view;
        view.resize(1600, 1000);
        view.setChain(chain());
        view.show();
        QSignalSpy edited(&view.device(3), &DeviceWidget::edited), chosen(&view, &RigView::selected);
        QWindow* window = view.windowHandle();
        const Point knob = view.device(3).layout().toView.map(Point{60, 105 * 0.3});
        const QPoint at = view.device(3).mapTo(&view, QPoint(qRound(knob.x), qRound(knob.y)));
        QTest::mousePress(window, Qt::LeftButton, {}, at);
        QTest::mouseMove(window, at - QPoint(0, 100));
        QTest::mouseRelease(window, Qt::LeftButton, {}, at - QPoint(0, 100));
        QCOMPARE(edited.last().at(1).toDouble(), 0.75);
        QTRY_COMPARE(chosen.size(), 1);
        QCOMPARE(view.current(), 3);
    }

    void wheelScrollsItsLaneOnly() {
        RigView view;
        view.resize(500, 900);
        view.setChain(chain());
        view.show();
        QTest::wheelEvent(view.windowHandle(), {4, 120}, {-120, 0});
        QCOMPARE(view.scene().back.scroll, 120.);
        QCOMPARE(view.scene().board.scroll, 0.);
        const int before = view.device(0).y();
        for (int i = 0; i < 20; ++i)
            QTest::wheelEvent(view.windowHandle(), {4, 120}, {0, -120});
        QCOMPARE(view.device(0).y(), before - int(std::ceil(view.scene().height)) + 900);
        QTest::wheelEvent(view.windowHandle(), {4, 880}, {-120, 0});
        QCOMPARE(view.scene().back.scroll, 120.);
        QCOMPARE(view.scene().board.scroll, 120.);
    }
};

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    RigTest test;
    return QTest::qExec(&test, argc, argv);
}

#include "test_rig.moc"
