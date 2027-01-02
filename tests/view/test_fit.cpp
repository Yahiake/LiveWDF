#include "core/FitRecord.h"
#include "qt/DeviceWidget.h"
#include "qt/FileDevice.h"
#include "qt/Fronts.h"
#include "qt/QtPainter.h"

#include <QApplication>
#include <QPainter>
#include <QtTest>

#include <fstream>
#include <iterator>

using namespace livewdf::view;

/// Where the controls and their lettering lie: by a look, and by the record of a photograph.
class FitTest : public QObject {
    Q_OBJECT

    static Item part(Kind kind, Point at, double d, const char* control) {
        Item item;
        item.kind = kind, item.at = at, item.d = d, item.controls = {control}, item.pointed = true;
        item.type = kind == Kind::Slider ? "slider" : "knob";
        return item;
    }
    static std::vector<ControlInfo> controlsOf(const Look& look) {
        std::vector<ControlInfo> controls;
        for (const Item& item : look.items)
            for (const std::string& name : item.controls)
                controls.push_back({.name = name});
        return controls;
    }
    static Layout readableLayout(const Look& look, const std::vector<ControlInfo>& controls) {
        const Crop crop = look.amp() ? Crop::Panel : Crop::Whole;
        Layout layout = place(look, controls, readableSize(look, controls, measureText, crop), measureText, crop);
        pose(layout, look, {.position = std::vector(controls.size(), 0.)});
        return layout;
    }

    /// What is wrong with the lettering, in words.
    static QStringList faults(const Look& look, const Layout& layout) {
        QStringList wrong;
        for (const std::string& name : layout.crowded)
            wrong << "no room for " + QString::fromStdString(name);
        for (const Placed& text : layout.items) {
            if (text.kind != Kind::Legend || text.text.empty() || text.onPart)
                continue;
            const Rect box = text.box.grown(-0.5 * layout.px, -0.5 * layout.px);
            const QString name = QString::fromStdString(text.text);
            for (const Placed& other : layout.items) {
                const bool bare = other.kind == Kind::Grille || other.kind == Kind::Cone || other.kind == Kind::Lines || other.kind == Kind::Wedge || other.kind == Kind::Cable;
                if (&other == &text || bare || (other.kind == Kind::Legend && other.text.empty()) || !box.intersects(other.box))
                    continue;
                if (other.kind == Kind::Plate) {
                    const auto of = std::ranges::find_if(layout.items, [&](const Placed& part) { return part.kind != Kind::Legend && text.control >= 0 && part.control == text.control; });
                    if (text.role == FontRole::Name && of != layout.items.end() && of->box.intersects(other.box) && !other.box.contains(of->box))
                        continue;  // its control stands across the edge
                    if (look.items[std::size_t(other.item)].fill && !other.box.contains(box) && !box.contains(other.box.centre()))
                        wrong << name + " over the edge of a panel";
                    continue;
                }
                const Point centre = other.box.centre(), near{std::clamp(centre.x, box.x, box.right()), std::clamp(centre.y, box.y, box.bottom())};
                const bool round = other.kind == Kind::Knob || other.kind == Kind::Stomp || other.kind == Kind::Jack || other.kind == Kind::Lamp;
                if (!round || distance(centre, near) < other.box.w / (other.kind == Kind::Lamp ? 4 : 2))
                    wrong << name + " on " + QString::fromStdString(other.kind == Kind::Legend ? other.text : look.items[std::size_t(other.item)].type);
            }
        }
        return wrong;
    }

    static constexpr const char* record = R"({"source": "photo", "photo_fit": 1, "verdict": "ok", "aspect": 2, "missing": [], "min_centre_px": 48, "min_legend_px": 9, "measured_width": 400, "size": [800, 400],
        "controls": [
            {"item": 0, "kind": "knob", "at": [0.25, 0.5], "size": [0.1, 0.2], "skirt_r_w": 0.05, "numbers_r_w": 0.08, "pointer_deg": 90, "legend": {"at": [0.25, 0.63], "side": "below"},
             "layers": {"cap": {"file": "parts/unit/cap.png", "rect": [0.2, 0.4, 0.1, 0.2]}}},
            {"item": 1, "kind": "slider", "at": [0.75, 0.5], "size": [0.05, 0.7], "travel": [[0.75, 0.8], [0.75, 0.2]], "legend": {"at": [0.7, 0.5], "side": "left"},
             "layers": {"cap": {"file": "parts/unit/slide.png", "rect": [0.725, 0.45, 0.05, 0.1]}}}],
        "legends": [], "jacks": {"in": [{"at": [0, 0.3], "side": "left"}], "out": [{"at": [0.9, 0], "side": "back"}]}})";

    static Look unit() {
        Look look;
        look.id = "unit", look.form = "rack", look.size = {400, 100};
        look.items = {part(Kind::Knob, {50, 30}, 20, "gain"), part(Kind::Slider, {100, 50}, 0, "level"), part(Kind::Toggle, {200, 50}, 8, "power")};
        look.items[1].length = 60, look.items[1].width = 10, look.items[1].height = 6;
        return look;
    }

    static void pictures(const QTemporaryDir& root) {
        for (const char* name : {"plates/unit.png", "parts/unit/cap.png", "parts/unit/slide.png"}) {
            QDir(root.path()).mkpath(QFileInfo(name).path());
            QImage(4, 2, QImage::Format_ARGB32).save(root.filePath(name));
        }
    }

private Q_SLOTS:
    void legendsKeepOffEverything() {
        // The looks whose own lettering collides, for whoever draws them.
        const QSet<QString> known{"ampeg-vh140c", "korg-ms-20", "minimoog-model-d", "roland-tb-303", "sequential-prophet-5"};
        std::ifstream file(LIVEWDF_LOOKS, std::ios::binary);
        for (const auto& [id, look] : loadLooks({std::istreambuf_iterator<char>(file), {}})) {
            const auto controls = qEnvironmentVariableIsSet("LIVEWDF_SHEETS") ? loadDevice(LIVEWDF_LOOKS, id)->controls : controlsOf(look);
            const Layout layout = readableLayout(look, controls);
            const QStringList wrong = faults(look, layout);
            if (qEnvironmentVariableIsSet("LIVEWDF_SHEETS"))
                std::printf("%s %.0f%s\n", id.c_str(), layout.extent.w / layout.px + 16, qPrintable(wrong.isEmpty() ? "" : " | " + wrong.join("; ")));
            else
                QVERIFY2(wrong.isEmpty() || known.contains(QString::fromStdString(id)), qPrintable(QString::fromStdString(id) + ": " + wrong.join(", ")));
        }
    }

    /// Six knobs closer together than their names are long, between a grille above and jacks beside.
    void aDensePanelGrowsInsteadOfSpilling() {
        Look look;
        look.id = "head", look.form = "head", look.size = {740, 300};
        Item panel;
        panel.kind = Kind::Plate, panel.box = {33, 214, 673, 68}, panel.fill = argb(0xFFCFAB4C);
        look.items = {panel};
        const char* names[] = {"presence", "bass", "middle", "treble", "master", "preamp"};
        for (int i = 0; i < 6; ++i)
            look.items.push_back(part(Kind::Knob, {281. + 48 * i, 249}, 20, names[i]));
        look.items.push_back(part(Kind::Jack, {570, 249}, 12, "low"));
        const auto controls = controlsOf(look);
        const Layout layout = readableLayout(look, controls);
        QCOMPARE(faults(look, layout), QStringList());
        QCOMPARE(std::ranges::count_if(layout.items, [](const Placed& placed) { return placed.kind == Kind::Legend && placed.role == FontRole::Name; }), 7);
    }

    void figuresStandClearOfNames() {
        Look look;
        look.id = "pedal", look.form = "boss", look.size = {73, 129};
        look.items = {part(Kind::Knob, {21, 20}, 18, "tone"), part(Kind::Knob, {55, 20}, 19, "dist"), part(Kind::Knob, {37, 32}, 16, "level")};
        const auto controls = controlsOf(look);
        for (const double width : {160., 240., 420.}) {
            const Layout layout = place(look, controls, {width, 1.8 * width}, measureText, Crop::Whole);
            for (const Placed& name : layout.items)
                for (const Placed& figure : layout.items)
                    if (name.role == FontRole::Name && name.kind == Kind::Legend && figure.role == FontRole::Number)
                        QVERIFY(!name.box.grown(2.9 * layout.px, 0).intersects(figure.box));
        }
    }

    void aRecordMovesTheControls() {
        const QTemporaryDir root;
        pictures(root);
        const auto fit = readFit(record, root.path().toStdString());
        const Look look = fit->apply(unit());
        const auto controls = controlsOf(look);
        QCOMPARE(look.size.h, 200.);
        QCOMPARE(look.items[1].photo->layers.at("cap").picture, root.path().toStdString() + "/parts/unit/slide.png");
        QVERIFY(fit->jacks->out.right && !fit->jacks->in.right);

        const Size view = readableSize(look, controls, measureText, Crop::Whole);
        QVERIFY(view.w >= 200);  // the knobs 24 pixels apart
        Layout layout = place(look, controls, {816, 416}, measureText, Crop::Whole);
        const auto controlAt = [&](double x, double y) {
            const int hit = hitAt(layout, {8 + 800 * x, 8 + 400 * y});
            return hit < 0 ? -1 : layout.hits[std::size_t(hit)].control;
        };
        QCOMPARE(controlAt(0.25, 0.5), 0);
        QCOMPARE(controlAt(0.125, 0.3), -1);  // where the look has it
        QCOMPARE(controlAt(0.75, 0.25), 1);
        QCOMPARE(controlAt(0.5, 0.5), 2);  // has no entry
        QCOMPARE(sliderCap(look.items[1], 1).centre().y, 40.);
        const Layout small = place(look, controls, {216, 116}, measureText, Crop::Whole);
        const auto gain = std::ranges::find(small.items, "GAIN", &Placed::text);
        QVERIFY(gain != small.items.end() && gain->box.y >= 120);  // larger than it was measured, and still off its knob
        const auto name = std::ranges::find(layout.items, "LEVEL", &Placed::text);
        QVERIFY(name != layout.items.end() && std::abs(name->box.right() - 280) < 0.01);
    }

    void theLayersLieWhereTheRecordSays() {
        const QTemporaryDir root;
        pictures(root);
        const auto paint = [&](const char* name, Size size, QColor colour, QRect mark) {
            QImage picture(int(size.w), int(size.h), QImage::Format_ARGB32);
            picture.fill(colour);
            QPainter(&picture).fillRect(mark, Qt::white);
            picture.save(root.filePath(name));
        };
        paint("plates/unit.png", {80, 40}, Qt::black, {});
        paint("parts/unit/still.png", {20, 20}, Qt::red, {});
        paint("parts/unit/cap.png", {10, 10}, Qt::green, {0, 0, 10, 3});
        paint("parts/unit/up.png", {40, 10}, Qt::blue, {});
        paint("parts/unit/down.png", {40, 10}, Qt::yellow, {});
        const auto fit = readFit(R"({"source": "photo", "verdict": "ok", "aspect": 2, "size": [80, 40], "controls": [
            {"item": 0, "kind": "knob", "at": [0.25, 0.5], "size": [0.25, 0.5], "skirt_r_w": 0.125, "cap_at": [0.1875, 0.5], "layers": {
                "still": {"file": "parts/unit/still.png", "rect": [0.125, 0.25, 0.25, 0.5]}, "cap": {"file": "parts/unit/cap.png", "rect": [0.125, 0.375, 0.125, 0.25]}}},
            {"item": 1, "kind": "button", "at": [0.75, 0.5], "size": [0.5, 0.25], "faces": [[0.5, 0.375, 0.25, 0.25], [0.75, 0.375, 0.25, 0.25]], "layers": {
                "up": {"file": "parts/unit/up.png", "rect": [0.5, 0.375, 0.5, 0.25]}, "down": {"file": "parts/unit/down.png", "rect": [0.5, 0.375, 0.5, 0.25]}}}]})", root.path().toStdString());
        Look look;
        look.id = "unit", look.form = "rack", look.size = {400, 200}, look.unnumbered = true;
        look.items = {part(Kind::Knob, {50, 30}, 20, "gain"), part(Kind::Button, {100, 50}, 0, "mode")};
        look.items[1].type = "button", look.items[1].count = 2, look.items[1].box = {90, 40, 20, 20};
        look = fit->apply(look);
        auto controls = controlsOf(look);
        controls[1].steps = {"a", "b"};
        Layout layout = place(look, controls, {816, 416}, measureText, Crop::Whole);
        pose(layout, look, {.position = {1., 1.}});
        QImage shown(816, 416, QImage::Format_ARGB32_Premultiplied);
        {
            QPainter g(&shown);
            QtPainter painter(g);
            draw(painter, look, layout, {}, {.plate = root.filePath("plates/unit.png").toStdString()});
        }
        const auto at = [&](double x, double y) { return shown.pixelColor(int(8 + 800 * x), int(8 + 400 * y)); };
        QCOMPARE(at(0.35, 0.3), QColor(Qt::red));
        QCOMPARE(at(0.19, 0.5), QColor(Qt::green));
        QCOMPARE(at(0.222, 0.565), QColor(Qt::white));  // its line, at the end of the turn
        QCOMPARE(at(0.6, 0.5), QColor(Qt::blue));
        QCOMPARE(at(0.9, 0.5), QColor(Qt::yellow));
    }

    void aFailedRecordLeavesTheDrawing() {
        const QTemporaryDir root;
        pictures(root);
        const auto front = [&](QByteArray text) {
            QFile file(root.filePath("plates/unit.json"));
            if (file.open(QIODevice::WriteOnly))
                file.write(text), file.close();
            return loadFront(root.path().toStdString(), "unit");
        };
        QVERIFY(front(record).record);
        QVERIFY(!front("{}").plate.empty());  // the older kind: a plate with the look's places
        QVERIFY(front(QByteArray(record).replace("\"missing\": []", "\"missing\": [{\"item\": 2}]")).plate.empty());

        QFile::remove(root.filePath("parts/unit/cap.png"));
        QVERIFY(front(record).plate.empty());
        pictures(root);

        const Look look = unit();
        DeviceWidget widget(look, controlsOf(look));
        widget.setFront(front(record));
        QCOMPARE(widget.layout().extent.h, 200.);
        widget.setFront({});
        QCOMPARE(widget.layout().extent.h, 100.);

        Look other = unit();
        std::swap(other.items[0], other.items[1]);
        DeviceWidget changed(other, controlsOf(other));
        changed.setFront(front(record));
        QCOMPARE(changed.layout().extent.h, 100.);
    }
};

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    FitTest test;
    return QTest::qExec(&test, argc, argv);
}

#include "test_fit.moc"
