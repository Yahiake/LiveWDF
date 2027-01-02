// One device in a window of its own: a top side to drag it by, with the name and the window's keys, and a front with a
// knob and a fader. Flat without pictures; --skin <dir> dresses it, --shot <file> saves a picture and ends.
#include "faceplate.h"
#include "parameterknob.h"
#include "style.h"
#include "theme.h"
#include "theme/modulewindow.h"
#include "theme/skin.h"
#include "theme/solids.h"

#include <QApplication>
#include <QCommandLineParser>
#include <QHBoxLayout>
#include <QPainter>
#include <QTimer>

#include <memory>

namespace {

// Says of every event whether its widget is hardware, which only the pictured look draws in full.
class Application : public QApplication {
    using QApplication::QApplication;
    bool notify(QObject* receiver, QEvent* event) override
    {
        const Skin::Scope scope(*receiver);
        return QApplication::notify(receiver, event);
    }
};

// The knob's own behaviour under a fader's drawing. The cap travels the drag's 200 pixels, so it stays under the hand.
class Fader : public ParameterKnob {
public:
    explicit Fader(devices::Parameter parameter) : ParameterKnob(std::move(parameter))
    {
        setDial(0);
        setFixedSize(40, travel + capHeight + 24);
    }

protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter painter(this);
        const int middle = width() / 2;
        hardware::faderSlot(painter, QRectF(middle - 2, capHeight / 2, 4, travel), theme().color(QStringLiteral("color.bg.inset")));
        const int top = qRound((1 - parameter().position(value())) * travel);
        drawFaderCap(painter, QRect(middle - 11, top, 22, capHeight), isDragging());
        QFont mono = font();
        mono.setFamilies(theme().families(QStringLiteral("font.family.value")));
        mono.setPixelSize(theme().metric(QStringLiteral("font.size.sm")));
        painter.setFont(mono);
        face::print(painter, *this, QRectF(0, height() - 20, width(), 20), Qt::AlignCenter, parameter().format(value()),
                    theme().color(QStringLiteral("color.text.primary")));
    }

private:
    static constexpr int travel = 200, capHeight = 24;
};

class Panel : public face::Front {
public:
    Panel() : Front(face::Plate::Brushed) {}

protected:
    void paintEvent(QPaintEvent* event) override
    {
        if (!Skin::current().real())
            QPainter(this).fillRect(rect(), theme().color(QStringLiteral("color.bg.panel")));
        Front::paintEvent(event);
    }
};

TopFace topFace()
{
    if (Skin::current().photographed())
        return {.edge = face::edgeOf(face::Plate::Brushed)};
    QImage edge(1, 1, QImage::Format_RGB32);
    edge.fill(theme().color(QStringLiteral("color.surface.hover")));
    return {.edge = edge};
}

// The sound follows every `moved`; one pair of gesture signals is one undo step.
void log(ParameterKnob& knob)
{
    auto before = std::make_shared<double>();
    QObject::connect(&knob, &ParameterKnob::gestureStarted, &knob, [&knob, before] { *before = knob.value(); });
    QObject::connect(&knob, &ParameterKnob::moved, &knob, [&knob](double value) {
        knob.setValue(value);
        qInfo("apply %s %s", qPrintable(knob.parameter().id), qPrintable(knob.parameter().format(value)));
    });
    QObject::connect(&knob, &ParameterKnob::gestureFinished, &knob, [&knob, before] {
        if (*before != knob.value())
            qInfo("undo step %s: %s to %s", qPrintable(knob.parameter().id), qPrintable(knob.parameter().format(*before)),
                  qPrintable(knob.parameter().format(knob.value())));
    });
}

} // namespace

int main(int argc, char* argv[])
{
    Application app(argc, argv);
    QCommandLineParser cli;
    cli.addHelpOption();
    const QCommandLineOption skin(QStringLiteral("skin"), QStringLiteral("Folder of pictures."), QStringLiteral("dir"));
    const QCommandLineOption shot(QStringLiteral("shot"), QStringLiteral("Save a picture of the window and end."), QStringLiteral("file"));
    cli.addOptions({skin, shot});
    cli.process(app);
    Skin::choose(cli.isSet(skin) ? QStringLiteral("real") : QStringLiteral("flat"), cli.value(skin));
    useSlimWindows();
    theme().apply(app);

    QWidget window;
    window.setWindowTitle(QStringLiteral("Device"));
    window.setWindowFlags(Qt::Window | Qt::CustomizeWindowHint | Qt::FramelessWindowHint | Qt::WindowMaximizeButtonHint | Qt::WindowCloseButtonHint);
    auto* panel = new Panel;
    auto* knob = new ParameterKnob({.id = QStringLiteral("cutoff"), .name = QStringLiteral("Cutoff"), .unit = QStringLiteral("Hz"), .min = 20, .max = 20000, .defaultValue = 1000, .logarithmic = true});
    auto* fader = new Fader({.id = QStringLiteral("level"), .name = QStringLiteral("Level"), .unit = QStringLiteral("dB"), .min = -60, .max = 6, .defaultValue = 0});
    log(*knob);
    log(*fader);
    auto* controls = new QHBoxLayout(panel);
    controls->setContentsMargins(32, 16, 32, 20);
    controls->setSpacing(32);
    controls->addWidget(knob, 1, Qt::AlignCenter);
    controls->addWidget(fader, 1, Qt::AlignCenter);
    auto* whole = new QHBoxLayout(&window);
    whole->setContentsMargins({});
    whole->addWidget(panel);

    window.setAttribute(Qt::WA_TranslucentBackground);
    addWindowRow(window, {.pop = [] { qInfo("pop out"); }, .dropped = {}, .top = topFace, .ownStrip = true});
    setRim(window, QStringLiteral("device"), topFace);
    window.resize(framedSize({360, 300}, QStringLiteral("device")));
    window.show();
    if (cli.isSet(shot))
        QTimer::singleShot(300, &app, [&] { app.exit(window.grab().save(cli.value(shot)) ? 0 : 1); });
    return app.exec();
}
