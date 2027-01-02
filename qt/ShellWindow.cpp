#include "ShellWindow.h"

#include <QCheckBox>
#include <QFormLayout>
#include <QPushButton>
#include <QTimer>

#include <stdexcept>

#include "theme.h"

using namespace livewdf;

ShellWindow::ShellWindow(const std::string& backend, const io::StreamConfig& request) : request_(request) {
    setWindowTitle("LiveWDF");
    auto* form = new QFormLayout(this);

    backend_ = new QComboBox;
    for (const auto& name : io::backendNames())
        backend_->addItem(QString::fromStdString(name));
    form->addRow("Backend", backend_);
    connect(backend_, &QComboBox::activated, this, [this] { openBackend(backend_->currentText().toStdString()); });

    const auto addPicker = [&](const QString& label, io::PortKind kind, std::uint32_t channel) {
        auto* combo = new QComboBox;
        form->addRow(label, combo);
        pickers_.push_back({kind, channel, combo});
        connect(combo, &QComboBox::activated, this, [=, this](int index) {
            const auto port = index == 0 ? std::string() : combo->currentText().toStdString();
            const bool connected = device_->connect(kind, channel, port);
            message_->setText(connected || port.empty() ? "" : "Could not connect " + combo->currentText());
        });
    };
    for (std::uint32_t i = 0; i < request.inputs; ++i)
        addPicker(QString("Input %1").arg(i + 1), io::PortKind::audioInput, i);
    for (std::uint32_t i = 0; i < request.outputs; ++i)
        addPicker(QString("Output %1").arg(i + 1), io::PortKind::audioOutput, i);
    addPicker("MIDI input", io::PortKind::midiInput, 0);

    auto* refresh = new QPushButton("Refresh ports");
    form->addRow(refresh);
    connect(refresh, &QPushButton::clicked, this, [this] { listPorts(); });

    auto* through = new QCheckBox("Input to output");
    form->addRow("Through", through);
    connect(through, &QCheckBox::toggled, this, [this](bool on) { processor_.through = on; });

    const auto addReadout = [&](const QString& label) {
        auto* value = new QLabel;
        QFont mono = value->font();
        mono.setFamilies(theme().families("font.family.value"));
        value->setFont(mono);
        form->addRow(label, value);
        return value;
    };
    state_ = addReadout("State");
    rate_ = addReadout("Sample rate");
    block_ = addReadout("Block size");
    xruns_ = addReadout("Xruns");
    midi_ = addReadout("MIDI events");
    time_ = addReadout("Callback time");
    message_ = new QLabel;
    form->addRow(message_);

    openBackend(backend);

    auto* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this] { showStatus(); });
    timer->start(250);
}

void ShellWindow::openBackend(const std::string& name) {
    message_->clear();
    try {
        startDevice(name);
        backend_->setCurrentText(QString::fromStdString(name));
    } catch (const std::runtime_error& error) {
        startDevice("null");
        backend_->setCurrentText("null");
        message_->setText(QString("%1, so nothing is heard").arg(error.what()));
    }
    for (const auto& picker : pickers_)
        picker.combo->clear();
    listPorts();
    showStatus();
}

void ShellWindow::startDevice(const std::string& name) {
    device_ = io::makeDevice(name);
    device_->open(request_, processor_);
    device_->start();
}

void ShellWindow::listPorts() {
    for (const auto& [kind, channel, combo] : pickers_) {
        const auto current = combo->currentText();
        combo->clear();
        combo->addItem("Not connected");
        for (const auto& port : device_->availablePorts(kind))
            combo->addItem(QString::fromStdString(port));
        combo->setCurrentIndex(std::max(0, combo->findText(current)));
    }
}

static QString stateText(io::DeviceState state) {
    switch (state) {
    case io::DeviceState::stopped: return "Stopped";
    case io::DeviceState::running: return "Running";
    case io::DeviceState::stalled: return "No sound device is driving us";
    case io::DeviceState::lost: return "The sound server went away";
    }
    return {};
}

void ShellWindow::showStatus() {
    state_->setText(stateText(device_->state()));
    const auto stream = device_->stream();
    rate_->setText(QString("%1 Hz").arg(stream.sampleRate));
    block_->setText(QString("%1 samples").arg(stream.blockSize));
    xruns_->setText(QString("%1 ours, %2 reported by the backend").arg(device_->xruns()).arg(device_->backendXruns()));
    midi_->setText(QString::number(processor_.midiEvents));
    time_->setText(QString("%1 µs average, %2 µs worst")
                       .arg(processor_.averageNs / 1e3, 0, 'f', 1)
                       .arg(processor_.worstNs / 1e3, 0, 'f', 1));
}
