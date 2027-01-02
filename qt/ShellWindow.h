#pragma once

#include <QComboBox>
#include <QLabel>
#include <QWidget>

#include "ThroughProcessor.h"

class ShellWindow final : public QWidget {
public:
    ShellWindow(const std::string& backend, const livewdf::io::StreamConfig& request);

private:
    struct PortPicker {
        livewdf::io::PortKind kind;
        std::uint32_t channel;
        QComboBox* combo;
    };

    void openBackend(const std::string& name);
    void startDevice(const std::string& name);
    void listPorts();
    void showStatus();

    livewdf::io::StreamConfig request_;
    ThroughProcessor processor_;
    std::unique_ptr<livewdf::io::AudioDevice> device_;  // after the processor it calls

    QComboBox* backend_;
    std::vector<PortPicker> pickers_;
    QLabel *state_, *rate_, *block_, *xruns_, *midi_, *time_, *message_;
};
