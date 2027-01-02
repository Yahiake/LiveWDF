#pragma once

// The chain as the window shows it. The window only ever talks to RigModel; MemoryRig has no engine behind it.

#include <QObject>
#include <QString>

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace livewdf::app {

enum class Mode { Lite, Auto, Full };

struct Unit {
    int id = 0;  // stays with the unit through moves and undo
    std::string look;
    QString name;
    bool bypassed = false;
    Mode mode = Mode::Auto;
    double cost = 0;  // share of the audio block, 0..1
    std::map<std::string, double> positions{};  // of the controls that were moved, 0..1
};

struct Levels {
    double in = -100, out = -100;  // dBFS
};

class RigModel : public QObject {
    Q_OBJECT

public:
    virtual const std::vector<Unit>& units() const = 0;
    virtual Levels levels() const = 0;

    virtual void insert(int at, const std::string& look) = 0;
    virtual void remove(int at) = 0;
    /// `to` is where the unit stands afterwards.
    virtual void move(int from, int to) = 0;
    virtual void replace(const std::vector<std::string>& looks) = 0;
    virtual void setBypassed(int at, bool bypassed) = 0;
    virtual void setMode(int at, Mode mode) = 0;
    virtual void setAllModes(Mode mode) = 0;

    /// One drag of a control is one begin, any number of edits, one end, and one step of undo.
    virtual void beginEdit(int at, const std::string& control) = 0;
    virtual void edit(int at, const std::string& control, double position) = 0;
    virtual void endEdit(int at, const std::string& control) = 0;

    virtual void undo() = 0;

Q_SIGNALS:
    void chainChanged();
    void unitChanged(int at);
};

class MemoryRig : public RigModel {
public:
    /// A new unit of a look, with its name and what it costs in a mode.
    struct Source {
        std::function<QString(const std::string& look)> name;
        std::function<double(const std::string& look, Mode mode)> cost;
    };
    explicit MemoryRig(Source source) : source_(std::move(source)) {}

    const std::vector<Unit>& units() const override { return units_; }
    Levels levels() const override { return {}; }
    void insert(int at, const std::string& look) override;
    void remove(int at) override;
    void move(int from, int to) override;
    void replace(const std::vector<std::string>& looks) override;
    void setBypassed(int at, bool bypassed) override;
    void setMode(int at, Mode mode) override;
    void setAllModes(Mode mode) override;
    void beginEdit(int, const std::string&) override { remember(); }
    void edit(int at, const std::string& control, double position) override { unit(at).positions[control] = position; }
    void endEdit(int, const std::string&) override {}
    void undo() override;

private:
    Unit& unit(int at) { return units_.at(std::size_t(at)); }
    Unit made(const std::string& look);
    void remember() { past_.push_back(units_); }

    Source source_;
    std::vector<Unit> units_;
    std::vector<std::vector<Unit>> past_;
    int lastId_ = 0;
};

}  // namespace livewdf::app
