#include "RigModel.h"

#include <algorithm>

namespace livewdf::app {

Unit MemoryRig::made(const std::string& look) {
    return {.id = ++lastId_, .look = look, .name = source_.name(look), .cost = source_.cost(look, Mode::Auto)};
}

void MemoryRig::insert(int at, const std::string& look) {
    remember();
    units_.insert(units_.begin() + at, made(look));
    Q_EMIT chainChanged();
}

void MemoryRig::remove(int at) {
    remember();
    units_.erase(units_.begin() + at);
    Q_EMIT chainChanged();
}

void MemoryRig::move(int from, int to) {
    remember();
    const auto begin = units_.begin();
    from < to ? std::rotate(begin + from, begin + from + 1, begin + to + 1) : std::rotate(begin + to, begin + from, begin + from + 1);
    Q_EMIT chainChanged();
}

void MemoryRig::replace(const std::vector<std::string>& looks) {
    remember();
    units_.clear();
    for (const std::string& look : looks)
        units_.push_back(made(look));
    Q_EMIT chainChanged();
}

void MemoryRig::setBypassed(int at, bool bypassed) {
    remember();
    unit(at).bypassed = bypassed;
    Q_EMIT unitChanged(at);
}

void MemoryRig::setMode(int at, Mode mode) {
    remember();
    unit(at).mode = mode, unit(at).cost = source_.cost(unit(at).look, mode);
    Q_EMIT unitChanged(at);
}

void MemoryRig::setAllModes(Mode mode) {
    remember();
    for (std::size_t i = 0; i < units_.size(); ++i) {
        units_[i].mode = mode, units_[i].cost = source_.cost(units_[i].look, mode);
        Q_EMIT unitChanged(int(i));
    }
}

void MemoryRig::undo() {
    if (past_.empty())
        return;
    units_ = std::move(past_.back());
    past_.pop_back();
    Q_EMIT chainChanged();
}

}  // namespace livewdf::app
