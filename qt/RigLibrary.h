#pragma once

// The devices there are to choose from: their looks, types and costs.

#include "RigModel.h"
#include "qt/RigView.h"

#include <QStringList>

#include <filesystem>

namespace livewdf::app {

class RigLibrary {
public:
    /// `root` is the source tree, for the look file and the sheets; `fronts` may be empty.
    RigLibrary(std::filesystem::path root, std::filesystem::path fronts);

    struct Type {
        QString name;
        std::vector<std::string> looks{};
    };
    const std::vector<Type>& types() const { return types_; }
    QString name(const std::string& look) const;
    /// Share of a 128-sample block at 48 kHz. Auto counts as Full while that is a small share.
    double cost(const std::string& look, Mode mode) const;
    const view::RigDevice& device(const std::string& look);

private:
    std::filesystem::path root_, fronts_;
    std::map<std::string, view::Look> looks_;
    std::map<std::string, view::Jacks> jacks_;
    std::map<std::string, std::pair<double, double>> costs_;  // on Full and on Lite
    std::map<std::string, view::RigDevice> devices_;
    std::vector<Type> types_;
};

}  // namespace livewdf::app
