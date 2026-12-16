#pragma once

#include "format/Document.h"

/// A schematic part, with its pins on the given nets.
inline wdf::SchematicComponent part(std::string id, std::string type, std::map<std::string, std::string> pins,
                                    std::map<std::string, double> values = {},
                                    std::map<std::string, std::string> properties = {}) {
    wdf::SchematicComponent c;
    c.id = std::move(id);
    c.type = std::move(type);
    c.pins = std::move(pins);
    c.values = std::move(values);
    c.properties = std::move(properties);
    return c;
}
