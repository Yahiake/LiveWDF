#pragma once

#include "core/Painter.h"

class QPainter;
class QString;

namespace livewdf::view {

/// The families to letter with, which the app has loaded; without them the built-in one.
void setFamilies(const QString& lettering, const QString& numbers);

Size measureText(const std::string& text, const Font& font);

/// Paints on a QPainter whose untransformed unit is a pixel of the view.
class QtPainter final : public Painter {
public:
    explicit QtPainter(QPainter& painter);
    void save() override;
    void restore() override;
    void transform(const Affine& by) override;
    void clip(const Path& path, FillRule rule) override;
    void opacity(double a) override;
    void fill(const Path& path, const Paint& paint) override;
    void stroke(const Path& path, const Paint& paint, double width, Cap cap) override;
    void text(const std::string& text, const Font& font, Point centre, double narrowed, Colour colour) override;
    Size measure(const std::string& text, const Font& font) const override { return measureText(text, font); }
    void image(const ImageId& id, const Rect& into, Colour tint) override;
    void cached(const std::string& key, const Rect& area, const std::function<void(Painter&)>& draw) override;

private:
    QPainter& g_;
};

}  // namespace livewdf::view
