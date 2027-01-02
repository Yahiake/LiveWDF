#pragma once

#include <QAbstractButton>
#include <QKeySequence>
#include <QPixmap>

class QShortcut;

// The icon ui/icons/<name>.svg drawn in one colour, or a placeholder glyph if the file is missing.
QPixmap tintedIcon(const QString& name, int size, const QColor& tint, qreal devicePixelRatio);

// A text-free tool button; its hint and shortcut come from ui/icons/index.json and show in the hint bar.
class IconButton : public QAbstractButton {
    Q_OBJECT
public:
    explicit IconButton(const QString& iconName, QWidget* parent = nullptr);
    // Replaces the hint bar text; the shortcut is only shown, not bound.
    void setHint(const QString& hint, const QKeySequence& shortcut = {});
    // Binds and shows another key, reaching as far as the one in the index does, or only the button's own window.
    void setKey(const QKeySequence& key, bool inOwnWindow = false);
    // Its key works in all of the app's windows and while the button is hidden, once per press.
    void actEverywhere(QWidget& window);
    bool actsEverywhere() const { return everywhere_; }
    // While the typing keyboard is on, a bare letter or digit plays a note, so the hints leave it out.
    static void setLettersPlayNotes(bool on, QWidget& window);
    // Wears another icon than the one it is named after; empty for its own again.
    void setPicture(const QString& icon) { picture_ = icon; update(); }
    QString picture() const { return picture_.isEmpty() ? objectName() : picture_; }
    QKeySequence hintShortcut() const { return key_; }
    QSize sizeHint() const override;

protected:
    bool event(QEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    void enterEvent(QEnterEvent* event) override;
    void leaveEvent(QEvent* event) override;
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;

private:
    void showHint();
    void bindScoped();
    static inline bool lettersPlayNotes_ = false;
    static inline QString typingKey_;
    QString hint_;
    QString picture_;
    QKeySequence key_;
    bool inFocusedWindow_ = false;
    QKeySequence scoped_;
    QShortcut* scopedShortcut_ = nullptr;
    QShortcut* everywhere_ = nullptr;
};

// Design B's power switch: the icon green while the device or band runs, over the latched underline.
class PowerButton : public IconButton {
public:
    PowerButton() : IconButton(QStringLiteral("bypass")) { setCheckable(true); }

protected:
    void paintEvent(QPaintEvent* event) override;
};
