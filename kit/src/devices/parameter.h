// A device's control and its law: where a value stands on the knob, and how it reads.
#pragma once

#include <QList>
#include <QMap>
#include <QPointF>
#include <QString>
#include <QStringList>

#include <cmath>

namespace devices {

// One control: continuous between min and max on a linear or log taper, or stepped onto marks,
// the positions printed on the unit's front panel.
struct Parameter {
    QString id;
    QString name;
    QString unit;
    double min = 0;
    double max = 1;
    double defaultValue = 0;
    // What a preset or song that leaves the control out was saved with, where the default has changed since.
    double leftOut = NAN;
    bool logarithmic = false;
    QList<double> marks;
    QStringList labels;
    // The backend plugin's port this control drives (for a VST3 backend its name as the plugin shows
    // it), empty when it drives none, and for a stepped control the port's value at each mark.
    QString symbol;
    QList<double> pluginValues;
    // Where the port's range differs from ours, the port's values at our min and max, the knob's
    // position mapped linearly between them.
    double pluginMin = NAN;
    double pluginMax = NAN;
    // An in-house circuit's pot law ("Lin", "Log m0.15", ...): drawing only, the port takes the rotation.
    QString taper;
    // A switch of an in-house circuit, by its name on the device; its host parameter switch_<i>
    // ("Switch i+1") takes the throw over 0..15, in the order the device table lists the switches.
    QString deviceSwitch;
    bool live = true;
    // An input jack's patch cord: each mark but 0, none, is the number of the output jack the cord comes from.
    bool cord = false;
    // The mark that turns a switch to the strip's sidechain, NAN for a control that does not.
    double sidechain = NAN;
    // How the plugin answers the keys, which the real panel has no control for.
    bool playing = false;
    // The control does nothing while the switch `idleBy` stands at `idleAt`, as a mic gain on a line input.
    QString idleBy, idleWhy;
    double idleAt = NAN, idleDefault = NAN;
    // A cabinet or impulse choice: the Rig's cabinet IR, or a factory impulse file, at each mark, which the device loads with its state; an impulse's pluginValues are its makeup gain.
    QStringList cabinets;
    // A control whose printed values do not follow one taper: [position, value] pairs, straight
    // between them, on a log scale for a logarithmic control.
    QList<QPointF> points;
    // What the unit's front prints instead of that value: readings over the knob's turn, or words spread evenly over it.
    QList<QPointF> printed;
    QString printedUnit;
    // What it prints at its counter-clockwise stop where that is no number.
    QString printedStop;
    QStringList printedWords;

    // What the plugin's own curves report the control sets, per mark or over knob positions (tools/livewdf-catalogue.py --laws):
    // the reading settings carry between devices by, where the printed values say it in another unit or none.
    QString lawUnit;
    QList<QPointF> law;
    // A threshold's readings of the law at each mark of the unit's ratio switch, which can move them all.
    QList<QList<double>> lawAtRatio;
    Parameter atRatio(const Parameter* ratio, double value) const;
    double mark(const QString& label) const { return marks.value(labels.indexOf(label)); }
    bool stepped() const { return !marks.isEmpty(); }
    bool idle(const QMap<QString, double>& values) const { return !idleBy.isEmpty() && values.value(idleBy, idleDefault) == idleAt; }
    QString realUnit() const { return law.isEmpty() ? unit : lawUnit; }
    double real(double value) const;
    // The control's value whose reading comes nearest `real`.
    double fromReal(double real) const;
    double value(double position) const;
    double position(double value) const;
    // What the front prints at a position, and the position of such a reading.
    double reading(double position) const;
    double positionOf(double reading) const;
    // What the port takes for `value`: a level in dB as an amplitude where the port's unit is not dB.
    double pluginValue(double value, const QString& pluginUnit) const;
    // The control's value for what the port holds, the nearest mark for a stepped control.
    double deviceValue(double pluginValue, const QString& pluginUnit) const;
    QString format(double value) const;
};

} // namespace devices
