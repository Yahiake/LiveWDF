#include "parameter.h"

#include <algorithm>
#include <cmath>

namespace devices {

namespace {

// A reading between the points, straight between them; their x rises or falls throughout.
double across(const QList<QPointF>& points, double x)
{
    const bool rising = points.back().x() > points.front().x();
    qsizetype i = 1;
    while (i < points.size() - 1 && (rising ? x > points[i].x() : x < points[i].x()))
        ++i;
    const QPointF a = points[i - 1], b = points[i];
    return a.x() == b.x() ? a.y() : std::lerp(a.y(), b.y(), std::clamp((x - a.x()) / (b.x() - a.x()), 0.0, 1.0));
}

} // namespace

double Parameter::value(double position) const
{
    position = std::clamp(position, 0.0, 1.0);
    if (stepped())
        return marks[int(std::lround(position * double(marks.size() - 1)))];
    if (points.size() > 1) {
        qsizetype i = 1;
        while (i < points.size() - 1 && position > points[i].x())
            ++i;
        const QPointF a = points[i - 1], b = points[i];
        const double t = (position - a.x()) / (b.x() - a.x());
        return logarithmic ? a.y() * std::pow(b.y() / a.y(), t) : a.y() + t * (b.y() - a.y());
    }
    return logarithmic ? min * std::pow(max / min, position) : min + position * (max - min);
}

Parameter Parameter::atRatio(const Parameter* ratio, double value) const
{
    Parameter there = *this;
    const QList<double> readings = ratio ? lawAtRatio.value(ratio->marks.indexOf(value)) : QList<double>();
    for (qsizetype i = 0; i < readings.size(); ++i)
        there.law[i].setY(readings[i]);
    return there;
}

double Parameter::real(double value) const
{
    if (law.isEmpty())
        return value;
    const double x = stepped() ? double(std::ranges::min_element(marks, {}, [value](double mark) { return std::abs(mark - value); }) - marks.begin()) : position(value);
    const auto after = std::ranges::find_if(law, [x](const QPointF& point) { return point.x() >= x; });
    if (after == law.begin() || after == law.end())
        return (after == law.end() ? law.back() : law.front()).y();
    const QPointF a = *(after - 1), b = *after;
    return a.y() + (x - a.x()) / (b.x() - a.x()) * (b.y() - a.y());
}

double Parameter::fromReal(double real) const
{
    if (law.isEmpty())
        return value(position(real));
    if (stepped()) {
        // A frequency switch's Off reads 0 Hz, which is near no frequency.
        const auto away = [&](const QPointF& p) { return lawUnit == u"Hz" && p.y() == 0 && real > 0 ? INFINITY : std::abs(p.y() - real); };
        return marks.value(qsizetype(std::ranges::min_element(law, {}, away)->x()));
    }
    double best = law.front().x();
    for (qsizetype i = 1; i < law.size(); ++i) {
        const QPointF a = law[i - 1], b = law[i];
        const double t = a.y() == b.y() ? 0 : std::clamp((real - a.y()) / (b.y() - a.y()), 0.0, 1.0);
        if (std::abs(a.y() + t * (b.y() - a.y()) - real) < std::abs(this->real(value(best)) - real))
            best = a.x() + t * (b.x() - a.x());
    }
    return value(best);
}

double Parameter::position(double value) const
{
    if (stepped()) {
        const auto nearest = std::ranges::min_element(marks, {}, [value](double mark) { return std::abs(mark - value); });
        return marks.size() > 1 ? double(nearest - marks.begin()) / double(marks.size() - 1) : 0;
    }
    if (points.size() > 1) {
        // The points rise or fall throughout, so the value's place among them is unique.
        const bool rising = points.back().y() > points.front().y();
        qsizetype i = 1;
        while (i < points.size() - 1 && (rising ? value > points[i].y() : value < points[i].y()))
            ++i;
        const QPointF a = points[i - 1], b = points[i];
        if (a.y() == b.y())
            return a.x();
        const double t = logarithmic ? std::log(value / a.y()) / std::log(b.y() / a.y()) : (value - a.y()) / (b.y() - a.y());
        return std::clamp(a.x() + t * (b.x() - a.x()), 0.0, 1.0);
    }
    return std::clamp(logarithmic ? std::log(value / min) / std::log(max / min) : (value - min) / (max - min), 0.0, 1.0);
}

double Parameter::reading(double position) const
{
    return printed.isEmpty() ? value(position) : across(printed, position);
}

double Parameter::positionOf(double reading) const
{
    if (printed.isEmpty())
        return position(reading);
    QList<QPointF> turns;
    for (const QPointF& point : printed)
        turns.append(point.transposed());
    return across(turns, reading);
}

double Parameter::pluginValue(double value, const QString& pluginUnit) const
{
    if (!pluginValues.isEmpty())
        return pluginValues.value(marks.indexOf(value));
    if (!std::isnan(pluginMin))
        return pluginMin + position(value) * (pluginMax - pluginMin);
    // LSP specifies the knee as the gain factor at its lower edge relative to threshold.
    if (symbol.startsWith(u"kn") && unit == u"dB" && pluginUnit != u"db")
        value = -value;
    return unit == u"dB" && pluginUnit != u"db" ? std::pow(10, value / 20) : value;
}

double Parameter::deviceValue(double pluginValue, const QString& pluginUnit) const
{
    if (!pluginValues.isEmpty()) {
        const auto nearest = std::ranges::min_element(pluginValues, {}, [pluginValue](double value) { return std::abs(value - pluginValue); });
        return marks.value(nearest - pluginValues.begin());
    }
    if (!std::isnan(pluginMin))
        return value((pluginValue - pluginMin) / (pluginMax - pluginMin));
    const double valueDb = unit == u"dB" && pluginUnit != u"db" ? 20 * std::log10(std::max(pluginValue, 1e-9)) : pluginValue;
    return std::clamp(symbol.startsWith(u"kn") && unit == u"dB" && pluginUnit != u"db" ? -valueDb : valueDb, min, max);
}

QString Parameter::format(double value) const
{
    QString unit = this->unit;
    double span = max - min;
    if (!printed.isEmpty()) {
        if (!printedStop.isEmpty() && position(value) == 0)
            return printedStop;
        value = across(printed, position(value));
        unit = printedUnit;
        span = std::abs(printed.back().y() - printed.front().y());
    } else if (const qsizetype mark = marks.indexOf(value); mark >= 0 && mark < labels.size())
        return labels[mark];
    if (unit == u"Hz" && value >= 999.5)
        return QStringLiteral("%1 kHz").arg(value / 1000, 0, 'g', 3);
    if (std::abs(value) < 1e-5 * span) // a drag back to the middle ends beside it
        value = 0;
    const QString number = std::abs(value) >= 999.5 ? QString::number(value, 'f', 0) : QString::number(value, 'g', std::abs(value) < 1 ? 2 : 3);
    return unit.isEmpty() ? number : number + (unit.front().isLetter() ? u" " : u"") + unit;
}

} // namespace devices
