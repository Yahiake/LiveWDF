#include "DynamicsLight.h"

#include "format/Json.h"
#include "devices/WrightOmega.h"

#include <algorithm>
#include <bit>
#include <span>
#include <cmath>
#include <complex>
#include <numbers>
#include <tuple>
#include <utility>

namespace livewdf {
namespace {

double number(const wdf::json::Value& value, double fallback) {
    return value.isNumber() ? value.asDouble() : fallback;
}

// exp, ln and tanh for the detectors' feedback path, where each sample waits for the last: the exponent split as in WrightOmega.h, then
// the series to where its rest is under 3e-10 (relative for exp, absolute for the other two).
double quickExp(double x) noexcept {
    x = std::clamp(x, -700., 700.);
    const double shifted = x * std::numbers::log2e + 0x1.8p52, r = x - (shifted - 0x1.8p52) * std::numbers::ln2, r2 = r * r;
    const double series = 1. + r + r2 * (1. / 2 + 1. / 6 * r + r2 * (1. / 24 + 1. / 120 * r)) + r2 * r2 * r2 * (1. / 720 + 1. / 5040 * r + 1. / 40320 * r2);
    return series * std::bit_cast<double>((std::bit_cast<uint64_t>(shifted) + 1023) << 52);
}

double quickLog(double x) noexcept {
    const uint64_t bits = std::bit_cast<uint64_t>(x), above = bits - 0x3fe6a09e667f3bcdull;  // from the root of a half
    const double m = std::bit_cast<double>(bits - (above & 0xfff0000000000000ull)), s = (m - 1.) / (m + 1.), s2 = s * s, s4 = s2 * s2;
    return static_cast<double>(static_cast<int64_t>(above) >> 52) * std::numbers::ln2 + 2. * s * (1. + 1. / 3 * s2 + s4 * (1. / 5 + 1. / 7 * s2) + s4 * s4 * (1. / 9 + 1. / 11 * s2));
}

double quickTanh(double x) noexcept { return 1. - 2. / (quickExp(2. * x) + 1.); }

// Two lanes side by side; one alone is a double.
#ifdef __GNUC__ // MSVC has no vector types
typedef double Pair __attribute__((vector_size(16)));
#else
struct Pair {
    double a, b;
    Pair(double both = 0.) noexcept : a(both), b(both) {}
    Pair(double left, double right) noexcept : a(left), b(right) {}
    Pair operator-() const noexcept { return {-a, -b}; }
    double operator[](size_t lane) const noexcept { return lane ? b : a; }
    friend Pair operator+(Pair x, Pair y) noexcept { return {x.a + y.a, x.b + y.b}; }
    friend Pair operator-(Pair x, Pair y) noexcept { return {x.a - y.a, x.b - y.b}; }
    friend Pair operator*(Pair x, Pair y) noexcept { return {x.a * y.a, x.b * y.b}; }
    friend Pair operator/(Pair x, Pair y) noexcept { return {x.a / y.a, x.b / y.b}; }
    Pair& operator+=(Pair y) noexcept { return *this = *this + y; }
    Pair& operator*=(Pair y) noexcept { return *this = *this * y; }
};
Pair larger(Pair x, Pair y) noexcept { return {std::max(x.a, y.a), std::max(x.b, y.b)}; }
Pair smaller(Pair x, Pair y) noexcept { return {std::min(x.a, y.a), std::min(x.b, y.b)}; }
Pair unlessUnder(Pair x, Pair value) noexcept { return {x.a < 0. ? 0. : value.a, x.b < 0. ? 0. : value.b}; }
#endif
template <class T, class F> T lanesOf(const F& value) noexcept {
    if constexpr (sizeof(T) == sizeof(double))
        return value(0);
    else
        return T{value(0), value(1)};
}
double laneAt(double value, size_t) noexcept { return value; }
double laneAt(Pair value, size_t lane) noexcept { return value[lane]; }
template <class T> T larger(T a, T b) noexcept { return a > b ? a : b; }
template <class T> T smaller(T a, T b) noexcept { return a < b ? a : b; }
template <class T> T unlessUnder(T x, T value) noexcept { return x < 0. ? T{} : value; }  // 0 where x is under it
template <class T> bool any(T positive) noexcept { return larger(laneAt(positive, 0), laneAt(positive, sizeof(T) / sizeof(double) - 1)) > 0.; }

// ln of a power over the one that charges a logarithmic detector, as a rational: only how its samples compare counts.
template <class T> T overVolts(T ratio) noexcept {
    const T r = smaller(ratio, T{} + 1e6);
    return 3. * (r * r - 1.) / (r * r + 4. * r + 1.);
}
// How much a diode passes this many of its softnesses over its drop: omega to a few percent, a rational either side.
template <class T> T conducts(T over) noexcept {
    const T above = larger(over, T{}), under = larger(-over, T{}), root = 1. + under * (.153 + .042 * under), square = root * root;
    return (above * (above + 2.94) + 3.86) / ((above + 6.8) * square * square);
}

template <class T> struct BiquadLanes {
    T b0, b1, b2, a1, a2, z1, z2;
    bool wire = false;  // only a gain, b0
    T operator()(T x) noexcept {
        if (wire)
            return b0 * x;
        const T y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2, z2 = b2 * x - a2 * y;
        return y;
    }
};

} // namespace

void DynamicsLight::design(double& b0, double& b1, double& b2, double& a1, double& a2, bool highPass, double hz,
                           double q, double db, double rate) noexcept {
    const double w = 2. * std::numbers::pi * std::min(hz, .45 * rate) / rate;
    const double cw = std::cos(w), alpha = std::sin(w) / (2. * q), A = std::pow(10., db / 40.);
    const double a0 = highPass ? 1. + alpha : 1. + alpha / A;
    b0 = (highPass ? (1. + cw) / 2. : 1. + alpha * A) / a0;
    b1 = (highPass ? -(1. + cw) : -2. * cw) / a0;
    b2 = (highPass ? (1. + cw) / 2. : 1. - alpha * A) / a0;
    a1 = -2. * cw / a0;
    a2 = (highPass ? 1. - alpha : 1. - alpha / A) / a0;
}

double DynamicsLight::Biquad::process(double x) noexcept {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

// The gain of a section within .05 dB of one up to 18 kHz, such as a pole beyond hearing; 0 for any other.
double DynamicsLight::Biquad::inBand(double rate) const noexcept {
    const auto at = [&](double hz) {
        const auto z = std::polar(1., -2. * std::numbers::pi * hz / rate);
        return (b0 + z * (b1 + z * b2)) / (1. + z * (a1 + z * a2));
    };
    const double middle = std::copysign(std::abs(at(1000.)), at(1000.).real());
    for (double hz = .05; hz < 18000.; hz *= 1.2)  // from there up, as a coupling capacitor keeps the source's standing volts out
        if (const auto ratio = at(hz) / middle; !(std::abs(20. * std::log10(std::abs(ratio))) < .05) || (hz > 100. && std::abs(ratio - 1.) > .15))
            return 0.;
    return middle;
}

// Between the fitted positions a law moves geometrically, resting volts under zero in a straight line.
double DynamicsLight::Law::at() const noexcept {
    if (points == 1)
        return values[0];
    const double scaled = std::clamp(static_cast<double>(position), 0., 1.) * (points - 1);
    const int i = std::min(static_cast<int>(scaled), points - 2);
    const double from = values[static_cast<size_t>(i)], to = values[static_cast<size_t>(i + 1)];
    return from > 0. && to > 0. ? from * std::pow(to / from, scaled - i) : std::lerp(from, to, scaled - i);
}

double DynamicsLight::curveAt(const std::vector<double>& values, const Control& control, double position) noexcept {
    const double scaled = std::clamp(control.fraction(position), 0., 1.) * static_cast<double>(values.size() - 1);
    if (control.throws > 0)
        return values[static_cast<size_t>(std::lround(scaled))];
    const size_t i = std::min(static_cast<size_t>(scaled), values.size() - 2);
    return std::lerp(values[i], values[i + 1], scaled - static_cast<double>(i));
}

lite::Coefficients<double> greybox::analog(const std::array<double, 5>& w, double rate) {
    const double k = std::tan(std::numbers::pi * std::min(w[3], .45 * rate) / rate), q = w[4], norm = 1. / (1. + k / q + k * k);
    return {(w[0] * k * k + w[1] * k / q + w[2]) * norm, 2. * (w[0] * k * k - w[2]) * norm, (w[0] * k * k - w[1] * k / q + w[2]) * norm,
            2. * (k * k - 1.) * norm, (1. - k / q + k * k) * norm};
}

void greybox::Clip::set(double top, double shift) noexcept {
    ceiling = top, perVolt = 2. / top, straight = shift == 0., rise = 2. / (1. + std::exp(-2. * shift)), fall = 2. / (1. + std::exp(2. * shift));
}

void greybox::Detector::set(const Values& p, double direction, Kind kind, double rate, double reach) noexcept {
    const auto keep = [&](Param hz) { return std::exp(-2. * std::numbers::pi * std::exp(p[hz]) / rate); };
    low_ = keep(lowCutHz), block_ = keep(kind == Kind::band ? lowCutHz : blockHz), high_ = 1. - keep(highCutHz);
    const auto c = analog({p[shelfLow], 1., p[shelfHigh], std::exp(p[shelfHz]), std::exp(p[shelfQ])}, rate);
    std::tie(b0_, b1_, b2_, a1_, a2_) = std::tuple{c[0], c[1], c[2], c[3], c[4]};
    top_ = std::exp(p[ceiling]), holdFor_ = static_cast<int>(rate * std::exp(p[holdFor]));
    clip_.set(kind == Kind::gate || kind == Kind::pump || kind == Kind::band ? 1e4 : std::exp(p[ceiling]), p[bias]);
    drive_ = std::pow(10., p[driveDb] / 20.), drop_ = kind == Kind::pump ? std::max(p[drop], 0.) : p[drop], sharpness_ = std::exp(-p[softness]);
    load_ = kind == Kind::coupled ? std::exp(p[load]) : 0., span_ = std::exp(p[span]);
    attack_ = 1. / (1. + rate * std::exp(p[attack]) + load_), passes_ = attack_ / sharpness_, hold_ = std::exp(-1. / (rate * std::exp(p[release])));
    slow_ = -std::expm1(-1. / (rate * std::exp(p[memory]))), couple_ = p[coupling] * slow_, share_ = p[share], rest_ = p[rest], sign_ = direction;
    average_ = -std::expm1(-1. / (rate * std::exp(p[average]))), slope_ = std::exp(p[slope]), kind_ = kind;
    const double passes = std::min(attack_ * (1. + load_), 1. - 1e-12), keeps = std::max(hold_ - couple_, 1e-9);
    attackRate_ = -std::log1p(-passes), releaseRate_ = -std::log(keeps), pull_ = couple_ / (1. - keeps), leak_ = releaseRate_ * sharpness_ / passes;
    moving_ = reach / span_ / (kind == Kind::pump ? slope_ : passes_);
    double half = 1., left = 1.;
    for (size_t n = 0; n < halfTick_.size(); ++n, half *= std::sqrt(keeps), left *= 1. - slow_)
        halfTick_[n] = half, memoryTick_[n] = 1. - left;
}

double greybox::Clip::operator()(double x) const noexcept {
    if (const double u = .5 * perVolt * x, u2 = u * u; straight && u2 < 1e-2)  // tanh's series, within 3e-10
        return x * (1. - u2 * (1. / 3 - u2 * (2. / 15 - u2 * (17. / 315))));
    const double e = quickExp(x * perVolt);
    return ceiling * (e - 1.) / (fall + rise * e);
}

inline double greybox::Detector::step() noexcept {
    const double held = (held_ > 0 ? 1. : hold_) * volts_ + couple_ * (memory_ - volts_);
    const auto charge = [&](double level, double into) {
        const double over = (level - drop_ - into) * sharpness_;
        return over < -36. ? 0. : passes_ * wdf::detail::omega4(over);
    };
    if (kind_ == Kind::coupled) {
        volts_ = held;
        for (auto [side, most] : {std::pair{&out_, heard_.most}, {&coupled_, heardBelow_.most}}) {
            const double passed = charge(std::min(*side, most), volts_);
            volts_ += passed, *side -= load_ * passed;
        }
    } else if (kind_ == Kind::pump) {
        volts_ = held + std::min(slope_ * heard_.over, attack_ * std::max(top_ - held, 0.));
    } else {
        const double level = level_ = kind_ == Kind::rectifier ? heard_.most : volts(heard_.most);
        if (kind_ == Kind::gate)
            held_ = level > .5 * top_ ? holdFor_ : std::max(held_ - 1, 0);
        volts_ = held + charge(level, held);
    }
    memory_ += slow_ * (volts_ - memory_);
    return rest_ + sign_ * span_ * (volts_ + share_ * (memory_ - volts_));
}

// The level a logarithmic detector charges to on a power.
double greybox::Detector::volts(double power) const noexcept {
    const double level = slope_ * .5 * quickLog(power + 1e-20);
    return kind_ == Kind::band ? level - slope_ * .5 * quickLog(whole_ + top_ * top_) : kind_ == Kind::gate ? top_ + std::min(level, 0.) : level;
}

void greybox::Detector::aim() noexcept {
    heard_ = heardBelow_ = {}, enough_ = moving_;
    const double released = held_ > 0 ? 0. : (hold_ - 1.) * volts_ + couple_ * (memory_ - volts_);
    floor_ = volts_ + released + drop_, leaks_ = kind_ == Kind::pump ? 0. : std::max(-released / passes_, 0.);
    if (kind_ == Kind::logarithmic || kind_ == Kind::gate || kind_ == Kind::band) {
        const double nearby = std::max(level_, floor_);  // the rational holds near the level it is taken from
        ahead_ = (nearby - floor_) * sharpness_;
        scale_ = quickExp(-2. / slope_ * (nearby - (kind_ == Kind::gate ? top_ : 0.))) / (kind_ == Kind::band ? whole_ + top_ * top_ : 1.);
    }
}

// The current a diode takes from what is left of a level over the volts, and the volts it charges in `samples` of it.
double greybox::Detector::charge(double over, double samples) const noexcept {
    over *= sharpness_;
    if (over < -36.)
        return 0.;
    const double scale = 1. / (sharpness_ * (1. + load_)), steps = attackRate_ * samples, current = std::max(wdf::detail::omega4(over), 1e-16);
    if (steps < .5)
        return steps * scale * current / (1. + .5 * steps * current / (1. + current));  // what it passed holds back only a diode in its straight part
    // A quick attack is soon on the diode alone, which goes on creeping: d ln v = -steps / (1 + ratio v), with v one over the current, has omega for its answer too.
    const double ratio = attackRate_ / (attack_ * (1. + load_)), before = ratio / current;
    const double left = ratio / wdf::detail::omega4(before + quickLog(before) + steps);
    return scale * std::max(current - left + quickLog(current / left), 0.);
}

double greybox::Detector::tick(int every) noexcept {
    const double halfTick = halfTick_[static_cast<size_t>(every)];
    const auto samples = [every](const Heard& heard, double under) {
        return heard.over > 0. ? std::min(heard.over / conducts(under), static_cast<double>(every)) : every;  // none stood near the volts: only a quick release gets down to them
    };
    const double towards = pull_ * memory_, into = held_ > 0 ? volts_ : towards + (volts_ - towards) * halfTick, over = into + drop_;
    double level = 0., count = every, passed = 0.;
    bool open = false;
    if (kind_ == Kind::coupled) {
        const double above = charge(heard_.most - over, samples(heard_, (heard_.most - floor_) * sharpness_)),
                     below = charge(heardBelow_.most - over, samples(heardBelow_, (heardBelow_.most - floor_) * sharpness_));
        out_ -= load_ * above, coupled_ -= load_ * below, passed = above + below;
    } else if (kind_ == Kind::pump) {
        passed = std::min(slope_ * heard_.over, (1. - quickExp(-attackRate_ * every)) * std::max(top_ - into, 0.));
    } else {
        level = heard_.most;
        double under = (level - floor_) * sharpness_;
        if (kind_ != Kind::rectifier) {
            under = ahead_ + overVolts((kind_ == Kind::gate ? std::min(heard_.most, 1.) : heard_.most) * scale_) * .5 * slope_ * sharpness_;
            level = level_ = volts(heard_.most), open = kind_ == Kind::gate && level > .5 * top_;
        }
        count = samples(heard_, under);
        // Where the release takes volts as fast as the attack brings them, both go on through the samples that charge.
        const double leak = std::min(leak_ * (into - towards), wdf::detail::omega4(std::max((level - over) * sharpness_, -36.)));
        if (leak > .02 && held_ <= 0) {
            const double passes = attack_ * leak / (1. + leak), attack = -quickLog(1. - passes), apart = quickExp(-.5 * releaseRate_ * (every - count));
            const double from = towards + (volts_ - towards) * apart, full = from + charge(level - drop_ - from, count) / (1. - quickExp(-attack * count));
            const double ends = (passes * full + (1. - passes) * couple_ * memory_) / (1. - (1. - passes) * (hold_ - couple_));
            volts_ = towards + (ends + (from - ends) * quickExp(-(attack + releaseRate_) * count) - towards) * apart, held_ = open ? holdFor_ : 0;
            return control(every);
        }
        passed = charge(level - over, count);
    }
    volts_ = into + passed;
    if (held_ <= 0)
        volts_ = towards + (volts_ - towards) * halfTick;
    held_ = open ? holdFor_ : std::max(held_ - every, 0);
    return control(every);
}

double greybox::Detector::control(int every) noexcept {
    memory_ += memoryTick_[static_cast<size_t>(every)] * (volts_ - memory_);
    return rest_ + sign_ * span_ * (volts_ + share_ * (memory_ - volts_));
}

/// Every sample of up to two lanes' detectors.
template <class T> struct greybox::DetectorLanes {
    std::array<Detector*, sizeof(T) / sizeof(double)> of;
    Kind kind = of[0]->kind_;
    T low = all(&Detector::low_), block = all(&Detector::block_), high = all(&Detector::high_), drive = all(&Detector::drive_), average = all(&Detector::average_),
      drop = all(&Detector::drop_), x1 = all(&Detector::x1_), cut = all(&Detector::cut_), lag = all(&Detector::lag_), y1 = all(&Detector::y1_),
      power = all(&Detector::power_), sharp = all(&Detector::sharpness_), slope = .5 * all(&Detector::slope_) * sharp, out{}, enough{}, leaks{}, coupled{}, whole{}, floor{}, scale{}, ahead{};
    struct Side {
        T most, over;
    } heard{}, below{}, before{}, beforeBelow{}, last{}, lastBelow{};
    BiquadLanes<T> shelf{all(&Detector::b0_), all(&Detector::b1_), all(&Detector::b2_), all(&Detector::a1_), all(&Detector::a2_), all(&Detector::z1_), all(&Detector::z2_)};
    bool clips = of[0]->clip_.ceiling < 1e3 || !of[0]->clip_.straight;  // over that it is a straight wire

    explicit DetectorLanes(const std::array<Detector*, sizeof(T) / sizeof(double)>& detectors) noexcept : of(detectors) { read(); }
    ~DetectorLanes() {
        write();
        for (size_t l = 0; l < of.size(); ++l) {
            auto& d = *of[l];
            d.x1_ = at(x1, l), d.cut_ = at(cut, l), d.lag_ = at(lag, l), d.y1_ = at(y1, l), d.power_ = at(power, l), d.z1_ = at(shelf.z1, l), d.z2_ = at(shelf.z2, l);
        }
    }
    T all(double Detector::*value) const noexcept { return lanesOf<T>([&](size_t l) { return of[l]->*value; }); }
    static double at(T value, size_t l) noexcept { return laneAt(value, l); }
    // What a tick reads and moves.
    void read() noexcept {
        out = all(&Detector::out_), coupled = all(&Detector::coupled_), whole = all(&Detector::whole_), floor = all(&Detector::floor_), scale = all(&Detector::scale_), ahead = all(&Detector::ahead_),
        enough = all(&Detector::enough_), leaks = all(&Detector::leaks_);
        const auto side = [this](Detector::Heard Detector::*which) { return Side{lanesOf<T>([&](size_t l) { return (of[l]->*which).most; }), lanesOf<T>([&](size_t l) { return (of[l]->*which).over; })}; };
        heard = side(&Detector::heard_), below = side(&Detector::heardBelow_);
    }
    /// `over` is positive where the last sample ended the tick, which is then heard on its own.
    void write(T over = T{}) const noexcept {
        for (size_t l = 0; l < of.size(); ++l) {
            auto& d = *of[l];
            const auto side = [&](const Side& which) { return Detector::Heard{at(which.most, l), at(which.over, l)}; };
            d.enough_ = at(enough, l), d.out_ = at(out, l), d.coupled_ = at(coupled, l), d.whole_ = at(whole, l);
            const bool ended = at(over, l) > 0.;
            d.heard_ = side(ended ? before : heard), d.heardBelow_ = side(ended ? beforeBelow : below), d.last_ = side(last), d.lastBelow_ = side(lastBelow);
        }
    }
    /// A sample heard on its own goes to the detectors, whose step() may take from its coupling capacitors.
    void hand() const noexcept {
        for (size_t l = 0; l < of.size(); ++l) {
            auto& d = *of[l];
            d.heard_ = {at(last.most, l), at(last.over, l)};
            if (kind == Kind::band)
                d.whole_ = at(whole, l);
            if (kind == Kind::coupled)
                d.heardBelow_.most = at(lastBelow.most, l), d.out_ = at(out, l), d.coupled_ = at(coupled, l);
        }
    }
    void take() noexcept {
        if (kind == Kind::coupled)
            out = all(&Detector::out_), coupled = all(&Detector::coupled_);
    }
    /// One sample; positive where the tick has heard enough to move the gain, unless it is `alone` in its tick.
    template <bool alone = false> T hear(T sense) noexcept {
        const auto conducts = [](T over) {
            const T passes = over + 36.;  // or the diode passes nothing, as step() has it
            return alone || !any(passes) ? T{} : unlessUnder(passes, livewdf::conducts(over));
        };
        cut = low * (cut + sense - x1), x1 = sense;
        lag += high * (drive * shelf(cut) - lag);
        const T y = clips ? lanesOf<T>([&](size_t l) { return of[l]->clip_(at(lag, l)); }) : lag;
        const T step = y - y1;
        y1 = y, out = block * (out + step);
        if (kind == Kind::rectifier) {
            last.most = larger(out, -out), last.over = conducts((last.most - floor) * sharp);
        } else if (kind == Kind::coupled) {
            coupled = block * (coupled - step), last = {out, conducts((out - floor) * sharp)}, lastBelow = {coupled, conducts((coupled - floor) * sharp)};
        } else if (kind == Kind::pump) {
            const T was = coupled;
            coupled = smaller(larger(coupled, out - drop), out + drop), last.over = larger(coupled - was, was - coupled);
        } else {
            power += average * (out * out - power), last = {power, alone ? T{} : conducts(ahead + slope * overVolts(smaller(power * scale, kind == Kind::gate ? scale : T{} + 1e6)))};
            if (kind == Kind::band)
                whole += average * (sense * sense - whole);
        }
        if constexpr (alone)
            return T{};
        before = heard, heard = {larger(heard.most, last.most), heard.over + last.over};
        if (kind == Kind::coupled)
            beforeBelow = below, below = {larger(below.most, coupled), below.over + lastBelow.over};
        return larger(heard.over, below.over) - (enough += leaks);
    }
};

double greybox::Detector::operator()(double sense) noexcept {
    DetectorLanes<double>({this}).hear<true>(sense);
    heardLast();
    return step();
}

/// OutputStage of every lane at once; the clip is worked out only for a sample past its linear part.
template <class T> struct greybox::StageLanes {
    std::array<OutputStage*, sizeof(T) / sizeof(double)> of;
    int order = of[0]->clip_.order;
    double grid = of[0]->grid_;
    T up = all([](const OutputStage& s) { return linearPart(s.clip_.order) * s.clip_.up; }), down = all([](const OutputStage& s) { return linearPart(s.clip_.order) * s.clip_.down; }),
      most = all([](const OutputStage& s) { return std::max(s.clip_.up, s.clip_.down); }), volts = all([](const OutputStage& s) { return s.volts_; }),
      charge = all([](const OutputStage& s) { return s.grid_ * s.charge_; }), kept = all([](const OutputStage& s) { return s.keep_; }), pass = all([](const OutputStage& s) { return s.pass_; }),
      bias = all([](const OutputStage& s) { return s.bias_; }), in = all([](const OutputStage& s) { return s.in_; }), out = all([](const OutputStage& s) { return s.out_; });

    template <class F> T all(const F& value) const noexcept { return lanesOf<T>([&](size_t l) { return value(*of[l]); }); }
    static double linearPart(int order) noexcept { return order > 3 ? .3 : order > 2 ? .1 : 0.; }
    T clip(T x) const noexcept {
        return any(larger(x - up, -down - x)) ? lanesOf<T>([&](size_t l) { return of[l]->clip_(laneAt(x, l)); }) : x;
    }
    T operator()(T x) noexcept {
        if (order == 0)
            return x;
        if (grid == 0.) {
            const T added = clip(x) - x;
            out = smaller(larger(pass * (out + added - in), added - most), added + most), in = added;
            return x + out;
        }
        const T driven = x - bias, over = grid * driven - volts, level = clip(driven);
        bias *= kept;
        if (any(over))
            bias += charge * larger(over, T{});
        out = pass * (out + level - in), in = level;
        return out;
    }
    void keep() const noexcept {
        for (size_t l = 0; l < of.size(); ++l)
            of[l]->bias_ = laneAt(bias, l), of[l]->in_ = laneAt(in, l), of[l]->out_ = laneAt(out, l);
    }
};

void greybox::Photocell::prepare(double rate) noexcept {
    for (size_t n = 0; n < attack.size(); ++n)
        attack[n] = -std::expm1(-static_cast<double>(n) / (rate * part.attackSeconds)), release[n] = -std::expm1(-static_cast<double>(n) / (rate * part.releaseSeconds));
    span = 1. / part.brightOhms - dark, conductance = dark;
}

void greybox::OutputStage::set(const Values& p, int order, int grid, double rate) noexcept {
    clip_ = {std::exp(p[clipUp]), std::exp(p[clipDown]), order};
    grid_ = grid, volts_ = grid ? std::exp(p[gridVolts]) : 1e9;
    charge_ = -std::expm1(-1. / (rate * std::exp(p[gridCharge]))), keep_ = std::exp(-1. / (rate * std::exp(p[gridRelease])));
    pass_ = std::exp(-2. * std::numbers::pi * 2. / rate);
}

void greybox::Tone::set(const Values& p, double rate) noexcept {
    const double g = std::tan(std::numbers::pi * std::min(std::exp(p[toneHz]) / rate, .45));
    lowTo_ = std::pow(10., p[toneLow] / 20.), highTo_ = std::pow(10., p[toneHigh] / 20.), mix_ = g / (1. + g), glide_ = -std::expm1(-1. / (.01 * rate));
}

double greybox::light(std::vector<Photocell>& cells, double volts, int samples) noexcept {
    double sum = 0., lit = 0.;
    for (size_t i = 0; i < cells.size(); ++i) {
        auto& cell = cells[i];
        if (i == 0 || cell.part.gamma != cells[i - 1].part.gamma || cell.part.referenceVolts != cells[i - 1].part.referenceVolts)
            lit = volts <= 0. ? 0. : cell.part.gamma == 1. ? std::min(volts / cell.part.referenceVolts, 1.) : quickExp(cell.part.gamma * quickLog(std::min(volts / cell.part.referenceVolts, 1.)));
        const double target = cell.dark + cell.span * lit;
        sum += cell.conductance += (target > cell.conductance ? cell.attack : cell.release)[static_cast<size_t>(samples)] * (target - cell.conductance);
    }
    return sum;
}

void greybox::EnvelopeFilter::prepare(double rate) noexcept {
    const auto follows = [rate](double seconds) { return -std::expm1(-1. / (rate * seconds)); };
    range_ = 1. / (2. * rate * p[capacitance]), cut_ = p[inputCut] / rate;
    attack_ = follows(p[attack]), release_ = follows(p[release]), smoothMix_ = follows(p[smooth]);
    mixTo_ = {}, mixTo_[p[filterOn] < .5 ? 3 : static_cast<size_t>(p[mode])] = p[output];
}

double greybox::EnvelopeFilter::operator()(double x, double& led, std::vector<Photocell>& cells, double glide) noexcept {
    const auto rail = [limit = p[audioLimit]](double v) { return std::clamp(v, -limit, limit); };
    gain_ += glide * (p[gain] - gain_), damping_ += glide * (p[damping] - damping_);
    const double g = range_ * (p[shunt] + light(cells, led)), b = damping_ + g;
    const double coupled = x - dc_;
    dc_ += cut_ * gain_ * coupled;
    const double in = rail(-gain_ * coupled);
    rect_ = lite::follow(rect_, std::clamp((in >= 0. ? p[detectorUp] : -p[detectorDown]) * in - p[detectorOffset], 0., p[detectorMax]), attack_, release_);
    smooth_ += smoothMix_ * (rect_ - smooth_);
    led = std::clamp(p[driveOffset] + p[driveDirection] * smooth_, 0., p[ledLimit]);
    const double high = rail(((2. - damping_) * in + b * band_ - low_) / (1. + b * g));
    const double band = rail(band_ - g * high), low = rail(low_ - g * band);
    band_ += 2. * (band - band_), low_ += 2. * (low - low_);
    double out = 0.;
    for (size_t i = 0; const double from : {low, band, high, in})
        mix_[i] += glide * (mixTo_[i] - mix_[i]), out += mix_[i++] * from;
    return out;
}

std::pair<double, double> greybox::Cell::at(double control) const noexcept {
    const double scaled = std::clamp((control - from) * perStep, 0., static_cast<double>(last));
    const int i = std::clamp(static_cast<int>(scaled), 0, last - 1);
    const double t = scaled - i;
    return {attenuation[i] + t * (attenuation[i + 1] - attenuation[i]), sense[i] + t * (sense[i + 1] - sense[i])};
}

void greybox::Cell::integrate() {
    perStep = 1. / step, last = static_cast<int>(attenuation.size()) - 1;
    gain.clear(), area.assign(1, 0.);
    for (const double a : attenuation)
        gain.push_back(1. / a);
    for (size_t i = 1; i < gain.size(); ++i)
        area.push_back(area.back() + (gain[i - 1] + gain[i]) / 2);
    for (size_t i = 1; i < gain.size(); ++i)
        steepest = std::max(steepest, 2. * std::abs(gain[i] - gain[i - 1]) / (gain[i] + gain[i - 1]) / step);
}

double greybox::Cell::bend(double control, double swing) const noexcept {
    const auto place = [&](double volts) {
        const double scaled = (volts - from) / step;
        const size_t i = std::min(static_cast<size_t>(std::max(0., scaled)), gain.size() - 2);
        return std::pair{i, scaled - static_cast<double>(i)};
    };
    const auto upTo = [&](double volts) {
        const auto [i, t] = place(volts);
        const double inside = std::clamp(t, 0., 1.);
        return area[i] + inside * (gain[i] + inside / 2 * (gain[i + 1] - gain[i])) + (t - inside) * gain[t > 1. ? i + 1 : i];
    };
    const auto [i, t] = place(control);
    const double wide = std::max(std::abs(swing) / step, 1e-3);
    return (upTo(control + wide * step) - upTo(control - wide * step)) / (2 * wide * std::lerp(gain[i], gain[i + 1], std::clamp(t, 0., 1.)));
}

bool DynamicsLight::load(const std::string& json, double) {
    wdf::json::Value root;
    std::string error;
    if (!wdf::json::Value::parse(json, root, error) || root["format"].asString("") != "livewdf-dynamics-light")
        return false;
    DynamicsLight next;
    const auto& whole = root["whole"];
    if (whole.isObject()) {
        next.whole_ = true;
        next.fitWarped = root["fit_warped"].asBool(false);
        next.direction_ = number(whole["direction"], 1.);
        next.dry_ = number(whole["dry"], 0.);
        next.tickMoves_ = number(whole["tick_moves"], next.tickMoves_);
        next.clipFirst_ = whole["clip_before_makeup"].asBool(false), next.inputOrder_ = std::clamp(whole["input_clip_order"].asInt(0), 0, 4);
        next.inputClipFirst_ = whole["input_clip_before_level"].asBool(false), next.inputClipBehind_ = whole["input_clip_behind_element"].asBool(false);
        next.clipOrder_ = std::clamp(whole["clip_order"].asInt(0), 0, 4), next.grid_ = std::clamp(whole["clip_grid"].asInt(0), -1, 1);
        for (const auto& control : whole["controls"].arrVal)
            next.controls.push_back({control["name"].asString(""), control["throws"].asInt(0), number(control["default"], 0.),
                                     static_cast<float>(number(control["default"], 0.)), control["taper"].asString("Linear"),
                                     number(control["taper_mid"], 0.)});
        if (const auto& bypass = whole["bypass"]; bypass.isObject()) {
            next.bypass_ = next.switchKnobIndex(bypass["switch"].asString(""), bypass["throws"].asInt(0));
            next.bypassThrow_ = bypass["throw"].asInt(0), next.bypassGain_ = number(bypass["gain"], 1.);
        }
        const auto read = [&](const wdf::json::Value& from, Sidechain& side) {
            side.direction = number(from["direction"], 0.);
            side.kind = static_cast<greybox::Kind>(std::ranges::find(greybox::kinds, from["detector"].asString("rectifier")) - std::begin(greybox::kinds));
            if (side.kind > greybox::Kind::band)
                return false;
            if (side.kind == greybox::Kind::gate && root["version"].asInt(0) < 3)  // its level counted from shut, not from open
                return false;
            for (size_t p = 0; p < greybox::count; ++p) {
                const auto& entry = from["parameters"][greybox::names[p]];
                side.base[p] = number(entry["base"], 0.);
                for (size_t c = 0; c < next.controls.size(); ++c) {
                    Curve curve{p, c, {}, {}};
                    for (const auto& v : entry["curves"][next.controls[c].name].arrVal)
                        curve.values.push_back(number(v, 0.));
                    const auto& law = entry["laws"][next.controls[c].name].arrVal;
                    if (law.size() == 3)
                        curve.law = {number(law[0], 0.), number(law[1], 1.), number(law[2], 0.)};
                    else if (curve.values.empty())
                        continue;
                    else if (curve.values.size() < 2 || (next.controls[c].throws > 0 && curve.values.size() != static_cast<size_t>(next.controls[c].throws)))
                        return false;
                    next.toned_ = next.toned_ || p == greybox::toneLow || p == greybox::toneHigh;
                    side.curves.push_back(std::move(curve));
                }
            }
            return true;
        };
        next.twoSidechains_ = whole["second"].isObject();
        if (!read(whole, next.first_) || (next.twoSidechains_ && !read(whole["second"], next.second_)))
            return false;
        for (const auto& cell : whole["photocells"].arrVal) {
            auto& photo = next.photocells_.emplace_back();
            photo.part.brightOhms = number(cell["bright_ohms"], 4000.), photo.part.referenceVolts = number(cell["reference_v"], 1.);
            photo.part.gamma = number(cell["gamma"], 1.), photo.part.attackSeconds = number(cell["attack_s"], .002);
            photo.part.releaseSeconds = number(cell["release_s"], .02), photo.dark = 1. / number(cell["dark_ohms"], 1e7);
        }
        if (const auto& filter = whole["filter"]; filter.isObject()) {
            auto& laws = next.filter_.emplace().laws;
            for (size_t p = 0; p < laws.size(); ++p) {
                const auto& entry = filter[greybox::EnvelopeFilter::names[p]];
                const auto control = std::ranges::find(next.controls, entry["control"].asString(""), &Control::name);
                for (const auto& v : entry["values"].arrVal)
                    laws[p].values.push_back(number(v, 0.));
                laws[p].control = control == next.controls.end() ? -1 : static_cast<int>(control - next.controls.begin());
                const size_t values = laws[p].values.size();
                if (laws[p].control < 0 ? values != 1 : control->throws > 0 ? values != static_cast<size_t>(control->throws) : values < 2)
                    return false;
            }
        }
        for (const auto& table : whole["cells"].arrVal) {
            greybox::Cell cell{number(table["from"], 0.), number(table["step"], 1.), {}, {}};
            for (const auto& v : table["attenuation"].arrVal)
                cell.attenuation.push_back(number(v, 1.));
            for (const auto& v : table["sense"].arrVal)
                cell.sense.push_back(number(v, 1.));
            if (cell.attenuation.size() < 2 || cell.sense.size() != cell.attenuation.size())
                return false;
            cell.integrate();
            next.steepest_ = std::max(next.steepest_, cell.steepest);
            next.cells_.push_back(std::move(cell));
        }
        next.valve_ = number(whole["valve"], 0.);
        next.cellSwitch_ = next.cells_.size() > 1 ? static_cast<int>(std::ranges::find(next.controls, whole["cell_switch"].asString(""), &Control::name) - next.controls.begin()) : -1;
        if ((next.cells_.empty() && !next.filter_) || (next.cellSwitch_ >= 0 && (static_cast<size_t>(next.cellSwitch_) == next.controls.size() ||
                                                              next.controls[static_cast<size_t>(next.cellSwitch_)].throws != static_cast<int>(next.cells_.size()))))
            return false;
        for (const auto& [shape, name] : {std::pair{&next.preShape_, "pre"}, {&next.lowShape_, "low"}, {&next.postShape_, "post"}})
            for (size_t i = 0; i < 5; ++i)
                (*shape)[i] = number(whole[name].arrVal.size() == 5 ? whole[name].arrVal[i] : wdf::json::Value{}, (*shape)[i]);
        if (!next.cells_.empty()) {
            const auto fitted = next.valuesOf(next.first_);
            const auto at = next.cellSwitch_ < 0 ? 0 : std::lround(next.controls[static_cast<size_t>(next.cellSwitch_)].position * static_cast<float>(next.cells_.size() - 1));
            double dark = 0.;
            for (const auto& photo : next.photocells_)
                dark += photo.dark;
            const auto [attenuation, share] = next.cells_[static_cast<size_t>(at)].at(next.photocells_.empty() ? fitted[greybox::rest] : dark);
            const auto& [low, band, high, hz, q] = next.preShape_;
            const std::complex<double> s{0., 1000. / hz};
            next.restSense_ = std::abs((low + band * s / q + high * s * s) / (1. + s / q + s * s)) * std::pow(10., fitted[greybox::preDb] / 20.) * share / attenuation;
        }
        *this = std::move(next);
        return true;
    }
    for (const auto& id : root["removed"].arrVal)
        next.removed.push_back(id.asString(""));
    next.controlPart = root["control"]["part"].asString("");
    next.controlPin = root["control"]["pin"].asInt(0);
    next.sensePart = root["sense"]["part"].asString("");
    next.sensePin = root["sense"]["pin"].asInt(0);
    next.highPassHz_ = number(root["highpass"]["hz"], 30.);
    next.highPassQ_ = number(root["highpass"]["q"], .707);
    next.peakHz_ = number(root["peak"]["hz"], 1000.);
    next.peakQ_ = number(root["peak"]["q"], .7);
    next.clip_ = number(root["clip_volts"], 1.);
    next.diode_ = number(root["diode_volts"], .6);
    next.sharpness_ = number(root["diode_sharpness"], 20.);
    next.quiescent_ = number(root["quiescent_volts"], 0.);
    for (const auto& knot : root["knots"].arrVal)
        next.knots_.push_back(number(knot, 0.));
    for (const auto& slope : root["slopes"].arrVal)
        next.slopes_.push_back(number(slope, 0.));
    for (size_t law = 0; law < next.laws_.size(); ++law) {
        const auto& entry = root[std::array{"attack", "release", "gain", "peak_gain", "quiescent"}[law]];
        const auto& values = entry["values"].arrVal;
        // A knob that moves the control's resting volts (the CS-3 Sustain) is optional; without it they stay put.
        if (law == 4 && values.empty()) {
            next.laws_[law].values[0] = next.quiescent_;
            continue;
        }
        if (values.empty() || values.size() > static_cast<size_t>(tablePoints))
            return false;
        auto& target = next.laws_[law];
        target.knob = entry["knob"].asString("");
        target.points = static_cast<int>(values.size());
        for (int i = 0; i < target.points; ++i)
            target.values[static_cast<size_t>(i)] = std::max(number(values[static_cast<size_t>(i)], 1.), law == 4 ? -1.e9 : 1.e-7);
    }
    if (next.removed.empty() || next.controlPart.empty() || next.sensePart.empty() || next.knots_.size() != next.slopes_.size()
        || next.clip_ <= 0.)
        return false;
    *this = std::move(next);
    return true;
}

void DynamicsLight::prepare(double sampleRate) noexcept {
    rate_ = sampleRate;
    design(highPass_.b0, highPass_.b1, highPass_.b2, highPass_.a1, highPass_.a2, true, highPassHz_, highPassQ_, 0., rate_);
    for (auto [shape, biquad] : {std::pair{&preShape_, &pre_}, {&lowShape_, &low_}, {&postShape_, &post_}}) {
        const auto c = greybox::analog(*shape, rate_);
        std::tie(biquad->b0, biquad->b1, biquad->b2, biquad->a1, biquad->a2) = std::tuple{c[0], c[1], c[2], c[3], c[4]};
        biquad->wire = biquad->inBand(rate_);
    }
    dirty_ = true;
    whole_ ? reset() : update();
}

greybox::Values DynamicsLight::valuesOf(const Sidechain& side) const noexcept {
    auto values = side.base;
    for (const auto& curve : side.curves) {
        const auto& control = controls[curve.control];
        values[curve.parameter] += curve.values.empty() ? curve.law.at(control.fraction(control.position), control.fraction(control.defaultPosition))
                                                        : curveAt(curve.values, control, control.position);
    }
    if (side.kind == greybox::Kind::gate)
        greybox::keepOpenEnd(values, side.base[greybox::rest], side.direction == 0. ? direction_ : side.direction);
    return values;
}

void DynamicsLight::update() noexcept {
    if (whole_) {
        using namespace greybox;
        restGlide_ += parameters[rest];
        parameters = valuesOf(first_);
        restGlide_ -= parameters[rest];
        const double reach = photocells_.empty() ? tickMoves_ / steepest_ : .05 * photocells_[0].part.referenceVolts;
        detector_.set(parameters, direction_, first_.kind, rate_, reach);
        if (twoSidechains_) {
            auto second = valuesOf(second_);
            if (second_.direction == 0.)
                second[rest] = parameters[rest];
            secondDetector_.set(second, second_.direction == 0. ? direction_ : second_.direction, second_.kind, rate_, reach);
        }
        preTarget_ = std::pow(10., parameters[preDb] / 20.), makeupTarget_ = std::pow(10., parameters[makeupDb] / 20.);
        dryTarget_ = dry_ * std::pow(10., parameters[dryDb] / 20.);
        outputStage_.set(parameters, clipOrder_, grid_, rate_), tone_.set(parameters, rate_);
        inputClip_ = {std::exp(parameters[inputUp]), std::exp(parameters[inputDown]), inputOrder_};
        if (filter_) {
            for (size_t p = 0; p < filter_->laws.size(); ++p) {
                const auto& [control, values] = filter_->laws[p];
                filter_->p[p] = control < 0 ? values[0] : curveAt(values, controls[static_cast<size_t>(control)], controls[static_cast<size_t>(control)].position);
            }
            filter_->prepare(rate_);
        }
        dirty_ = false;
        return;
    }
    attackMix_ = -std::expm1(-1. / (rate_ * laws_[0].at()));
    releaseMix_ = -std::expm1(-1. / (rate_ * laws_[1].at()));
    gain_ = laws_[2].at();
    quiescent_ = laws_[4].at();
    design(peak_.b0, peak_.b1, peak_.b2, peak_.a1, peak_.a2, false, peakHz_, peakQ_, 20. * std::log10(laws_[3].at()), rate_);
}

void DynamicsLight::reset() noexcept {
    highPass_.z1 = highPass_.z2 = peak_.z1 = peak_.z2 = level_ = sense = 0.;
    settled_ = false;
    pre_.z1 = pre_.z2 = low_.z1 = low_.z2 = post_.z1 = post_.z2 = 0.;
    if (!whole_)
        return;
    detector_ = secondDetector_ = {}, outputStage_.reset(), preGain_ = 0.;
    for (auto& cell : photocells_)
        cell.prepare(rate_);
    update();
    tone_.reset();
    control_ = photocells_.empty() ? parameters[greybox::rest] : greybox::light(photocells_, 0.);
    if (filter_)
        filter_->reset(), control_ = filter_->rest();
}

int DynamicsLight::knobIndex(const std::string& name) const noexcept {
    if (whole_) {
        const auto control = std::ranges::find(controls, name, &Control::name);
        return control != controls.end() && control->throws == 0 ? static_cast<int>(control - controls.begin()) : -1;
    }
    const auto law = std::ranges::find(laws_, name, &Law::knob);
    return !name.empty() && law != laws_.end() ? static_cast<int>(law - laws_.begin()) : -1;
}

int DynamicsLight::switchKnobIndex(const std::string& name, int throws) const noexcept {
    if (whole_) {
        const auto control = std::ranges::find(controls, name, &Control::name);
        return control != controls.end() && control->throws == throws ? static_cast<int>(control - controls.begin()) : -1;
    }
    const int law = knobIndex(name);
    return law >= 0 && laws_[static_cast<size_t>(law)].points == throws ? law : -1;
}

void DynamicsLight::setKnob(int index, float position) noexcept {
    if (whole_) {
        auto& control = controls[static_cast<size_t>(index)];
        dirty_ = dirty_ || control.position != position;
        control.position = position;
        return;
    }
    laws_[static_cast<size_t>(index)].position = position;
    update();
}

bool DynamicsLight::bypassed() const noexcept {
    return bypass_ >= 0 && std::lround(controls[static_cast<size_t>(bypass_)].position * static_cast<float>(controls[static_cast<size_t>(bypass_)].throws - 1)) == bypassThrow_;
}

void DynamicsLight::begin() noexcept {
    const bool moved = std::exchange(dirty_, false);
    if (moved)
        update();
    const size_t cell = cellSwitch_ < 0 ? 0 : static_cast<size_t>(std::lround(controls[static_cast<size_t>(cellSwitch_)].position * static_cast<float>(cells_.size() - 1)));
    const bool fresh = preGain_ <= 0.;
    if (fresh)
        cell_ = cell, cellMix_ = 1., bypassMix_ = bypassed() ? 1. : 0., preGain_ = preTarget_, makeup_ = makeupTarget_, dryGain_ = dryTarget_, restGlide_ = 0.;
    if (fresh)
        every_ = 1, tickAt_ = 0, late_ = 0.;
    else if (moved)
        fall();
    for (auto [level, target] : {std::pair{&preGain_, preTarget_}, {&makeup_, makeupTarget_}, {&dryGain_, dryTarget_}})
        if (std::abs(target - *level) <= 1e-7 * std::abs(target))
            *level = target;
    glide_ = -std::expm1(-1. / (.01 * rate_));  // a turned knob steps the levels and the rest volts once a block, which would buzz
    if (cell != cell_ && cellMix_ >= 1.)  // a throw during the glide waits for its end
        cellFrom_ = cell_, cell_ = cell, cellMix_ = 0.;
}

inline double DynamicsLight::listen(int samples) noexcept {
    const auto volts = [samples](greybox::Detector& detector) { return samples == 1 ? detector.step() : detector.tick(samples); };
    double control = volts(detector_);
    if (twoSidechains_)
        control = direction_ > 0. ? std::max(control, volts(secondDetector_)) : std::min(control, volts(secondDetector_));
    control += restGlide_ *= 1. - glide_ * samples;
    return photocells_.empty() ? control : greybox::light(photocells_, control, samples);
}

inline std::pair<double, double> DynamicsLight::element(int heard) noexcept {
    auto [attenuation, share] = cells_[cell_].at(control_);
    double gain = 1. / attenuation;
    if (cellMix_ < 1.) {
        cellMix_ = std::min(cellMix_ + glide_ * heard, 1.);
        const auto [attenuationBefore, shareBefore] = cells_[cellFrom_].at(control_);
        gain += (1. - cellMix_) * (1. / attenuationBefore - gain), share += (1. - cellMix_) * (shareBefore - share);
    }
    return {gain, inputClipBehind_ || valve_ > 0. ? share : gain * share};
}

void DynamicsLight::fall() noexcept {
    if (const int heard = std::exchange(tickAt_, 0); std::exchange(every_, 1) > 1)
        late_ = gainLine_.from + gainLine_.step * heard - element(heard).first;
}

void DynamicsLight::aim(int next) noexcept {
    const int heard = std::exchange(tickAt_, 0);
    every_ = next, detector_.aim();
    if (twoSidechains_)
        secondDetector_.aim();
    const auto [gain, share] = element(heard);
    gainLine_.to(gain, heard, every_), senseLine_.to(share, heard, every_), controlLine_.to(control_, heard, every_);
}

inline int DynamicsLight::move(std::span<DynamicsLight* const> lanes, int samples) noexcept {
    const auto& a = *lanes[0];
    const double rest = a.photocells_.empty() ? a.parameters[greybox::rest] : 0.;
    double furthest = lanes[0]->listen(samples);
    for (auto* lane : lanes.subspan(1))  // linked detectors diode-OR into one
        if (const double control = lane->listen(samples); std::abs(control - rest) >= std::abs(furthest - rest))
            furthest = control;
    // A release moves the gain without a charge, and photocells go on brightening long after the volts have settled.
    const double moved = std::abs(furthest - a.control_) * a.steepest_, much = 1.5 * a.tickMoves_ * (a.photocells_.empty() ? 1. : a.steepest_ * a.control_);
    for (auto* lane : lanes)
        lane->control_ = furthest;
    if (a.every_ == 1)  // a tick of two costs more than its samples one by one
        return moved > .25 * much ? 1 : std::min(4, greybox::longestTick);
    return moved > much ? (a.every_ > 4 ? 4 : 1) : moved > .5 * much ? a.every_ : greybox::longestTick;
}

void DynamicsLight::endTick(std::span<DynamicsLight* const> lanes, bool enough) noexcept {
    const int samples = lanes[0]->tickAt_;
    if (enough) {
        if (samples > 1)
            move(lanes, samples - 1);
        for (auto* lane : lanes)
            lane->fall(), lane->detector_.heardLast(), lane->secondDetector_.heardLast();
        move(lanes, 1);
        return;
    }
    const int next = move(lanes, samples);
    for (auto* lane : lanes)
        next == 1 ? lane->fall() : lane->aim(next);
}

template <class T, bool linked>
void DynamicsLight::playTicks(const std::array<DynamicsLight*, sizeof(T) / sizeof(double)>& lanes, const std::array<float*, sizeof(T) / sizeof(double)>& samples,
                              int frames, const Key& key) noexcept {
    auto& a = *lanes[0];
    constexpr size_t together = linked ? 1 : sizeof(T) / sizeof(double);  // ticks: linked lanes share theirs
    const auto each = [&](const auto& tick) {
        for (size_t l = 0; l < together; ++l)
            tick(l, std::span<DynamicsLight* const>(lanes).subspan(l, lanes.size() / together));
    };
    const auto count = [&](int length) { return std::ranges::count(std::span(lanes).first(together), length, &DynamicsLight::every_); };
    const auto at = [](T value, size_t l) { return laneAt(value, l); };
    const auto all = [&](const auto& value) { return lanesOf<T>([&](size_t l) { return static_cast<double>(value(*lanes[l])); }); };
    const auto biquad = [&](Biquad DynamicsLight::*which) {
        const auto one = [&](double Biquad::*value) { return all([&](DynamicsLight& lane) { return lane.*which.*value; }); };
        const bool wire = (a.*which).wire != 0.;
        return BiquadLanes<T>{one(wire ? &Biquad::wire : &Biquad::b0), one(&Biquad::b1), one(&Biquad::b2), one(&Biquad::a1), one(&Biquad::a2), one(&Biquad::z1), one(&Biquad::z2), wire};
    };
    const auto keep = [&](const BiquadLanes<T>& from, Biquad DynamicsLight::*which) {
        for (size_t l = 0; l < lanes.size(); ++l)
            (lanes[l]->*which).z1 = at(from.z1, l), (lanes[l]->*which).z2 = at(from.z2, l);
    };
    // A level on its way to where a knob put it, sample by sample; a constant once there.
    struct Glide {
        T now, to;
        double mix;
        T operator()() noexcept { return mix == 0. ? to : now += mix * (to - now); }
    };
    const auto glide = [&](double DynamicsLight::*level, double DynamicsLight::*target) {
        const bool there = std::ranges::all_of(lanes, [&](DynamicsLight* lane) { return lane->*target == lane->*level; });
        return Glide{all([&](DynamicsLight& lane) { return lane.*level; }), all([&](DynamicsLight& lane) { return lane.*target; }), there ? 0. : a.glide_};
    };
    const auto keepLevel = [&](const Glide& from, double DynamicsLight::*level) {
        for (size_t l = 0; l < lanes.size(); ++l)
            lanes[l]->*level = at(from.now, l);
    };
    const auto detectors = [&](greybox::Detector DynamicsLight::*which) {
        std::array<greybox::Detector*, sizeof(T) / sizeof(double)> of;
        for (size_t l = 0; l < lanes.size(); ++l)
            of[l] = &(lanes[l]->*which);
        return of;
    };
    auto pre = biquad(&DynamicsLight::pre_), low = biquad(&DynamicsLight::low_), post = biquad(&DynamicsLight::post_);
    {
        greybox::DetectorLanes<T> first(detectors(&DynamicsLight::detector_));
        std::optional<greybox::DetectorLanes<T>> second;
        if (a.twoSidechains_)
            second.emplace(detectors(&DynamicsLight::secondDetector_));
        std::array<greybox::OutputStage*, sizeof(T) / sizeof(double)> stages;
        for (size_t l = 0; l < lanes.size(); ++l)
            stages[l] = &lanes[l]->outputStage_;
        greybox::StageLanes<T> stage{stages};
        const bool dried = std::ranges::any_of(lanes, [](DynamicsLight* lane) { return lane->dryTarget_ != 0. || lane->dryGain_ != 0.; });
        auto level = glide(&DynamicsLight::preGain_, &DynamicsLight::preTarget_), makeUp = glide(&DynamicsLight::makeup_, &DynamicsLight::makeupTarget_),
             dryLevel = glide(&DynamicsLight::dryGain_, &DynamicsLight::dryTarget_);
        // What is in front of the element and behind it plays in the time the detector waits for its own last sample.
        const bool clips = a.inputOrder_ > 0 && !a.inputClipBehind_;
        const auto clipped = [&](T x) { return clips ? lanesOf<T>([&](size_t l) { return lanes[l]->inputClip_(at(x, l)); }) : x; };
        T dry{};
        const auto enter = [&](int i) {
            dry = lanesOf<T>([&](size_t l) { return static_cast<double>(samples[l][i]); });
            const T x = pre(dry);
            return a.inputClipFirst_ ? clipped(x) * level() : clipped(x * level());
        };
        const auto leave = [&](int i, T s) {
            const auto withMakeUp = [&](T wet) { return dried ? makeUp() * wet + dryLevel() * dry : makeUp() * wet; };
            const T shaped = post(low(a.clipFirst_ ? withMakeUp(stage(s)) : stage(withMakeUp(s))));
            for (size_t l = 0; l < lanes.size(); ++l)
                samples[l][i] = static_cast<float>(a.toned_ ? lanes[l]->tone_(at(shaped, l)) : at(shaped, l));
        };
        const bool behind = a.inputClipBehind_ || a.valve_ > 0.;
        const auto played = [&](T in, T gain, const auto& control) {
            const T s = in * gain;
            return !behind ? s : lanesOf<T>([&](size_t l) {
                const auto& lane = *lanes[l];
                const double bent = lane.valve_ > 0. ? at(s, l) * lane.cells_[lane.cell_].bend(control(l), lane.valve_ * at(in, l)) : at(s, l);
                return lane.inputClipBehind_ ? lane.inputClip_(bent) : bent;
            });
        };
        const auto heard = [&](int i, T sense) {
            return key.samples[0] == nullptr ? sense : lanesOf<T>([&](size_t l) { return key.level * static_cast<double>(key.samples[l][i]); });
        };
        const auto handAll = [&] { first.hand(); if (second) second->hand(); };
        const auto takeAll = [&] { first.take(); if (second) second->take(); };
        const auto writeAll = [&](T over) { first.write(over); if (second) second->write(over); };
        const auto readAll = [&] { first.read(); if (second) second->read(); };
        std::array<std::pair<double, double>, sizeof(T) / sizeof(double)> now;  // of the lanes that play sample by sample
        std::array<double, sizeof(T) / sizeof(double)> control;
        const auto look = [&](size_t l) { now[l] = linked && l > 0 && a.cellMix_ >= 1. ? now[0] : lanes[l]->element(1), control[l] = lanes[l]->control_; };
        const auto late = [&](size_t l) { return now[l].first + (lanes[l]->late_ *= .85); };
        const auto startTick = [&](size_t l, int next) {
            lanes[l]->gainLine_ = {now[l].first + lanes[l]->late_, 0.}, lanes[l]->senseLine_ = {now[l].second, 0.}, lanes[l]->controlLine_ = {control[l], 0.}, lanes[l]->aim(next);
        };
        for (int from = 0, m; from < frames; from += m) {
            const auto singles = count(1);
            if (singles == static_cast<std::ptrdiff_t>(together)) {  // while the gain moves this fast each sample is played on its own, without a tick's lines and levels
                for (m = 0; from + m < frames && count(1) == singles; ++m) {
                    for (size_t l = 0; l < lanes.size(); ++l)
                        look(l);
                    const T in = enter(from + m), s = played(in, lanesOf<T>(late), [&](size_t l) { return control[l]; });
                    const T sense = heard(from + m, (behind ? s : in) * lanesOf<T>([&](size_t l) { return now[l].second; }));
                    first.template hear<true>(sense);
                    if (second)
                        second->template hear<true>(sense);
                    handAll();
                    each([](size_t, auto tick) { tick[0]->every_ = move(tick, 1); });
                    leave(from + m, s);
                    takeAll();
                }
                if (count(1) == singles)
                    continue;
                writeAll(T{});
                each([&](size_t l, auto tick) {
                    for (const int next = tick[0]->every_; next > 1 && l < lanes.size(); l += together)
                        startTick(l, next);
                });
                readAll();
                continue;
            }
            const bool mixed = !linked && singles > 0;
            const size_t single = !mixed ? lanes.size() : a.every_ == 1 ? 0 : 1;  // the lane that still plays sample by sample beside the other's tick
            m = frames - from;
            each([&](size_t l, auto tick) { m = l == single ? m : std::min(m, tick[0]->every_ - tick[0]->tickAt_); });
            const auto line = [&](Line DynamicsLight::*which) {
                return std::pair{all([&](DynamicsLight& lane) { return (lane.*which).from; }), all([&](DynamicsLight& lane) { return (lane.*which).step; })};
            };
            const auto [gain, gainStep] = line(&DynamicsLight::gainLine_);
            const auto [share, shareStep] = line(&DynamicsLight::senseLine_);
            T place = all([](DynamicsLight& lane) { return lane.tickAt_; }), over{};
            int i = 0;
            bool ends = false;
            while (i < m && !ends) {
                place += T{} + 1.;
                T gainNow = gain + gainStep * place, shareNow = share + shareStep * place;
                if (mixed) {
                    look(single);
                    gainNow = lanesOf<T>([&](size_t l) { return l == single ? late(l) : at(gainNow, l); }), shareNow = lanesOf<T>([&](size_t l) { return l == single ? now[l].second : at(shareNow, l); });
                }
                const T in = enter(from + i), s = played(in, gainNow, [&](size_t l) { return l == single ? control[l] : lanes[l]->controlLine_.from + lanes[l]->controlLine_.step * at(place, l); });
                const T sense = heard(from + i, (behind ? s : in) * shareNow);
                over = first.hear(sense);
                if (second)
                    over = larger(over, second->hear(sense));
                if (mixed) {
                    over = lanesOf<T>([&](size_t l) { return l == single ? 0. : at(over, l); });
                    handAll();
                    ends = (lanes[single]->every_ = move(std::span(lanes).subspan(single, 1), 1)) > 1;
                    takeAll();
                }
                ends = ends || any(over);
                leave(from + i++, s);
            }
            m = i;
            if constexpr (linked)
                over = T{} + larger(at(over, 0), at(over, lanes.size() - 1));
            for (size_t l = 0; l < lanes.size(); ++l)
                if (l != single)
                    lanes[l]->tickAt_ += m, ends = ends || lanes[l]->tickAt_ >= lanes[l]->every_;
            if (!ends)
                continue;
            writeAll(over);
            each([&](size_t l, auto tick) {
                if (const int next = tick[0]->every_; l == single && next > 1)
                    startTick(l, next);
                else if (l != single && (at(over, l) > 0. || tick[0]->tickAt_ >= next))
                    endTick(tick, at(over, l) > 0.);
            });
            readAll();
        }
        stage.keep();
        keepLevel(level, &DynamicsLight::preGain_), keepLevel(makeUp, &DynamicsLight::makeup_), keepLevel(dryLevel, &DynamicsLight::dryGain_);
    }
    keep(pre, &DynamicsLight::pre_), keep(low, &DynamicsLight::low_), keep(post, &DynamicsLight::post_);
}

void DynamicsLight::end(float* samples, int frames) noexcept {
    // A bad host sample would stay in the filters and mute the device for good.
    if (frames > 0 && !(detector_.finite() && secondDetector_.finite() && std::isfinite(control_ + samples[frames - 1])))
        reset(), std::fill_n(samples, frames, 0.f);
}

std::optional<CompressorCurve> DynamicsLight::curve(double input, double output, const std::atomic<bool>& cancelled) {
    CompressorCurve curve;
    // Rising levels, each on from the last until 50 ms of it no longer differ, so a slow detector has little left to charge.
    std::vector<float> tone(static_cast<size_t>(std::lround(.05 * rate_)));
    long sample = 0;
    for (int i = 0; i < CompressorCurve::points; ++i) {
        curve.inDb[i] = static_cast<float>(-60. + 72. * i / (CompressorCurve::points - 1));
        const double peak = input * std::pow(10., curve.inDb[i] / 20.);
        double last = 1e9, now = 0.;
        for (int run = 0, still = 0; run < 60 && still < 3; ++run) {
            if (cancelled)
                return std::nullopt;
            for (auto& s : tone)
                s = static_cast<float>(peak * std::sin(2000. * std::numbers::pi * static_cast<double>(sample++) / rate_));
            processWhole(tone.data(), static_cast<int>(tone.size()));
            double sum = 0., square = 0.;
            for (const double s : tone)
                sum += s, square += s * s;
            const double n = static_cast<double>(tone.size());
            now = 10. * std::log10(2. * (square / n - sum / n * (sum / n)) + 1e-20);
            still = std::abs(now - last) < .002 ? still + 1 : 0;
            last = now;
        }
        curve.outDb[i] = static_cast<float>(now + 20. * std::log10(output));
    }
    // In each direction the detector's stages follow one another, so its slowest leads; a second cell or capacitor stretches it.
    const auto seconds = [this](greybox::Param p) { return std::exp(parameters[p]); };
    const double averaging = first_.kind == greybox::Kind::rectifier || first_.kind == greybox::Kind::pump ? 0. : seconds(greybox::average);
    std::array attack{std::max(seconds(greybox::attack), averaging), 0.}, release{std::max(seconds(greybox::release), averaging), 0.};
    attack[1] = attack[0], release[1] = std::max(release[0], parameters[greybox::coupling] > .05 ? seconds(greybox::memory) : 0.);
    if (!photocells_.empty()) {
        const auto [quick, slow] = std::ranges::minmax(photocells_, {}, [](const auto& cell) { return cell.part.releaseSeconds; });
        attack = {std::max(attack[0], quick.part.attackSeconds), std::max(attack[1], slow.part.attackSeconds)};
        release = {std::max(release[0], quick.part.releaseSeconds), std::max(release[1], slow.part.releaseSeconds)};
    }
    for (size_t i = 0; i < 2; ++i)
        curve.attackMs[i] = static_cast<float>(1000. * attack[i]), curve.releaseMs[i] = static_cast<float>(1000. * release[i]);
    return curve;
}

void DynamicsLight::processWhole(float* samples, int frames, DynamicsLight* twin, float* twinSamples, const Key& key) noexcept {
    if (const std::array lanes{this, twin}; tickAt_ > 0 && (dirty_ || (twin != nullptr && twin->dirty_)))  // what it heard was measured by the old knobs
        endTick(std::span(lanes).first(twin != nullptr ? 2 : 1), false);
    begin();
    if (twin != nullptr) {
        twin->begin();
        if (twin->every_ != every_ || twin->tickAt_ != tickAt_)  // just linked, or only one knob moved
            fall(), twin->fall();
    }
    const bool bypass = bypassed();
    if (bypass && bypassMix_ >= 1.) {
        for (int n = 0; n < frames; ++n) {
            samples[n] *= static_cast<float>(bypassGain_);
            if (twin != nullptr)
                twinSamples[n] *= static_cast<float>(bypassGain_);
        }
        return;
    }
    const double rest = filter_ ? filter_->rest() : photocells_.empty() ? parameters[greybox::rest] : 0.;
    if (!filter_) {
        std::array<float, greybox::longestTick> dry, twinDry;
        for (int done = 0, n; done < frames; done += n) {
            const bool blends = bypass || bypassMix_ > 0.;
            n = blends ? std::min(greybox::longestTick, frames - done) : frames - done;
            if (blends)
                std::copy_n(samples + done, n, dry.begin()), std::copy_n(twin ? twinSamples + done : samples + done, n, twinDry.begin());
            auto now = key;
            for (auto& lane : now.samples)
                lane = lane ? lane + done : nullptr;
            twin ? playTicks<Pair, true>({this, twin}, {samples + done, twinSamples + done}, n, now) : playTicks<double, true>({this}, {samples + done}, n, now);
            for (int i = 0; blends && i < n; ++i) {
                const float mix = static_cast<float>(bypassMix_ = std::clamp(bypassMix_ + (bypass ? glide_ : -glide_), 0., 1.));
                const auto blend = [&](float& wet, float in) { wet += mix * (in * static_cast<float>(bypassGain_) - wet); };
                blend(samples[done + i], dry[static_cast<size_t>(i)]);
                if (twin != nullptr)
                    blend(twinSamples[done + i], twinDry[static_cast<size_t>(i)]), twin->bypassMix_ = bypassMix_;
            }
        }
    }
    for (int n = 0; filter_ && n < frames; ++n) {
        const float mix = static_cast<float>(bypassMix_ = std::clamp(bypassMix_ + (bypass ? glide_ : -glide_), 0., 1.));
        const auto blend = [&](float dry, float wet) { return mix > 0.f ? wet + mix * (dry * static_cast<float>(bypassGain_) - wet) : wet; };
        samples[n] = blend(samples[n], static_cast<float>((*filter_)(samples[n], control_, photocells_, glide_)));
        if (twin != nullptr) {
            twinSamples[n] = blend(twinSamples[n], static_cast<float>((*twin->filter_)(twinSamples[n], twin->control_, twin->photocells_, twin->glide_)));
            twin->bypassMix_ = bypassMix_;
            control_ = twin->control_ = std::abs(twin->control_ - rest) > std::abs(control_ - rest) ? twin->control_ : control_;
        }
    }
    end(samples, frames);
    if (twin != nullptr)
        twin->end(twinSamples, frames);
}

void DynamicsLight::processApart(float* samples, int frames, DynamicsLight& twin, float* twinSamples, const Key& key) noexcept {
    const std::array lanes{this, &twin};
    if (std::ranges::any_of(lanes, [](const DynamicsLight* lane) { return lane->filter_ || lane->bypassed() || lane->bypassMix_ > 0.; }))
        return processWhole(samples, frames, nullptr, nullptr, key), twin.processWhole(twinSamples, frames, nullptr, nullptr, {{key.samples[1], nullptr}, key.level});
    for (auto* lane : lanes) {
        if (lane->tickAt_ > 0 && lane->dirty_)
            endTick({&lane, 1}, false);
        lane->begin();
    }
    playTicks<Pair, false>(lanes, {samples, twinSamples}, frames, key);
    end(samples, frames), twin.end(twinSamples, frames);
}

// The state a biquad holds after a constant input forever.
double DynamicsLight::Biquad::settle(double x) noexcept {
    const double y = (b0 + b1 + b2) / (1. + a1 + a2) * x;
    z2 = b2 * x - a2 * y;
    z1 = b1 * x - a1 * y + z2;
    return y;
}

double DynamicsLight::rectify(double input) noexcept {
    // The sense pin starts at its operating point, not at zero: settle the filters there so the first samples
    // do not read a step and open the gain element before anything plays.
    if (!settled_ && input != 0.) {
        peak_.settle(highPass_.settle(input));
        settled_ = true;
    }
    const double driven = gain_ * peak_.process(highPass_.process(input));
    const double clipped = clip_ * quickTanh(driven / clip_);
    const double over = (std::sqrt(clipped * clipped + 1.e-8) - diode_) * sharpness_;
    return (over > 30. ? over : quickLog(1. + quickExp(over))) / sharpness_;
}

double DynamicsLight::follow(double rectified) noexcept {
    level_ = lite::follow(level_, rectified, attackMix_, releaseMix_);
    return controlAt(level_);
}

double DynamicsLight::controlAt(double level) const noexcept {
    double control = quiescent_;
    for (size_t j = 0; j < knots_.size(); ++j) {
        const double width = j + 1 < knots_.size() ? knots_[j + 1] - knots_[j] : 1.e300;
        control += slopes_[j] * std::clamp(level - knots_[j], 0., width);
    }
    return control;
}

} // namespace livewdf
