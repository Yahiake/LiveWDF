// Prepare Lite for a synth voice: the numbers of the document's voice Lite
// refitted on Full renders of notes played through the plugin, its modules and
// wires kept. The loss is a multi-resolution log-spectrum distance (DDSP, Engel
// et al. 2020; research/voice-lite-fit.md): an oscillator runs free, so its
// phase never matches Full's and a waveform loss would punish a right timbre.
// Pitch is not fitted, spectral losses give no usable gradient for it (Turian
// and Henry 2020): the oscillator keeps its tuning. A voice with no pitch
// source is a drum: single hits at three accents and the knobs' ends.
#include "FactorySchematics.h"
#include "LiteFitCore.h"
#include "LitePool.h"
#include "VoiceLite.h"
#include "format/Document.h"
#include "format/MidiCv.h"

#include <juce_audio_basics/juce_audio_basics.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>

namespace livewdf::litefit {
namespace {
using wdf::json::Value;
constexpr int rate = 48000, noteOn = 960, block = 128;
constexpr double step = 1e-3;

// the numbers the fit moves, each by an offset: a log one scales the value (an
// array as a whole), the others add to it
struct Free {
  const char *type, *name;
  bool log;
};
constexpr Free freeNumbers[] = {
    {"adsr", "attack_s", true},       {"adsr", "release_s", true},
    {"adsr", "attack_target", false}, {"ladder4", "a", false},
    {"ladder4", "gamma", false},      {"ladder4", "gin", true},
    {"ladder4", "gout", true},        {"ladder4", "fh", true},
    {"ladder4", "k", true},           {"ota4-fast", "hz", true},
    {"ota4-fast", "vs", true},        {"ota4-fast", "k_vs", true},
    {"ota4-fast", "k_limit", true},   {"ota4-fast", "rail", true},
    {"ota4-fast", "k", true},         {"ota4-fast", "lead", false},
    {"strike", "r_off", true}};

struct Note {
  int key;
  double velocity, gate; // gate in seconds
  std::vector<double> knobs;
  double again = 0; // a second strike this long after the first, seconds
  std::vector<std::tuple<int, std::uint8_t, int>> events() const {
    std::vector<std::tuple<int, std::uint8_t, int>> list;
    for (const double from :
         again > 0 ? std::vector{0., again} : std::vector{0.}) {
      const int at = noteOn + static_cast<int>(from * rate);
      list.emplace_back(at, std::uint8_t{0x90},
                        static_cast<int>(std::lround(velocity * 127)));
      list.emplace_back(at + static_cast<int>(gate * rate), std::uint8_t{0x80},
                        0);
    }
    return list;
  }
};

void move(Value &v, double offset, bool log) {
  if (v.type == wdf::json::Type::Array)
    for (auto &x : v.arrVal)
      move(x, offset, log);
  else if (v.type == wdf::json::Type::Number)
    v.numVal = log ? v.numVal * std::exp(offset) : v.numVal + offset;
}

// the Lite's output over the document's full scale, MIDI through the plugin's
// MidiCv as the bench's --voice-lite plays it
void play(voicelite::Voice &voice, wdf::MidiCv cv, const Note &note,
          const std::vector<std::string> &labels, double fullScale, float *out,
          int length) {
  for (size_t j = 0; j < labels.size(); ++j)
    voice.setKnob(labels[j], note.knobs[j]);
  voice.reset();
  std::vector<double> volts(block);
  const auto events = note.events();
  for (int start = 0; start < length; start += block) {
    for (const auto &[at, status, velocity] : events)
      if (at >= start && at < start + block) {
        const std::uint8_t bytes[] = {status,
                                      static_cast<std::uint8_t>(note.key),
                                      static_cast<std::uint8_t>(velocity)};
        cv.play(at - start, bytes, 3);
      }
    cv.finish(block);
    voice.process(cv.ports(), volts.data(), block);
    for (int n = 0; n < block; ++n)
      out[start + n] =
          static_cast<float>(volts[static_cast<size_t>(n)] / fullScale);
  }
}
} // namespace

Result
prepareVoiceLite(const wdf::LiveWDFDocument &drawing,
                 const wdf::ProfileSection &section, int threads,
                 bool callTimers, const std::atomic<bool> &cancel,
                 const std::function<void(const std::string &, double)> &report,
                 const std::function<void(const std::string &)> &say) {
  const auto began = std::chrono::steady_clock::now();
  const auto log = [&](const std::string &line) {
    if (say)
      say(line);
  };
  Result result;
  FactorySchematics::ensureInstalled();
  Value shipped;
  std::string error;
  const auto text = !section.modelInline.empty()
                        ? section.modelInline
                        : FactorySchematics::folder()
                              .getChildFile("power-profiles")
                              .getChildFile(section.modelFile)
                              .loadFileAsString()
                              .toStdString();
  if (!Value::parse(text, shipped, error) ||
      shipped["kind"].asString() != "voice") {
    result.outcome = Result::Outcome::notCovered;
    result.message = "a voice refits the modules of its voice Lite, and this "
                     "document has none";
    return result;
  }
  // a set's own Lite is fitted to the set alone, at the net its voices leave by
  wdf::LiveWDFDocument document = drawing, shared;
  if (std::vector<wdf::LiveWDFDocument> sets;
      drawing.instrument && drawing.makeVoiceDocuments(shared, sets, error))
    for (size_t k = 0; k < sets.size(); ++k)
      if (drawing.instrument->voices[k].out == section.id)
        document = sets[k];
  const bool drum =
      std::ranges::none_of(document.components, [](const auto &part) {
        return part.properties.contains("cv") &&
               part.properties.at("cv") == "pitch";
      });
  const int length = drum ? 96000 : 28800;
  // the fitted numbers, the Lite's knobs and the document's parts that turn
  // them
  std::vector<std::pair<size_t, const Free *>> numbers;
  std::vector<std::string> labels;
  for (size_t m = 0; m < shipped["modules"].arrVal.size(); ++m) {
    const auto &module = shipped["modules"].arrVal[m];
    for (const auto &free : freeNumbers)
      if (module["type"].asString() == free.type &&
          module["params"].objVal.contains(free.name))
        numbers.emplace_back(m, &free);
    for (const auto &[name, label] : module["knobs"].objVal)
      if (std::ranges::find(labels, label.asString()) == labels.end())
        labels.push_back(label.asString());
  }
  wdf::LiveWDFDocument full = document;
  full.profileSections.clear();
  std::vector<std::string> ids;
  std::vector<size_t> columns;
  std::vector<double> defaults(labels.size(), .5);
  for (const auto &part : full.components)
    if (const auto label = part.properties.find("label");
        part.values.contains("pos") && label != part.properties.end())
      if (const auto j = static_cast<size_t>(
              std::ranges::find(labels, label->second) - labels.begin());
          j < labels.size())
        ids.push_back(part.id), columns.push_back(j),
            defaults[j] = part.values.at("pos");
  // training notes across the keyboard, knobs spread by an additive recurrence,
  // some soft, some short; two held out at the defaults
  std::vector<Note> notes;
  constexpr double spread[] = {.41421356, .73205081, .23606798, .64575131,
                               .31662479};
  for (int accent = 0; drum && accent < 3; ++accent) {
    // the accent knob counts on a loud note only: none, half way, full
    const auto add = [&](const std::vector<std::pair<size_t, double>> &at,
                         double again = 0) {
      Note note{36, accent ? 1. : .6, .05, defaults, again};
      for (const auto &[j, position] : at)
        note.knobs[j] = position;
      if (const auto j = std::ranges::find(labels, "Accent"); j != labels.end())
        note.knobs[static_cast<size_t>(j - labels.begin())] =
            accent == 2 ? 1. : .5;
      notes.push_back(note);
    };
    add({});
    std::vector<size_t> own;
    for (size_t j = 0; j < labels.size(); ++j)
      if (labels[j] != "Accent")
        own.push_back(j), add({{j, 0.}}), add({{j, 1.}});
    for (size_t corner = 0; corner < size_t{1} << own.size(); ++corner) {
      std::vector<std::pair<size_t, double>> at;
      for (size_t j = 0; j < own.size(); ++j)
        at.emplace_back(own[j], static_cast<double>(corner >> j & 1));
      add(at);
    }
    add({}, .12);
  }
  for (int i = 0; !drum && i < 14; ++i) {
    Note note{
        36 + 12 * (i % 5), i % 3 == 2 ? .5 : 1., i % 4 == 3 ? .03 : .3, {}, 0};
    for (size_t j = 0; j < labels.size(); ++j)
      note.knobs.push_back(
          .1 + .8 * std::fmod(.5 + i * spread[j % std::size(spread)], 1.));
    notes.push_back(note);
  }
  const size_t trained = notes.size();
  if (drum)
    notes.push_back({36, 1., .05, std::vector(labels.size(), .3)});
  else
    notes.push_back({55, .8, .3, defaults}),
        notes.push_back({67, .8, .3, defaults});

  // Full: rendered through the plugin, or read back from LIVEWDF_LITE_POOL (fit
  // experiments)
  const auto samples = static_cast<size_t>(length);
  std::vector<float> target(notes.size() * samples), silence(samples),
      lite(target.size());
  const char *cached = std::getenv("LIVEWDF_LITE_POOL");
  std::ifstream in(cached ? cached : "", std::ios::binary);
  if (!(cached &&
        in.read(reinterpret_cast<char *>(target.data()),
                static_cast<std::streamsize>(target.size() * sizeof(float))))) {
    std::vector<juce::MidiBuffer> midi(notes.size());
    std::vector<RenderJob> jobs;
    for (size_t i = 0; i < notes.size(); ++i) {
      for (const auto &[at, status, velocity] : notes[i].events())
        midi[i].addEvent(juce::MidiMessage(status, notes[i].key, velocity), at);
      std::vector<double> row;
      for (const size_t j : columns)
        row.push_back(notes[i].knobs[j]);
      jobs.push_back(
          {&full, row, silence.data(), target.data() + i * samples, &midi[i]});
    }
    report("rendering the notes", 0);
    if (!renderJobs(jobs, ids, length, threads, callTimers, cancel)) {
      result.outcome =
          cancel ? Result::Outcome::cancelled : Result::Outcome::failed;
      result.message = "the voice did not render";
      return result;
    }
    if (cached)
      std::ofstream(cached, std::ios::binary)
          .write(reinterpret_cast<const char *>(target.data()),
                 static_cast<std::streamsize>(target.size() * sizeof(float)));
  }
  log("voice notes: " + std::to_string(notes.size()) + " in " +
      std::to_string(std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - began)
                         .count()) +
      " s");
  std::vector<Floors> floors(notes.size());
  std::vector<std::vector<float>> targetDb(notes.size());
  for (size_t i = 0; i < notes.size(); ++i)
    targetDb[i] = spectra(target.data() + i * samples, length, floors[i], true);

  const auto profile = [&](const Vec &x) {
    Value p = shipped;
    for (size_t d = 0; d < numbers.size(); ++d)
      move(p["modules"]
               .arrVal[numbers[d].first]["params"][numbers[d].second->name],
           x[d], numbers[d].second->log);
    return p;
  };
  const wdf::MidiCv cv(document, document.toCircuit().src, rate);
  const double fullScale = document.outputFullScaleVolts();
  // mean squared dB difference over the notes [from, to) at every point;
  // renders of the first point kept in `lite`
  const auto losses = [&](const std::vector<Vec> &points, size_t from,
                          size_t to) {
    std::vector<Value> profiles;
    for (const auto &x : points)
      profiles.push_back(profile(x));
    return casesLoss(
        threads, cancel, points.size(), from, to, [&](size_t point, size_t i) {
          voicelite::Voice voice;
          if (!voice.load(profiles[point], rate))
            return 1e30;
          std::vector<float> own(samples);
          float *out = point == 0 ? lite.data() + i * samples : own.data();
          play(voice, cv, notes[i], labels, fullScale, out, length);
          const double loss =
              spectralLoss(targetDb[i], out, length, floors[i]) /
              static_cast<double>(to - from);
          return std::isfinite(loss) ? loss : 1e30;
        });
  };
  const Objective objective = forwardDifferences(
      [&](const std::vector<Vec> &points) {
        return losses(points, 0, trained);
      },
      step);
  const Vec start(numbers.size(), 0.);
  const double startTrain = losses({start}, 0, trained)[0],
               startHeld = losses({start}, trained, notes.size())[0];
  const int iterations = setting(Kind::voice).iterations;
  const Vec fitted =
      lbfgs(objective, start, iterations, [&](int it, double, int) {
        report("fitting the voice", (it + 1.) / iterations);
      });
  if (cancel)
    return result.outcome = Result::Outcome::cancelled, result;
  const double train = losses({fitted}, 0, trained)[0],
               held = losses({fitted}, trained, notes.size())[0];
  if (cached)
    std::ofstream(std::string(cached) + "-lite.f32", std::ios::binary)
        .write(reinterpret_cast<const char *>(lite.data()),
               static_cast<std::streamsize>(lite.size() * sizeof(float)));
  std::string moved;
  for (size_t d = 0; d < numbers.size(); ++d)
    moved += std::string(" ") +
             shipped["modules"].arrVal[numbers[d].first]["id"].asString() +
             "." + numbers[d].second->name + " " + std::to_string(fitted[d]);
  log("voice fit: rms dB of the spectra " +
      std::to_string(std::sqrt(startTrain)) + " at the start, " +
      std::to_string(std::sqrt(train)) + " fitted; held-out notes " +
      std::to_string(std::sqrt(startHeld)) + " -> " +
      std::to_string(std::sqrt(held)) + "; " +
      std::to_string(std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - began)
                         .count()) +
      " s; offsets" + moved);
  result.profileJson = profile(fitted).serialize();
  result.outcome = Result::Outcome::ok;
  report("done", 1);
  return result;
}

} // namespace livewdf::litefit
