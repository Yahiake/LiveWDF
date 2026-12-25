// Diagnosis only (diag/lite-cost). litecost_host <so> <state,state,...|-> <N> <settle s> <seconds> <paced 0|1> <same|diff> <dBFS|off> <cpu> [ips file]
// Loads N instances the DAW's way (construct, setState, one prepare), states in turn; plays them one after another on one thread, 44.1 kHz / 128.
#include "pluginterfaces/base/ibstream.h"
#include "pluginterfaces/base/ipluginbase.h"
#include "pluginterfaces/vst/ivstaudioprocessor.h"
#include "pluginterfaces/vst/ivstcomponent.h"
#include "pluginterfaces/vst/ivsthostapplication.h"
#include "pluginterfaces/vst/ivstparameterchanges.h"
#include "pluginterfaces/vst/ivstprocesscontext.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <fstream>
#include <linux/perf_event.h>
#include <map>
#include <pthread.h>
#include <random>
#include <sched.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <filesystem>
#include <atomic>
using namespace Steinberg;
using namespace Steinberg::Vst;
#define DI(n) const FUID n::iid(n##_iid);
namespace Steinberg { namespace Vst { DI(IComponent) DI(IAudioProcessor) DI(IHostApplication) } }
using Clock = std::chrono::steady_clock;
static double ms(Clock::time_point a) { return std::chrono::duration<double, std::milli>(Clock::now() - a).count(); }
constexpr int most = 1024;
static const int frames = getenv("LC_FRAMES") ? atoi(getenv("LC_FRAMES")) : 128;
static const double rate = getenv("LC_RATE") ? atof(getenv("LC_RATE")) : 44100.;

struct Stream : IBStream {
    std::vector<char> v; size_t at = 0;
    tresult PLUGIN_API queryInterface(const TUID, void** o) override { *o = nullptr; return kNoInterface; }
    uint32 PLUGIN_API addRef() override { return 1; }
    uint32 PLUGIN_API release() override { return 1; }
    tresult PLUGIN_API read(void* b, int32 n, int32* r) override { const size_t k = std::min<size_t>(n, v.size() - at); memcpy(b, v.data() + at, k); at += k; if (r) *r = int32(k); return kResultOk; }
    tresult PLUGIN_API write(void*, int32 n, int32* w) override { if (w) *w = n; return kResultOk; }
    tresult PLUGIN_API seek(int64 p, int32 m, int64* r) override { at = m == 0 ? p : m == 1 ? at + p : v.size() + p; if (r) *r = at; return kResultOk; }
    tresult PLUGIN_API tell(int64* p) override { *p = at; return kResultOk; }
};
struct App : IHostApplication {
    tresult PLUGIN_API queryInterface(const TUID i, void** o) override { const bool ok = FUnknownPrivate::iidEqual(i, IHostApplication::iid) || FUnknownPrivate::iidEqual(i, FUnknown::iid); *o = ok ? this : nullptr; return ok ? kResultOk : kNoInterface; }
    uint32 PLUGIN_API addRef() override { return 1; }
    uint32 PLUGIN_API release() override { return 1; }
    tresult PLUGIN_API getName(String128 n) override { n[0] = 'h', n[1] = 0; return kResultOk; }
    tresult PLUGIN_API createInstance(TUID, TUID, void** o) override { *o = nullptr; return kNotImplemented; }
} app;
// A host that takes the plugin's output parameters, as Ardour does.
struct Changes : IParameterChanges {
    tresult PLUGIN_API queryInterface(const TUID, void** o) override { *o = nullptr; return kNoInterface; }
    uint32 PLUGIN_API addRef() override { return 1; }
    uint32 PLUGIN_API release() override { return 1; }
    int32 PLUGIN_API getParameterCount() override { return 0; }
    IParamValueQueue* PLUGIN_API getParameterData(int32) override { return nullptr; }
    IParamValueQueue* PLUGIN_API addParameterData(const ParamID&, int32&) override { return nullptr; }
} changes;

// LC_SET="<id>=<normalised>,...": written by the host as parameter changes with the first block, the ids hashed as JUCE's wrapper hashes them.
struct Queue : IParamValueQueue {
    ParamID id = 0; double value = 0.;
    tresult PLUGIN_API queryInterface(const TUID, void** o) override { *o = nullptr; return kNoInterface; }
    uint32 PLUGIN_API addRef() override { return 1; }
    uint32 PLUGIN_API release() override { return 1; }
    ParamID PLUGIN_API getParameterId() override { return id; }
    int32 PLUGIN_API getPointCount() override { return 1; }
    tresult PLUGIN_API getPoint(int32, int32& offset, ParamValue& v) override { offset = 0, v = value; return kResultOk; }
    tresult PLUGIN_API addPoint(int32, ParamValue, int32&) override { return kNotImplemented; }
};
struct Writes : Changes {
    std::vector<Queue> all;
    int32 PLUGIN_API getParameterCount() override { return int32(all.size()); }
    IParamValueQueue* PLUGIN_API getParameterData(int32 i) override { return &all[size_t(i)]; }
} writes;

static int counter(unsigned type, unsigned long long config, int group, bool sampling = false) {
    perf_event_attr a{};
    a.size = sizeof a, a.type = type, a.config = config, a.exclude_hv = 1, a.exclude_kernel = 1;
    if (sampling)
        a.sample_period = 50021, a.sample_type = PERF_SAMPLE_IP, a.precise_ip = 2, a.disabled = 1;
    else
        a.read_format = PERF_FORMAT_GROUP;
    return int(syscall(SYS_perf_event_open, &a, 0, -1, group, 0));
}
struct Count { unsigned long long n = 0, v[4]{}; };

struct Inst { IComponent* c; IAudioProcessor* p; std::array<std::array<float, most>, 4> in; std::array<std::array<float, most>, 2> out; std::vector<float> us; };
struct Row { float us, kc, ki, miss; };
static float at(std::vector<float> v, double q) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); return v[size_t(q * (v.size() - 1))]; }

// LC_STACKS=<file>: user call stacks of the loading thread, by step, for every instance but the first. One line per stack:
// step, samples, then frames innermost first ("so:<offset>" or the library's symbol).
struct Stacks {
    static constexpr size_t bytes = 4096 * 4096;
    int fd = -1; perf_event_mmap_page* ring = nullptr; std::map<std::string, std::map<std::vector<unsigned long>, long>> hits; std::map<std::string, double> cpu; double from = 0.;
    static double now() { timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return t.tv_sec * 1e3 + t.tv_nsec * 1e-6; }
    void open(int tid = 0, unsigned long period = 50000) {
        perf_event_attr a{};
        a.size = sizeof a, a.type = PERF_TYPE_SOFTWARE, a.config = PERF_COUNT_SW_CPU_CLOCK, a.sample_period = period, a.sample_type = PERF_SAMPLE_CALLCHAIN;
        a.exclude_callchain_kernel = 1, a.exclude_hv = 1, a.disabled = 1;
        fd = int(syscall(SYS_perf_event_open, &a, tid, -1, -1, 0));
        void* m = mmap(nullptr, bytes + 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        ring = m == MAP_FAILED ? nullptr : (perf_event_mmap_page*)m;
        printf("stacks %s\n", ring ? "on" : "NOT AVAILABLE");
    }
    void start() { if (ring) from = now(), ioctl(fd, PERF_EVENT_IOC_ENABLE, 0); }
    void stop(const char* step) {
        if (!ring) return;
        ioctl(fd, PERF_EVENT_IOC_DISABLE, 0); cpu[step] += now() - from;
        const auto head = __atomic_load_n(&ring->data_head, __ATOMIC_ACQUIRE);
        const char* data = (const char*)ring + ring->data_offset;
        const auto word = [&](unsigned long at) { return *(const unsigned long*)(data + at % bytes); };
        for (auto tail = ring->data_tail; tail < head;) {
            const auto* e = (const perf_event_header*)(data + tail % bytes);
            if (e->type == PERF_RECORD_SAMPLE) {
                std::vector<unsigned long> frames;
                for (unsigned long i = 0, n = word(tail + 8); i < n; ++i)
                    if (const auto ip = word(tail + 16 + 8 * i); ip < PERF_CONTEXT_MAX) frames.push_back(ip);
                ++hits[step][frames];
            } else if (e->type == PERF_RECORD_LOST) printf("LOST samples\n");
            tail += e->size;
        }
        ring->data_tail = head;
    }
    void write(const char* path, void* inside) {
        Dl_info so; dladdr(inside, &so); std::ofstream out(path);
        for (const auto& [step, ms] : cpu) out << "cpu " << step << ' ' << ms << '\n';
        for (const auto& [step, all] : hits) for (const auto& [frames, n] : all) {
            out << step << ' ' << n;
            for (size_t i = 0; i < frames.size(); ++i) {
                Dl_info q{};
                if (dladdr((void*)frames[i], &q) && q.dli_fbase == so.dli_fbase) out << " so:" << std::hex << frames[i] - (unsigned long)so.dli_fbase - (i ? 1 : 0) << std::dec; // the call, not the return
                else out << ' ' << (q.dli_sname ? q.dli_sname : q.dli_fname ? strrchr(q.dli_fname, '/') ? strrchr(q.dli_fname, '/') + 1 : q.dli_fname : "kernel");
            }
            out << '\n';
        }
    }
} stacks;

int main(int argc, char** argv) {
    if (argc < 10) return 2;
    const std::string so = argv[1], stateArg = argv[2], lanes = argv[7], level = argv[8];
    const int N = atoi(argv[3]), cpu = atoi(argv[9]);
    const double settle = atof(argv[4]), seconds = atof(argv[5]);
    const bool paced = atoi(argv[6]) != 0;
    const char* ips = argc > 10 ? argv[10] : nullptr;
    auto from = Clock::now();
    void* h = dlopen(so.c_str(), RTLD_NOW);
    if (!h) return puts(dlerror()), 1;
    ((bool (*)(void*))dlsym(h, "ModuleEntry"))(h);
    auto* factory = ((IPluginFactory * (*)()) dlsym(h, "GetPluginFactory"))();
    const auto solves = [] { return 0L; };
    const auto engines = [] { return 0L; };
    const bool early = getenv("LC_PREPARE_FIRST") != nullptr; // prepare, setState, then three more prepares
    const int gap = getenv("LC_GAP_MS") ? atoi(getenv("LC_GAP_MS")) : 0;
    const auto report = [](FILE*) {};
    TUID cid{};
    for (int i = 0; i < factory->countClasses(); ++i) {
        PClassInfo info;
        factory->getClassInfo(i, &info);
        if (!strcmp(info.category, kVstAudioEffectClass)) { memcpy(cid, info.cid, 16); break; }
    }
    printf("module %.1f ms\n", ms(from));
    std::vector<Stream> states;
    for (size_t a = 0; stateArg != "-" && a < stateArg.size();) {
        const size_t b = std::min(stateArg.find(',', a), stateArg.size());
        std::ifstream file(stateArg.substr(a, b - a), std::ios::binary);
        states.emplace_back().v.assign(std::istreambuf_iterator<char>(file), {});
        if (states.back().v.empty()) return printf("no state %s\n", stateArg.substr(a, b - a).c_str()), 1;
        a = b + 1;
    }
    if (const char* set = getenv("LC_SET"))
        for (std::string all = set; !all.empty();) {
            const auto one = all.substr(0, all.find(','));
            all = one.size() < all.size() ? all.substr(one.size() + 1) : "";
            unsigned hash = 0;
            for (char c : one.substr(0, one.find('='))) hash = 31 * hash + unsigned(c);
            Queue q; q.id = hash & 0x7fffffff, q.value = atof(one.c_str() + one.find('=') + 1);
            writes.all.push_back(q);
        }
    std::vector<Inst*> units;
    const char* stackFile = getenv("LC_STACKS"); if (stackFile && !getenv("LC_IDLE")) stacks.open();
    const auto loadFrom = Clock::now();
    for (int n = 0; n < N; ++n) {
        auto* x = units.emplace_back(new Inst);
        const auto t0 = Clock::now();
        if (n) stacks.start();
        factory->createInstance(cid, IComponent::iid, (void**)&x->c);
        x->c->initialize(&app);
        x->c->queryInterface(IAudioProcessor::iid, (void**)&x->p);
        const double construct = ms(t0);
        if (n) stacks.stop("construct");
        std::string steps;
        const auto step = [&](const char* name, auto&& run) {
            const auto t = Clock::now(); const long had = engines();
            if (n) stacks.start();
            run();
            if (n) stacks.stop(name);
            char text[120]; snprintf(text, sizeof text, " %s %.2f (%ld engines)", name, ms(t), engines() - had); steps += text;
            if (gap) std::this_thread::sleep_for(std::chrono::milliseconds(gap));
        };
        const auto prepare = [&](bool again) {
            if (again) x->p->setProcessing(false), x->c->setActive(false);
            ProcessSetup setup{kRealtime, kSample32, frames, rate};
            x->p->setupProcessing(setup);
            SpeakerArrangement stereo = SpeakerArr::kStereo, ins[2] = {stereo, SpeakerArr::kEmpty};
            x->p->setBusArrangements(ins, x->c->getBusCount(kAudio, kInput), &stereo, 1);
            x->c->activateBus(kAudio, kInput, 0, true), x->c->activateBus(kAudio, kOutput, 0, true);
            x->c->setActive(true), x->p->setProcessing(true);
        };
        const auto restore = [&] { if (!states.empty()) { auto& s = states[size_t(n) % states.size()]; s.at = 0; x->c->setState(&s); } };
        if (early) step("prepare1", [&] { prepare(false); });
        step("setState", restore);
        step(early ? "prepare2" : "prepare1", [&] { prepare(early); });
        if (early) step("prepare3", [&] { prepare(true); }), step("prepare4", [&] { prepare(true); });
        printf("LOAD %d construct %.2f%s total %.2f ms\n", n + 1, construct, steps.c_str(), ms(t0) - gap * (early ? 5. : 2.));
        if (n == 0 || n == 1 || n == 7) report(stdout); else { FILE* none = fopen("/dev/null", "w"); report(none); fclose(none); }
    }
    if (stackFile && stacks.ring) stacks.write(stackFile, dlsym(h, "GetPluginFactory"));
    if (getenv("LC_IDLE")) { // no editor: every instance plays a block each 10 ms while the plugin's own message thread ticks
        const double idle = atof(getenv("LC_IDLE"));
        std::this_thread::sleep_for(std::chrono::seconds(15));
        std::atomic<bool> playing{true};
        std::thread player([&] {
            ProcessContext context{}; context.sampleRate = rate, context.state = ProcessContext::kPlaying;
            auto due = Clock::now(); std::minstd_rand random(1);
            while (playing) {
                std::this_thread::sleep_until(due += std::chrono::milliseconds(10));
                due = std::max(due, Clock::now() - std::chrono::milliseconds(10));
                for (auto* x : units) {
                    for (int i = 0; i < frames; ++i) x->in[0][size_t(i)] = float(random() % 2001) * 1e-4f - .1f, x->in[1][size_t(i)] = -x->in[0][size_t(i)];
                    float* ip[4] = {x->in[0].data(), x->in[1].data(), x->in[2].data(), x->in[3].data()}; float* op[2] = {x->out[0].data(), x->out[1].data()};
                    AudioBusBuffers ib[2], ob;
                    ib[0].numChannels = 2, ib[0].channelBuffers32 = ip, ib[1].numChannels = 0, ib[1].channelBuffers32 = ip + 2, ob.numChannels = 2, ob.channelBuffers32 = op;
                    ProcessData d;
                    d.processMode = kRealtime, d.symbolicSampleSize = kSample32, d.numSamples = frames, d.numInputs = 1, d.numOutputs = 1, d.inputs = ib, d.outputs = &ob, d.outputParameterChanges = &changes, d.processContext = &context;
                    x->p->process(d);
                }
            }
        });
        const auto threads = [] {
            std::map<int, std::pair<std::string, double>> all;
            for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task")) {
                std::string name; unsigned long long ns = 0;
                std::getline(std::ifstream(entry.path() / "comm") >> std::ws, name), std::ifstream(entry.path() / "schedstat") >> ns;
                all[atoi(entry.path().filename().c_str())] = {name, double(ns) * 1e-6};
            }
            return all;
        };
        std::this_thread::sleep_for(std::chrono::seconds(5));
        const auto before = threads();
        const int message = std::next(before.begin())->first; // the plugin makes its message thread first
        for (const auto& [tid, thread] : before) printf("HAS %d %s %.0f ms\n", tid, thread.first.c_str(), thread.second);
        if (stackFile && message) stacks.open(message, 1000000), stacks.start();
        const auto from = Clock::now();
        std::this_thread::sleep_for(std::chrono::duration<double>(idle));
        const auto after = threads(); const double wall = ms(from);
        if (stackFile && message) stacks.stop("tick"), stacks.write(stackFile, dlsym(h, "GetPluginFactory"));
        for (const auto& [tid, thread] : after)
            if (const auto was = before.find(tid); was != before.end() && thread.second - was->second.second > wall * 2e-4)
                printf("THREAD %-16s %s%.2f %% of a core\n", thread.first.c_str(), tid == message ? "MESSAGE " : "", (thread.second - was->second.second) / wall * 100);
        playing = false, player.join();
        fflush(stdout), _exit(0);
    }
    printf("LOADED %d in %.1f ms\n", N, ms(loadFrom));
    fflush(stdout);
    std::thread([&] {
        cpu_set_t set; CPU_ZERO(&set); CPU_SET(cpu, &set); pthread_setaffinity_np(pthread_self(), sizeof set, &set);
        const sched_param param{70}; const bool fifo = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;
        const int cycles = counter(PERF_TYPE_HARDWARE, PERF_COUNT_HW_CPU_CYCLES, -1), instructions = counter(PERF_TYPE_HARDWARE, PERF_COUNT_HW_INSTRUCTIONS, cycles),
                  misses = counter(PERF_TYPE_HARDWARE, PERF_COUNT_HW_CACHE_MISSES, cycles);
        const int sampler = ips ? counter(PERF_TYPE_HARDWARE, PERF_COUNT_HW_CPU_CYCLES, -1, true) : -1;
        const size_t ringBytes = 512 * 4096;
        auto* ring = sampler >= 0 ? (perf_event_mmap_page*)mmap(nullptr, ringBytes + 4096, PROT_READ | PROT_WRITE, MAP_SHARED, sampler, 0) : nullptr;
        printf("fifo %d counters %d %d %d sampler %d\n", fifo, cycles, instructions, misses, ring && ring != MAP_FAILED);
        if (ring == MAP_FAILED) ring = nullptr;
        std::map<unsigned long, long> hits;
        const auto drain = [&] {
            const auto head = __atomic_load_n(&ring->data_head, __ATOMIC_ACQUIRE);
            const char* data = (const char*)ring + ring->data_offset;
            for (auto tail = ring->data_tail; tail < head;) {
                const auto* e = (const perf_event_header*)(data + tail % ringBytes);
                if (e->type == PERF_RECORD_SAMPLE) ++hits[*(const unsigned long*)(data + (tail + 8) % ringBytes)];
                tail += e->size;
                ring->data_tail = tail;
            }
        };
        const auto read3 = [&] { Count c; if (cycles >= 0) (void)!read(cycles, &c, sizeof c); return c; };
        std::vector<float> idle;
        for (int i = 0; i < 2000; ++i) { const auto a = read3(), b = read3(); idle.push_back(float(b.v[0] - a.v[0])); }
        const float bias = at(idle, .5);
        std::minstd_rand random(1);
        std::array<std::array<double, 3>, 2> pink{};
        const float gain = level == "off" ? 0.f : float(std::pow(10., atof(level.c_str()) / 20.));
        const auto noise = [&](int lane) {
            auto& p = pink[size_t(lane)];
            const double white = double(random() % 2000001) * 1e-6 - 1.;
            p[0] = .99765 * p[0] + white * .0990460, p[1] = .963 * p[1] + white * .2965164, p[2] = .57 * p[2] + white * 1.0526913;
            return float((p[0] + p[1] + p[2] + white * .1848) * .5905) * gain; // unit RMS before the gain
        };
        std::vector<Row> rows; std::vector<float> rounds;
        const long settleBlocks = long(settle * rate / frames), blocks = long(seconds * rate / frames);
        rows.reserve(size_t(blocks * N)), rounds.reserve(size_t(blocks));
        long solvedBlocks = 0, lastSolved = -1; double solvedMs = 0., worstSolved = 0., power = 0., inPower = 0.;
        std::vector<double> firsts;
        ProcessContext context{}; context.sampleRate = rate, context.state = ProcessContext::kPlaying;
        FILE* dump = getenv("LC_DUMP") ? fopen(getenv("LC_DUMP"), "wb") : nullptr;
        auto due = Clock::now();
        for (long b = 0; b < settleBlocks + blocks; ++b) {
            const bool record = b >= settleBlocks;
            std::array<std::array<float, most>, 2> sig;
            for (int i = 0; i < frames; ++i) sig[0][size_t(i)] = noise(0), sig[1][size_t(i)] = lanes == "diff" ? noise(1) : sig[0][size_t(i)];
            for (int i = 0; i < frames; ++i) inPower += record ? sig[0][size_t(i)] * sig[0][size_t(i)] : 0.;
            if (paced || !record) std::this_thread::sleep_until(due += std::chrono::nanoseconds(long(frames * 1e9 / rate)));
            double round = 0.;
            for (auto* x : units) {
                x->in[0] = sig[0], x->in[1] = sig[1], x->in[2].fill(0.f), x->in[3].fill(0.f);
                float* ip[4] = {x->in[0].data(), x->in[1].data(), x->in[2].data(), x->in[3].data()}; float* op[2] = {x->out[0].data(), x->out[1].data()};
                AudioBusBuffers ib[2], ob;
                ib[0].numChannels = 2, ib[0].channelBuffers32 = ip, ib[1].numChannels = 0, ib[1].channelBuffers32 = ip + 2, ob.numChannels = 2, ob.channelBuffers32 = op;
                ProcessData d;
                d.processMode = kRealtime, d.symbolicSampleSize = kSample32, d.numSamples = frames, d.numInputs = 1, d.numOutputs = 1, d.inputs = ib, d.outputs = &ob;
                d.outputParameterChanges = &changes, d.processContext = &context;
                if (b == 0) d.inputParameterChanges = &writes;
                const long before = solves();
                const auto c0 = read3();
                if (record && ring) ioctl(sampler, PERF_EVENT_IOC_ENABLE, 0);
                const auto a = Clock::now();
                x->p->process(d);
                const float us = std::chrono::duration<float, std::micro>(Clock::now() - a).count();
                if (record && ring) ioctl(sampler, PERF_EVENT_IOC_DISABLE, 0);
                const auto c1 = read3();
                round += us;
                if (dump) for (auto& lane : x->out) fwrite(lane.data(), sizeof(float), size_t(frames), dump); // every block, the settling ones too
                if (solves() != before) ++solvedBlocks, lastSolved = b, solvedMs += us / 1e3, worstSolved = std::max(worstSolved, us / 1e3);
                if (b < 8 && x == units[0]) firsts.push_back(us);
                if (record) {
                    rows.push_back({us, float(c1.v[0] - c0.v[0] - bias) / 1e3f, float(c1.v[1] - c0.v[1]) / 1e3f, float(c1.v[2] - c0.v[2])});
                    for (int i = 0; i < frames; ++i) power += x->out[0][size_t(i)] * x->out[0][size_t(i)];
                }
            }
            if (record) rounds.push_back(float(round));
            if (record && ring) drain();
        }
        if (dump) fclose(dump);
        const auto col = [&](float Row::*m) { std::vector<float> v; for (auto& r : rows) v.push_back(r.*m); return v; };
        const auto us = col(&Row::us), kc = col(&Row::kc);
        printf("BLOCK N %d %s %s %s dBFS: us p50 %.2f p99 %.2f max %.2f | kcycles p50 %.2f p99 %.2f max %.1f | kinstr p50 %.2f LLC misses p50 %.0f | ns/sample %.1f cycles/sample %.0f | in %.1f out %.1f dB\n",
               N, paced ? "paced" : "lap", lanes.c_str(), level.c_str(), at(us, .5), at(us, .99), at(us, 1.), at(kc, .5), at(kc, .99), at(kc, 1.),
               at(col(&Row::ki), .5), at(col(&Row::miss), .5), at(us, .5) * 1e3 / frames, at(kc, .5) * 1e3 / frames,
               10 * std::log10(inPower / (double(blocks) * frames) + 1e-20), 10 * std::log10(power / (double(rows.size()) * frames) + 1e-20));
        if (N > 1) printf("ROUND N %d: us p50 %.1f p99 %.1f max %.1f of %.0f\n", N, at(rounds, .5), at(rounds, .99), at(rounds, 1.), frames * 1e6 / rate);
        printf("FULL blocks that stepped the circuit %ld, last at block %ld (%.0f ms), %.1f ms in all, worst %.2f ms; first blocks us", solvedBlocks, lastSolved, (lastSolved + 1) * frames * 1e3 / rate, solvedMs, worstSolved);
        for (double e : firsts) printf(" %.0f", e);
        printf("\n");
        if (ips) {
            Dl_info info; dladdr(dlsym(h, "GetPluginFactory"), &info);
            std::ofstream out(ips);
            for (const auto& [ip, n] : hits) {
                const long off = long(ip) - long(info.dli_fbase); Dl_info q{};
                if (dladdr((void*)ip, &q) && q.dli_fbase == info.dli_fbase) out << n << " so " << std::hex << off << std::dec << '\n';
                else out << n << " other " << (q.dli_fname ? q.dli_fname : "?") << ' ' << (q.dli_sname ? q.dli_sname : "?") << '\n';
            }
        }
    }).join();
    printf("AFTER LOAD (timers and jobs, whole run), %ld engines since the process began\n", engines());
    report(stdout);
    fflush(stdout);
    _exit(0);
}
