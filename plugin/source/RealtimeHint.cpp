#include "RealtimeHint.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <type_traits>
#if JUCE_ANDROID
#include <dlfcn.h>
#include <unistd.h>
#elif JUCE_WINDOWS
#include <windows.h>
#include <avrt.h>
#pragma comment(lib, "avrt")
#endif

namespace livewdf::RealtimeHint {
namespace {

const bool enabled = [] {
    const char* setting = std::getenv("LIVEWDF_REALTIME_HINT");
    return setting == nullptr || std::strcmp(setting, "off") != 0;
}();

#if JUCE_ANDROID
struct Api {
    void* manager = nullptr;
    void* (*create)(void*, const int32_t*, size_t, int64_t) = nullptr;
    int (*update)(void*, int64_t) = nullptr;
    int (*report)(void*, int64_t) = nullptr;
    void (*close)(void*) = nullptr;
};

// Looked up at run time, so the app still loads below Android 13, which has no hint API.
const Api& api() noexcept {
    static const Api resolved = [] {
        Api a;
        void* lib = dlopen("libandroid.so", RTLD_NOW);
        if (lib == nullptr) return a;
        const auto bind = [lib](auto& function, const char* name) {
            function = reinterpret_cast<std::remove_reference_t<decltype(function)>>(dlsym(lib, name));
        };
        void* (*manager)() = nullptr;
        bind(manager, "APerformanceHint_getManager");
        bind(a.create, "APerformanceHint_createSession");
        bind(a.update, "APerformanceHint_updateTargetWorkDuration");
        bind(a.report, "APerformanceHint_reportActualWorkDuration");
        bind(a.close, "APerformanceHint_closeSession");
        if (manager && a.create && a.update && a.report && a.close) a.manager = manager();
        return a;
    }();
    return resolved;
}

// Android 13 cannot add threads to a session, so the reporting thread rebuilds its session when this set changes.
std::array<std::atomic<int32_t>, 32> helpers{};
std::atomic<int> helperChanges{0};

struct Member {
    size_t slot = helpers.size();
    Member() noexcept {
        for (size_t i = 0; i < helpers.size(); ++i)
            if (int32_t free = 0; helpers[i].compare_exchange_strong(free, gettid())) {
                slot = i;
                ++helperChanges;
                return;
            }
    }
    ~Member() {
        if (slot == helpers.size()) return;
        helpers[slot] = 0;
        ++helperChanges;
    }
};

struct Session {
    void* handle = nullptr;
    int changes = -1;
    long long targetNs = 0;
    ~Session() {
        if (handle) api().close(handle);
    }
};
#elif JUCE_WINDOWS
struct Member {
    HANDLE task;
    Member() noexcept {
        DWORD index = 0;
        task = AvSetMmThreadCharacteristicsW(L"Pro Audio", &index);
        THREAD_POWER_THROTTLING_STATE fast{THREAD_POWER_THROTTLING_CURRENT_VERSION, THREAD_POWER_THROTTLING_EXECUTION_SPEED, 0};
        SetThreadInformation(GetCurrentThread(), ThreadPowerThrottling, &fast, sizeof fast);
    }
    ~Member() {
        if (task) AvRevertMmThreadCharacteristics(task);
    }
};

// Only our own executable opts the whole process out of throttling; a plugin leaves its host's process alone.
[[maybe_unused]] const bool processFast = [] {
    HMODULE self = nullptr;
    PROCESS_POWER_THROTTLING_STATE fast{PROCESS_POWER_THROTTLING_CURRENT_VERSION, PROCESS_POWER_THROTTLING_EXECUTION_SPEED, 0};
    return enabled
        && GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                              reinterpret_cast<LPCWSTR>(&enabled), &self)
        && self == GetModuleHandleW(nullptr)
        && SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &fast, sizeof fast);
}();
#elif JUCE_MAC || JUCE_IOS
juce::SpinLock workgroupLock;
juce::AudioWorkgroup workgroup;
std::atomic<int> workgroupChanges{0};
#endif

} // namespace

void join() noexcept {
    if (!enabled) return;
#if JUCE_ANDROID || JUCE_WINDOWS
    [[maybe_unused]] thread_local Member member;
#elif JUCE_MAC || JUCE_IOS
    thread_local juce::WorkgroupToken token;
    thread_local int joined = -1;
    if (const int changes = workgroupChanges.load(); changes != joined) {
        joined = changes;
        juce::AudioWorkgroup current;
        {
            const juce::SpinLock::ScopedLockType hold(workgroupLock);
            current = workgroup;
        }
        current.join(token);
    }
#endif
}

void report([[maybe_unused]] long long workNs, [[maybe_unused]] long long periodNs) noexcept {
#if JUCE_ANDROID
    if (!enabled) return;
    const Api& hint = api();
    if (hint.manager == nullptr) return;
    thread_local Session session;
    if (const int changes = helperChanges.load(); changes != session.changes) {
        session.changes = changes;
        if (session.handle) hint.close(session.handle);
        std::array<int32_t, helpers.size() + 1> tids{gettid()};
        size_t count = 1;
        for (const auto& helper : helpers)
            if (const int32_t tid = helper.load()) tids[count++] = tid;
        session.handle = hint.create(hint.manager, tids.data(), count, session.targetNs = periodNs);
    } else if (session.handle && periodNs != session.targetNs) {
        hint.update(session.handle, session.targetNs = periodNs);
    }
    if (session.handle) hint.report(session.handle, workNs);
#endif
}

void setWorkgroup([[maybe_unused]] const juce::AudioWorkgroup& next) {
#if JUCE_MAC || JUCE_IOS
    {
        const juce::SpinLock::ScopedLockType hold(workgroupLock);
        workgroup = next;
    }
    ++workgroupChanges;
#endif
}

} // namespace livewdf::RealtimeHint
