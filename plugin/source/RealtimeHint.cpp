#include "RealtimeHint.h"

#include "ChainSlots.h"

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <type_traits>
#include <utility>
#if defined(__ANDROID__)
#include <dlfcn.h>
#include <sys/resource.h>
#include <unistd.h>
#include <algorithm>
#include <mutex>
#include <vector>
#elif defined(_WIN32)
#include <windows.h>
#include <avrt.h>
#pragma comment(lib, "avrt.lib")
#endif

namespace livewdf::RealtimeHint {
namespace {

const bool enabled = [] {
    const char* setting = std::getenv("LIVEWDF_REALTIME_HINT");
    return setting == nullptr || std::strcmp(setting, "off") != 0;
}();

#if defined(__ANDROID__)
struct Api {
    void* manager = nullptr;
    void* (*create)(void*, const int32_t*, size_t, int64_t) = nullptr;
    int (*update)(void*, int64_t) = nullptr;
    int (*report)(void*, int64_t) = nullptr;
    int (*setThreads)(void*, const int32_t*, size_t) = nullptr;
    void (*close)(void*) = nullptr;
} api;

// Looked up at run time, so the app still loads below Android 13, which has no hint API.
bool resolve() noexcept {
    void* lib = dlopen("libandroid.so", RTLD_NOW);
    if (lib == nullptr) return false;
    const auto bind = [lib](auto& function, const char* name) {
        function = reinterpret_cast<std::remove_reference_t<decltype(function)>>(dlsym(lib, name));
    };
    void* (*manager)() = nullptr;
    bind(manager, "APerformanceHint_getManager");
    bind(api.create, "APerformanceHint_createSession");
    bind(api.update, "APerformanceHint_updateTargetWorkDuration");
    bind(api.report, "APerformanceHint_reportActualWorkDuration");
    bind(api.close, "APerformanceHint_closeSession");
    bind(api.setThreads, "APerformanceHint_setThreads");
    if (manager && api.create && api.update && api.report && api.close) api.manager = manager();
    return api.manager != nullptr;
}

std::atomic<int32_t> audioTid{0};
std::atomic<long long> audioPeriodNs{0};
void* session = nullptr;
// The audio thread only keeps the longest block; the message thread reports it, because the
// platform's report call takes a lock and may make a binder call.
std::atomic<long long> longestWorkNs{0};
std::mutex helpersMutex;
std::vector<int32_t> helperTids;
std::atomic<int> helpersAsked{0}, helperError{0};
#elif defined(_WIN32)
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

bool threadFast() noexcept {
    THREAD_POWER_THROTTLING_STATE fast{THREAD_POWER_THROTTLING_CURRENT_VERSION, THREAD_POWER_THROTTLING_EXECUTION_SPEED, 0};
    return SetThreadInformation(GetCurrentThread(), ThreadPowerThrottling, &fast, sizeof fast) != 0;
}

thread_local HANDLE helperTask = nullptr;
#endif

} // namespace

void report([[maybe_unused]] long long workNs, [[maybe_unused]] long long periodNs) noexcept {
    if (!enabled) return;
#if defined(__ANDROID__)
    if (const int32_t tid = gettid(); audioTid.load(std::memory_order_relaxed) != tid)
        audioTid.store(tid, std::memory_order_relaxed);
    if (audioPeriodNs.load(std::memory_order_relaxed) != periodNs)
        audioPeriodNs.store(periodNs, std::memory_order_relaxed);
    if (workNs > longestWorkNs.load(std::memory_order_relaxed))
        longestWorkNs.store(workNs, std::memory_order_relaxed);
#elif defined(_WIN32)
    [[maybe_unused]] thread_local const bool fast = threadFast();
#endif
}

void refresh() noexcept {
#if defined(__ANDROID__)
    static std::vector<int32_t> tids;
    static long long periodNs = 0;
    std::vector<int32_t> nowTids{audioTid.load(std::memory_order_relaxed)};
    {
        const std::lock_guard<std::mutex> lock(helpersMutex);
        nowTids.insert(nowTids.end(), helperTids.begin(), helperTids.end());
    }
    const long long nowPeriodNs = audioPeriodNs.load(std::memory_order_relaxed);
    if (const long long workNs = longestWorkNs.exchange(0, std::memory_order_relaxed); session != nullptr && workNs > 0)
        api.report(session, workNs);
    if (!enabled || nowTids[0] == 0 || (nowTids == tids && nowPeriodNs == periodNs)) return;
    static const bool available = resolve();
    if (!available) return;
    void* current = std::exchange(session, nullptr);
    const auto targetNs = std::llround(chain::audioShare * static_cast<double>(nowPeriodNs));
    if (current != nullptr && nowTids != tids && (api.setThreads == nullptr || api.setThreads(current, nowTids.data(), nowTids.size()) != 0)) {
        api.close(current);
        current = nullptr;
    }
    if (current != nullptr)
        api.update(current, targetNs);
    else
        current = api.create(api.manager, nowTids.data(), nowTids.size(), targetNs);
    tids = std::move(nowTids);
    periodNs = nowPeriodNs;
    session = current;
#endif
}

bool beginHelper() noexcept {
    if (!enabled) return false;
#if defined(__ANDROID__)
    // Apps cannot make FIFO threads; this is the nice level Android gives audio threads.
    ++helpersAsked;
    if (setpriority(PRIO_PROCESS, static_cast<id_t>(gettid()), -16) != 0) {
        helperError.store(errno);
        return false;
    }
    const std::lock_guard<std::mutex> lock(helpersMutex);
    helperTids.push_back(gettid());
    return true;
#elif defined(_WIN32)
    DWORD task = 0;
    helperTask = AvSetMmThreadCharacteristicsW(L"Pro Audio", &task);
    if (helperTask == nullptr) return false;
    AvSetMmThreadPriority(helperTask, AVRT_PRIORITY_NORMAL);
    threadFast();
    return true;
#else
    return false;
#endif
}

Helpers helpers() noexcept {
#if defined(__ANDROID__)
    const std::lock_guard<std::mutex> lock(helpersMutex);
    return {helpersAsked.load(), static_cast<int>(helperTids.size()), helperError.load(), session != nullptr};
#else
    return {};
#endif
}

void endHelper() noexcept {
#if defined(__ANDROID__)
    const std::lock_guard<std::mutex> lock(helpersMutex);
    helperTids.erase(std::find(helperTids.begin(), helperTids.end(), gettid()));
#elif defined(_WIN32)
    AvRevertMmThreadCharacteristics(helperTask);
#endif
}

} // namespace livewdf::RealtimeHint
