#pragma once

#if defined(__linux__) && !defined(__ANDROID__) && defined(__x86_64__)
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <linux/perf_event.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <x86intrin.h>
#endif

namespace wdf {

struct ThreadWork {
    long long instructions = 0, cycles = 0;
};

/// User-space instructions this thread has retired and the cycles they took, for the bench: the instructions are a count of
/// work that neither the core it runs on nor other load changes. Read without a system call (perf's mapped counter page); 0 where the kernel gives none.
inline ThreadWork threadWork() noexcept {
#if defined(__linux__) && !defined(__ANDROID__) && defined(__x86_64__)
    // A hybrid CPU counts each core type apart; a thread that moves adds up on both.
    thread_local const std::array<perf_event_mmap_page*, 4> pages = [] {
        std::array<perf_event_mmap_page*, 4> found{};
        size_t at = 0;
        for (const char* type : {"/sys/bus/event_source/devices/cpu_core/type", "/sys/bus/event_source/devices/cpu_atom/type", ""}) {
            unsigned long long pmu = 0;
            if (std::FILE* f = *type ? std::fopen(type, "r") : nullptr) {
                if (std::fscanf(f, "%llu", &pmu) != 1)
                    pmu = 0;
                std::fclose(f);
            }
            if (at == found.size() || (!pmu && (*type || at)))
                continue;
            for (unsigned long long event : {PERF_COUNT_HW_INSTRUCTIONS, PERF_COUNT_HW_CPU_CYCLES}) {
                perf_event_attr attr{};
                attr.size = sizeof attr, attr.type = PERF_TYPE_HARDWARE, attr.config = event | pmu << 32;
                attr.exclude_kernel = attr.exclude_hv = 1;
                const long fd = syscall(SYS_perf_event_open, &attr, 0, -1, -1, 0);
                void* page = fd < 0 ? MAP_FAILED : mmap(nullptr, size_t(sysconf(_SC_PAGESIZE)), PROT_READ, MAP_SHARED, int(fd), 0);
                found[at++] = page == MAP_FAILED ? nullptr : static_cast<perf_event_mmap_page*>(page);
            }
        }
        return found;
    }();
    long long sum[2]{};
    for (size_t k = 0; k < pages.size(); ++k) {
        const auto* page = pages[k];
        if (!page)
            continue;
        std::uint32_t before;
        long long count;
        do {
            before = *const_cast<const volatile __u32*>(&page->lock);
            std::atomic_signal_fence(std::memory_order_seq_cst);
            const std::uint32_t index = page->index;
            count = page->offset;
            if (page->cap_user_rdpmc && index)
                count += static_cast<long long>(_rdpmc(int(index - 1)) << (64 - page->pmc_width)) >> (64 - page->pmc_width);
            std::atomic_signal_fence(std::memory_order_seq_cst);
        } while (*const_cast<const volatile __u32*>(&page->lock) != before);
        sum[k % 2] += count;
    }
    return {sum[0], sum[1]};
#else
    return {};
#endif
}

} // namespace wdf
