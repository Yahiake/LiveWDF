#include "../source/BlockWorker.h"

// The worker pins itself through Calibration, which pulls in the whole engine; the test runs unpinned.
int livewdf::Calibration::helperCpu(int) noexcept { return -1; }
bool livewdf::Calibration::pin(std::thread::native_handle_type, int) noexcept { return false; }

int main() {
    livewdf::BlockWorker worker;
    worker.start();
    auto job = [] {};
    const bool posted = worker.post(job);
    if (posted) {
        if (!worker.takeBack())
            worker.join();
    }
    return !worker.realtime() && posted;
}
