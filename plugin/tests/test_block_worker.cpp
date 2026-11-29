#include "../source/BlockWorker.h"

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
