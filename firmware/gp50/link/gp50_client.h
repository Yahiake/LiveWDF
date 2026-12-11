#pragma once

#include "gp50_link.h"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace livewdf::gp50 {

/// Bytes to and from the pedal: a USB serial port, the simulator's socket, later a BLE characteristic.
class Transport {
public:
    virtual ~Transport() = default;
    virtual bool open() = 0;
    virtual void close() = 0;
    /// Bytes read, 0 on a timeout, -1 once the link is gone.
    virtual int read(uint8_t* buffer, int capacity, int timeoutMs) = 0;
    virtual bool write(const uint8_t* bytes, int count) = 0;
    /// The largest write the link takes: 20 on a BLE characteristic at the default MTU.
    virtual int mtu() const { return 4096; }
};

std::unique_ptr<Transport> socketTransport(std::string host, int port);
std::unique_ptr<Transport> serialTransport(std::string path);
std::vector<std::string> serialPorts();

inline constexpr int linkLost = -1, timedOut = -2;

/// The app side of the link: numbered calls with retries, events, and resumable uploads. A reader thread decodes;
/// calls block the thread that makes them, which is the app's link thread, never the audio or message thread.
class Client {
public:
    explicit Client(std::unique_ptr<Transport> transport);
    ~Client();
    bool start();
    void stop();
    bool alive() const { return alive_; }
    /// 7E `cmd` `args`; the reply's status (`reply` gets the bytes after it), or linkLost / timedOut.
    int call(uint8_t cmd, std::span<const uint8_t> args, std::vector<uint8_t>* reply = nullptr, int timeoutMs = 500,
             int tries = 3);
    /// Uploads and commits `blob`; a session the device still holds for the same key resumes where it stopped.
    int upload(uint8_t kind, std::span<const uint8_t> blob, std::span<const uint8_t, GP50_KEY_BYTES> key, uint8_t knobs,
               const std::string& name, const std::function<void(uint32_t done, uint32_t total)>& progress,
               uint8_t* session = nullptr);
    /// Events as the reader thread decodes them: cmd, then the bytes after it.
    std::function<void(uint8_t cmd, std::span<const uint8_t> body)> onEvent;
    uint32_t droppedFrames() const { return dropped_; }

private:
    void readLoop();
    bool send(uint8_t index, std::span<const uint8_t> payload);
    uint8_t nextId();

    std::unique_ptr<Transport> transport_;
    std::thread reader_;
    std::atomic<bool> alive_{false}, stopping_{false};
    std::atomic<uint32_t> dropped_{0};
    std::mutex sendMutex_, mutex_;
    std::condition_variable replied_;
    struct Pending { bool waiting = false, done = false; std::vector<uint8_t> payload; };
    std::array<Pending, 256> pending_;
    uint8_t lastId_ = 0, chunkSession_ = 0;
    uint32_t chunkAck_ = 0;
};

} // namespace livewdf::gp50
