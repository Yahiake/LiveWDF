#include "gp50_client.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace livewdf::gp50 {

#if !defined(_WIN32)
namespace {

class FdTransport : public Transport {
public:
    void close() override {
        if (fd_ >= 0)
            ::close(fd_);
        fd_ = -1;
    }
    int read(uint8_t* buffer, int capacity, int timeoutMs) override {
        pollfd p{fd_, POLLIN, 0};
        const int ready = ::poll(&p, 1, timeoutMs);
        if (ready == 0)
            return 0;
        const auto n = ready > 0 ? ::read(fd_, buffer, static_cast<size_t>(capacity)) : -1;
        return n > 0 ? static_cast<int>(n) : -1;
    }
    bool write(const uint8_t* bytes, int count) override {
        while (count > 0) {
            // A peer gone between two writes must not raise SIGPIPE and end the app.
            const auto n = socket_ ? ::send(fd_, bytes, static_cast<size_t>(count), noSignal) : ::write(fd_, bytes, static_cast<size_t>(count));
            if (n <= 0)
                return false;
            bytes += n;
            count -= static_cast<int>(n);
        }
        return true;
    }

protected:
#ifdef MSG_NOSIGNAL
    static constexpr int noSignal = MSG_NOSIGNAL;
#else
    static constexpr int noSignal = 0;
#endif
    int fd_ = -1;
    bool socket_ = false;
};

class SocketTransport final : public FdTransport {
public:
    SocketTransport(std::string host, int port) : host_(std::move(host)), port_(port) {}
    ~SocketTransport() override { close(); }
    bool open() override {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(static_cast<uint16_t>(port_));
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd_ < 0 || ::inet_pton(AF_INET, host_.c_str(), &address.sin_addr) != 1
            || ::connect(fd_, reinterpret_cast<sockaddr*>(&address), sizeof address) != 0) {
            close();
            return false;
        }
        const int on = 1;
        ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
#ifdef SO_NOSIGPIPE
        ::setsockopt(fd_, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof on);
#endif
        socket_ = true;
        return true;
    }

private:
    std::string host_;
    int port_;
};

class SerialTransport final : public FdTransport {
public:
    explicit SerialTransport(std::string path) : path_(std::move(path)) {}
    ~SerialTransport() override { close(); }
    bool open() override {
        fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY);
        termios mode{};
        if (fd_ < 0 || ::tcgetattr(fd_, &mode) != 0) {
            close();
            return false;
        }
        ::cfmakeraw(&mode);
        ::tcsetattr(fd_, TCSANOW, &mode);
        return true;
    }

private:
    std::string path_;
};

} // namespace

std::unique_ptr<Transport> socketTransport(std::string host, int port) {
    return std::make_unique<SocketTransport>(std::move(host), port);
}

std::unique_ptr<Transport> serialTransport(std::string path) { return std::make_unique<SerialTransport>(std::move(path)); }

std::vector<std::string> serialPorts() {
    std::vector<std::string> ports;
    std::error_code error;
    for (const auto& entry : std::filesystem::directory_iterator("/dev", error)) {
        const auto name = entry.path().filename().string();
        if (name.starts_with("ttyACM") || name.starts_with("ttyUSB") || name.starts_with("cu.usbmodem"))
            ports.push_back(entry.path().string());
    }
    std::ranges::sort(ports);
    return ports;
}
#else
std::unique_ptr<Transport> socketTransport(std::string, int) { return nullptr; }
std::unique_ptr<Transport> serialTransport(std::string) { return nullptr; }
std::vector<std::string> serialPorts() { return {}; }
#endif

Client::Client(std::unique_ptr<Transport> transport) : transport_(std::move(transport)) {}

Client::~Client() { stop(); }

bool Client::start() {
    if (transport_ == nullptr || !transport_->open())
        return false;
    alive_ = true;
    stopping_ = false;
    reader_ = std::thread([this] { readLoop(); });
    return true;
}

void Client::stop() {
    stopping_ = true;
    if (reader_.joinable())
        reader_.join();
    if (transport_ != nullptr)
        transport_->close();
    alive_ = false;
    replied_.notify_all();
}

void Client::readLoop() {
    gp50_decoder decoder;
    gp50_decoder_init(&decoder);
    uint8_t buffer[512];
    while (!stopping_) {
        const int n = transport_->read(buffer, sizeof buffer, 50);
        if (n < 0) {
            const std::lock_guard lock(mutex_);
            alive_ = false;
            replied_.notify_all();
            return;
        }
        for (int i = 0; i < n; ++i) {
            gp50_frame frame;
            if (!gp50_decode(&decoder, buffer[i], &frame) || frame.length < 2 || frame.payload[0] != GP50_GROUP)
                continue;
            const std::span<const uint8_t> payload(frame.payload, frame.length);
            if (frame.frame_class == GP50_CLASS_EVENT) {
                if (onEvent)
                    onEvent(payload[1], payload.subspan(2));
                continue;
            }
            const std::lock_guard lock(mutex_);
            if (payload[1] == GP50_CHUNK && payload.size() >= 8 && payload[3] == chunkSession_)
                chunkAck_ = std::max(chunkAck_, gp50_get32(&payload[4]));
            else if (auto& pending = pending_[frame.index]; pending.waiting) {
                pending.payload.assign(payload.begin() + 2, payload.end());
                pending.done = true;
            }
            replied_.notify_all();
        }
        dropped_ = decoder.dropped;
    }
}

uint8_t Client::nextId() {
    const std::lock_guard lock(mutex_);
    lastId_ = static_cast<uint8_t>(lastId_ == 255 ? 1 : lastId_ + 1);
    return lastId_;
}

bool Client::send(uint8_t index, std::span<const uint8_t> payload) {
    uint8_t frame[GP50_FRAME_MAX];
    const auto length = static_cast<int>(gp50_encode(GP50_CLASS_CALL, index, payload.data(), payload.size(), frame));
    const std::lock_guard lock(sendMutex_);
    for (int at = 0; at < length; at += transport_->mtu())
        if (!transport_->write(frame + at, std::min(transport_->mtu(), length - at)))
            return false;
    return true;
}

int Client::call(uint8_t cmd, std::span<const uint8_t> args, std::vector<uint8_t>* reply, int timeoutMs, int tries) {
    std::vector<uint8_t> payload{GP50_GROUP, cmd};
    payload.insert(payload.end(), args.begin(), args.end());
    for (int attempt = 0; attempt < tries && alive_; ++attempt) {
        const uint8_t id = nextId();
        std::unique_lock lock(mutex_);
        auto& pending = pending_[id];
        pending = {true, false, {}};
        lock.unlock();
        if (!send(id, payload))
            return linkLost;
        lock.lock();
        replied_.wait_for(lock, std::chrono::milliseconds(timeoutMs), [&] { return pending.done || !alive_; });
        pending.waiting = false;
        if (pending.done && !pending.payload.empty()) {
            // OpenGP5's live value answers "taken", not a status.
            const int status = cmd == GP50_SET ? (pending.payload[0] ? 0 : int{GP50_BAD_ARG}) : pending.payload[0];
            if (reply != nullptr)
                reply->assign(pending.payload.begin() + 1, pending.payload.end());
            return status;
        }
    }
    return alive_ ? timedOut : linkLost;
}

int Client::upload(uint8_t kind, std::span<const uint8_t> blob, std::span<const uint8_t, GP50_KEY_BYTES> key,
                   uint8_t knobs, const std::string& name, const std::function<void(uint32_t, uint32_t)>& progress,
                   uint8_t* session) {
    const auto length = static_cast<uint32_t>(blob.size());
    std::vector<uint8_t> args(18 + GP50_NAME_BYTES), reply;
    args[0] = kind;
    gp50_put32(&args[1], length);
    gp50_put32(&args[5], gp50_crc32(0, blob.data(), blob.size()));
    std::ranges::copy(key, args.begin() + 9);
    args[17] = knobs;
    std::memcpy(&args[18], name.data(), std::min<size_t>(name.size(), GP50_NAME_BYTES));
    if (const int status = call(GP50_BEGIN, args, &reply); status != GP50_OK || reply.size() < 8)
        return status == GP50_OK ? GP50_BAD_ARG : status;
    const uint8_t sid = reply[0];
    gp50_sender sender;
    gp50_sender_start(&sender, length, gp50_get32(&reply[1]),
                      std::min<uint16_t>(gp50_get16(&reply[5]), GP50_CHUNK_MAX), std::max<uint8_t>(reply[7], 1));
    {
        const std::lock_guard lock(mutex_);
        chunkSession_ = sid;
        chunkAck_ = sender.acked;
    }
    if (progress)
        progress(sender.acked, length);
    for (int stalls = 0; sender.acked < length;) {
        uint32_t offset = 0;
        while (const uint16_t count = gp50_sender_next(&sender, &offset)) {
            std::vector<uint8_t> chunk{GP50_GROUP, GP50_CHUNK, sid, 0, 0, 0, 0};
            gp50_put32(&chunk[3], offset);
            chunk.insert(chunk.end(), blob.begin() + offset, blob.begin() + offset + count);
            if (!send(nextId(), chunk))
                return linkLost;
        }
        uint32_t ack;
        {
            std::unique_lock lock(mutex_);
            replied_.wait_for(lock, std::chrono::milliseconds(1000), [&] { return chunkAck_ > sender.acked || !alive_; });
            ack = chunkAck_;
        }
        if (!alive_)
            return linkLost;
        if (ack > sender.acked) {
            gp50_sender_ack(&sender, ack);
            stalls = 0;
            if (progress)
                progress(sender.acked, length);
        } else if (++stalls > 8) {
            return timedOut;
        } else {
            gp50_sender_rewind(&sender);
        }
    }
    if (session != nullptr)
        *session = sid;
    return call(GP50_COMMIT, std::span<const uint8_t>(&sid, 1), nullptr, 2000);
}

} // namespace livewdf::gp50
