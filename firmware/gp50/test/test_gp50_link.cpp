#include <catch2.hpp>

#include "gp50_client.h"
#include "gp50_sim.h"
#include "lite_player.h"

#include <algorithm>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <set>
#include <vector>

namespace {

std::vector<uint8_t> frame(uint8_t index, const std::vector<uint8_t>& payload) {
    uint8_t out[GP50_FRAME_MAX];
    return {out, out + gp50_encode(GP50_CLASS_CALL, index, payload.data(), payload.size(), out)};
}

} // namespace

TEST_CASE("gp50 link frames come through a stream cut at 20 bytes, corrupted ones are dropped", "[link]") {
    auto flipped = frame(8, {0x7E, 0x21, 0, 0});
    flipped[5] ^= 0x01;
    auto unterminated = frame(9, std::vector<uint8_t>(GP50_PAYLOAD_MAX, 0xA5));
    REQUIRE(unterminated.size() == GP50_FRAME_MAX);
    unterminated.resize(100);
    std::vector<uint8_t> stream{0x55, 0xF7};
    for (const auto& part : {unterminated, flipped, frame(7, {0x7E, 0x20, 1, 0})})
        stream.insert(stream.end(), part.begin(), part.end());

    gp50_decoder decoder;
    gp50_decoder_init(&decoder);
    std::vector<int> taken;
    for (size_t at = 0; at < stream.size(); at += 20)
        for (size_t i = at; i < std::min(stream.size(), at + 20); ++i)
            if (gp50_frame f; gp50_decode(&decoder, stream[i], &f)) {
                taken.push_back(f.index);
                REQUIRE(std::vector<uint8_t>(f.payload, f.payload + f.length) == std::vector<uint8_t>{0x7E, 0x20, 1, 0});
            }
    REQUIRE(taken == std::vector<int>{7});
    REQUIRE(decoder.dropped == 2);
}

TEST_CASE("gp50 uploads resend lost and reordered chunks and resume after a dropped link", "[link]") {
    std::vector<uint8_t> blob(5000), store(8192);
    for (size_t i = 0; i < blob.size(); ++i)
        blob[i] = static_cast<uint8_t>(i * 131 + 7);
    const uint32_t crc = gp50_crc32(0, blob.data(), blob.size());
    const uint8_t key[GP50_KEY_BYTES] = {1, 2, 3, 4, 5, 6, 7, 8};
    gp50_receiver receiver{};
    receiver.store = store.data();
    receiver.capacity = static_cast<uint32_t>(store.size());
    uint32_t resume = 99;
    REQUIRE(gp50_receiver_begin(&receiver, GP50_KIND_LITE, 5000, crc, key, &resume) == GP50_OK);
    REQUIRE(resume == 0);

    gp50_sender sender;
    gp50_sender_start(&sender, 5000, resume, GP50_CHUNK_MAX, GP50_WINDOW);
    for (int round = 0; sender.acked < 2600; ++round) {
        std::vector<std::pair<uint32_t, uint16_t>> window;
        uint32_t offset;
        while (const uint16_t count = gp50_sender_next(&sender, &offset))
            window.emplace_back(offset, count);
        if (round == 1)
            window.erase(window.begin()); // lost: the rest arrive past the gap and are dropped
        if (round == 2)
            std::swap(window[0], window[1]);
        const uint32_t before = sender.acked;
        for (const auto& [at, count] : window)
            gp50_sender_ack(&sender, gp50_receiver_chunk(&receiver, at, blob.data() + at, count));
        if (sender.acked == before)
            gp50_sender_rewind(&sender);
    }

    // The link drops; the app begins the same session again and continues where the pedal stopped.
    REQUIRE(gp50_receiver_begin(&receiver, GP50_KIND_LITE, 5000, crc, key, &resume) == GP50_OK);
    REQUIRE(resume == receiver.have);
    REQUIRE(resume >= 2600);
    gp50_sender_start(&sender, 5000, resume, GP50_CHUNK_MAX, GP50_WINDOW);
    uint32_t offset;
    while (const uint16_t count = gp50_sender_next(&sender, &offset))
        gp50_sender_ack(&sender, gp50_receiver_chunk(&receiver, offset, blob.data() + offset, count));
    REQUIRE(gp50_receiver_commit(&receiver) == GP50_OK);
    REQUIRE(std::equal(blob.begin(), blob.end(), store.begin()));
}

namespace {

// The simulated pedal behind a 20-byte link that loses, corrupts and reorders frames and can be cut.
class FaultyLink final : public livewdf::gp50::Transport {
public:
    FaultyLink(gp50_sim& sim, std::set<int> lost, std::set<int> corrupt, std::set<int> late, int cutAt)
        : sim_(sim), lost_(std::move(lost)), corrupt_(std::move(corrupt)), late_(std::move(late)), cutAt_(cutAt) {}
    bool open() override {
        sim_.user = this;
        sim_.emit = [](void* self, const uint8_t* bytes, size_t count) {
            auto& link = *static_cast<FaultyLink*>(self);
            link.in_.insert(link.in_.end(), bytes, bytes + count);
            link.ready_.notify_all();
        };
        return true;
    }
    void close() override {}
    int read(uint8_t* buffer, int capacity, int timeoutMs) override {
        std::unique_lock lock(mutex_);
        ready_.wait_for(lock, std::chrono::milliseconds(timeoutMs), [&] { return !in_.empty() || cut_; });
        if (in_.empty())
            return cut_ ? -1 : 0;
        const auto n = std::min<size_t>(static_cast<size_t>(capacity), in_.size());
        std::copy_n(in_.begin(), n, buffer);
        in_.erase(in_.begin(), in_.begin() + static_cast<long>(n));
        return static_cast<int>(n);
    }
    bool write(const uint8_t* bytes, int count) override {
        REQUIRE(count <= mtu());
        const std::lock_guard lock(mutex_);
        for (int i = 0; i < count && !cut_; ++i) {
            frame_.push_back(bytes[i]);
            if (bytes[i] != 0xF7)
                continue;
            if (++frames_ == cutAt_) {
                cut_ = true;
                ready_.notify_all();
            } else if (corrupt_.contains(frames_)) {
                frame_[frame_.size() / 2] ^= 0x01;
            }
            if (late_.contains(frames_))
                held_ = frame_;
            else if (!cut_ && !lost_.contains(frames_)) {
                gp50_sim_input(&sim_, frame_.data(), frame_.size());
                gp50_sim_input(&sim_, held_.data(), held_.size());
                held_.clear();
            }
            frame_.clear();
        }
        return !cut_;
    }
    int mtu() const override { return 20; }

private:
    gp50_sim& sim_;
    std::set<int> lost_, corrupt_, late_;
    int cutAt_, frames_ = 0;
    bool cut_ = false;
    std::vector<uint8_t> frame_, held_, in_;
    std::mutex mutex_;
    std::condition_variable ready_;
};

} // namespace

TEST_CASE("gp50 client uploads to the simulated pedal through faults and a cut link, and over-budget picks are refused", "[link]") {
    using namespace livewdf::gp50;
    auto sim = std::make_unique<gp50_sim>();
    gp50_sim_init(sim.get(), 2000);
    lite_player_blob_header header{};
    header.magic = LITE_PLAYER_MAGIC;
    header.version = LITE_PLAYER_VERSION;
    header.bytes = 12000;
    std::vector<uint8_t> blob(sizeof header + header.bytes);
    std::memcpy(blob.data(), &header, sizeof header);
    for (size_t i = sizeof header; i < blob.size(); ++i)
        blob[i] = static_cast<uint8_t>(i * 7);
    const std::array<uint8_t, GP50_KEY_BYTES> key{9, 9, 9, 9, 1, 2, 3, 4};

    Client first(std::make_unique<FaultyLink>(*sim, std::set{8}, std::set{12}, std::set{15}, 40));
    REQUIRE(first.start());
    REQUIRE(first.call(GP50_HELLO, std::array<uint8_t, 2>{GP50_PROTO_MAJOR, GP50_PROTO_MINOR}) == GP50_OK);
    REQUIRE(first.upload(GP50_KIND_LITE, blob, key, 2, "My boost", {}) == linkLost);
    first.stop();

    Client second(std::make_unique<FaultyLink>(*sim, std::set<int>{}, std::set<int>{}, std::set<int>{}, -1));
    REQUIRE(second.start());
    uint32_t resumedAt = 0;
    REQUIRE(second.upload(GP50_KIND_LITE, blob, key, 2, "My boost",
                          [&](uint32_t done, uint32_t) { resumedAt = resumedAt ? resumedAt : done; }) == GP50_OK);
    REQUIRE(resumedAt > 4000);
    REQUIRE(sim->models == 13);
    REQUIRE(std::equal(blob.begin(), blob.end(), sim->store));

    // The edit buffer plays a TS808; the biggest Lite next to it does not fit and nothing changes.
    const auto revision = sim->edit.revision;
    std::array<uint8_t, 2 + GP50_KEY_BYTES> pick{GP50_SLOT_DEVICE, 1};
    std::memcpy(&pick[2], sim->model[11].key, GP50_KEY_BYTES);
    std::vector<uint8_t> reply;
    REQUIRE(second.call(GP50_SLOT, pick, &reply) == GP50_OVER_BUDGET);
    REQUIRE(gp50_get32(&reply[6]) > gp50_get32(&reply[10]));
    REQUIRE(sim->edit.revision == revision);
    REQUIRE(sim->edit.slots == 1);
}
