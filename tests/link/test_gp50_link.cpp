#include <catch2.hpp>

#include "gp50_link.h"

#include <algorithm>
#include <cstdint>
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
