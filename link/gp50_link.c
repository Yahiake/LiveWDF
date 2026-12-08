#include "gp50_link.h"

#include <string.h>

uint8_t gp50_crc8(uint8_t crc, const uint8_t* data, size_t count) {
    size_t i;
    int bit;
    for (i = 0; i < count; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8; ++bit)
            crc = (uint8_t)(crc & 0x80 ? crc << 1 ^ 0x07 : crc << 1);
    }
    return crc;
}

uint32_t gp50_crc32(uint32_t crc, const void* data, size_t count) {
    const uint8_t* bytes = (const uint8_t*)data;
    size_t i;
    int bit;
    crc = ~crc;
    for (i = 0; i < count; ++i) {
        crc ^= bytes[i];
        for (bit = 0; bit < 8; ++bit)
            crc = crc & 1 ? crc >> 1 ^ 0xEDB88320u : crc >> 1;
    }
    return ~crc;
}

void gp50_put16(uint8_t* at, uint16_t value) {
    at[0] = (uint8_t)value;
    at[1] = (uint8_t)(value >> 8);
}

void gp50_put32(uint8_t* at, uint32_t value) {
    gp50_put16(at, (uint16_t)value);
    gp50_put16(at + 2, (uint16_t)(value >> 16));
}

uint16_t gp50_get16(const uint8_t* at) { return (uint16_t)(at[0] | at[1] << 8); }

uint32_t gp50_get32(const uint8_t* at) { return gp50_get16(at) | (uint32_t)gp50_get16(at + 2) << 16; }

static uint8_t* nibbles(uint8_t* out, const uint8_t* bytes, size_t count) {
    size_t i;
    for (i = 0; i < count; ++i) {
        *out++ = bytes[i] >> 4;
        *out++ = bytes[i] & 0x0F;
    }
    return out;
}

size_t gp50_encode(uint8_t frame_class, uint8_t index, const uint8_t* payload, size_t length, uint8_t* out) {
    uint8_t head[4];
    uint8_t* end;
    if (length > GP50_PAYLOAD_MAX)
        return 0;
    head[0] = 0;
    head[1] = frame_class;
    head[2] = index;
    head[3] = (uint8_t)length;
    head[0] = gp50_crc8(gp50_crc8(0, head, 4), payload, length);
    out[0] = 0xF0;
    end = nibbles(nibbles(out + 1, head, 4), payload, length);
    *end++ = 0xF7;
    return (size_t)(end - out);
}

void gp50_decoder_init(gp50_decoder* decoder) { memset(decoder, 0, sizeof *decoder); }

int gp50_decode(gp50_decoder* d, uint8_t byte, gp50_frame* frame) {
    if (byte == 0xF0) {
        d->dropped += d->open && d->count > 0;
        d->open = 1;
        d->count = 0;
        d->half = 0;
        return 0;
    }
    if (!d->open)
        return 0;
    if (byte == 0xF7) {
        uint8_t crc;
        d->open = 0;
        if (d->half || d->count < 4 || d->body[3] != d->count - 4) {
            ++d->dropped;
            return 0;
        }
        crc = d->body[0];
        d->body[0] = 0;
        if (gp50_crc8(0, d->body, d->count) != crc) {
            ++d->dropped;
            return 0;
        }
        frame->frame_class = d->body[1];
        frame->index = d->body[2];
        frame->length = d->body[3];
        frame->payload = d->body + 4;
        return 1;
    }
    if (byte > 0x0F || d->count == GP50_BODY_MAX) {
        ++d->dropped;
        d->open = 0;
        return 0;
    }
    if (!d->half)
        d->high = byte;
    else
        d->body[d->count++] = (uint8_t)(d->high << 4 | byte);
    d->half ^= 1;
    return 0;
}

size_t gp50_patch_encode(const gp50_patch* patch, uint8_t* out) {
    size_t n = 24;
    int s, k;
    gp50_put32(out, GP50_PATCH_MAGIC);
    out[4] = 1;
    gp50_put16(out + 5, patch->revision);
    memcpy(out + 7, patch->name, GP50_NAME_BYTES);
    out[23] = patch->slots;
    for (s = 0; s < patch->slots; ++s) {
        const gp50_slot* slot = &patch->slot[s];
        memcpy(out + n, slot->key, GP50_KEY_BYTES);
        out[n + 8] = slot->on;
        out[n + 9] = slot->state;
        out[n + 10] = slot->knobs;
        n += 11;
        for (k = 0; k < slot->knobs; ++k, n += 2)
            gp50_put16(out + n, (uint16_t)slot->knob[k]);
    }
    gp50_put32(out + n, gp50_crc32(0, out, n));
    return n + 4;
}

int gp50_patch_decode(gp50_patch* patch, const uint8_t* bytes, size_t count) {
    size_t n = 24;
    int s, k;
    if (count < 28 || gp50_get32(bytes) != GP50_PATCH_MAGIC || bytes[4] != 1 || bytes[23] > GP50_SLOTS_MAX)
        return GP50_BAD_ARG;
    if (gp50_crc32(0, bytes, count - 4) != gp50_get32(bytes + count - 4))
        return GP50_CRC;
    memset(patch, 0, sizeof *patch);
    patch->revision = gp50_get16(bytes + 5);
    memcpy(patch->name, bytes + 7, GP50_NAME_BYTES);
    patch->slots = bytes[23];
    for (s = 0; s < patch->slots; ++s) {
        gp50_slot* slot = &patch->slot[s];
        if (n + 11 > count - 4 || bytes[n + 10] > GP50_KNOBS_MAX)
            return GP50_BAD_ARG;
        memcpy(slot->key, bytes + n, GP50_KEY_BYTES);
        slot->on = bytes[n + 8];
        slot->state = bytes[n + 9];
        slot->knobs = bytes[n + 10];
        n += 11;
        if (n + 2u * slot->knobs > count - 4)
            return GP50_BAD_ARG;
        for (k = 0; k < slot->knobs; ++k, n += 2)
            slot->knob[k] = (int16_t)gp50_get16(bytes + n);
    }
    return n == count - 4 ? GP50_OK : GP50_BAD_ARG;
}

void gp50_sender_start(gp50_sender* sender, uint32_t length, uint32_t resume, uint16_t chunk, uint8_t window) {
    sender->length = length;
    sender->acked = sender->next = resume < length ? resume : length;
    sender->chunk = chunk;
    sender->window = window;
}

uint16_t gp50_sender_next(gp50_sender* s, uint32_t* offset) {
    uint32_t left;
    if (s->next >= s->length || s->next >= s->acked + (uint32_t)s->window * s->chunk)
        return 0;
    left = s->length - s->next;
    *offset = s->next;
    s->next += left < s->chunk ? left : s->chunk;
    return (uint16_t)(s->next - *offset);
}

void gp50_sender_ack(gp50_sender* sender, uint32_t contiguous) {
    if (contiguous > sender->length)
        contiguous = sender->length;
    if (contiguous > sender->acked)
        sender->acked = contiguous;
    if (sender->next < sender->acked)
        sender->next = sender->acked;
}

void gp50_sender_rewind(gp50_sender* sender) { sender->next = sender->acked; }

int gp50_receiver_begin(gp50_receiver* r, uint8_t kind, uint32_t length, uint32_t crc, const uint8_t* key,
                        uint32_t* resume) {
    if (length > r->capacity)
        return GP50_NO_SPACE;
    if (!((r->open || r->committed) && r->kind == kind && r->length == length && r->crc == crc
          && memcmp(r->key, key, GP50_KEY_BYTES) == 0)) {
        r->open = 1;
        r->kind = kind;
        r->length = length;
        r->crc = crc;
        r->have = 0;
        r->committed = 0;
        memcpy(r->key, key, GP50_KEY_BYTES);
        ++r->session;
    }
    *resume = r->have;
    return GP50_OK;
}

uint32_t gp50_receiver_chunk(gp50_receiver* r, uint32_t offset, const uint8_t* data, size_t count) {
    if (r->open && offset == r->have && count <= r->length - offset) {
        memcpy(r->store + offset, data, count);
        r->have += (uint32_t)count;
    }
    return r->have;
}

int gp50_receiver_commit(gp50_receiver* r) {
    if (r->committed)
        return GP50_OK;
    if (!r->open || r->have != r->length)
        return GP50_BAD_ARG;
    if (gp50_crc32(0, r->store, r->length) != r->crc) {
        r->have = 0;
        return GP50_CRC;
    }
    r->open = 0;
    r->committed = 1;
    return GP50_OK;
}
