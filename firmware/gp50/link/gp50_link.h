#ifndef LIVEWDF_GP50_LINK_H
#define LIVEWDF_GP50_LINK_H

/* GP-50 link, protocol v1 (~/Documents/livewdf-design/gp50-link-device.md "Protocol v1"): one protocol between the
 * Rig apps and the pedal over USB and Bluetooth LE. Shared by the firmware, the desktop and the mobile apps: C99, no
 * heap, the device holds at most GP50_FRAME_MAX bytes of a frame.
 *
 * Framing is OpenGP5's USB-MIDI SysEx frame (OpenGP5 docs/platform/protocols.md §1): F0, every body byte as two
 * nibbles, F7, body = crc8, class, index, length, payload. F0 and F7 never occur inside a frame, so a byte stream
 * (CDC serial, a GATT characteristic cut at any MTU) resynchronises on the next F0 the way SLIP does on END, and the
 * same bytes go over USB-MIDI and BLE-MIDI unchanged. Calls carry an id in `index` that the reply echoes; events carry
 * a sequence number there. Uploads take the DFU/XMODEM shape: a session that states length and CRC-32 up front,
 * offset-addressed chunks with a cumulative acknowledgement, a window of GP50_WINDOW chunks, go-back-N on a timeout,
 * and a resume offset when a dropped link begins the same session again. */

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GP50_PROTO_MAJOR 1
#define GP50_PROTO_MINOR 0
#define GP50_PAYLOAD_MAX 255
#define GP50_BODY_MAX (4 + GP50_PAYLOAD_MAX)
#define GP50_FRAME_MAX (2 + 2 * GP50_BODY_MAX)
#define GP50_CHUNK_MAX 200
#define GP50_WINDOW 4
#define GP50_KEY_BYTES 8
#define GP50_NAME_BYTES 16
#define GP50_SLOTS_MAX 8
#define GP50_KNOBS_MAX 12
#define GP50_KNOB_FULL 10000 /* a knob position, 0..1 on the pot, in ten-thousandths */
#define GP50_EDIT_BUFFER 0xFF
#define GP50_PATCH_MAGIC 0x4150574Cu /* "LWPA" */
#define GP50_PATCH_BYTES_MAX (24 + GP50_SLOTS_MAX * (11 + 2 * GP50_KNOBS_MAX) + 4)

enum { GP50_CLASS_CALL = 0x01, GP50_CLASS_EVENT = 0x02 };
#define GP50_GROUP 0x7E

enum {
    GP50_SET = 0x10,          /* OpenGP5 live value: id u16 = 0x8000 | slot << 5 | knob, value u32 → taken u8 */
    GP50_GET = 0x11,
    GP50_HELLO = 0x20,
    GP50_CATALOG = 0x21,
    GP50_PATCHES = 0x22,
    GP50_READ_PATCH = 0x23,
    GP50_WRITE_PATCH = 0x24,
    GP50_DELETE_PATCH = 0x25,
    GP50_SLOT = 0x26,
    GP50_DELETE_MODEL = 0x27,
    GP50_BUDGET = 0x28,
    GP50_SUBSCRIBE = 0x29,
    GP50_CHANGED = 0x2A,
    GP50_ERROR = 0x2B,
    GP50_METERS = 0x2D,
    GP50_LOAD_PATCH = 0x2E,
    GP50_BEGIN = 0x30,
    GP50_CHUNK = 0x31,
    GP50_COMMIT = 0x32,
    GP50_ABORT = 0x33
};

enum {
    GP50_OK, GP50_UNKNOWN, GP50_BAD_ARG, GP50_BUSY, GP50_NO_SPACE, GP50_CRC, GP50_ABI, GP50_STALE, GP50_OVER_BUDGET,
    GP50_NOT_FOUND, GP50_FLASH, GP50_IN_USE, GP50_VERSION
};

enum { GP50_KIND_LITE = 1, GP50_KIND_PLAN = 2, GP50_KIND_PATCH = 3 };
enum { GP50_SLOT_DEVICE, GP50_SLOT_ON, GP50_SLOT_MOVE };
enum { GP50_CHANGED_KNOB, GP50_CHANGED_EDIT, GP50_CHANGED_PATCHES };
enum { GP50_SUB_BUDGET = 1, GP50_SUB_CHANGES = 2, GP50_SUB_ERRORS = 4, GP50_SUB_METERS = 8 };

uint8_t gp50_crc8(uint8_t crc, const uint8_t* data, size_t count);
uint32_t gp50_crc32(uint32_t crc, const void* data, size_t count); /* start with 0 */

void gp50_put16(uint8_t* at, uint16_t value);
void gp50_put32(uint8_t* at, uint32_t value);
uint16_t gp50_get16(const uint8_t* at);
uint32_t gp50_get32(const uint8_t* at);

/* Writes one frame to `out` (GP50_FRAME_MAX bytes) and returns its length; 0 when the payload is too long. */
size_t gp50_encode(uint8_t frame_class, uint8_t index, const uint8_t* payload, size_t length, uint8_t* out);

typedef struct {
    uint8_t frame_class, index, length;
    const uint8_t* payload;
} gp50_frame;

typedef struct {
    uint8_t body[GP50_BODY_MAX];
    uint16_t count;
    uint8_t high, half, open;
    uint32_t dropped; /* frames thrown away for a bad CRC, length, digit or a missing F7 */
} gp50_decoder;

void gp50_decoder_init(gp50_decoder* decoder);
/* 1 when `byte` completes a valid frame, which stays readable until the next byte. */
int gp50_decode(gp50_decoder* decoder, uint8_t byte, gp50_frame* frame);

typedef struct {
    uint8_t key[GP50_KEY_BYTES]; /* all zero: an empty slot */
    uint8_t on, state, knobs;    /* state: the switch state the plan was made for */
    int16_t knob[GP50_KNOBS_MAX];
} gp50_slot;

typedef struct {
    uint16_t revision;
    char name[GP50_NAME_BYTES];
    uint8_t slots;
    gp50_slot slot[GP50_SLOTS_MAX];
} gp50_patch;

size_t gp50_patch_encode(const gp50_patch* patch, uint8_t* out); /* out: GP50_PATCH_BYTES_MAX */
int gp50_patch_decode(gp50_patch* patch, const uint8_t* bytes, size_t count); /* GP50_OK, GP50_BAD_ARG or GP50_CRC */

/* The sending side of an upload: which chunk goes next within the window. */
typedef struct {
    uint32_t length, acked, next;
    uint16_t chunk;
    uint8_t window;
} gp50_sender;

void gp50_sender_start(gp50_sender* sender, uint32_t length, uint32_t resume, uint16_t chunk, uint8_t window);
/* The next chunk's size, its offset in `offset`; 0 when the window is full or every byte is out. */
uint16_t gp50_sender_next(gp50_sender* sender, uint32_t* offset);
void gp50_sender_ack(gp50_sender* sender, uint32_t contiguous);
void gp50_sender_rewind(gp50_sender* sender); /* go back to the last acknowledged byte after a timeout */

/* The receiving side: chunks land in `store` in order; one session at a time survives a dropped link. */
typedef struct {
    uint8_t* store;
    uint32_t capacity, length, crc, have;
    uint8_t key[GP50_KEY_BYTES];
    uint8_t kind, session, open, committed;
} gp50_receiver;

/* GP50_OK and the offset to resume at in `resume`; the same kind, key, length and CRC continue the open session. */
int gp50_receiver_begin(gp50_receiver* receiver, uint8_t kind, uint32_t length, uint32_t crc, const uint8_t* key,
                        uint32_t* resume);
/* The contiguous bytes held after this chunk; a chunk past them is dropped, one before them is a repeat. */
uint32_t gp50_receiver_chunk(gp50_receiver* receiver, uint32_t offset, const uint8_t* data, size_t count);
int gp50_receiver_commit(gp50_receiver* receiver);

#ifdef __cplusplus
}
#endif

#endif
