/* Host regression test for the GP-50 controller's catalog and saved patches.
 * Compile with OpenGP50's platform/{nds32,dsp,host/include} include paths,
 * -DGP5_HOST -DGP5_CTL_SIDE -DGP50_BOARD -DGP5_BLOCK=32 -ffunction-sections -fdata-sections
 * and link with -Wl,--gc-sections -lm. */
#include <assert.h>
#include "../opengp5/nds32/lean_firmware.c"

static const uint8_t pre[] = { 1 }, whole[] = { 2 }, power[] = { 3 };
const lean_model lean_model_table[257] = {
    [0] = { .name = "Split Pre", .kind = LEAN_AMP, .data = pre, .bytes = sizeof pre, .slots = 1u,
            .knobs = 1, .knob_name = { "Gain" }, .knob_default = { 128, 255 } },
    [1 ... 252] = { .name = "Unused" },
    [253] = { .name = "First Throw", .knob_default = { 0 } },
    [254] = { .name = "Split Power", .kind = LEAN_POWER, .data = power, .bytes = sizeof power, .slots = 1u,
              .knobs = 1, .knob_name = { "Master" }, .knob_default = { 128, 255 } },
    [255] = { .name = "Whole", .kind = LEAN_AMP, .data = whole, .bytes = sizeof whole, .slots = 1u,
              .knobs = 1, .knob_name = { "Gain" }, .knob_default = { 128, 255 } },
    [256] = { .name = "Last Throw", .knob_default = { 1 } },
};
const unsigned lean_model_count = sizeof lean_model_table / sizeof lean_model_table[0];
const lean_switch lean_switch_table[] = { { .model = 252, .throws = 2, .member = { 253, 256 } } };
const unsigned lean_switch_count = 1;
static const lean_old_row old_rows[] = {
    { 0, { [1 ... LEAN_KNOBS - 1] = 0xFFu } },
    { 254, { [1 ... LEAN_KNOBS - 1] = 0xFFu } },
    { 255, { [1 ... LEAN_KNOBS - 1] = 0xFFu } },
    { LEAN_NO_MODEL, { 0 } },
};
const lean_old_pack lean_old_packs[] = { { 1, 4, old_rows } };
const unsigned lean_old_pack_count = 1;
const float lean_adjust_w[LEAN_ADJUST_POINTS];
const lean_playback lean_playback_table[1];
const unsigned lean_playback_count = 0;

static uint8_t storage[GP5_STORE_MAX];
static unsigned bytes, now;

uint32_t gp5_ms(void) { return now; }
void gp5_log(const char *fmt, ...) { (void)fmt; }
unsigned gp5_store_load(uint32_t id, void *dst, unsigned max)
{
    assert(id == store_id(0) && bytes <= max);
    memcpy(dst, storage, bytes);
    return bytes;
}
int gp5_store_save(uint32_t id, const void *src, unsigned len)
{
    assert(id == store_id(0) && len <= sizeof storage);
    memcpy(storage, src, len);
    bytes = len;
    return 0;
}

static void check_upload(const uint8_t *amp, int upload_power)
{
    uint8_t p[LEAN_BLOB_CHUNK + 16];
    int data = 0, amp_state = 0, power_data = 0;
    for (unsigned n; (n = next_frame(p));) {
        unsigned cmd = p[0] | p[1] << 8;
        if (cmd == LEAN_CMD_BLOB_BEGIN && p[4] == LEAN_AMP) assert(n == 12 && p[6] == 0);
        if (cmd == LEAN_CMD_BLOB_DATA && p[4] == LEAN_AMP) {
            assert(amp && n == 13 && p[12] == *amp);
            data++;
        }
        if (cmd == LEAN_CMD_BLOB_DATA && p[4] == LEAN_POWER) {
            assert(n == 13 && p[12] == *power);
            power_data++;
        }
        if (cmd == LEAN_CMD_SLOT && p[4] == LEAN_AMP) {
            assert(n == 12 + LEAN_KNOBS && p[5] == (amp ? 0u : LEAN_NO_TOKEN));
            amp_state++;
        }
        if (cmd == LEAN_CMD_SLOT && p[4] == LEAN_POWER) assert(p[5] == 254);
    }
    assert(data == (amp != 0) && amp_state == 1);
    assert(power_data == upload_power);
}

static void check_upload_retry(unsigned failed, const uint8_t *amp)
{
    uint8_t p[LEAN_BLOB_CHUNK + 16];
    unsigned n;
    do {
        n = fw_take_frame(p, sizeof p);
        assert(n != 0);
    } while ((p[0] | (unsigned)p[1] << 8) != failed);
    for (unsigned retry = 0; retry < 3; retry++) {
        if (retry) assert(fw_take_frame(p, sizeof p) == n);
        fw_frame_reply(0, 0, 0);
    }
    assert(!fw_take_frame(p, sizeof p));
    now += 500;
    assert(fw_take_frame(p, sizeof p) == 12 && p[0] == (LEAN_CMD_BLOB_BEGIN & 0xFFu));
    check_upload(amp, 0);
}

int main(void)
{
    assert(lean_switch_of(256) == &lean_switch_table[0]);
    assert(lean_throw_member(256, 0) == 253);
    assert(!lean_switch_of(1));

    lean_patch split, loaded;
    stored_v1 saved = { .pack = 1, .name = "Edited Split", .level = 67, .bpm10 = 1200 };
    for (unsigned s = 0; s < LEAN_SLOTS; s++) {
        saved.slot[s].model = 255u;
        saved.order[s] = (uint8_t)s;
    }
    saved.order[LEAN_EQ] = LEAN_POWER;
    saved.order[LEAN_POWER] = LEAN_EQ;
    saved.slot[LEAN_AMP].model = 0; saved.slot[LEAN_AMP].on = 1; saved.slot[LEAN_AMP].knob[0] = 123;
    saved.slot[LEAN_POWER].model = 1; saved.slot[LEAN_POWER].on = 1; saved.slot[LEAN_POWER].knob[0] = 207;
    saved.slot[LEAN_CAB].model = 3;
    assert(!gp5_store_save(store_id(0), &saved, sizeof saved));
    assert(lean_store_load(0, &split));
    assert(split.slot[LEAN_AMP].model == 0 && split.slot[LEAN_AMP].knob[0] == 123);
    assert(split.slot[LEAN_POWER].model == 254 && split.slot[LEAN_POWER].knob[0] == 207);
    assert(split.slot[LEAN_CAB].model == LEAN_NO_MODEL && split.slot[LEAN_EQ].model == LEAN_NO_MODEL);
    assert(!lean_store_save(0, &split) && !memcmp(storage, "LWP2", 4));
    assert(lean_store_load(0, &loaded));
    assert(!memcmp(loaded.order, saved.order, sizeof loaded.order));
    assert(loaded.slot[LEAN_AMP].model == 0 && loaded.slot[LEAN_AMP].knob[0] == 123);
    assert(loaded.slot[LEAN_POWER].model == 254 && loaded.slot[LEAN_POWER].knob[0] == 207);

    fw_dsp_ready();
    lean_engine_load(&loaded);
    check_upload(pre, 1);

    saved.slot[LEAN_AMP].model = 2;
    assert(!gp5_store_save(store_id(0), &saved, sizeof saved) && lean_store_load(0, &loaded));
    assert(loaded.slot[LEAN_AMP].model == 255);
    lean_slot_set(&loaded.slot[LEAN_AMP], 255);
    loaded.slot[LEAN_AMP].knob[0] = 57;
    assert(!lean_store_save(0, &loaded));
    memset(&loaded, 0, sizeof loaded);
    assert(lean_store_load(0, &loaded));
    assert(loaded.slot[LEAN_AMP].model == 255 && loaded.slot[LEAN_AMP].knob[0] == 57);
    lean_engine_load(&loaded);
    check_upload(whole, 0);

    lean_engine_load(&split);
    check_upload_retry(LEAN_CMD_BLOB_BEGIN, pre);
    lean_engine_load(&loaded);
    check_upload_retry(LEAN_CMD_BLOB_DATA, whole);
    lean_engine_load(&split);
    check_upload_retry(LEAN_CMD_BLOB_END, pre);

    uint8_t p[LEAN_BLOB_CHUNK + 16];
    lean_engine_load(&loaded);
    assert(next_frame(p) == 5 && p[0] == (LEAN_CMD_HOLD & 0xFFu));
    assert(next_frame(p) == 12 && p[0] == (LEAN_CMD_BLOB_BEGIN & 0xFFu));
    lean_engine_load(&split);
    check_upload(pre, 0);

    loaded.slot[LEAN_AMP].model = LEAN_NO_MODEL;
    lean_engine_load(&loaded);
    check_upload(0, 0);
    return 0;
}
