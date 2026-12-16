#include "gp50_sim.h"

#include "lite_player.h"
#include "rig_budget.h"

#include <string.h>

#define BUDGET_CYCLES 278464u /* per 64 samples at 44.1 kHz, from hardware block counts */
#define FIXED_SLOTS 68300u     /* cab 38k, hall 24.8k, delay 3.6k, gate 1.9k emulated slots: fixed on this pedal */
#define DSP_RAM (96u * 1024u)  /* large RAM left for models once cab, delay and reverb leave the DSP */
#define LITE_SLOTS 51000u      /* what a freshly uploaded Lite is costed at until it is benched */

/* Emulated Thumb slots per block (E22, 42k-60k per Lite), times the unmeasured cycles per slot. */
static const struct {
    const char* name;
    uint32_t slots;
    uint8_t knobs;
} factory[] = {
    {"MXR Micro Amp", 42000, 1},      {"DOD 250", 44000, 2},           {"Ibanez TS808", 46000, 3},
    {"Boss SD-1", 47000, 3},          {"Klon Centaur", 48000, 3},      {"Champ 5F1 pre", 50000, 1},
    {"Orange Squeezer", 51000, 1},    {"Deluxe power", 52000, 1},      {"JCM800 power", 54000, 2},
    {"LA-2A", 56000, 2},              {"Bassman pre", 58000, 4},       {"Hiwatt DR103 pre", 60000, 5},
};

static uint32_t scaled(const gp50_sim* sim, uint32_t slots) {
    return (uint32_t)((uint64_t)slots * sim->cycles_per_slot_milli / 1000u);
}

static gp50_sim_model* find(gp50_sim* sim, const uint8_t* key) {
    int i;
    for (i = 0; i < sim->models; ++i)
        if (memcmp(sim->model[i].key, key, GP50_KEY_BYTES) == 0)
            return &sim->model[i];
    return NULL;
}

static void send(gp50_sim* sim, uint8_t frame_class, uint8_t index, const uint8_t* payload, size_t length) {
    uint8_t frame[GP50_FRAME_MAX];
    sim->emit(sim->user, frame, gp50_encode(frame_class, index, payload, length, frame));
}

static void event(gp50_sim* sim, uint8_t bit, const uint8_t* body, size_t length) {
    uint8_t payload[GP50_PAYLOAD_MAX];
    if (!(sim->mask & bit))
        return;
    payload[0] = GP50_GROUP;
    payload[1] = bit == GP50_SUB_BUDGET ? GP50_BUDGET : bit == GP50_SUB_METERS ? GP50_METERS : GP50_CHANGED;
    memcpy(payload + 2, body, length);
    send(sim, GP50_CLASS_EVENT, sim->seq++, payload, length + 2);
}

static void edit_changed(gp50_sim* sim) {
    uint8_t body[3] = {GP50_CHANGED_EDIT};
    gp50_put16(body + 1, sim->edit.revision);
    event(sim, GP50_SUB_CHANGES, body, 3);
}

/* The shared admission rule (rig_budget.h) over every slot, on or off, so switching one on never breaks it. */
static int cost(gp50_sim* sim, const gp50_patch* patch, rig_fit* fit) {
    const rig_budget budget = {BUDGET_CYCLES, scaled(sim, FIXED_SLOTS), DSP_RAM, 64u, 0u};
    rig_cost slots[GP50_SLOTS_MAX];
    int s;
    for (s = 0; s < patch->slots; ++s) {
        const gp50_sim_model* model = find(sim, patch->slot[s].key);
        if (model == NULL)
            return GP50_NOT_FOUND;
        slots[s].cycles = model->cycles;
        slots[s].ram_bytes = model->ram;
        slots[s].ctl_cycles = 0u;
    }
    *fit = rig_fits(&budget, slots, patch->slots);
    return fit->fits ? GP50_OK : GP50_OVER_BUDGET;
}

static size_t put_fit(uint8_t* at, const rig_fit* fit) {
    gp50_put32(at, fit->total_cycles);
    gp50_put32(at + 4, fit->limit_cycles);
    gp50_put32(at + 8, fit->total_ram);
    gp50_put32(at + 12, DSP_RAM);
    return 16;
}

static size_t budget_body(gp50_sim* sim, uint8_t* out) {
    rig_fit fit;
    uint32_t last = 0;
    int s;
    memset(&fit, 0, sizeof fit);
    cost(sim, &sim->edit, &fit);
    out[0] = sim->edit.slots;
    gp50_put32(out + 1, fit.limit_cycles);
    gp50_put32(out + 5, scaled(sim, FIXED_SLOTS));
    for (s = 0; s < sim->edit.slots; ++s)
        last += sim->last[s];
    gp50_put32(out + 9, fit.total_cycles);
    gp50_put32(out + 13, last);
    gp50_put32(out + 17, sim->late);
    gp50_put32(out + 21, fit.total_ram);
    gp50_put32(out + 25, DSP_RAM);
    for (s = 0; s < sim->edit.slots; ++s) {
        gp50_put32(out + 29 + 8 * s, sim->last[s]);
        gp50_put32(out + 33 + 8 * s, sim->worst[s]);
    }
    return 29 + 8u * sim->edit.slots;
}

static void default_slot(gp50_sim* sim, gp50_slot* slot, const uint8_t* key) {
    const gp50_sim_model* model = find(sim, key);
    int k;
    memset(slot, 0, sizeof *slot);
    memcpy(slot->key, key, GP50_KEY_BYTES);
    slot->on = 1;
    slot->knobs = model != NULL ? model->knobs : 0;
    for (k = 0; k < slot->knobs; ++k)
        slot->knob[k] = GP50_KNOB_FULL / 2;
}

void gp50_sim_init(gp50_sim* sim, uint32_t cycles_per_slot_milli) {
    static const char* const names[] = {"Clean boost", "Crunch", "Lead", "Squash"};
    static const int picks[] = {0, 2, 4, 6};
    size_t i;
    memset(sim, 0, sizeof *sim);
    sim->cycles_per_slot_milli = cycles_per_slot_milli;
    sim->receiver.store = sim->staging;
    sim->receiver.capacity = GP50_SIM_STAGING;
    sim->noise = 12345;
    gp50_decoder_init(&sim->decoder);
    for (i = 0; i < sizeof factory / sizeof factory[0]; ++i) {
        gp50_sim_model* model = &sim->model[sim->models++];
        const uint32_t hash = gp50_crc32(0, factory[i].name, strlen(factory[i].name));
        gp50_put32(model->key, hash);
        gp50_put32(model->key + 4, ~hash);
        strncpy(model->name, factory[i].name, GP50_NAME_BYTES);
        model->kind = GP50_KIND_LITE;
        model->knobs = factory[i].knobs;
        model->cycles = scaled(sim, factory[i].slots);
        model->ram = 16384;
    }
    for (i = 0; i < 4; ++i) {
        gp50_patch* patch = &sim->patch[sim->patches++];
        strncpy(patch->name, names[i], GP50_NAME_BYTES);
        patch->revision = 1;
        patch->slots = 1;
        default_slot(sim, &patch->slot[0], sim->model[picks[i]].key);
    }
    sim->edit = sim->patch[1];
}

static int slot_op(gp50_sim* sim, const uint8_t* args, size_t count, uint32_t* slot_cycles, rig_fit* fit) {
    gp50_patch next = sim->edit;
    const uint8_t op = args[0], s = args[1];
    static const uint8_t empty[GP50_KEY_BYTES];
    int status;
    if (op == GP50_SLOT_DEVICE && count >= 2 + GP50_KEY_BYTES && s <= next.slots && s < GP50_SLOTS_MAX) {
        if (memcmp(args + 2, empty, GP50_KEY_BYTES) == 0) {
            if (s == next.slots)
                return GP50_BAD_ARG;
            memmove(&next.slot[s], &next.slot[s + 1], (size_t)(next.slots - s - 1) * sizeof next.slot[0]);
            --next.slots;
        } else {
            if (find(sim, args + 2) == NULL)
                return GP50_NOT_FOUND;
            default_slot(sim, &next.slot[s], args + 2);
            next.slots += s == next.slots;
        }
    } else if (op == GP50_SLOT_ON && count >= 3 && s < next.slots) {
        next.slot[s].on = args[2] != 0;
    } else if (op == GP50_SLOT_MOVE && count >= 3 && s < next.slots && args[2] < next.slots) {
        const gp50_slot moved = next.slot[s];
        if (args[2] > s)
            memmove(&next.slot[s], &next.slot[s + 1], (size_t)(args[2] - s) * sizeof moved);
        else
            memmove(&next.slot[args[2] + 1], &next.slot[args[2]], (size_t)(s - args[2]) * sizeof moved);
        next.slot[args[2]] = moved;
    } else {
        return GP50_BAD_ARG;
    }
    *slot_cycles = op == GP50_SLOT_DEVICE && find(sim, args + 2) != NULL ? find(sim, args + 2)->cycles : 0;
    if ((status = cost(sim, &next, fit)) != GP50_OK)
        return status;
    ++next.revision;
    sim->edit = next;
    memset(sim->worst, 0, sizeof sim->worst);
    edit_changed(sim);
    return GP50_OK;
}

static int write_patch(gp50_sim* sim, uint8_t n, uint16_t base, uint8_t session, uint8_t* fit) {
    gp50_patch patch;
    gp50_patch* target = n == GP50_EDIT_BUFFER ? &sim->edit : n < sim->patches ? &sim->patch[n] : NULL;
    rig_fit result;
    int status;
    memset(&result, 0, sizeof result);
    if (!sim->receiver.committed || sim->receiver.kind != GP50_KIND_PATCH || sim->receiver.session != session)
        return GP50_BAD_ARG;
    if ((status = gp50_patch_decode(&patch, sim->staging, sim->receiver.length)) != GP50_OK)
        return status;
    status = cost(sim, &patch, &result);
    put_fit(fit, &result);
    if (status != GP50_OK)
        return status;
    if (target == NULL) {
        if (n != sim->patches || n >= GP50_SIM_PATCHES)
            return GP50_NO_SPACE;
        target = &sim->patch[sim->patches++];
        target->revision = 0;
    } else if (target->revision != base) {
        return GP50_STALE;
    }
    patch.revision = (uint16_t)(target->revision + 1);
    *target = patch;
    if (target == &sim->edit) {
        memset(sim->worst, 0, sizeof sim->worst);
        edit_changed(sim);
    }
    return GP50_OK;
}

static int delete_model(gp50_sim* sim, const uint8_t* key) {
    gp50_sim_model* model = find(sim, key);
    int p, s, i;
    if (model == NULL)
        return GP50_NOT_FOUND;
    if (!model->user)
        return GP50_BAD_ARG;
    for (p = -1; p < sim->patches; ++p) {
        const gp50_patch* patch = p < 0 ? &sim->edit : &sim->patch[p];
        for (s = 0; s < patch->slots; ++s)
            if (memcmp(patch->slot[s].key, key, GP50_KEY_BYTES) == 0)
                return GP50_IN_USE;
    }
    memmove(sim->store + model->offset, sim->store + model->offset + model->ram,
            sim->store_used - model->offset - model->ram);
    sim->store_used -= model->ram;
    for (i = 0; i < sim->models; ++i)
        if (sim->model[i].user && sim->model[i].offset > model->offset)
            sim->model[i].offset -= model->ram;
    *model = sim->model[--sim->models];
    return GP50_OK;
}

static int commit(gp50_sim* sim, uint8_t session) {
    gp50_receiver* r = &sim->receiver;
    lite_player_blob_header header;
    gp50_sim_model* model;
    int status;
    if (r->session != session)
        return GP50_BAD_ARG;
    if (r->committed || (status = gp50_receiver_commit(r)) != GP50_OK)
        return r->committed ? GP50_OK : status;
    if (r->kind == GP50_KIND_PATCH)
        return GP50_OK;
    if (r->kind != GP50_KIND_LITE)
        return GP50_ABI; /* no circuit executor on the device yet */
    memcpy(&header, sim->staging, sizeof header < r->length ? sizeof header : r->length);
    if (r->length < sizeof header || header.magic != LITE_PLAYER_MAGIC || !lite_player_supports(header.version)
        || header.bytes + sizeof header != r->length) {
        r->committed = 0;
        return GP50_ABI;
    }
    if (find(sim, r->key) != NULL)
        return GP50_OK;
    if (sim->models == GP50_SIM_MODELS || r->length > GP50_SIM_STORE - sim->store_used) {
        r->committed = 0;
        return GP50_NO_SPACE;
    }
    model = &sim->model[sim->models++];
    memcpy(model->key, r->key, GP50_KEY_BYTES);
    memcpy(model->name, sim->pending_name, GP50_NAME_BYTES);
    model->knobs = sim->pending_knobs;
    model->kind = GP50_KIND_LITE;
    model->user = 1;
    model->cycles = scaled(sim, LITE_SLOTS);
    model->ram = r->length;
    model->offset = sim->store_used;
    memcpy(sim->store + sim->store_used, sim->staging, r->length);
    sim->store_used += r->length;
    return GP50_OK;
}

static void call(gp50_sim* sim, uint8_t index, const uint8_t* p, size_t count) {
    uint8_t out[GP50_PAYLOAD_MAX];
    const uint8_t* args = p + 2;
    const size_t argc = count - 2;
    size_t n = 3;
    int status = GP50_OK, i;
    if (count < 2 || p[0] != GP50_GROUP)
        return;
    out[0] = GP50_GROUP;
    out[1] = p[1];
    switch (p[1]) {
    case GP50_SET: {
        const uint16_t id = argc >= 6 ? gp50_get16(args) : 0;
        const int slot = id >> 5 & 0x3F, knob = id & 0x1F;
        const int taken = (id & 0x8000) && slot < sim->edit.slots && knob < sim->edit.slot[slot].knobs;
        if (taken)
            sim->edit.slot[slot].knob[knob] = (int16_t)gp50_get32(args + 2);
        out[2] = (uint8_t)taken;
        send(sim, GP50_CLASS_CALL, index, out, 3);
        return;
    }
    case GP50_HELLO:
        status = argc >= 1 && args[0] == GP50_PROTO_MAJOR ? GP50_OK : GP50_VERSION;
        out[3] = GP50_PROTO_MAJOR;
        out[4] = GP50_PROTO_MINOR;
        gp50_put32(out + 5, 0x80000000u); /* features: bit 31 = simulated */
        gp50_put32(out + 9, 0x00000100u); /* firmware 0.1.0 */
        gp50_put32(out + 13, LITE_PLAYER_REACTIVE_VERSION);
        gp50_put32(out + 17, BUDGET_CYCLES);
        gp50_put16(out + 21, 64);
        gp50_put32(out + 23, 44100);
        gp50_put32(out + 27, GP50_SIM_STORE);
        gp50_put32(out + 31, GP50_SIM_STORE - sim->store_used);
        gp50_put16(out + 35, (uint16_t)sim->models);
        out[37] = (uint8_t)sim->patches;
        out[38] = GP50_SLOTS_MAX;
        memcpy(out + 39, "SIM00001", 8);
        memset(out + 47, 0, GP50_NAME_BYTES);
        memcpy(out + 47, "GP-50 LiveWDF", 13);
        gp50_put32(out + 63, scaled(sim, FIXED_SLOTS));
        gp50_put32(out + 67, DSP_RAM);
        n = 71;
        break;
    case GP50_CATALOG: {
        const int first = argc >= 2 ? gp50_get16(args) : 0;
        gp50_put16(out + 3, (uint16_t)sim->models);
        gp50_put16(out + 5, (uint16_t)first);
        out[7] = 0;
        n = 8;
        for (i = first; i < sim->models && n + 35 <= GP50_PAYLOAD_MAX; ++i, ++out[7], n += 35) {
            const gp50_sim_model* model = &sim->model[i];
            memcpy(out + n, model->key, GP50_KEY_BYTES);
            out[n + 8] = model->kind;
            out[n + 9] = model->knobs;
            out[n + 10] = model->user;
            gp50_put32(out + n + 11, model->cycles);
            gp50_put32(out + n + 15, model->ram);
            memcpy(out + n + 19, model->name, GP50_NAME_BYTES);
        }
        break;
    }
    case GP50_PATCHES: {
        const int first = argc >= 1 ? args[0] : 0;
        out[3] = (uint8_t)sim->patches;
        out[4] = (uint8_t)first;
        out[5] = 0;
        n = 6;
        for (i = first; i < sim->patches && n + 19 <= GP50_PAYLOAD_MAX; ++i, ++out[5], n += 19) {
            out[n] = (uint8_t)i;
            gp50_put16(out + n + 1, sim->patch[i].revision);
            memcpy(out + n + 3, sim->patch[i].name, GP50_NAME_BYTES);
        }
        break;
    }
    case GP50_READ_PATCH: {
        uint8_t bytes[GP50_PATCH_BYTES_MAX];
        const gp50_patch* patch = argc < 3 ? NULL : args[0] == GP50_EDIT_BUFFER ? &sim->edit
            : args[0] < sim->patches ? &sim->patch[args[0]] : NULL;
        const size_t total = patch != NULL ? gp50_patch_encode(patch, bytes) : 0;
        const size_t offset = argc >= 3 ? gp50_get16(args + 1) : 0;
        const size_t part = offset < total ? (total - offset < 240 ? total - offset : 240) : 0;
        if (patch == NULL) {
            status = GP50_NOT_FOUND;
            break;
        }
        out[3] = args[0];
        gp50_put16(out + 4, (uint16_t)total);
        gp50_put16(out + 6, (uint16_t)offset);
        memcpy(out + 8, bytes + offset, part);
        n = 8 + part;
        break;
    }
    case GP50_WRITE_PATCH:
        memset(out + 5, 0, 16);
        status = argc >= 4 ? write_patch(sim, args[0], gp50_get16(args + 1), args[3], out + 5) : GP50_BAD_ARG;
        gp50_put16(out + 3, args[0] == GP50_EDIT_BUFFER ? sim->edit.revision
                            : args[0] < sim->patches ? sim->patch[args[0]].revision : 0);
        n = 21;
        break;
    case GP50_DELETE_PATCH:
        if (argc < 3 || args[0] >= sim->patches)
            status = GP50_NOT_FOUND;
        else if (sim->patch[args[0]].revision != gp50_get16(args + 1))
            status = GP50_STALE;
        else
            memmove(&sim->patch[args[0]], &sim->patch[args[0] + 1], (size_t)(--sim->patches - args[0]) * sizeof sim->patch[0]);
        break;
    case GP50_LOAD_PATCH:
        status = argc >= 1 ? gp50_sim_load(sim, args[0]) : GP50_BAD_ARG;
        gp50_put16(out + 3, sim->edit.revision);
        n = 5;
        break;
    case GP50_SLOT: {
        uint32_t slot_cycles = 0;
        rig_fit fit;
        memset(&fit, 0, sizeof fit);
        status = argc >= 2 ? slot_op(sim, args, argc, &slot_cycles, &fit) : GP50_BAD_ARG;
        gp50_put16(out + 3, sim->edit.revision);
        gp50_put32(out + 5, slot_cycles);
        n = 9 + put_fit(out + 9, &fit);
        break;
    }
    case GP50_DELETE_MODEL:
        status = argc >= GP50_KEY_BYTES ? delete_model(sim, args) : GP50_BAD_ARG;
        break;
    case GP50_BUDGET:
        if (argc >= 1 && args[0] == 1)
            memset(sim->worst, 0, sizeof sim->worst);
        n = 3 + budget_body(sim, out + 3);
        break;
    case GP50_SUBSCRIBE:
        sim->push_ms = argc >= 3 ? gp50_get16(args) : 0;
        sim->mask = argc >= 3 ? args[2] : 0;
        sim->next_push = sim->now;
        break;
    case GP50_BEGIN: {
        uint32_t resume = 0;
        if (argc < 9 + GP50_KEY_BYTES)
            status = GP50_BAD_ARG;
        else if (args[0] != GP50_KIND_PATCH && gp50_get32(args + 1) > GP50_SIM_STORE - sim->store_used)
            status = GP50_NO_SPACE;
        else
            status = gp50_receiver_begin(&sim->receiver, args[0], gp50_get32(args + 1), gp50_get32(args + 5), args + 9,
                                         &resume);
        if (status == GP50_OK && argc >= 18 + GP50_NAME_BYTES) {
            sim->pending_knobs = args[17];
            memcpy(sim->pending_name, args + 18, GP50_NAME_BYTES);
        }
        out[3] = sim->receiver.session;
        gp50_put32(out + 4, resume);
        gp50_put16(out + 8, GP50_CHUNK_MAX);
        out[10] = GP50_WINDOW;
        n = 11;
        break;
    }
    case GP50_CHUNK:
        status = argc >= 5 && args[0] == sim->receiver.session ? GP50_OK : GP50_BAD_ARG;
        out[3] = sim->receiver.session;
        gp50_put32(out + 4, status == GP50_OK ? gp50_receiver_chunk(&sim->receiver, gp50_get32(args + 1), args + 5, argc - 5)
                                              : sim->receiver.have);
        n = 8;
        break;
    case GP50_COMMIT:
        status = argc >= 1 ? commit(sim, args[0]) : GP50_BAD_ARG;
        break;
    case GP50_ABORT:
        sim->receiver.open = sim->receiver.committed = 0;
        break;
    default:
        status = GP50_UNKNOWN;
    }
    out[2] = (uint8_t)status;
    send(sim, GP50_CLASS_CALL, index, out, n);
}

void gp50_sim_input(gp50_sim* sim, const uint8_t* bytes, size_t count) {
    gp50_frame frame;
    size_t i;
    for (i = 0; i < count; ++i)
        if (gp50_decode(&sim->decoder, bytes[i], &frame) && frame.frame_class == GP50_CLASS_CALL)
            call(sim, frame.index, frame.payload, frame.length);
}

void gp50_sim_tick(gp50_sim* sim, uint32_t now_ms) {
    uint8_t body[GP50_PAYLOAD_MAX];
    int s;
    sim->now = now_ms;
    if (!sim->push_ms || (int32_t)(now_ms - sim->next_push) < 0)
        return;
    sim->next_push = now_ms + sim->push_ms;
    for (s = 0; s < sim->edit.slots; ++s) {
        const gp50_sim_model* model = find(sim, sim->edit.slot[s].key);
        sim->noise = sim->noise * 1103515245u + 12345u;
        sim->last[s] = model == NULL || !sim->edit.slot[s].on ? 0 : model->cycles - model->cycles / 5 + (sim->noise >> 8) % (model->cycles / 5 + 1);
        if (sim->last[s] > sim->worst[s])
            sim->worst[s] = sim->last[s];
    }
    event(sim, GP50_SUB_BUDGET, body, budget_body(sim, body));
    sim->noise = sim->noise * 1103515245u + 12345u;
    gp50_put16(body, (uint16_t)(6000 + (sim->noise >> 16) % 14000));
    gp50_put16(body + 2, (uint16_t)(9000 + (sim->noise >> 8) % 12000));
    event(sim, GP50_SUB_METERS, body, 4);
}

void gp50_sim_turn(gp50_sim* sim, int slot, int knob, int value) {
    uint8_t body[5] = {GP50_CHANGED_KNOB, (uint8_t)slot, (uint8_t)knob};
    if (slot >= sim->edit.slots || knob >= sim->edit.slot[slot].knobs)
        return;
    sim->edit.slot[slot].knob[knob] = (int16_t)value;
    gp50_put16(body + 3, (uint16_t)value);
    event(sim, GP50_SUB_CHANGES, body, 5);
}

int gp50_sim_load(gp50_sim* sim, int n) {
    rig_fit fit;
    uint16_t revision = sim->edit.revision;
    int status;
    if (n < 0 || n >= sim->patches)
        return GP50_NOT_FOUND;
    if ((status = cost(sim, &sim->patch[n], &fit)) != GP50_OK)
        return status;
    sim->edit = sim->patch[n];
    sim->edit.revision = (uint16_t)(revision + 1);
    memset(sim->worst, 0, sizeof sim->worst);
    edit_changed(sim);
    return GP50_OK;
}
