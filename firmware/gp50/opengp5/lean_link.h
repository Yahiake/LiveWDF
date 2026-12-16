/* Control -> DSP link of the lean firmware, all frames (the platform's fw_take_frame): model data into a slot's arena
 * and every slot's state while a hold mutes the rig (the DSP then skips the slots, so its serial line is read often
 * enough for long frames); while it plays only frames of at most 16 bytes on the wire (the DSP's receive FIFO holds
 * that much through a long block): a knob, a setting, the status query the control side polls (no audio link). */
#ifndef LEAN_LINK_H
#define LEAN_LINK_H

#define LEAN_LOOP_BYTES 882048u          /* stock's loop region 0x29000000..0x290d757f */
#define LEAN_NO_TOKEN 0xFFu              /* a wire token only pairs a slot with its upload */

enum { LEAN_ID_LOOPER = 0x300, LEAN_ID_LOOP_LEVELS, LEAN_ID_TUNER, LEAN_ID_TEMPO, LEAN_ID_EXP,
       LEAN_ID_TEST,                     /* 1: the test signal (test_input) instead of the guitar, from its start */
       LEAN_ID_LEVEL,                    /* the patch's output level, 128 = unity */
       LEAN_ID_PEDAL,                    /* the EXP treadle into the Wah slot's place, 0..255*255, 0: off the signal */
       LEAN_ID_INPUT,                    /* gain on the guitar before the rig, a float's bits */
       LEAN_ID_VOLUME,                   /* the master volume at the very end, a float's bits */
       LEAN_ID_METRO };                  /* the metronome: on | beats << 1 | level << 8 (audio/lean_metronome.c) */

/* frames: [cmd u16][len u16] then the fields */
enum {
    LEAN_CMD_BLOB_BEGIN = 0x7F20,        /* slot u8, engine u8, token u8, 0, bytes u32: the slot stops playing */
    LEAN_CMD_BLOB_DATA,                  /* slot u8, 0, 0, 0, offset u32, data */
    LEAN_CMD_BLOB_END,                   /* slot u8: the data is checked and the slot plays again */
    LEAN_CMD_SLOT,                       /* slot, token, on, engine, knob[LEAN_KNOBS] */
    LEAN_CMD_HOLD,                       /* 1: fade the output out until 0 */
    LEAN_CMD_STATUS,                     /* [1: start the worst counts again] -> LEAN_STATUS_WORDS u32 */
    LEAN_CMD_KNOB,                       /* slot, knob (LEAN_KNOB_ON: the slot on / off), value */
    LEAN_CMD_SET,                        /* id u16, value u32: the LEAN_ID_* settings */
    LEAN_CMD_ORDER,                      /* the slots in signal order, LEAN_SLOTS bytes, then the slots on the control CPU
                                          * (lean_patch.ctl) u16, then lean_patch_early u8 */
    LEAN_CMD_CAB_MIX,                    /* slot u8, index u8, up to two floats into the cab's mixes; the last remixes */
};
/* Audio link words (dsp/firmware.h, nds32/lean_firmware.c). The slots on the control CPU are one run in signal order:
 * the DSP plays what is before it, sends the block with a tag and plays the rest on the answer, which comes back first
 * in the next exchange (LEAN_OVF_LAG blocks later).
 * DSP -> control: wet sequence, the hall's feed and, the frame's last words, run tag, run input. Control -> DSP: run output, its tag, the
 * wet as 16-bit left / right pairs (LEAN_WET_Q), the wet sequence last. */
#define LEAN_OVF_LAG 1u
#ifdef GP5_LINK_TOTAL                    /* DSP -> control: the run's tag and input, the frame's last words */
#define LEAN_OVF_OUT (GP5_LINK_TOTAL - GP5_BLOCK - 1u)
#else
#define LEAN_OVF_OUT (GP5_LINK_WORDS - GP5_BLOCK - 1u)
#endif
#define LEAN_OVF_TAG(n) (0x0F700000u | ((n) & 0xFFFFFu))
#define LEAN_WET_BACK (GP5_BLOCK + 1u)
#define LEAN_WET_Q 16384.0f
#define LEAN_LINK_WORDS (2u * GP5_BLOCK + 2u)

#define LEAN_KNOB_ON 0xFFu
#define LEAN_BLOB_CHUNK 384u             /* data bytes per frame: the platform's frames carry 400 */

enum lean_engine { LEAN_ENGINE_LITE, LEAN_ENGINE_CAB, LEAN_ENGINE_GATE, LEAN_ENGINE_DELAY, LEAN_ENGINE_HALL, LEAN_ENGINE_MOD };

/* status words: looper, tuner, peaks, the rig's worst, late blocks, slots ready (bits), the looper's last and worst
 * cycles, fw_process's worst, the audio link's round trip in blocks, peak and clamps before the limiter, blocks whose
 * control-CPU answer was missing (played bypassed), the worst block without its waits on the link and the worst wait
 * for the control CPU's answer, the longest gap between audio polls, the block late blocks count from (0: the link
 * is still starting, nothing counted), then per slot last and worst cycles */
enum { LEAN_ST_LOOP, LEAN_ST_POS, LEAN_ST_LEN, LEAN_ST_REC, LEAN_ST_CAP, LEAN_ST_TUNER, LEAN_ST_IN_PEAK,
       LEAN_ST_OUT_PEAK, LEAN_ST_TOTAL_WORST, LEAN_ST_LATE, LEAN_ST_READY, LEAN_ST_LOOPER_LAST, LEAN_ST_LOOPER_WORST,
       LEAN_ST_FW_WORST, LEAN_ST_LINK_LAG, LEAN_ST_MIX_PEAK, LEAN_ST_CLIPS, LEAN_ST_OVF_MISS, LEAN_ST_BUSY_WORST,
       LEAN_ST_OVF_WAIT_WORST, LEAN_ST_GAP_WORST, LEAN_ST_LATE_ARMED, LEAN_ST_SLOT };
#define LEAN_STATUS_WORDS (LEAN_ST_SLOT + 2u * 12u)

/* the cab's model data after its 16-byte header {magic, version, sections, bytes}: direct gain, then per section the
 * trapezoidal SVF's g1 g2 g3 and its band-pass and low-pass weights (Bank 2008's fixed-pole parallel filter) */
/* ADC full scale at the jack over the plugin's Instrument full scale (-18 dBFS sine = 77.5 mV rms, 0.8706 V peak), so the
 * models hear a guitar as the plugin does. ES7243 AVDD/3.3 = 1 Vrms at 3.3 V with stock's PGA (0x08 = 0x11) gives 1.26 V
 * peak, but the owner's playing reads 24 dB lower at the ADC than in his desktop takes (12-09): the front end attenuates. */
#define RIG_VOLTS (15.848932f * 1.26f / 0.8706f)

#define LEAN_BLOB_HEADER 16u
#define LEAN_CAB_MAGIC 0x4243574Cu       /* "LWCB" */
#define LEAN_CAB_SECTIONS 8u        /* the pack's fit (pack_models.py CAB_SECTIONS) */
#define LEAN_CAB_STEPS 11u               /* a cab's mix per 10 % of transparency (the plugin's cab_transparency) */
#define LEAN_CAB_ALLPASS 1u              /* all-pass sections after it per 10 % of tightness (cab_tightness) */
#endif
