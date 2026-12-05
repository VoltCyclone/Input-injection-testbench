/**
 * protocols.h - Mouse Bridge Protocol Abstraction
 *
 * ═══════════════════════════════════════════════════════════════════════
 * PROTOCOL OVERVIEW
 * ═══════════════════════════════════════════════════════════════════════
 *
 * Three devices, two protocol families:
 *
 * ┌──────────────────────────────────────────────────────────────────┐
 * │ Device       │ ASCII (text)   │ Binary       │ Default Baud     │
 * ├──────────────┼────────────────┼──────────────┼──────────────────┤
 * │ KMBox B+     │ ✓ (native)     │ ✗            │ 2,000,000        │
 * │ Ferrum One   │ ✓ (compatible) │ ✗            │ 115,200          │
 * │ MAKCU        │ ✓ (default)    │ ✓ MAK_API/V2 │ 115,200          │
 * └──────────────────────────────────────────────────────────────────┘
 *
 * Ferrum: direct serial to the board is the Legacy API (no echo, 115200 at
 * power-up, km.baud() to change). The Software API is a virtual COM port
 * from the Ferrum Windows app; it echoes and ends replies with ">>> ".
 *   Source: https://ferrumllc.github.io/software_api.html
 * MAKCU: https://www.makcu.com/en/api and https://makcu.com/api/versions
 *
 * ─── Text protocol ─────────────────────────────────────────────────
 *
 *   TX (host → device):  km.command(args)\r\n
 *   RX (device → host):  [<echo>\r\n] [<result>\r\n] ">>> "
 *
 *   The prompt is ">>> " with no line terminator after it, so the next
 *   reply's first line follows it directly (">>> ERR"). Errors are "ERR"
 *   (MAKCU); Ferrum sends nothing for invalid lines. With echo off a setter
 *   sends nothing; MAKCU queries still end with ">>> ", Ferrum results do
 *   not. Ferrum callbacks ("km." + mask, "Axes(...)", "Keys(...)") end with
 *   ">>> " even with echo off. See proto_event_t.
 *
 *   ── Mouse Commands ──
 *
 *   km.move(dx, dy)
 *       Relative mouse move. KMBox/Ferrum: -127..127. MAKCU V4: -32768..32767.
 *       Supported: KMBox ✓  Ferrum ✓  MAKCU ✓
 *
 *   km.move(dx, dy, segments)
 *       Segmented move — firmware interpolates across N USB frames.
 *       segments: 1-512 (MAKCU), varies on KMBox.
 *       Supported: KMBox ✓  Ferrum ✓  MAKCU ✓
 *
 *   km.move(dx, dy, segments, cx1, cy1, cx2, cy2)
 *       Cubic Bézier curve move. Control points define the curve shape.
 *       The firmware interpolates through the Bézier path over N segments.
 *       Supported: KMBox ?  Ferrum ?  MAKCU ✓
 *
 *   km.moveto(x, y [, segments [, cx1, cy1, cx2, cy2]])
 *       Absolute move — device internally computes delta from current pos.
 *       Requires km.screen(w, h) to be set first.
 *       Supported: KMBox ✗  Ferrum ✗  MAKCU ✓
 *
 *   km.left(state) / km.right(state) / km.middle(state)
 *   km.side1(state) / km.side2(state)
 *       Mouse button control. state: 0=release, 1=down, 2=silent_release.
 *       Silent release sets internal state to 0 without sending a USB frame.
 *       GET (no args) returns lock state: 0=none, 1=raw, 2=injected, 3=both.
 *       Supported: KMBox ✓  Ferrum ✓  MAKCU ✓
 *
 *   km.click(button [, count [, delay_ms]])
 *       Schedule click(s) with optional count and inter-click delay.
 *       If delay_ms omitted, uses random 35-75ms internal timing.
 *       Supported: KMBox ✓  Ferrum ✓  MAKCU ✓
 *
 *   km.wheel(delta)
 *       Scroll wheel. MAKCU V4: i16 (legacy firmware clamps to ±1).
 *       Ferrum clamps to -128..127.
 *       Supported: KMBox ✓  Ferrum ✓  MAKCU ✓
 *
 *   km.mo(buttons, x, y, wheel, pan, tilt)
 *       Send a complete raw HID mouse frame in one command.
 *       buttons: bitmask (bit0=left, bit1=right, bit2=middle, ...).
 *       x/y/wheel/pan/tilt are one-shot deltas; button mask is stateful.
 *       mo(0) clears all state.
 *       Supported: KMBox ?  Ferrum ?  MAKCU ✓
 *
 *   km.turbo(button [, delay_ms])
 *       Enable rapid-fire on held button. delay auto-rounds to bInterval.
 *       turbo(0) disables all. turbo() queries active settings.
 *       Supported: KMBox ✗  Ferrum ✗  MAKCU ✓
 *
 *   km.silent(x, y)
 *       Move to absolute position then perform silent left click.
 *       Supported: KMBox ✗  Ferrum ✗  MAKCU ✓
 *
 *   km.getpos()
 *       Returns current pointer position as (x, y).
 *       Supported: KMBox ✗  Ferrum ✗  MAKCU ✓
 *
 *   km.screen(w, h)
 *       Set virtual screen dimensions (needed for moveto/getpos).
 *       Supported: KMBox ✗  Ferrum ✗  MAKCU ✓
 *
 *   ── KMBox/Ferrum-Specific ──
 *
 *   km.transform(sx, sy, enable)
 *       Input passthrough transform. sx/sy=0 with enable=1 blocks physical
 *       mouse. sx=256,sy=256 with enable=0 restores passthrough.
 *       Supported: KMBox ✓  Ferrum ✗ (not listed)  MAKCU ✗ (use km.bypass instead)
 *
 *   ── MAKCU-Specific Mouse Extensions ──
 *
 *   km.lock_<target>(state)
 *       Lock button or axis. target is part of the command name:
 *       Buttons: ml, mm, mr, ms1, ms2
 *       Axes: mx, my, mw (full), mx+/mx-/my+/my-/mw+/mw- (directional)
 *       state: 1=lock, 0=unlock. GET returns current lock state.
 *
 *   km.catch_<target>(mode)   (legacy MAKCU firmware; not on V4)
 *       Enable catch on a locked button (buttons only, not axes).
 *       Requires corresponding km.lock_<target> to be set first.
 *       mode: 0=auto, 1=manual
 *
 *   km.bypass(mode)
 *       Bypass mouse/keyboard USB endpoint.
 *       0=off, 1=mouse bypass (+streaming), 2=keyboard bypass (+streaming)
 *
 *   km.remap_button(src, dst)
 *       Remap physical buttons. Auto-clears conflicts. (0) resets all.
 *       1=left, 2=right, 3=middle, 4=side1, 5=side2
 *
 *   km.remap_axis(inv_x, inv_y, swap)
 *       Remap physical axes. Each flag 0 or 1. (0) resets all.
 *
 *   ── Keyboard Commands ──
 *
 *   km.down(key)        Key down. key: HID code (u8) or 'name'/"name"
 *   km.up(key)          Key up.
 *   km.press(key [, hold_ms [, rand_ms]])
 *                       Press + release. hold_ms default: random 35-75ms.
 *                       Duration auto-rounds to keyboard bInterval.
 *   km.string("text")   Type ASCII string with automatic Shift handling.
 *                       Max 256 chars. Inter-char delay: 10ms. (MAKCU only)
 *   km.init()           Release all pressed keys.
 *   km.isdown(key)      Query key state: 0=up, 1=down.
 *   km.disable(key1, key2, ...)  Block keys from passing through.
 *   km.mask(key, mode)  Mask key. mode: 0=off, 1=on.
 *   km.remap(src, dst)  Remap physical key. (src, 0) clears.
 *
 *   ── Streaming / callbacks ──
 *
 *   km.mouse(mode, period_ms)    Stream mouse as 8-byte binary frames (legacy MAKCU)
 *   km.buttons(mode)             Button mask: MAKCU V4 "km." + mask + "\r\n"
 *                                (no prompt; mode 3: bare byte). Ferrum:
 *                                "km." + mask + "\r\n>>> ".
 *   km.axis(mode, period_ms)     Stream axis data as "raw(x,y,w)"
 *   km.keyboard(mode, period_ms) Stream keys as "keyboard(raw,shift,'h')"
 *     mode: 1=raw (physical), 2=constructed (post-remap). (0) disables.
 *     The mask byte can be 0x0A or 0x0D; the parser reads it before
 *     splitting lines.
 *
 *   ── Misc Commands ──
 *
 *   km.info()           System info (MAC, temp, RAM, FW, CPU, uptime)
 *   km.version()        Firmware version string
 *   km.device()         Which device is primary: (keyboard)/(mouse)/(none)
 *   km.reboot()         Reboot (responds then reboots)
 *   km.baud(rate)       Change baud. 115200-4000000. (0) resets to 115200.
 *                       Applies immediately; host must reopen at new speed.
 *   km.echo(0|1)        Suppress/enable setter echo ACKs (MAKCU)
 *   km.release(ms)      Auto-release timer. 500-300000ms. (0) disables.
 *   km.serial("text")   Get/set attached device serial number (MAKCU)
 *   km.led(target, mode) LED control: target 1=device, 2=host (MAKCU)
 *   km.log(level)       Log verbosity 0-5 (MAKCU)
 *   km.fault()          Dump parse fault info (MAKCU)
 *   km.hs(0|1)          USB high-speed compat mode (MAKCU, persistent)
 *   km.help()           List available commands
 *
 * ─── MAKCU binary protocols ────────────────────────────────────────
 *
 * MAKCU accepts text and binary frames on the same port. The default is
 * text, which every MAKCU firmware accepts; select a binary format with
 * proto_init_mode() (CLI: --wire).
 *
 * V4 MAK_API (current firmware, PROTO_MAKCU_V4)
 *   Source: makcu.com/api/versions, MAK_API binary reference
 *   TX:        DE AD <LEN:u16 LE> <CMD> <PAYLOAD[LEN]>   (LEN excludes CMD)
 *   SET:       no reply when accepted
 *   Rejected:  DE AD 01 00 <CMD> FF
 *   GET:       DE AD <LEN> <CMD> <RESULT>
 *     0x11..0x15  LEFT, RIGHT, MIDDLE, SIDE1, SIDE2   state:u8 (0/1)
 *     0x18        MOVE                                x:i16 y:i16
 *     0x19        WHEEL                               delta:i16
 *
 * Legacy V2 binary (V3.x firmware, PROTO_MAKCU_V2)
 *   Source: makcu.com/en/api, V2 API (Binary)
 *   TX:        [0x50] [CMD] [LEN_LO] [LEN_HI] [PAYLOAD...]
 *   RX setter: [0x50] [CMD] [01 00] [0x00=OK | 0x01=ERR]
 *     0x08 left, 0x11 right, 0x0A middle, 0x12 side1, 0x13 side2  state:u8 (0/1/2)
 *     0x0D move   x:i16 y:i16 segments:u8 cx1:i8 cy1:i8
 *     0x18 wheel  delta:i8
 *     0xB1 baud   rate:u32 (persistent)
 *
 * Baud (V4: only 115200 and 4000000; power-up rate 115200)
 *   Legacy set-baud frame: DE AD 05 00 A5 <baud:u32 LE>, e.g.
 *   DE AD 05 00 A5 00 C2 01 00 for 115200. Not persisted. Send it at the
 *   current rate, then reopen the port at the new rate. Usable from V4.039.
 *
 * ═══════════════════════════════════════════════════════════════════════
 */

#ifndef PROTOCOLS_H
#define PROTOCOLS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// ============================================================================
// Types
// ============================================================================

typedef enum {
    PROTO_ASCII,        // Text protocol (km.move(), etc.) — all devices, default
    PROTO_MAKCU_V4,     // MAKCU V4 MAK_API binary (DE AD framing)
    PROTO_MAKCU_V2,     // MAKCU legacy V2 binary (0x50 framing), V3.x firmware
    PROTO_COUNT
} proto_type_t;

typedef enum {
    DEV_KMBOX,          // KMBox B/B+ — native ASCII, 2M baud
    DEV_FERRUM,         // Ferrum One  — KMBox-compatible text, 115200 baud (Legacy API)
    DEV_MAKCU,          // MAKCU       — ASCII + MAK_API binary, 115200 baud
    DEV_COUNT
} device_type_t;

typedef enum {
    PROTO_OK,
    PROTO_ERR_WRITE,
    PROTO_ERR_TIMEOUT,
    PROTO_ERR_NACK,
    PROTO_ERR_INVALID,
} proto_result_t;

/**
 * What the reply parser found in the byte stream.
 *
 *   PROTO_EV_LINE      A text line: a command echo or a result. CR/LF and any
 *                      leading ">>> " prompt are removed. data is NUL-terminated.
 *                      result is PROTO_ERR_NACK for lines starting with "ERR".
 *   PROTO_EV_PROMPT    The ">>> " input prompt (no line terminator follows it).
 *   PROTO_EV_CALLBACK  Unsolicited device output: a button-state callback
 *                      ("km." + mask byte), "Axes(...)", "Keys(...)" and similar
 *                      lines, or a binary stream frame. Not a command reply.
 *   PROTO_EV_FRAME     A binary reply frame. data = [CMD][payload...], cmd = CMD.
 *   PROTO_EV_REPLY     One command's reply is complete. result is PROTO_OK or
 *                      PROTO_ERR_NACK. Count these for OK/error statistics.
 *                      data/len repeat the line or frame that completed it
 *                      (">>> " for a prompt).
 */
typedef enum {
    PROTO_EV_LINE,
    PROTO_EV_PROMPT,
    PROTO_EV_CALLBACK,
    PROTO_EV_FRAME,
    PROTO_EV_REPLY,
} proto_event_kind_t;

typedef struct {
    proto_event_kind_t kind;
    proto_result_t     result;
    const uint8_t*     data;
    uint16_t           len;
    uint8_t            cmd;     // binary frame command byte, 0 for text
} proto_event_t;

typedef void (*proto_event_cb_t)(const proto_event_t* ev, void* ctx);

// ============================================================================
// Device Profile
// ============================================================================

typedef struct {
    const char*   name;           // "KMBox B+", "Ferrum One", "MAKCU"
    const char*   short_name;     // "kmbox", "ferrum", "makcu"
    device_type_t device;
    int           default_baud;
    int16_t       max_delta;      // Max single-axis delta per move command
    bool          has_transform;  // km.transform()
    bool          has_bezier;     // Bézier curve moves
    bool          has_moveto;     // km.moveto()
    bool          has_mak_api;    // MAKCU V4 MAK_API binary frames (DE AD)
    bool          has_binary_v2;  // MAKCU legacy V2 binary frames (0x50)
    bool          has_streaming;  // Mouse/button/axis streaming
    bool          has_lock;       // Button/axis locking
    bool          has_turbo;      // Rapid-fire mode
    bool          has_raw_frame;  // km.mo() raw frame command
    uint32_t      min_interval_us;
} device_profile_t;

// ============================================================================
// Protocol Operations & State
// ============================================================================

typedef struct proto_state proto_state_t;

typedef struct {
    int (*fmt_move)(uint8_t* buf, size_t buflen, int16_t dx, int16_t dy);
    int (*fmt_button)(uint8_t* buf, size_t buflen, const char* btn, uint8_t state);
    int (*fmt_scroll)(uint8_t* buf, size_t buflen, int8_t delta);
    int (*fmt_transform)(uint8_t* buf, size_t buflen, int16_t sx, int16_t sy, bool en);
    int (*parse_response)(proto_state_t* s, const uint8_t* data, size_t len,
                          proto_event_cb_t cb, void* ctx);
    void (*reset_parser)(proto_state_t* s);
} proto_ops_t;

struct proto_state {
    proto_type_t            type;
    const device_profile_t* profile;
    proto_ops_t             ops;
    uint8_t                 rx_buf[512];
    uint16_t                rx_pos;
    uint8_t                 parse_state;
    uint16_t                parse_expect;
    // Reply framing (see proto_set_prompted)
    bool                    prompted;        // replies end with ">>> "
    bool                    cb_prompted;     // callbacks are followed by ">>> "
    bool                    reply_err;       // an ERR line arrived in this reply
    bool                    last_was_cb;     // last item parsed was a callback
    uint8_t                 cb_mask;         // "km." + mask callback byte
};

// ============================================================================
// API
// ============================================================================

void                    proto_init(proto_state_t* state, device_type_t device);

/**
 * Initialise with an explicit wire protocol. PROTO_MAKCU_V4 and
 * PROTO_MAKCU_V2 are MAKCU only. Returns false (and leaves the device's
 * default protocol in place) when the device does not support the type.
 */
bool                    proto_init_mode(proto_state_t* state, device_type_t device,
                                        proto_type_t type);

/** "text", "mak-api", "v2" (and a few aliases) -> type. Returns PROTO_COUNT if unknown. */
proto_type_t            proto_type_from_name(const char* name);
const char*             proto_type_name(proto_type_t type);

/**
 * MAKCU set-baud frame: DE AD 05 00 A5 <baud u32 LE>. Only 115200 and
 * 4000000 are valid. Send it at the current rate, then reopen the port at
 * the new rate. Returns 9, or -1 for an invalid rate or short buffer.
 */
int                     proto_fmt_makcu_set_baud(uint8_t* buf, size_t buflen, uint32_t baud);

// ─── Device identification (km.version()) ───

typedef enum {
    PROTO_ID_UNKNOWN,
    PROTO_ID_MAKCU,         // "km.MAKCU" (MAKCU V4 and legacy)
    PROTO_ID_FERRUM,        // "kmbox: Ferrum" (Ferrum Software API, echo on)
    PROTO_ID_KMBOX,         // other "kmbox: ..." (KMBox B+, or Ferrum Legacy API,
                            // which answers "kmbox: 2.0.0 Aug 31 2020 21:49:51")
} proto_identity_t;

/** Version probe: "km.version()\r\n". Returns the length or -1. */
int                     proto_fmt_version_probe(uint8_t* buf, size_t buflen);

/** Classify one reply line (a PROTO_EV_LINE payload). Echo lines give UNKNOWN. */
proto_identity_t        proto_identify_line(const char* line);
const char*             proto_identity_name(proto_identity_t id);

/** True if the identity is what the selected device should answer. */
bool                    proto_identity_matches(device_type_t device, proto_identity_t id);

/**
 * Adjust reply framing to what the identified device sends. For Ferrum:
 * PROTO_ID_FERRUM (Software API) has echo and prompts; PROTO_ID_KMBOX is
 * the Legacy API, without echo. Other devices are unchanged.
 */
void                    proto_apply_identity(proto_state_t* state, proto_identity_t id);

// ─── Connect: probe and baud switching ───

/**
 * Serial I/O the connect sequence needs. open() (re)opens the port at a
 * rate, closing it first if it is open. read() must not block for long and
 * returns 0 when nothing is waiting. log may be NULL.
 */
typedef struct {
    void*    ctx;
    bool     (*open)(void* ctx, int baud);
    void     (*close)(void* ctx);
    int      (*write)(void* ctx, const uint8_t* data, int len);
    int      (*read)(void* ctx, uint8_t* buf, int len);
    uint64_t (*now_us)(void* ctx);
    void     (*sleep_us)(void* ctx, uint32_t us);
    void     (*log)(void* ctx, const char* msg);
} proto_link_t;

typedef struct {
    bool             opened;     // the port is open
    int              baud;       // rate the port is open at
    proto_identity_t identity;   // what answered km.version(), or UNKNOWN
} proto_connect_result_t;

#define PROTO_PROBE_TIMEOUT_US   300000u
#define PROTO_BAUD_SETTLE_US      20000u

/**
 * Open the port, identify the device with km.version(), and switch baud.
 *
 * Rates probed, in order: the device's power-up rate, the requested rate,
 * and for MAKCU the other of 115200 / 4000000 (the spec says to probe both;
 * km.baud is not persisted, so a device switched earlier may still be at
 * 4000000). When the device answers at a rate other than the requested
 * one, the switch command is sent (MAKCU: DE AD 05 00 A5 <u32>; Ferrum
 * Legacy API: km.baud(rate)), the port is reopened at the requested rate
 * and the device is probed again. If it does not answer, the port is put
 * back at the rate that worked.
 *
 * MAKCU rates other than 115200 and 4000000 are not supported by V4; they
 * are opened as asked, with a warning in the log. If nothing answers, the
 * port is left open at the requested rate with identity UNKNOWN.
 * On return the parser in state is reset and proto_apply_identity() has run.
 */
proto_connect_result_t  proto_connect(proto_state_t* state, const proto_link_t* link,
                                      int requested_baud);

/**
 * Ferrum km.catch_xy([duration_ms[, include_sw]]). Pass duration_ms < 0 to
 * omit it (device default 1000 ms); values above 1000 are sent as 1000, as
 * the device would treat them. include_sw: -1 omit, 0 "false", 1 "true".
 * If include_sw is given without a duration, 1000 is sent.
 */
int                     proto_fmt_ferrum_catch_xy(uint8_t* buf, size_t buflen,
                                                  int duration_ms, int include_sw);

/** Parse a Ferrum "(x, y)" result line, e.g. the km.catch_xy() reply. */
bool                    proto_parse_ferrum_xy(const char* line, int* x, int* y);

/**
 * Ferrum Legacy API km.baud(rate): "km.baud(<rate>)\r\n". The device does
 * not reply; reopen the port at the new rate. Not available through the
 * Software API. Rates above 3000000 are refused (CP2102N limit, and the
 * spec's recommended maximum).
 */
int                     proto_fmt_ferrum_baud(uint8_t* buf, size_t buflen, uint32_t baud);

/**
 * Tell the parser whether the device ends each reply with the ">>> " prompt.
 * True for KMBox, MAKCU and the Ferrum Software API (echo on). False for the
 * Ferrum Legacy API and Ferrum with km.echo(0): there a result line is the
 * whole reply and setters reply with nothing. If a prompt arrives while this
 * is false, the parser switches it on.
 */
void                    proto_set_prompted(proto_state_t* state, bool prompted);
const device_profile_t* proto_get_profile(device_type_t device);
device_type_t           device_from_name(const char* name);

// Inline convenience wrappers
static inline int proto_fmt_move(proto_state_t* s, uint8_t* b, size_t l,
                                 int16_t dx, int16_t dy)
    { return s->ops.fmt_move(b, l, dx, dy); }

static inline int proto_fmt_button(proto_state_t* s, uint8_t* b, size_t l,
                                   const char* btn, uint8_t st)
    { return s->ops.fmt_button ? s->ops.fmt_button(b, l, btn, st) : -1; }

static inline int proto_fmt_scroll(proto_state_t* s, uint8_t* b, size_t l,
                                   int8_t d)
    { return s->ops.fmt_scroll ? s->ops.fmt_scroll(b, l, d) : -1; }

static inline int proto_fmt_transform(proto_state_t* s, uint8_t* b, size_t l,
                                      int16_t sx, int16_t sy, bool en)
    { return s->ops.fmt_transform ? s->ops.fmt_transform(b, l, sx, sy, en) : -1; }

static inline int proto_parse(proto_state_t* s, const uint8_t* d, size_t l,
                              proto_event_cb_t cb, void* ctx)
    { return s->ops.parse_response(s, d, l, cb, ctx); }

static inline void proto_reset(proto_state_t* s)
    { if (s->ops.reset_parser) s->ops.reset_parser(s); }

#endif // PROTOCOLS_H
