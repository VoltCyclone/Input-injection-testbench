/**
 * protocols.c - Mouse Bridge Protocol Implementations
 *
 * Two protocol implementations, three device profiles:
 *
 *   1. ASCII protocol  — shared by KMBox B+, Ferrum One, and MAKCU
 *      TX: km.move(dx, dy)\n
 *      RX: km.<echo>\r\n>>>
 *
 *   2. MAKCU V2 Binary — MAKCU only
 *      TX: [0x50] [CMD] [LEN_LO] [LEN_HI] [PAYLOAD...]
 *      RX: [0x50] [CMD] [LEN_LO] [LEN_HI] [status|data...]
 *
 * References:
 *   MAKCU API v3.9:  https://www.makcu.com/en/api
 *   Ferrum docs:     https://ferrumllc.github.io/
 */

#include "protocols.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <strings.h>  // strcasecmp

// ============================================================================
// Device Profiles
// ============================================================================

static const device_profile_t profiles[DEV_COUNT] = {
    [DEV_KMBOX] = {
        .name           = "KMBox B+",
        .short_name     = "kmbox",
        .device         = DEV_KMBOX,
        .default_baud   = 2000000,
        .max_delta      = 127,
        .has_transform  = true,
        .has_bezier     = false,
        .has_moveto     = false,
        .has_binary_v2  = false,
        .has_streaming  = false,
        .has_lock       = false,
        .has_turbo      = false,
        .has_raw_frame  = false,
        .min_interval_us = 1000,   // ~1 kHz at 2M baud
    },
    [DEV_FERRUM] = {
        .name           = "Ferrum One",
        .short_name     = "ferrum",
        .device         = DEV_FERRUM,
        .default_baud   = 115200,    // Legacy API power-up rate; km.baud() to change
        .max_delta      = 127,
        .has_transform  = false,     // not in the Ferrum command list
        .has_bezier     = false,
        .has_moveto     = false,
        .has_binary_v2  = false,
        .has_streaming  = true,      // km.buttons(), km.axes(), km.keys() callbacks
        .has_lock       = true,      // km.lock_m*(), km.catch_xy()
        .has_turbo      = false,
        .has_raw_frame  = false,
        .min_interval_us = 1500,     // one ~17-byte text move at 115200 baud
    },
    [DEV_MAKCU] = {
        .name           = "MAKCU",
        .short_name     = "makcu",
        .device         = DEV_MAKCU,
        .default_baud   = 115200,    // power-up rate; 4000000 via km.baud / A5 frame
        .max_delta      = 32767,     // V4 km.move / MOVE take i16
        .has_transform  = false,     // no km.transform on MAKCU
        .has_bezier     = true,      // legacy V3 only; V4 accepts and ignores path args
        .has_moveto     = true,      // km.moveto(x,y)
        .has_mak_api    = true,      // V4 MAK_API, DE AD framing
        .has_binary_v2  = true,      // legacy V3.x [0x50] framing
        .has_streaming  = true,      // km.buttons(), km.stream(), ...
        .has_lock       = true,      // km.lock_<target>()
        .has_turbo      = true,      // km.turbo(btn,delay_ms), legacy firmware
        .has_raw_frame  = true,      // km.mo(btns,x,y,whl,pan,tilt), legacy firmware
        .min_interval_us = 1500,     // one ~17-byte text move at 115200 baud
    },
};

// ============================================================================
// ASCII Protocol (KMBox / Ferrum / MAKCU shared)
// ============================================================================
//
// All three devices accept the same text command format over serial:
//   TX: km.command(args)\n
//   RX: km.<echo>\r\n>>>
//
// The "km." prefix is optional on MAKCU (".move(1,1)" works).
// Ferrum One is a documented KMBox B+ Pro drop-in replacement.

static int ascii_fmt_move(uint8_t* buf, size_t buflen, int16_t dx, int16_t dy) {
    return snprintf((char*)buf, buflen, "km.move(%d,%d)\r\n", dx, dy);
}

static int ascii_fmt_button(uint8_t* buf, size_t buflen,
                            const char* button, uint8_t state) {
    // button: "left", "right", "middle", "side1", "side2"
    // state:  0=release, 1=down, 2=silent_release (MAKCU only)
    return snprintf((char*)buf, buflen, "km.%s(%u)\r\n", button, state);
}

static int ascii_fmt_scroll(uint8_t* buf, size_t buflen, int8_t delta) {
    return snprintf((char*)buf, buflen, "km.wheel(%d)\r\n", delta);
}

static int ascii_fmt_transform(uint8_t* buf, size_t buflen,
                               int16_t sx, int16_t sy, bool enable) {
    // KMBox/Ferrum: km.transform(sx, sy, enable)
    // Controls physical mouse passthrough.
    //   sx=0, sy=0, enable=1  -> block physical mouse
    //   sx=256, sy=256, enable=0 -> restore passthrough
    return snprintf((char*)buf, buflen, "km.transform(%d,%d,%d)\r\n",
                    sx, sy, enable ? 1 : 0);
}

// ============================================================================
// MAKCU binary protocols
// ============================================================================
//
// MAKCU accepts text and binary frames on the same CH343 serial port.
//
// ── V4 MAK_API (current firmware) ──
//   Source: makcu.com/api/versions, "MAK_API binary reference (V4, DE AD framed)"
//
//   Frame:  DE AD | LEN:u16 LE | CMD:u8 | PAYLOAD[LEN]     (LEN excludes CMD)
//   GET reply:      DE AD | LEN | CMD | RESULT[LEN]
//   SET accepted:   no reply
//   Rejected:       DE AD 01 00 CMD FF
//
//   0x11..0x15  LEFT, RIGHT, MIDDLE, SIDE1, SIDE2   state:u8 (0 or 1)
//   0x18        MOVE                                x:i16 y:i16
//   0x19        WHEEL                               delta:i16
//   0x53, 0x75  input-change stream events (device -> host)
//
// ── Legacy set-baud frame (MAKCU V3 and V4.039+) ──
//   DE AD 05 00 A5 <baud:u32 LE>, baud 115200 or 4000000, not persisted.
//   LEN=5 follows the old convention that counts the command byte.
//
// ── V2 binary (legacy V3.x firmware) ──
//   Source: makcu.com/en/api, "V2 API (Binary)"
//
//   Frame:  [0x50] [CMD] [LEN_LO] [LEN_HI] [PAYLOAD...]
//   Setter reply: [0x50] [CMD] [01 00] [0x00 = OK | 0x01 = ERR]
//
//   0x08 left, 0x11 right, 0x0A middle, 0x12 side1, 0x13 side2   state:u8 (0/1/2)
//   0x0D move   x:i16 y:i16 segments:u8 cx1:i8 cy1:i8
//   0x18 wheel  delta:i8
//
// V4 firmware does not implement the V2 opcodes; the two opcode spaces
// differ (0x18 is V4 MOVE but V2 wheel).

#define MAKAPI_SYNC0         0xDE
#define MAKAPI_SYNC1         0xAD
#define MAKAPI_LEFT          0x11
#define MAKAPI_RIGHT         0x12
#define MAKAPI_MIDDLE        0x13
#define MAKAPI_SIDE1         0x14
#define MAKAPI_SIDE2         0x15
#define MAKAPI_MOVE          0x18
#define MAKAPI_WHEEL         0x19
#define MAKAPI_INTERPOLATE   0x1F
#define MAKAPI_STREAM_EVENT  0x53
#define MAKAPI_CTRL_EVENT    0x75
#define MAKAPI_REJECT        0xFF
#define MAKCU_LEGACY_SETBAUD 0xA5

#define MAKCU_FRAME_START_V2 0x50
#define MAKCU_V2_LEFT        0x08
#define MAKCU_V2_MIDDLE      0x0A
#define MAKCU_V2_RIGHT       0x11
#define MAKCU_V2_SIDE1       0x12
#define MAKCU_V2_SIDE2       0x13
#define MAKCU_V2_MOVE        0x0D
#define MAKCU_V2_WHEEL       0x18

static void put_le16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static void put_le32(uint8_t* p, uint32_t v) {
    for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

// Button name -> index 0..4 (left, right, middle, side1, side2), or -1.
static int button_index(const char* button) {
    static const char* const names[5] = { "left", "right", "middle", "side1", "side2" };
    if (!button) return -1;
    for (int i = 0; i < 5; i++)
        if (strcasecmp(button, names[i]) == 0) return i;
    return -1;
}

// ── V4 MAK_API ──

static int makapi_frame(uint8_t* buf, size_t buflen,
                        uint8_t cmd, const uint8_t* payload, uint16_t plen) {
    size_t total = 5 + (size_t)plen;  // DE AD LEN(2) CMD payload
    if (total > buflen) return -1;
    buf[0] = MAKAPI_SYNC0;
    buf[1] = MAKAPI_SYNC1;
    put_le16(&buf[2], plen);
    buf[4] = cmd;
    if (plen > 0 && payload) memcpy(&buf[5], payload, plen);
    return (int)total;
}

static int makapi_fmt_move(uint8_t* buf, size_t buflen, int16_t dx, int16_t dy) {
    uint8_t p[4];
    put_le16(&p[0], (uint16_t)dx);
    put_le16(&p[2], (uint16_t)dy);
    return makapi_frame(buf, buflen, MAKAPI_MOVE, p, 4);
}

static int makapi_fmt_button(uint8_t* buf, size_t buflen,
                             const char* button, uint8_t state) {
    int idx = button_index(button);
    if (idx < 0 || state > 1) return -1;   // binary states are 0 or 1 only
    return makapi_frame(buf, buflen, (uint8_t)(MAKAPI_LEFT + idx), &state, 1);
}

static int makapi_fmt_scroll(uint8_t* buf, size_t buflen, int8_t delta) {
    uint8_t p[2];
    put_le16(p, (uint16_t)(int16_t)delta);
    return makapi_frame(buf, buflen, MAKAPI_WHEEL, p, 2);
}

// ── V2 binary (legacy) ──

static int makcu_v2_frame(uint8_t* buf, size_t buflen,
                          uint8_t cmd, const uint8_t* payload, uint16_t plen) {
    size_t total = 4 + (size_t)plen;  // 0x50 CMD LEN(2) payload
    if (total > buflen) return -1;
    buf[0] = MAKCU_FRAME_START_V2;
    buf[1] = cmd;
    put_le16(&buf[2], plen);
    if (plen > 0 && payload) memcpy(&buf[4], payload, plen);
    return (int)total;
}

static int makcu_v2_fmt_move(uint8_t* buf, size_t buflen, int16_t dx, int16_t dy) {
    // segments = 1 (the documented default), no control points
    uint8_t p[7];
    put_le16(&p[0], (uint16_t)dx);
    put_le16(&p[2], (uint16_t)dy);
    p[4] = 1;
    p[5] = 0;
    p[6] = 0;
    return makcu_v2_frame(buf, buflen, MAKCU_V2_MOVE, p, 7);
}

static int makcu_v2_fmt_button(uint8_t* buf, size_t buflen,
                               const char* button, uint8_t state) {
    static const uint8_t cmds[5] = { MAKCU_V2_LEFT, MAKCU_V2_RIGHT, MAKCU_V2_MIDDLE,
                                     MAKCU_V2_SIDE1, MAKCU_V2_SIDE2 };
    int idx = button_index(button);
    if (idx < 0 || state > 2) return -1;
    return makcu_v2_frame(buf, buflen, cmds[idx], &state, 1);
}

static int makcu_v2_fmt_scroll(uint8_t* buf, size_t buflen, int8_t delta) {
    uint8_t d = (uint8_t)delta;
    return makcu_v2_frame(buf, buflen, MAKCU_V2_WHEEL, &d, 1);
}

int proto_fmt_makcu_set_baud(uint8_t* buf, size_t buflen, uint32_t baud) {
    if (baud != 115200 && baud != 4000000) return -1;
    if (buflen < 9) return -1;
    buf[0] = MAKAPI_SYNC0;
    buf[1] = MAKAPI_SYNC1;
    buf[2] = 0x05;               // legacy LEN: command byte + u32
    buf[3] = 0x00;
    buf[4] = MAKCU_LEGACY_SETBAUD;
    put_le32(&buf[5], baud);
    return 9;
}

// ============================================================================
// Device identification
// ============================================================================
//
//   MAKCU:   km.version() -> "km.MAKCU\r\n>>> " (never echoed from V4.039;
//            V27/V29 echo the command line first)
//   Ferrum:  Software API "kmbox: Ferrum", Legacy API
//            "kmbox: 2.0.0 Aug 31 2020 21:49:51" (same as a KMBox)

int proto_fmt_version_probe(uint8_t* buf, size_t buflen) {
    static const char probe[] = "km.version()\r\n";
    if (buflen < sizeof(probe) - 1) return -1;
    memcpy(buf, probe, sizeof(probe) - 1);
    return (int)(sizeof(probe) - 1);
}

proto_identity_t proto_identify_line(const char* line) {
    if (!line) return PROTO_ID_UNKNOWN;
    size_t len = strlen(line);
    while (len > 0 && line[len - 1] == ' ') len--;
    if (len == 8 && memcmp(line, "km.MAKCU", 8) == 0) return PROTO_ID_MAKCU;
    if (len == 13 && memcmp(line, "kmbox: Ferrum", 13) == 0) return PROTO_ID_FERRUM;
    if (len >= 6 && memcmp(line, "kmbox:", 6) == 0) return PROTO_ID_KMBOX;
    return PROTO_ID_UNKNOWN;
}

const char* proto_identity_name(proto_identity_t id) {
    switch (id) {
    case PROTO_ID_MAKCU:  return "MAKCU";
    case PROTO_ID_FERRUM: return "Ferrum (Software API)";
    case PROTO_ID_KMBOX:  return "KMBox / Ferrum Legacy API";
    default:              return "unknown";
    }
}

bool proto_identity_matches(device_type_t device, proto_identity_t id) {
    switch (device) {
    case DEV_MAKCU:  return id == PROTO_ID_MAKCU;
    case DEV_FERRUM: return id == PROTO_ID_FERRUM || id == PROTO_ID_KMBOX;
    case DEV_KMBOX:  return id == PROTO_ID_KMBOX;
    default:         return false;
    }
}

void proto_apply_identity(proto_state_t* state, proto_identity_t id) {
    if (state->profile->device != DEV_FERRUM) return;
    if (id == PROTO_ID_FERRUM)      proto_set_prompted(state, true);
    else if (id == PROTO_ID_KMBOX)  proto_set_prompted(state, false);
}

// ============================================================================
// Connect: probe and baud switching
// ============================================================================

static void link_log(const proto_link_t* l, const char* fmt, ...) {
    if (!l->log) return;
    char msg[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    l->log(l->ctx, msg);
}

static void probe_cb(const proto_event_t* ev, void* ctx) {
    proto_identity_t* id = (proto_identity_t*)ctx;
    if (ev->kind != PROTO_EV_LINE || *id != PROTO_ID_UNKNOWN) return;
    *id = proto_identify_line((const char*)ev->data);
}

// Send km.version() on the open port and wait for an identifying line.
static proto_identity_t probe_open_port(const proto_state_t* s, const proto_link_t* l) {
    proto_state_t tmp;
    proto_init_mode(&tmp, s->profile->device, s->type);
    uint8_t buf[256];
    while (l->read(l->ctx, buf, sizeof(buf)) > 0) { }   // drop stale input

    int n = proto_fmt_version_probe(buf, sizeof(buf));
    if (l->write(l->ctx, buf, n) != n) return PROTO_ID_UNKNOWN;

    proto_identity_t id = PROTO_ID_UNKNOWN;
    uint64_t end = l->now_us(l->ctx) + PROTO_PROBE_TIMEOUT_US;
    while (id == PROTO_ID_UNKNOWN && l->now_us(l->ctx) < end) {
        int r = l->read(l->ctx, buf, sizeof(buf));
        if (r > 0) proto_parse(&tmp, buf, (size_t)r, probe_cb, &id);
        else       l->sleep_us(l->ctx, 1000);
    }
    return id;
}

static proto_identity_t probe_at(const proto_state_t* s, const proto_link_t* l, int baud,
                                 bool* opened) {
    *opened = l->open(l->ctx, baud);
    if (!*opened) {
        link_log(l, "open at %d baud failed", baud);
        return PROTO_ID_UNKNOWN;
    }
    proto_identity_t id = probe_open_port(s, l);
    link_log(l, "km.version() at %d baud: %s", baud, proto_identity_name(id));
    return id;
}

// Bytes that switch the device to baud, or -1 if it cannot be switched.
static int fmt_baud_switch(const proto_state_t* s, proto_identity_t id,
                           uint8_t* buf, size_t buflen, int baud) {
    switch (s->profile->device) {
    case DEV_MAKCU:
        return proto_fmt_makcu_set_baud(buf, buflen, (uint32_t)baud);
    case DEV_FERRUM:
        // km.baud exists on the Legacy API only; the Software API port is virtual.
        if (id != PROTO_ID_KMBOX) return -1;
        return proto_fmt_ferrum_baud(buf, buflen, (uint32_t)baud);
    default:
        return -1;   // no documented baud command for KMBox here
    }
}

static proto_connect_result_t connect_done(proto_state_t* s, bool opened, int baud,
                                           proto_identity_t id) {
    proto_reset(s);
    proto_apply_identity(s, id);
    proto_connect_result_t r = { opened, baud, id };
    return r;
}

proto_connect_result_t proto_connect(proto_state_t* s, const proto_link_t* l,
                                     int requested_baud) {
    const device_profile_t* p = s->profile;
    int target = requested_baud > 0 ? requested_baud : p->default_baud;
    bool makcu = (p->device == DEV_MAKCU);
    bool opened = false;

    if (makcu && target != 115200 && target != 4000000) {
        link_log(l, "MAKCU V4 supports only 115200 and 4000000 baud; trying %d anyway", target);
        proto_identity_t id = probe_at(s, l, target, &opened);
        return connect_done(s, opened, target, id);
    }

    // Candidate rates, without duplicates.
    int rates[3], nrates = 0;
    int cand[3] = { p->default_baud, target, makcu ? (p->default_baud == 115200 ? 4000000 : 115200) : 0 };
    for (int i = 0; i < 3; i++) {
        bool dup = (cand[i] <= 0);
        for (int j = 0; j < nrates && !dup; j++) dup = (rates[j] == cand[i]);
        if (!dup) rates[nrates++] = cand[i];
    }

    int found_rate = 0;
    proto_identity_t id = PROTO_ID_UNKNOWN;
    for (int i = 0; i < nrates && id == PROTO_ID_UNKNOWN; i++) {
        id = probe_at(s, l, rates[i], &opened);
        if (id != PROTO_ID_UNKNOWN) found_rate = rates[i];
    }

    if (id == PROTO_ID_UNKNOWN) {
        link_log(l, "no km.version() reply; staying at %d baud", target);
        opened = l->open(l->ctx, target);
        return connect_done(s, opened, target, id);
    }
    if (!proto_identity_matches(p->device, id))
        link_log(l, "warning: %s selected but the device says %s", p->name,
                 proto_identity_name(id));
    if (found_rate == target)
        return connect_done(s, opened, target, id);

    uint8_t buf[32];
    int n = fmt_baud_switch(s, id, buf, sizeof(buf), target);
    if (n < 0) {
        link_log(l, "cannot switch %s to %d baud; staying at %d", proto_identity_name(id),
                 target, found_rate);
        return connect_done(s, opened, found_rate, id);
    }
    link_log(l, "switching baud %d -> %d", found_rate, target);
    l->write(l->ctx, buf, n);
    l->sleep_us(l->ctx, PROTO_BAUD_SETTLE_US);

    proto_identity_t id2 = probe_at(s, l, target, &opened);
    if (id2 != PROTO_ID_UNKNOWN)
        return connect_done(s, opened, target, id2);

    link_log(l, "no reply at %d baud; going back to %d", target, found_rate);
    id2 = probe_at(s, l, found_rate, &opened);
    return connect_done(s, opened, found_rate, id2);
}

// ============================================================================
// Ferrum helpers
// ============================================================================
//
// Source: Ferrum API reference (ferrumllc.github.io/software_api).

int proto_fmt_ferrum_catch_xy(uint8_t* buf, size_t buflen, int duration_ms, int include_sw) {
    int n;
    if (duration_ms < 0 && include_sw < 0) {
        n = snprintf((char*)buf, buflen, "km.catch_xy()\r\n");
    } else {
        // Durations above 1000 ms are treated as 1000 by the device.
        if (duration_ms < 0 || duration_ms > 1000) duration_ms = 1000;
        if (include_sw < 0)
            n = snprintf((char*)buf, buflen, "km.catch_xy(%d)\r\n", duration_ms);
        else
            n = snprintf((char*)buf, buflen, "km.catch_xy(%d, %s)\r\n", duration_ms,
                         include_sw ? "true" : "false");
    }
    return (n < 0 || (size_t)n >= buflen) ? -1 : n;
}

bool proto_parse_ferrum_xy(const char* line, int* x, int* y) {
    if (!line) return false;
    char tail = 0;
    int a, b;
    // "(x, y)" with optional spaces; nothing may follow the ')'
    if (sscanf(line, " ( %d , %d %c", &a, &b, &tail) != 3 || tail != ')') return false;
    size_t len = strlen(line);
    while (len > 0 && line[len - 1] == ' ') len--;
    if (len == 0 || line[len - 1] != ')') return false;
    if (x) *x = a;
    if (y) *y = b;
    return true;
}

int proto_fmt_ferrum_baud(uint8_t* buf, size_t buflen, uint32_t baud) {
    // CP2102N tops out at 3 Mbaud; the spec recommends not exceeding it.
    if (baud == 0 || baud > 3000000) return -1;
    int n = snprintf((char*)buf, buflen, "km.baud(%u)\r\n", (unsigned)baud);
    return (n < 0 || (size_t)n >= buflen) ? -1 : n;
}

// ============================================================================
// Reply parser
// ============================================================================
//
// Text replies follow one pattern on KMBox, MAKCU and Ferrum:
//
//   [echo "\r\n"] [result "\r\n"] ">>> "
//
// The ">>> " prompt has no line terminator after it, so the next reply's
// first line arrives straight after it: "ERR\r\n>>> " followed by another
// "ERR\r\n" reads as ">>> ERR\r\n". The prompt is therefore recognised at the
// start of a line as soon as its four bytes are in, and removed before the
// rest of the line is classified.
//
//   - A line starting with "ERR" is an error (MAKCU).
//   - "km." followed by one byte below 0x20 is a button-state callback; the
//     mask byte can be '\r' or '\n', so it is read before line splitting.
//   - "Axes(", "Keys(", "ControllerAxes(", "ControllerButtons(",
//     "MouseOutput(" and "km.pc(" lines are callbacks (Ferrum / MAKCU).
//   - In prompted mode a non-callback prompt ends a reply. A Ferrum callback
//     is followed by its own prompt, which does not end a reply.
//   - In unprompted mode (Ferrum Legacy API, echo off) every non-callback
//     line is a whole reply.
//   - Empty lines are skipped. '\r' and '\n' both end a line.
//   - Binary frames are recognised at the start of a line: MAK_API frames
//     (DE AD) always, V2 frames (0x50) only in PROTO_MAKCU_V2 mode, because
//     0x50 is 'P' in text.

enum {
    PS_TEXT = 0,      // accumulating a text line
    PS_CB_EOL,        // got "km." + mask byte, waiting for the line end
    PS_V2_CMD,        // 0x50 frame: CMD
    PS_V2_LEN_LO,
    PS_V2_LEN_HI,
    PS_V2_PAYLOAD,
    PS_DA_SYNC1,      // DE seen, expecting AD
    PS_DA_LEN_LO,
    PS_DA_LEN_HI,
    PS_DA_CMD,
    PS_DA_PAYLOAD,
};

static void emit(proto_event_cb_t cb, void* ctx, proto_event_kind_t kind,
                 proto_result_t result, const uint8_t* data, uint16_t len,
                 uint8_t cmd) {
    if (!cb) return;
    proto_event_t ev = { kind, result, data, len, cmd };
    cb(&ev, ctx);
}

static const uint8_t PROMPT_TEXT[] = ">>> ";

// End of a reply: one REPLY event, then reset the per-reply error flag.
static void end_reply(proto_state_t* s, proto_event_cb_t cb, void* ctx,
                      bool err, const uint8_t* data, uint16_t len, uint8_t cmd) {
    emit(cb, ctx, PROTO_EV_REPLY, (err || s->reply_err) ? PROTO_ERR_NACK : PROTO_OK,
         data, len, cmd);
    s->reply_err = false;
}

static void handle_prompt(proto_state_t* s, proto_event_cb_t cb, void* ctx) {
    emit(cb, ctx, PROTO_EV_PROMPT, PROTO_OK, PROMPT_TEXT, 4, 0);
    if (s->last_was_cb && s->cb_prompted) {
        // This prompt belongs to a callback, not to a command.
        s->last_was_cb = false;
        return;
    }
    s->last_was_cb = false;
    if (!s->prompted) {
        // Unprompted mode, but the device sends prompts: it has echo on.
        s->prompted = true;
        s->reply_err = false;
        return;   // the result line(s) before it were already counted
    }
    end_reply(s, cb, ctx, false, PROMPT_TEXT, 4, 0);
}

static bool starts_with(const uint8_t* buf, uint16_t len, const char* prefix) {
    size_t n = strlen(prefix);
    return len >= n && memcmp(buf, prefix, n) == 0;
}

static bool is_callback_line(const uint8_t* buf, uint16_t len) {
    return starts_with(buf, len, "Axes(") || starts_with(buf, len, "Keys(") ||
           starts_with(buf, len, "ControllerAxes(") ||
           starts_with(buf, len, "ControllerButtons(") ||
           starts_with(buf, len, "MouseOutput(") ||
           starts_with(buf, len, "km.pc(");
}

static void handle_line(proto_state_t* s, proto_event_cb_t cb, void* ctx) {
    uint16_t len = s->rx_pos;
    s->rx_pos = 0;
    if (len == 0) return;
    s->rx_buf[len] = '\0';

    if (is_callback_line(s->rx_buf, len)) {
        emit(cb, ctx, PROTO_EV_CALLBACK, PROTO_OK, s->rx_buf, len, 0);
        s->last_was_cb = true;
        return;
    }
    s->last_was_cb = false;
    bool err = starts_with(s->rx_buf, len, "ERR");
    emit(cb, ctx, PROTO_EV_LINE, err ? PROTO_ERR_NACK : PROTO_OK, s->rx_buf, len, 0);
    if (s->prompted) {
        if (err) s->reply_err = true;
    } else {
        end_reply(s, cb, ctx, err, s->rx_buf, len, 0);
    }
}

static void handle_button_cb(proto_state_t* s, proto_event_cb_t cb, void* ctx) {
    uint8_t text[5] = { 'k', 'm', '.', s->cb_mask, 0 };
    emit(cb, ctx, PROTO_EV_CALLBACK, PROTO_OK, text, 4, 0);
    s->last_was_cb = true;
    s->rx_pos = 0;
}

// One text byte. Returns after the byte is fully handled.
static void text_byte(proto_state_t* s, uint8_t c, proto_event_cb_t cb, void* ctx) {
    // Prompt: ">>>" at the start of a line, then a space (or a line end).
    if (s->rx_pos == 3 && memcmp(s->rx_buf, ">>>", 3) == 0) {
        s->rx_pos = 0;
        handle_prompt(s, cb, ctx);
        if (c == ' ' || c == '\r' || c == '\n') return;
        // ">>>" directly followed by text: the text starts a new line.
    }
    // Button callback: "km." followed by a mask byte below 0x20.
    if (s->rx_pos == 3 && c < 0x20 && memcmp(s->rx_buf, "km.", 3) == 0) {
        s->cb_mask = c;
        s->parse_state = PS_CB_EOL;
        return;
    }
    if (c == '\r' || c == '\n') {
        handle_line(s, cb, ctx);
        return;
    }
    if (s->rx_pos < sizeof(s->rx_buf) - 1)
        s->rx_buf[s->rx_pos++] = c;
}

// ── MAKCU V2 reply frames ──
//
//   Setter: [0x50] [CMD] [01 00] [0x00 = OK | 0x01 = ERR]
//   Getter: [0x50] [CMD] [LEN_LO] [LEN_HI] [data...]
//
// The tool only sends setters in this mode, so a 1-byte payload of 0x01 is
// read as ERR. (A getter whose 1-byte answer is 1 would look the same.)
// Event data is [CMD][payload...].

static void finish_v2_frame(proto_state_t* s, proto_event_cb_t cb, void* ctx) {
    uint16_t n = s->rx_pos;          // CMD + payload
    s->rx_pos = 0;
    bool err = (s->parse_expect == 1 && s->rx_buf[1] == 0x01);
    proto_result_t r = err ? PROTO_ERR_NACK : PROTO_OK;
    emit(cb, ctx, PROTO_EV_FRAME, r, s->rx_buf, n, s->rx_buf[0]);
    end_reply(s, cb, ctx, err, s->rx_buf, n, s->rx_buf[0]);
    s->last_was_cb = false;
}

// ── MAK_API frames (DE AD) ──
//
// 0x53 / 0x75 are input-change stream events. A 1-byte payload of FF is a
// rejection, except for INTERPOLATE (0x1F), where FF means AUTO.
// Event data is [CMD][payload...].

static void finish_dead_frame(proto_state_t* s, proto_event_cb_t cb, void* ctx) {
    uint16_t n = s->rx_pos;          // CMD + payload
    uint8_t cmd = s->rx_buf[0];
    s->rx_pos = 0;
    if (cmd == MAKAPI_STREAM_EVENT || cmd == MAKAPI_CTRL_EVENT) {
        emit(cb, ctx, PROTO_EV_CALLBACK, PROTO_OK, s->rx_buf, n, cmd);
        return;
    }
    bool err = (s->parse_expect == 1 && s->rx_buf[1] == MAKAPI_REJECT &&
                cmd != MAKAPI_INTERPOLATE);
    proto_result_t r = err ? PROTO_ERR_NACK : PROTO_OK;
    emit(cb, ctx, PROTO_EV_FRAME, r, s->rx_buf, n, cmd);
    end_reply(s, cb, ctx, err, s->rx_buf, n, cmd);
    s->last_was_cb = false;
}

static int parse_stream(proto_state_t* s, const uint8_t* data, size_t len,
                        proto_event_cb_t cb, void* ctx) {
    for (size_t i = 0; i < len; i++) {
        uint8_t c = data[i];
        switch (s->parse_state) {
        case PS_TEXT:
            if (s->rx_pos == 0 && c == MAKAPI_SYNC0) {
                s->parse_state = PS_DA_SYNC1;
                break;
            }
            if (s->rx_pos == 0 && s->type == PROTO_MAKCU_V2 && c == MAKCU_FRAME_START_V2) {
                s->parse_state = PS_V2_CMD;
                break;
            }
            text_byte(s, c, cb, ctx);
            break;

        case PS_DA_SYNC1:
            s->parse_state = PS_TEXT;
            if (c == MAKAPI_SYNC1) {
                s->parse_state = PS_DA_LEN_LO;
            } else {
                text_byte(s, c, cb, ctx);   // stray 0xDE: drop it
            }
            break;
        case PS_DA_LEN_LO:
            s->parse_expect = c;
            s->parse_state = PS_DA_LEN_HI;
            break;
        case PS_DA_LEN_HI:
            s->parse_expect |= (uint16_t)c << 8;
            if (s->parse_expect > sizeof(s->rx_buf) - 2) {
                s->parse_state = PS_TEXT;   // impossible length: resync on text
                s->rx_pos = 0;
            } else {
                s->parse_state = PS_DA_CMD;
            }
            break;
        case PS_DA_CMD:
            s->rx_buf[0] = c;
            s->rx_pos = 1;
            if (s->parse_expect == 0) {
                s->parse_state = PS_TEXT;
                finish_dead_frame(s, cb, ctx);
            } else {
                s->parse_state = PS_DA_PAYLOAD;
            }
            break;
        case PS_DA_PAYLOAD:
            s->rx_buf[s->rx_pos++] = c;
            if (s->rx_pos - 1 >= s->parse_expect) {
                s->parse_state = PS_TEXT;
                finish_dead_frame(s, cb, ctx);
            }
            break;

        case PS_CB_EOL:
            if (c == '\r') break;               // "\r\n" after the mask byte
            s->parse_state = PS_TEXT;
            handle_button_cb(s, cb, ctx);
            if (c != '\n') text_byte(s, c, cb, ctx);
            break;

        case PS_V2_CMD:
            s->rx_buf[0] = c;
            s->parse_state = PS_V2_LEN_LO;
            break;
        case PS_V2_LEN_LO:
            s->parse_expect = c;
            s->parse_state = PS_V2_LEN_HI;
            break;
        case PS_V2_LEN_HI:
            s->parse_expect |= (uint16_t)c << 8;
            s->rx_pos = 1;
            if (s->parse_expect > sizeof(s->rx_buf) - 2) {
                // Impossible length: drop the header and resync on text.
                s->parse_state = PS_TEXT;
                s->rx_pos = 0;
            } else if (s->parse_expect == 0) {
                s->parse_state = PS_TEXT;
                finish_v2_frame(s, cb, ctx);
            } else {
                s->parse_state = PS_V2_PAYLOAD;
            }
            break;
        case PS_V2_PAYLOAD:
            s->rx_buf[s->rx_pos++] = c;
            if (s->rx_pos - 1 >= s->parse_expect) {
                s->parse_state = PS_TEXT;
                finish_v2_frame(s, cb, ctx);
            }
            break;
        }
    }
    return (int)len;
}

static void parser_reset(proto_state_t* s) {
    s->rx_pos = 0;
    s->parse_state = PS_TEXT;
    s->parse_expect = 0;
    s->reply_err = false;
    s->last_was_cb = false;
}

// ============================================================================
// Protocol API
// ============================================================================

static const proto_ops_t ops_ascii = {
    .fmt_move       = ascii_fmt_move,
    .fmt_button     = ascii_fmt_button,
    .fmt_scroll     = ascii_fmt_scroll,
    .fmt_transform  = ascii_fmt_transform,
    .parse_response = parse_stream,
    .reset_parser   = parser_reset,
};

// MAKCU text: same commands, no km.transform (MAKCU has no such command).
static const proto_ops_t ops_makcu_text = {
    .fmt_move       = ascii_fmt_move,
    .fmt_button     = ascii_fmt_button,
    .fmt_scroll     = ascii_fmt_scroll,
    .fmt_transform  = NULL,
    .parse_response = parse_stream,
    .reset_parser   = parser_reset,
};

// Ferrum: KMBox text commands without km.transform, which Ferrum does not list.
static const proto_ops_t ops_ferrum = {
    .fmt_move       = ascii_fmt_move,
    .fmt_button     = ascii_fmt_button,
    .fmt_scroll     = ascii_fmt_scroll,
    .fmt_transform  = NULL,
    .parse_response = parse_stream,
    .reset_parser   = parser_reset,
};

static const proto_ops_t ops_makcu_v4 = {
    .fmt_move       = makapi_fmt_move,
    .fmt_button     = makapi_fmt_button,
    .fmt_scroll     = makapi_fmt_scroll,
    .fmt_transform  = NULL,
    .parse_response = parse_stream,
    .reset_parser   = parser_reset,
};

static const proto_ops_t ops_makcu_v2 = {
    .fmt_move       = makcu_v2_fmt_move,
    .fmt_button     = makcu_v2_fmt_button,
    .fmt_scroll     = makcu_v2_fmt_scroll,
    .fmt_transform  = NULL,
    .parse_response = parse_stream,
    .reset_parser   = parser_reset,
};

// Every device defaults to text. For MAKCU that is the V4 text API
// ("km.move(x,y)\r\n"), which every MAKCU firmware accepts and which answers
// queries with "<result>\r\n>>> ". MAK_API binary and legacy V2 are opt-in.
void proto_init(proto_state_t* state, device_type_t device) {
    memset(state, 0, sizeof(*state));

    if (device >= DEV_COUNT) device = DEV_KMBOX;
    state->profile = &profiles[device];
    state->prompted = true;
    state->type = PROTO_ASCII;
    if (device == DEV_MAKCU) {
        state->ops = ops_makcu_text;
    } else if (device == DEV_FERRUM) {
        // Direct serial to the Ferrum board is the Legacy API: no echo, so a
        // result line is the whole reply and setters reply with nothing.
        // Callbacks still end with ">>> ". proto_apply_identity() switches
        // to prompted mode for the Software API.
        state->ops = ops_ferrum;
        state->prompted = false;
        state->cb_prompted = true;
    } else {
        state->ops = ops_ascii;
    }
}

bool proto_init_mode(proto_state_t* state, device_type_t device, proto_type_t type) {
    proto_init(state, device);
    if (type == PROTO_ASCII) return true;
    if (state->profile->device != DEV_MAKCU) return false;
    if (type == PROTO_MAKCU_V4) {
        state->type = PROTO_MAKCU_V4;
        state->ops = ops_makcu_v4;
        return true;
    }
    if (type == PROTO_MAKCU_V2) {
        state->type = PROTO_MAKCU_V2;
        state->ops = ops_makcu_v2;
        return true;
    }
    return false;
}

proto_type_t proto_type_from_name(const char* name) {
    if (!name) return PROTO_COUNT;
    if (!strcasecmp(name, "text") || !strcasecmp(name, "ascii"))
        return PROTO_ASCII;
    if (!strcasecmp(name, "mak-api") || !strcasecmp(name, "makapi") ||
        !strcasecmp(name, "v4") || !strcasecmp(name, "binary"))
        return PROTO_MAKCU_V4;
    if (!strcasecmp(name, "v2") || !strcasecmp(name, "legacy") ||
        !strcasecmp(name, "legacy-v2"))
        return PROTO_MAKCU_V2;
    return PROTO_COUNT;
}

const char* proto_type_name(proto_type_t type) {
    switch (type) {
    case PROTO_ASCII:    return "text";
    case PROTO_MAKCU_V4: return "mak-api";
    case PROTO_MAKCU_V2: return "v2";
    default:             return "?";
    }
}

void proto_set_prompted(proto_state_t* state, bool prompted) {
    state->prompted = prompted;
    state->reply_err = false;
}

const device_profile_t* proto_get_profile(device_type_t device) {
    if (device >= DEV_COUNT) return NULL;
    return &profiles[device];
}

device_type_t device_from_name(const char* name) {
    if (!name) return DEV_KMBOX;
    for (int i = 0; i < DEV_COUNT; i++) {
        if (strcasecmp(name, profiles[i].short_name) == 0) return (device_type_t)i;
        if (strcasecmp(name, profiles[i].name) == 0)       return (device_type_t)i;
    }
    return DEV_KMBOX;
}
