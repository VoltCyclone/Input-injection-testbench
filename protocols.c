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
        .default_baud   = 2000000,
        .max_delta      = 127,
        .has_transform  = true,      // Assumed KMBox-compatible
        .has_bezier     = false,
        .has_moveto     = false,
        .has_binary_v2  = false,
        .has_streaming  = false,
        .has_lock       = false,
        .has_turbo      = false,
        .has_raw_frame  = false,
        .min_interval_us = 1000,   // ~1 kHz at 2M baud
    },
    [DEV_MAKCU] = {
        .name           = "MAKCU",
        .short_name     = "makcu",
        .device         = DEV_MAKCU,
        .default_baud   = 921600,    // CP2102 max
        .max_delta      = 127,
        .has_transform  = false,     // Uses km.bypass() instead
        .has_bezier     = true,      // km.move(dx,dy,segs,cx1,cy1,cx2,cy2)
        .has_moveto     = true,      // km.moveto(x,y)
        .has_binary_v2  = true,      // [0x50] framed binary protocol
        .has_streaming  = true,      // km.mouse(mode,period), km.buttons()...
        .has_lock       = true,      // km.lock_<target>(), km.catch_<target>()
        .has_turbo      = true,      // km.turbo(btn,delay_ms)
        .has_raw_frame  = true,      // km.mo(btns,x,y,whl,pan,tilt)
        .min_interval_us = 200,      // ~5 kHz at 921600 baud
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

// ── Reply Parser (shared by every protocol) ──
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

#define MAKCU_FRAME_START_V2 0x50

enum {
    PS_TEXT = 0,      // accumulating a text line
    PS_CB_EOL,        // got "km." + mask byte, waiting for the line end
    PS_V2_CMD,        // 0x50 frame: CMD
    PS_V2_LEN_LO,
    PS_V2_LEN_HI,
    PS_V2_PAYLOAD,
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

static int parse_stream(proto_state_t* s, const uint8_t* data, size_t len,
                        proto_event_cb_t cb, void* ctx) {
    for (size_t i = 0; i < len; i++) {
        uint8_t c = data[i];
        switch (s->parse_state) {
        case PS_TEXT:
            if (s->rx_pos == 0 && s->type == PROTO_MAKCU_BIN && c == MAKCU_FRAME_START_V2) {
                s->parse_state = PS_V2_CMD;
                break;
            }
            text_byte(s, c, cb, ctx);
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
// MAKCU V2 Binary Protocol
// ============================================================================
//
// Frame format (from MAKCU API v3.9 docs):
//   TX: [0x50] [CMD] [LEN_LO] [LEN_HI] [PAYLOAD...]
//   RX setter: [0x50] [CMD] [LEN_LO] [LEN_HI] [0x00=OK | 0x01=ERR]
//   RX getter: [0x50] [CMD] [LEN_LO] [LEN_HI] [data...]
//
// All multi-byte values are little-endian.
//
// Also supports legacy baud rate frame:
//   [0xDE] [0xAD] [LEN_LO] [LEN_HI] [0xA5] [baud_LE32]
//
// Known command bytes (documented in MAKCU API):
//   0x08 = left(state)
//   0x0A = middle(state)
//   0x11 = right(state)
//   0x12 = side1(state)
//   0x13 = side2(state)
//   0xB1 = baud(rate)
//
// Note: Binary mouse move command byte is not documented in the public
// MAKCU API as of v3.9. For mouse movement, the ASCII km.move() command
// works on MAKCU and is what this protocol falls back to. The binary
// framing is used here for button commands and future expansion as
// more command bytes are documented.

#define MAKCU_FRAME_START    0x50
#define MAKCU_CMD_LEFT       0x08
#define MAKCU_CMD_MIDDLE     0x0A
#define MAKCU_CMD_RIGHT      0x11
#define MAKCU_CMD_SIDE1      0x12
#define MAKCU_CMD_SIDE2      0x13
#define MAKCU_CMD_BAUD       0xB1

// Build a V2 binary frame: [0x50] [cmd] [len_lo] [len_hi] [payload...]
static int makcu_bin_frame(uint8_t* buf, size_t buflen,
                           uint8_t cmd, const uint8_t* payload, uint16_t plen) {
    size_t total = 4 + plen;  // start + cmd + len(2) + payload
    if (total > buflen) return -1;

    buf[0] = MAKCU_FRAME_START;
    buf[1] = cmd;
    buf[2] = (uint8_t)(plen & 0xFF);         // LEN_LO
    buf[3] = (uint8_t)((plen >> 8) & 0xFF);  // LEN_HI
    if (plen > 0 && payload)
        memcpy(&buf[4], payload, plen);
    return (int)total;
}

// Binary move: not yet documented, use short ASCII (MAKCU accepts without km prefix)
static int makcu_bin_fmt_move(uint8_t* buf, size_t buflen,
                              int16_t dx, int16_t dy) {
    return snprintf((char*)buf, buflen, ".move(%d,%d)\r\n", dx, dy);
}

// Binary button: uses documented command bytes
static int makcu_bin_fmt_button(uint8_t* buf, size_t buflen,
                                const char* button, uint8_t state) {
    uint8_t cmd;
    if      (strcasecmp(button, "left")   == 0) cmd = MAKCU_CMD_LEFT;
    else if (strcasecmp(button, "right")  == 0) cmd = MAKCU_CMD_RIGHT;
    else if (strcasecmp(button, "middle") == 0) cmd = MAKCU_CMD_MIDDLE;
    else if (strcasecmp(button, "side1")  == 0) cmd = MAKCU_CMD_SIDE1;
    else if (strcasecmp(button, "side2")  == 0) cmd = MAKCU_CMD_SIDE2;
    else return ascii_fmt_button(buf, buflen, button, state); // Unknown, use ASCII

    return makcu_bin_frame(buf, buflen, cmd, &state, 1);
}

// Binary scroll: not yet documented, fall back to ASCII
static int makcu_bin_fmt_scroll(uint8_t* buf, size_t buflen, int8_t delta) {
    return ascii_fmt_scroll(buf, buflen, delta);
}

// ============================================================================
// Protocol API
// ============================================================================

void proto_init(proto_state_t* state, device_type_t device) {
    memset(state, 0, sizeof(*state));

    if (device >= DEV_COUNT) device = DEV_KMBOX;
    state->profile = &profiles[device];
    state->prompted = true;

    // All three devices support ASCII. MAKCU can also use binary V2.
    // Default to ASCII for KMBox and Ferrum, binary V2 for MAKCU.
    if (device == DEV_MAKCU) {
        state->type = PROTO_MAKCU_BIN;
        state->ops = (proto_ops_t){
            .fmt_move       = makcu_bin_fmt_move,
            .fmt_button     = makcu_bin_fmt_button,
            .fmt_scroll     = makcu_bin_fmt_scroll,
            .fmt_transform  = NULL,  // MAKCU uses km.bypass() instead
            .parse_response = parse_stream,
            .reset_parser   = parser_reset,
        };
    } else {
        state->type = PROTO_ASCII;
        state->ops = (proto_ops_t){
            .fmt_move       = ascii_fmt_move,
            .fmt_button     = ascii_fmt_button,
            .fmt_scroll     = ascii_fmt_scroll,
            .fmt_transform  = ascii_fmt_transform,
            .parse_response = parse_stream,
            .reset_parser   = parser_reset,
        };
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
