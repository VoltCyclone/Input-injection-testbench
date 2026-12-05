/**
 * test_protocols.c - Unit tests for protocol formatting and parsing
 *
 * Lightweight assert-based test harness. No external dependencies.
 * Tests the pure-C protocol layer (protocols.c) without hardware or
 * macOS frameworks.
 *
 * Build:  make test
 * Run:    ./test_protocols
 */

#include "protocols.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

// ============================================================================
// Minimal test framework
// ============================================================================

static int g_tests_run = 0;
static int g_tests_passed = 0;
static int g_tests_failed = 0;
static const char* g_current_test = NULL;

static int g_current_failed = 0;

#define TEST(name) \
    static void test_##name(void); \
    static void run_test_##name(void) { \
        g_current_test = #name; \
        g_current_failed = 0; \
        g_tests_run++; \
        test_##name(); \
        if (!g_current_failed) { g_tests_passed++; printf("  ✓ %s\n", #name); } \
    } \
    static void test_##name(void)

#define FAIL_HERE() do { g_current_failed = 1; g_tests_failed++; } while (0)

#define ASSERT(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "  ✗ %s — ASSERT FAILED: %s (line %d)\n", \
                g_current_test, #cond, __LINE__); \
        FAIL_HERE(); return; \
    } \
} while(0)

#define ASSERT_EQ_INT(a, b) do { \
    long _a = (long)(a), _b = (long)(b); \
    if (_a != _b) { \
        fprintf(stderr, "  ✗ %s — ASSERT_EQ_INT: %ld != %ld (line %d)\n", \
                g_current_test, _a, _b, __LINE__); \
        FAIL_HERE(); return; \
    } \
} while(0)

#define ASSERT_STR_EQ(a, b) do { \
    if (strcmp((a), (b)) != 0) { \
        fprintf(stderr, "  ✗ %s — ASSERT_STR_EQ: \"%s\" != \"%s\" (line %d)\n", \
                g_current_test, (a), (b), __LINE__); \
        FAIL_HERE(); return; \
    } \
} while(0)

// Compare a formatted buffer with an exact byte sequence.
#define ASSERT_BYTES(buf, n, ...) do { \
    static const uint8_t _exp[] = { __VA_ARGS__ }; \
    if ((n) != (int)sizeof(_exp) || memcmp((buf), _exp, sizeof(_exp)) != 0) { \
        fprintf(stderr, "  ✗ %s — ASSERT_BYTES: got %d bytes:", g_current_test, (int)(n)); \
        for (int _i = 0; _i < (int)(n) && _i < 64; _i++) \
            fprintf(stderr, " %02X", (buf)[_i]); \
        fprintf(stderr, " (line %d)\n", __LINE__); \
        FAIL_HERE(); return; \
    } \
} while(0)

// ============================================================================
// Event log for parse tests
// ============================================================================

#define LOG_MAX 64

typedef struct {
    proto_event_kind_t kind[LOG_MAX];
    proto_result_t     result[LOG_MAX];
    uint16_t           len[LOG_MAX];
    uint8_t            cmd[LOG_MAX];
    char               data[LOG_MAX][256];
    int                count;
} parse_log_t;

static void log_cb(const proto_event_t* ev, void* ctx) {
    parse_log_t* log = (parse_log_t*)ctx;
    if (log->count >= LOG_MAX) return;
    int i = log->count++;
    log->kind[i]   = ev->kind;
    log->result[i] = ev->result;
    log->len[i]    = ev->len;
    log->cmd[i]    = ev->cmd;
    size_t copy = (ev->len < 255) ? ev->len : 255;
    memcpy(log->data[i], ev->data, copy);
    log->data[i][copy] = '\0';
}

static void feed(proto_state_t* s, parse_log_t* log, const void* bytes, size_t n) {
    proto_parse(s, (const uint8_t*)bytes, n, log_cb, log);
}

// Feed a string one byte at a time.
static void feed_bytewise(proto_state_t* s, parse_log_t* log, const char* str, size_t n) {
    for (size_t i = 0; i < n; i++) proto_parse(s, (const uint8_t*)str + i, 1, log_cb, log);
}

static int count_kind(const parse_log_t* log, proto_event_kind_t k, proto_result_t r) {
    int n = 0;
    for (int i = 0; i < log->count; i++)
        if (log->kind[i] == k && log->result[i] == r) n++;
    return n;
}

#define FEED_STR(s, log, str) feed((s), (log), (str), sizeof(str) - 1)

// ============================================================================
// Device profile tests
// ============================================================================

TEST(profile_count) {
    // All three devices should be retrievable
    ASSERT(proto_get_profile(DEV_KMBOX)  != NULL);
    ASSERT(proto_get_profile(DEV_FERRUM) != NULL);
    ASSERT(proto_get_profile(DEV_MAKCU)  != NULL);
    ASSERT(proto_get_profile(DEV_COUNT)  == NULL);
}

TEST(profile_kmbox) {
    const device_profile_t* p = proto_get_profile(DEV_KMBOX);
    ASSERT_STR_EQ(p->short_name, "kmbox");
    ASSERT_EQ_INT(p->default_baud, 2000000);
    ASSERT_EQ_INT(p->max_delta, 127);
    ASSERT(p->has_transform == true);
    ASSERT(p->has_bezier == false);
    ASSERT(p->has_binary_v2 == false);
}

TEST(profile_ferrum) {
    const device_profile_t* p = proto_get_profile(DEV_FERRUM);
    ASSERT_STR_EQ(p->short_name, "ferrum");
    ASSERT_EQ_INT(p->default_baud, 115200);   // Legacy API starting rate
    ASSERT(p->has_transform == false);        // not in the Ferrum command list
    ASSERT(p->has_binary_v2 == false);
    ASSERT(p->has_mak_api == false);
}

TEST(profile_makcu) {
    const device_profile_t* p = proto_get_profile(DEV_MAKCU);
    ASSERT_STR_EQ(p->short_name, "makcu");
    ASSERT_EQ_INT(p->default_baud, 115200);   // V4 spec: 115200 or 4000000
    ASSERT_EQ_INT(p->max_delta, 32767);
    ASSERT(p->has_mak_api == true);
    ASSERT(p->has_transform == false);
    ASSERT(p->has_bezier == true);
    ASSERT(p->has_moveto == true);
    ASSERT(p->has_binary_v2 == true);
    ASSERT(p->has_streaming == true);
    ASSERT(p->has_lock == true);
    ASSERT(p->has_turbo == true);
    ASSERT(p->has_raw_frame == true);
}

TEST(device_from_name_short) {
    ASSERT_EQ_INT(device_from_name("kmbox"),  DEV_KMBOX);
    ASSERT_EQ_INT(device_from_name("ferrum"), DEV_FERRUM);
    ASSERT_EQ_INT(device_from_name("makcu"),  DEV_MAKCU);
}

TEST(device_from_name_full) {
    ASSERT_EQ_INT(device_from_name("KMBox B+"),   DEV_KMBOX);
    ASSERT_EQ_INT(device_from_name("Ferrum One"),  DEV_FERRUM);
    ASSERT_EQ_INT(device_from_name("MAKCU"),       DEV_MAKCU);
}

TEST(device_from_name_case_insensitive) {
    ASSERT_EQ_INT(device_from_name("KMBOX"),  DEV_KMBOX);
    ASSERT_EQ_INT(device_from_name("Ferrum"), DEV_FERRUM);
    ASSERT_EQ_INT(device_from_name("MAKCU"),  DEV_MAKCU);
}

TEST(device_from_name_null_and_unknown) {
    // NULL and unknown strings default to DEV_KMBOX
    ASSERT_EQ_INT(device_from_name(NULL),      DEV_KMBOX);
    ASSERT_EQ_INT(device_from_name("unknown"), DEV_KMBOX);
    ASSERT_EQ_INT(device_from_name(""),        DEV_KMBOX);
}

// ============================================================================
// ASCII format tests
// ============================================================================

TEST(ascii_fmt_move_basic) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    uint8_t buf[64];
    int len = proto_fmt_move(&s, buf, sizeof(buf), 10, -5);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.move(10,-5)\r\n");
}

TEST(ascii_fmt_move_zero) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    uint8_t buf[64];
    int len = proto_fmt_move(&s, buf, sizeof(buf), 0, 0);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.move(0,0)\r\n");
}

TEST(ascii_fmt_move_extremes) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    uint8_t buf[64];

    int len = proto_fmt_move(&s, buf, sizeof(buf), 127, 127);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.move(127,127)\r\n");

    len = proto_fmt_move(&s, buf, sizeof(buf), -127, -127);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.move(-127,-127)\r\n");
}

TEST(ascii_fmt_move_buffer_too_small) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    uint8_t buf[5];  // Way too small
    // snprintf returns what would have been written, but truncates
    int len = proto_fmt_move(&s, buf, sizeof(buf), 10, 20);
    ASSERT(len > (int)sizeof(buf) - 1);  // Would have needed more space
}

TEST(ascii_fmt_button) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    uint8_t buf[64];

    int len = proto_fmt_button(&s, buf, sizeof(buf), "left", 1);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.left(1)\r\n");

    len = proto_fmt_button(&s, buf, sizeof(buf), "right", 0);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.right(0)\r\n");

    len = proto_fmt_button(&s, buf, sizeof(buf), "middle", 2);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.middle(2)\r\n");
}

TEST(ascii_fmt_scroll) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    uint8_t buf[64];

    int len = proto_fmt_scroll(&s, buf, sizeof(buf), 1);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.wheel(1)\r\n");

    len = proto_fmt_scroll(&s, buf, sizeof(buf), -1);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.wheel(-1)\r\n");
}

TEST(ascii_fmt_transform) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    uint8_t buf[64];

    // Block physical mouse
    int len = proto_fmt_transform(&s, buf, sizeof(buf), 0, 0, true);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.transform(0,0,1)\r\n");

    // Restore passthrough
    len = proto_fmt_transform(&s, buf, sizeof(buf), 256, 256, false);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.transform(256,256,0)\r\n");
}

TEST(makcu_no_transform) {
    // MAKCU should not have fmt_transform — should return -1
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];
    int len = proto_fmt_transform(&s, buf, sizeof(buf), 0, 0, true);
    ASSERT_EQ_INT(len, -1);
}

// ============================================================================
// Reply parser tests (text)
// ============================================================================

TEST(parse_query_reply_prompt_without_newline) {
    // MAKCU V4 query reply with echo off: "<result>\r\n>>> " (no newline after the prompt)
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "km.MAKCU\r\n>>> ");
    ASSERT_EQ_INT(log.count, 3);
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_LINE);
    ASSERT_STR_EQ(log.data[0], "km.MAKCU");
    ASSERT_EQ_INT(log.len[0], 8);
    ASSERT_EQ_INT(log.kind[1], PROTO_EV_PROMPT);
    ASSERT_STR_EQ(log.data[1], ">>> ");
    ASSERT_EQ_INT(log.kind[2], PROTO_EV_REPLY);
    ASSERT_EQ_INT(log.result[2], PROTO_OK);
}

TEST(parse_err_after_prompt_is_error) {
    // Two errors in a row: the second "ERR" arrives right after "> " and
    // used to be read as the line ">>> ERR" and counted as OK.
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "ERR\r\n>>> ERR\r\n>>> ");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_ERR_NACK), 2);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 0);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_LINE, PROTO_ERR_NACK), 2);
    for (int i = 0; i < log.count; i++)
        if (log.kind[i] == PROTO_EV_LINE) ASSERT_STR_EQ(log.data[i], "ERR");
}

TEST(parse_ok_then_err_then_ok) {
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "1\r\n>>> ERR\r\n>>> 0\r\n>>> ");
    int replies = 0;
    proto_result_t r[3] = {0};
    for (int i = 0; i < log.count; i++)
        if (log.kind[i] == PROTO_EV_REPLY && replies < 3) r[replies++] = log.result[i];
    ASSERT_EQ_INT(replies, 3);
    ASSERT_EQ_INT(r[0], PROTO_OK);
    ASSERT_EQ_INT(r[1], PROTO_ERR_NACK);
    ASSERT_EQ_INT(r[2], PROTO_OK);
}

TEST(parse_echo_on_reply_is_one_reply) {
    // Echo on: "km.move(10,-5)\r\n>>> " is one reply, not two
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "km.move(10,-5)\r\n>>> km.left(1)\r\n>>> ");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 2);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_LINE, PROTO_OK), 2);
    ASSERT_STR_EQ(log.data[0], "km.move(10,-5)");
    ASSERT_STR_EQ(log.data[3], "km.left(1)");
}

TEST(parse_echo_result_prompt) {
    // Echo + result + prompt (Ferrum Software API / MAKCU echo on)
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "km.left()\r\n1\r\n>>> ");
    ASSERT_EQ_INT(log.count, 4);
    ASSERT_STR_EQ(log.data[0], "km.left()");
    ASSERT_STR_EQ(log.data[1], "1");
    ASSERT_EQ_INT(log.kind[2], PROTO_EV_PROMPT);
    ASSERT_EQ_INT(log.kind[3], PROTO_EV_REPLY);
}

TEST(parse_echo_then_err_is_error_reply) {
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "km.foo()\r\nERR\r\n>>> ");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_ERR_NACK), 1);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 0);
}

TEST(parse_bytewise_same_as_bulk) {
    const char in[] = "km.move(1,2)\r\n>>> ERR\r\n>>> 1\r\n>>> ";
    proto_state_t a, b; proto_init(&a, DEV_MAKCU); proto_init(&b, DEV_MAKCU);
    parse_log_t la = {0}, lb = {0};
    feed(&a, &la, in, sizeof(in) - 1);
    feed_bytewise(&b, &lb, in, sizeof(in) - 1);
    ASSERT_EQ_INT(la.count, lb.count);
    for (int i = 0; i < la.count; i++) {
        ASSERT_EQ_INT(la.kind[i], lb.kind[i]);
        ASSERT_EQ_INT(la.result[i], lb.result[i]);
        ASSERT_STR_EQ(la.data[i], lb.data[i]);
    }
}

TEST(parse_prompt_split_across_reads) {
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "1\r\n>>");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 0);
    FEED_STR(&s, &log, "> ");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
}

TEST(parse_legacy_prompt_with_crlf) {
    // Older firmware that ends the prompt with a line terminator
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "km.move(1,1)\r\n>>>\r\n");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_PROMPT, PROTO_OK), 1);
    ASSERT_EQ_INT(log.count, 3);   // line, prompt, reply: no empty line events
}

TEST(parse_lf_only_and_cr_only) {
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "a\nb\rc\r\n\r\n");
    ASSERT_EQ_INT(log.count, 3);
    ASSERT_STR_EQ(log.data[0], "a");
    ASSERT_STR_EQ(log.data[1], "b");
    ASSERT_STR_EQ(log.data[2], "c");
}

TEST(parse_empty_lines_ignored) {
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "\r\n\n\r\r\n");
    ASSERT_EQ_INT(log.count, 0);
}

TEST(parse_null_callback) {
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    const char in[] = "km.move(1,1)\r\n>>> ";
    int n = proto_parse(&s, (const uint8_t*)in, sizeof(in) - 1, NULL, NULL);
    ASSERT_EQ_INT(n, (int)(sizeof(in) - 1));
}

TEST(parse_reset_drops_partial_line) {
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "partial");
    proto_reset(&s);
    FEED_STR(&s, &log, "ok\r\n");
    ASSERT_EQ_INT(log.count, 1);
    ASSERT_STR_EQ(log.data[0], "ok");
}

TEST(parse_long_line_truncated) {
    proto_state_t s; proto_init(&s, DEV_KMBOX);
    parse_log_t log = {0};
    char big[700]; memset(big, 'x', sizeof(big));
    feed(&s, &log, big, sizeof(big));
    FEED_STR(&s, &log, "\r\n>>> ");
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_LINE);
    ASSERT_EQ_INT(log.len[0], (int)sizeof(s.rx_buf) - 1);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
}

TEST(parse_button_callback_mask_bytes) {
    // "km." + raw mask byte + "\r\n". Masks 0x0A and 0x0D look like line ends.
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    parse_log_t log = {0};
    const uint8_t in[] = { 'k','m','.',0x0A,'\r','\n', 'k','m','.',0x0D,'\r','\n',
                           'k','m','.',0x00,'\r','\n' };
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(log.count, 3);
    for (int i = 0; i < 3; i++) {
        ASSERT_EQ_INT(log.kind[i], PROTO_EV_CALLBACK);
        ASSERT_EQ_INT(log.len[i], 4);
    }
    ASSERT_EQ_INT((uint8_t)log.data[0][3], 0x0A);
    ASSERT_EQ_INT((uint8_t)log.data[1][3], 0x0D);
    ASSERT_EQ_INT((uint8_t)log.data[2][3], 0x00);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 0);
}

TEST(parse_v2_frames_and_text) {
    // Legacy V2: setter status frames [50 CMD 01 00 status], text in between
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V2));
    parse_log_t log = {0};
    const uint8_t in[] = { 0x50,0x08,0x01,0x00,0x00,  'E','R','R','\r','\n','>','>','>',' ',
                           0x50,0x11,0x01,0x00,0x01,  0x50,0xB1,0x04,0x00,0x00,0xC2,0x01,0x00 };
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_FRAME);
    ASSERT_EQ_INT(log.cmd[0], 0x08);
    ASSERT_EQ_INT(log.len[0], 2);
    ASSERT_EQ_INT(log.kind[1], PROTO_EV_REPLY);
    ASSERT_EQ_INT(log.result[1], PROTO_OK);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_ERR_NACK), 2);  // text ERR + 0x11 status 1
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 2);        // 0x08 ok + 0xB1 getter
    ASSERT_EQ_INT(log.kind[log.count - 2], PROTO_EV_FRAME);
    ASSERT_EQ_INT(log.len[log.count - 2], 5);
}

TEST(parse_v2_oversized_length_resyncs) {
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V2));
    parse_log_t log = {0};
    const uint8_t in[] = { 0x50,0x08,0xFF,0xFF, '1','\r','\n','>','>','>',' ' };
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
    ASSERT_STR_EQ(log.data[0], "1");
}

// ============================================================================
// MAKCU format tests
// ============================================================================

TEST(makcu_default_is_v4_text) {
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    ASSERT_EQ_INT(s.type, PROTO_ASCII);
    uint8_t buf[64];
    int n = proto_fmt_move(&s, buf, sizeof(buf), 10, -5);
    ASSERT_BYTES(buf, n, 'k','m','.','m','o','v','e','(','1','0',',','-','5',')','\r','\n');
    n = proto_fmt_button(&s, buf, sizeof(buf), "left", 1);
    ASSERT_STR_EQ((char*)buf, "km.left(1)\r\n");
    n = proto_fmt_scroll(&s, buf, sizeof(buf), -1);
    ASSERT_STR_EQ((char*)buf, "km.wheel(-1)\r\n");
}

TEST(makapi_fmt_move) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    uint8_t buf[16];
    int n = proto_fmt_move(&s, buf, sizeof(buf), 10, -5);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x04,0x00, 0x18, 0x0A,0x00, 0xFB,0xFF);
    n = proto_fmt_move(&s, buf, sizeof(buf), -32768, 32767);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x04,0x00, 0x18, 0x00,0x80, 0xFF,0x7F);
    n = proto_fmt_move(&s, buf, 8, 1, 1);           // needs 9 bytes
    ASSERT_EQ_INT(n, -1);
}

TEST(makapi_fmt_buttons) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    uint8_t buf[16];
    int n = proto_fmt_button(&s, buf, sizeof(buf), "left", 1);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x01,0x00, 0x11, 0x01);
    n = proto_fmt_button(&s, buf, sizeof(buf), "right", 0);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x01,0x00, 0x12, 0x00);
    n = proto_fmt_button(&s, buf, sizeof(buf), "middle", 1);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x01,0x00, 0x13, 0x01);
    n = proto_fmt_button(&s, buf, sizeof(buf), "side1", 1);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x01,0x00, 0x14, 0x01);
    n = proto_fmt_button(&s, buf, sizeof(buf), "SIDE2", 0);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x01,0x00, 0x15, 0x00);
    // binary button state is 0 or 1; unknown names are refused
    ASSERT_EQ_INT(proto_fmt_button(&s, buf, sizeof(buf), "left", 2), -1);
    ASSERT_EQ_INT(proto_fmt_button(&s, buf, sizeof(buf), "unknown_btn", 1), -1);
}

TEST(makapi_fmt_wheel) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    uint8_t buf[16];
    int n = proto_fmt_scroll(&s, buf, sizeof(buf), 1);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x02,0x00, 0x19, 0x01,0x00);
    n = proto_fmt_scroll(&s, buf, sizeof(buf), -1);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x02,0x00, 0x19, 0xFF,0xFF);
    ASSERT_EQ_INT(proto_fmt_transform(&s, buf, sizeof(buf), 0, 0, true), -1);
}

TEST(makcu_v2_fmt_move) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V2));
    uint8_t buf[16];
    int n = proto_fmt_move(&s, buf, sizeof(buf), 10, -5);
    ASSERT_BYTES(buf, n, 0x50, 0x0D, 0x07,0x00, 0x0A,0x00, 0xFB,0xFF, 0x01, 0x00, 0x00);
}

TEST(makcu_v2_fmt_buttons) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V2));
    uint8_t buf[16];
    int n = proto_fmt_button(&s, buf, sizeof(buf), "left", 1);
    ASSERT_BYTES(buf, n, 0x50, 0x08, 0x01,0x00, 0x01);
    n = proto_fmt_button(&s, buf, sizeof(buf), "right", 0);
    ASSERT_BYTES(buf, n, 0x50, 0x11, 0x01,0x00, 0x00);
    n = proto_fmt_button(&s, buf, sizeof(buf), "middle", 2);
    ASSERT_BYTES(buf, n, 0x50, 0x0A, 0x01,0x00, 0x02);
    n = proto_fmt_button(&s, buf, sizeof(buf), "side1", 1);
    ASSERT_BYTES(buf, n, 0x50, 0x12, 0x01,0x00, 0x01);
    n = proto_fmt_button(&s, buf, sizeof(buf), "side2", 1);
    ASSERT_BYTES(buf, n, 0x50, 0x13, 0x01,0x00, 0x01);
    ASSERT_EQ_INT(proto_fmt_button(&s, buf, sizeof(buf), "unknown_btn", 1), -1);
}

TEST(makcu_v2_fmt_wheel) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V2));
    uint8_t buf[16];
    int n = proto_fmt_scroll(&s, buf, sizeof(buf), -1);
    ASSERT_BYTES(buf, n, 0x50, 0x18, 0x01,0x00, 0xFF);
}

TEST(makcu_set_baud_frame) {
    uint8_t buf[16];
    int n = proto_fmt_makcu_set_baud(buf, sizeof(buf), 115200);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x05,0x00, 0xA5, 0x00,0xC2,0x01,0x00);   // spec example
    n = proto_fmt_makcu_set_baud(buf, sizeof(buf), 4000000);
    ASSERT_BYTES(buf, n, 0xDE,0xAD, 0x05,0x00, 0xA5, 0x00,0x09,0x3D,0x00);
    ASSERT_EQ_INT(proto_fmt_makcu_set_baud(buf, sizeof(buf), 921600), -1);
    ASSERT_EQ_INT(proto_fmt_makcu_set_baud(buf, sizeof(buf), 2000000), -1);
    ASSERT_EQ_INT(proto_fmt_makcu_set_baud(buf, 8, 115200), -1);
}

TEST(makcu_modes_rejected_on_other_devices) {
    proto_state_t s;
    ASSERT(!proto_init_mode(&s, DEV_KMBOX, PROTO_MAKCU_V4));
    ASSERT_EQ_INT(s.type, PROTO_ASCII);
    ASSERT(!proto_init_mode(&s, DEV_FERRUM, PROTO_MAKCU_V2));
    ASSERT_EQ_INT(s.type, PROTO_ASCII);
    ASSERT(proto_init_mode(&s, DEV_FERRUM, PROTO_ASCII));
}

TEST(proto_type_names) {
    ASSERT_EQ_INT(proto_type_from_name("text"), PROTO_ASCII);
    ASSERT_EQ_INT(proto_type_from_name("mak-api"), PROTO_MAKCU_V4);
    ASSERT_EQ_INT(proto_type_from_name("V4"), PROTO_MAKCU_V4);
    ASSERT_EQ_INT(proto_type_from_name("v2"), PROTO_MAKCU_V2);
    ASSERT_EQ_INT(proto_type_from_name("legacy"), PROTO_MAKCU_V2);
    ASSERT_EQ_INT(proto_type_from_name("nope"), PROTO_COUNT);
    ASSERT_EQ_INT(proto_type_from_name(NULL), PROTO_COUNT);
    ASSERT_STR_EQ(proto_type_name(PROTO_MAKCU_V4), "mak-api");
}

// ============================================================================
// MAK_API reply parser tests
// ============================================================================

TEST(parse_makapi_get_reply) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    parse_log_t log = {0};
    const uint8_t in[] = { 0xDE,0xAD, 0x01,0x00, 0x11, 0x01 };   // GET LEFT -> 1
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(log.count, 2);
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_FRAME);
    ASSERT_EQ_INT(log.cmd[0], 0x11);
    ASSERT_EQ_INT(log.len[0], 2);
    ASSERT_EQ_INT((uint8_t)log.data[0][1], 0x01);
    ASSERT_EQ_INT(log.kind[1], PROTO_EV_REPLY);
    ASSERT_EQ_INT(log.result[1], PROTO_OK);
}

TEST(parse_makapi_reject) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    parse_log_t log = {0};
    const uint8_t in[] = { 0xDE,0xAD, 0x01,0x00, 0x18, 0xFF };   // MOVE rejected
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_ERR_NACK), 1);
    ASSERT_EQ_INT(log.cmd[1], 0x18);
}

TEST(parse_makapi_interpolate_auto_is_not_reject) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    parse_log_t log = {0};
    const uint8_t in[] = { 0xDE,0xAD, 0x01,0x00, 0x1F, 0xFF };
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
}

TEST(parse_makapi_stream_event_is_callback) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    parse_log_t log = {0};
    const uint8_t in[] = { 0xDE,0xAD, 0x03,0x00, 0x53, 0x01,0x02,0x03 };
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(log.count, 1);
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_CALLBACK);
    ASSERT_EQ_INT(log.cmd[0], 0x53);
}

TEST(parse_makapi_mixed_with_text_bytewise) {
    // Text reply, binary GET reply, text error, all in one stream
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    parse_log_t log = {0};
    const char in[] = "km.MAKCU\r\n>>> \xDE\xAD\x02\x00\x19\x00\x00" "ERR\r\n>>> ";
    feed_bytewise(&s, &log, in, sizeof(in) - 1);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 2);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_ERR_NACK), 1);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_FRAME, PROTO_OK), 1);
}

TEST(parse_makapi_zero_length_and_oversize) {
    proto_state_t s; ASSERT(proto_init_mode(&s, DEV_MAKCU, PROTO_MAKCU_V4));
    parse_log_t log = {0};
    const uint8_t in[] = { 0xDE,0xAD, 0x00,0x00, 0x09,          // empty payload
                           0xDE,0xAD, 0xFF,0xFF,                 // impossible length
                           '1','\r','\n','>','>','>',' ' };
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_FRAME);
    ASSERT_EQ_INT(log.cmd[0], 0x09);
    ASSERT_EQ_INT(log.len[0], 1);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 2);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_LINE, PROTO_OK), 1);
}

TEST(parse_text_mode_ignores_0x50) {
    // 0x50 is 'P': only a frame start in legacy V2 mode
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "PONG\r\n>>> ");
    ASSERT_STR_EQ(log.data[0], "PONG");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
}

// ============================================================================
// Ferrum tests
// ============================================================================

TEST(ferrum_no_transform) {
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    uint8_t buf[64];
    ASSERT_EQ_INT(proto_fmt_transform(&s, buf, sizeof(buf), 0, 0, true), -1);
}

TEST(ferrum_legacy_api_no_echo) {
    // Legacy API (direct serial): setters reply nothing, a query replies "<result>\r\n"
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    ASSERT(s.prompted == false);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "1\r\n");
    ASSERT_EQ_INT(log.count, 2);
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_LINE);
    ASSERT_STR_EQ(log.data[0], "1");
    ASSERT_EQ_INT(log.kind[1], PROTO_EV_REPLY);
    ASSERT_EQ_INT(log.result[1], PROTO_OK);
}

TEST(ferrum_software_api_echo_and_prompt) {
    // Software API: "<command>\r\n" [<result>\r\n] ">>> "
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    proto_apply_identity(&s, PROTO_ID_FERRUM);
    ASSERT(s.prompted == true);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "km.move(10, 10)\r\n>>> km.left()\r\n0\r\n>>> ");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 2);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_LINE, PROTO_OK), 3);
}

TEST(ferrum_legacy_switches_to_prompted_on_prompt) {
    // A device that does send prompts is not double counted
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "kmbox: 2.0.0 Aug 31 2020 21:49:51\r\n>>> 1\r\n>>> ");
    ASSERT(s.prompted == true);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 2);
}

TEST(ferrum_button_callback_prompt_is_not_a_reply) {
    // "km." + mask byte + "\r\n>>> ", with echo on or off
    for (int prompted = 0; prompted <= 1; prompted++) {
        proto_state_t s; proto_init(&s, DEV_FERRUM);
        proto_set_prompted(&s, prompted);
        parse_log_t log = {0};
        const uint8_t in[] = { 'k','m','.',0x09,'\r','\n','>','>','>',' ' };
        feed(&s, &log, in, sizeof(in));
        ASSERT_EQ_INT(log.count, 2);
        ASSERT_EQ_INT(log.kind[0], PROTO_EV_CALLBACK);
        ASSERT_EQ_INT((uint8_t)log.data[0][3], 0x09);
        ASSERT_EQ_INT(log.kind[1], PROTO_EV_PROMPT);
        ASSERT(s.prompted == (bool)prompted);   // callback prompt does not switch modes
    }
}

TEST(ferrum_axes_keys_callbacks) {
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    proto_apply_identity(&s, PROTO_ID_FERRUM);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "Axes(1, -2, 0)\r\n>>> Keys(4, 5)\r\n>>> km.move(1, 1)\r\n>>> ");
    ASSERT_EQ_INT(log.kind[0], PROTO_EV_CALLBACK);
    ASSERT_STR_EQ(log.data[0], "Axes(1, -2, 0)");
    ASSERT_EQ_INT(log.kind[2], PROTO_EV_CALLBACK);
    ASSERT_STR_EQ(log.data[2], "Keys(4, 5)");
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);   // only km.move
}

TEST(ferrum_catch_xy_format) {
    uint8_t buf[64];
    int n = proto_fmt_ferrum_catch_xy(buf, sizeof(buf), -1, -1);
    ASSERT_STR_EQ((char*)buf, "km.catch_xy()\r\n");
    ASSERT_EQ_INT(n, 15);
    proto_fmt_ferrum_catch_xy(buf, sizeof(buf), 10, -1);
    ASSERT_STR_EQ((char*)buf, "km.catch_xy(10)\r\n");
    n = proto_fmt_ferrum_catch_xy(buf, sizeof(buf), 10, 1);
    ASSERT_BYTES(buf, n, 'k','m','.','c','a','t','c','h','_','x','y','(','1','0',',',' ',
                         't','r','u','e',')','\r','\n');
    proto_fmt_ferrum_catch_xy(buf, sizeof(buf), 5000, 0);    // > 1000 behaves as 1000
    ASSERT_STR_EQ((char*)buf, "km.catch_xy(1000, false)\r\n");
    proto_fmt_ferrum_catch_xy(buf, sizeof(buf), -1, 1);      // include_sw needs a duration
    ASSERT_STR_EQ((char*)buf, "km.catch_xy(1000, true)\r\n");
    ASSERT_EQ_INT(proto_fmt_ferrum_catch_xy(buf, 10, 10, 1), -1);
}

TEST(ferrum_catch_xy_result) {
    int x = 0, y = 0;
    ASSERT(proto_parse_ferrum_xy("(500, -500)", &x, &y));
    ASSERT_EQ_INT(x, 500);
    ASSERT_EQ_INT(y, -500);
    ASSERT(proto_parse_ferrum_xy("(0,0)", &x, &y));
    ASSERT_EQ_INT(x, 0);
    ASSERT(!proto_parse_ferrum_xy("km.catch_xy(10)", &x, &y));
    ASSERT(!proto_parse_ferrum_xy("(1, 2) junk", &x, &y));
    ASSERT(!proto_parse_ferrum_xy("(1)", &x, &y));
    ASSERT(!proto_parse_ferrum_xy(NULL, &x, &y));
}

TEST(ferrum_catch_xy_reply_through_parser) {
    // Echo on: command echo, result, prompt. The result line is the "(x, y)" line.
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    proto_apply_identity(&s, PROTO_ID_FERRUM);
    parse_log_t log = {0};
    FEED_STR(&s, &log, "km.catch_xy(10, true)\r\n(500, -500)\r\n>>> ");
    int x = 0, y = 0;
    ASSERT(!proto_parse_ferrum_xy(log.data[0], &x, &y));
    ASSERT(proto_parse_ferrum_xy(log.data[1], &x, &y));
    ASSERT_EQ_INT(x, 500);
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
}

TEST(ferrum_baud_format) {
    uint8_t buf[32];
    int n = proto_fmt_ferrum_baud(buf, sizeof(buf), 2000000);
    ASSERT_BYTES(buf, n, 'k','m','.','b','a','u','d','(','2','0','0','0','0','0','0',')','\r','\n');
    ASSERT_EQ_INT(proto_fmt_ferrum_baud(buf, sizeof(buf), 4000000), -1);
    ASSERT_EQ_INT(proto_fmt_ferrum_baud(buf, sizeof(buf), 0), -1);
}

// ============================================================================
// Identification tests
// ============================================================================

TEST(version_probe_bytes) {
    uint8_t buf[32];
    int n = proto_fmt_version_probe(buf, sizeof(buf));
    ASSERT_BYTES(buf, n, 'k','m','.','v','e','r','s','i','o','n','(',')','\r','\n');
    ASSERT_EQ_INT(proto_fmt_version_probe(buf, 4), -1);
}

TEST(identify_lines) {
    ASSERT_EQ_INT(proto_identify_line("km.MAKCU"), PROTO_ID_MAKCU);
    ASSERT_EQ_INT(proto_identify_line("kmbox: Ferrum"), PROTO_ID_FERRUM);
    ASSERT_EQ_INT(proto_identify_line("kmbox: 2.0.0 Aug 31 2020 21:49:51"), PROTO_ID_KMBOX);
    ASSERT_EQ_INT(proto_identify_line("km.version()"), PROTO_ID_UNKNOWN);   // echo
    ASSERT_EQ_INT(proto_identify_line("km.MAKCU.extra"), PROTO_ID_UNKNOWN);
    ASSERT_EQ_INT(proto_identify_line(NULL), PROTO_ID_UNKNOWN);
    ASSERT(proto_identity_matches(DEV_MAKCU, PROTO_ID_MAKCU));
    ASSERT(!proto_identity_matches(DEV_MAKCU, PROTO_ID_KMBOX));
    ASSERT(proto_identity_matches(DEV_FERRUM, PROTO_ID_FERRUM));
    ASSERT(proto_identity_matches(DEV_FERRUM, PROTO_ID_KMBOX));
    ASSERT(!proto_identity_matches(DEV_KMBOX, PROTO_ID_MAKCU));
}

TEST(identify_makcu_reply_stream) {
    // V27/V29 echo the query; V4.039+ does not. Both identify as MAKCU.
    const char* replies[2] = { "km.MAKCU\r\n>>> ", "km.version()\r\nkm.MAKCU\r\n>>> " };
    for (int r = 0; r < 2; r++) {
        proto_state_t s; proto_init(&s, DEV_MAKCU);
        parse_log_t log = {0};
        feed(&s, &log, replies[r], strlen(replies[r]));
        proto_identity_t id = PROTO_ID_UNKNOWN;
        for (int i = 0; i < log.count; i++)
            if (log.kind[i] == PROTO_EV_LINE && proto_identify_line(log.data[i]) != PROTO_ID_UNKNOWN)
                id = proto_identify_line(log.data[i]);
        ASSERT_EQ_INT(id, PROTO_ID_MAKCU);
    }
}

// ============================================================================
// Connect sequence tests (simulated device)
// ============================================================================

typedef struct {
    int      dev_baud;          // rate the device listens at
    const char* reply;          // what it sends for km.version()
    bool     makcu_switch;      // honours DE AD 05 00 A5 <u32>
    bool     ferrum_switch;     // honours km.baud(N)
    int      open_baud;         // rate the host port is open at (0 = closed)
    int      opens[8];          // rates opened, in order
    int      nopens;
    uint8_t  tx[512];           // bytes written while open (all rates)
    int      ntx;
    uint8_t  rxq[256];
    int      nrx;
    uint64_t now;
} fake_dev_t;

static bool fake_open(void* c, int baud) {
    fake_dev_t* f = c;
    if (f->nopens < 8) f->opens[f->nopens++] = baud;
    f->open_baud = baud;
    f->nrx = 0;
    return true;
}
static void fake_close(void* c) { ((fake_dev_t*)c)->open_baud = 0; }
static int fake_write(void* c, const uint8_t* d, int n) {
    fake_dev_t* f = c;
    if (f->ntx + n <= (int)sizeof(f->tx)) { memcpy(f->tx + f->ntx, d, n); f->ntx += n; }
    if (f->open_baud != f->dev_baud) return n;        // garbage at the wrong rate
    if (n == 14 && memcmp(d, "km.version()\r\n", 14) == 0 && f->reply) {
        size_t r = strlen(f->reply);
        memcpy(f->rxq + f->nrx, f->reply, r); f->nrx += (int)r;
    } else if (f->makcu_switch && n == 9 && d[0] == 0xDE && d[1] == 0xAD && d[4] == 0xA5) {
        f->dev_baud = d[5] | (d[6] << 8) | (d[7] << 16) | (d[8] << 24);
    } else if (f->ferrum_switch && n > 8 && memcmp(d, "km.baud(", 8) == 0) {
        f->dev_baud = atoi((const char*)d + 8);
    }
    return n;
}
static int fake_read(void* c, uint8_t* b, int n) {
    fake_dev_t* f = c;
    if (f->open_baud != f->dev_baud || f->nrx == 0) return 0;
    int k = f->nrx < n ? f->nrx : n;
    memcpy(b, f->rxq, k);
    memmove(f->rxq, f->rxq + k, f->nrx - k);
    f->nrx -= k;
    return k;
}
static uint64_t fake_now(void* c) { return ((fake_dev_t*)c)->now; }
static void fake_sleep(void* c, uint32_t us) { ((fake_dev_t*)c)->now += us; }

static proto_link_t fake_link(fake_dev_t* f) {
    proto_link_t l = { f, fake_open, fake_close, fake_write, fake_read, fake_now, fake_sleep, NULL };
    return l;
}

static int tx_count(const fake_dev_t* f, const void* pat, int n) {
    int c = 0;
    for (int i = 0; i + n <= f->ntx; i++) if (memcmp(f->tx + i, pat, n) == 0) c++;
    return c;
}

TEST(connect_makcu_default_115200) {
    fake_dev_t f = { .dev_baud = 115200, .reply = "km.MAKCU\r\n>>> ", .makcu_switch = true };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    proto_connect_result_t r = proto_connect(&s, &l, 0);
    ASSERT(r.opened);
    ASSERT_EQ_INT(r.baud, 115200);
    ASSERT_EQ_INT(r.identity, PROTO_ID_MAKCU);
    ASSERT_EQ_INT(f.nopens, 1);
    ASSERT_BYTES(f.tx, f.ntx, 'k','m','.','v','e','r','s','i','o','n','(',')','\r','\n');
}

TEST(connect_makcu_switch_to_4m) {
    fake_dev_t f = { .dev_baud = 115200, .reply = "km.MAKCU\r\n>>> ", .makcu_switch = true };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    proto_connect_result_t r = proto_connect(&s, &l, 4000000);
    ASSERT_EQ_INT(r.baud, 4000000);
    ASSERT_EQ_INT(r.identity, PROTO_ID_MAKCU);
    ASSERT_EQ_INT(f.dev_baud, 4000000);
    ASSERT_EQ_INT(f.nopens, 2);
    ASSERT_EQ_INT(f.opens[0], 115200);
    ASSERT_EQ_INT(f.opens[1], 4000000);
    const uint8_t frame[] = { 0xDE,0xAD,0x05,0x00,0xA5,0x00,0x09,0x3D,0x00 };
    ASSERT_EQ_INT(tx_count(&f, frame, sizeof(frame)), 1);
    ASSERT(f.now >= PROTO_BAUD_SETTLE_US);
}

TEST(connect_makcu_already_at_4m) {
    // km.baud is volatile, but a device switched earlier this power cycle is at 4M
    fake_dev_t f = { .dev_baud = 4000000, .reply = "km.MAKCU\r\n>>> ", .makcu_switch = true };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    proto_connect_result_t r = proto_connect(&s, &l, 0);   // wants 115200
    ASSERT_EQ_INT(f.opens[0], 115200);
    ASSERT_EQ_INT(f.opens[1], 4000000);
    ASSERT_EQ_INT(r.baud, 115200);                           // switched back
    ASSERT_EQ_INT(f.dev_baud, 115200);
    ASSERT_EQ_INT(r.identity, PROTO_ID_MAKCU);
    const uint8_t frame[] = { 0xDE,0xAD,0x05,0x00,0xA5,0x00,0xC2,0x01,0x00 };
    ASSERT_EQ_INT(tx_count(&f, frame, sizeof(frame)), 1);
}

TEST(connect_makcu_switch_refused_falls_back) {
    // Firmware before V4.039 rejects the frame: stay at 115200
    fake_dev_t f = { .dev_baud = 115200, .reply = "km.MAKCU\r\n>>> ", .makcu_switch = false };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    proto_connect_result_t r = proto_connect(&s, &l, 4000000);
    ASSERT_EQ_INT(r.baud, 115200);
    ASSERT_EQ_INT(r.identity, PROTO_ID_MAKCU);
    ASSERT_EQ_INT(f.opens[f.nopens - 1], 115200);
}

TEST(connect_makcu_unsupported_rate_opened_as_asked) {
    fake_dev_t f = { .dev_baud = 115200, .reply = "km.MAKCU\r\n>>> ", .makcu_switch = true };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    proto_connect_result_t r = proto_connect(&s, &l, 921600);
    ASSERT_EQ_INT(f.nopens, 1);
    ASSERT_EQ_INT(r.baud, 921600);
    ASSERT_EQ_INT(r.identity, PROTO_ID_UNKNOWN);
    ASSERT_EQ_INT(f.dev_baud, 115200);
}

TEST(connect_no_reply_stays_at_target) {
    fake_dev_t f = { .dev_baud = 9600, .reply = NULL };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_MAKCU);
    proto_connect_result_t r = proto_connect(&s, &l, 0);
    ASSERT(r.opened);
    ASSERT_EQ_INT(r.baud, 115200);
    ASSERT_EQ_INT(r.identity, PROTO_ID_UNKNOWN);
    ASSERT_EQ_INT(f.open_baud, 115200);
}

TEST(connect_ferrum_legacy_switch) {
    // Legacy API: no echo, km.baud(N) with no reply
    fake_dev_t f = { .dev_baud = 115200, .reply = "kmbox: 2.0.0 Aug 31 2020 21:49:51\r\n",
                     .ferrum_switch = true };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    proto_connect_result_t r = proto_connect(&s, &l, 2000000);
    ASSERT_EQ_INT(r.baud, 2000000);
    ASSERT_EQ_INT(r.identity, PROTO_ID_KMBOX);
    ASSERT(s.prompted == false);
    const char cmd[] = "km.baud(2000000)\r\n";
    ASSERT_EQ_INT(tx_count(&f, cmd, sizeof(cmd) - 1), 1);
}

TEST(connect_ferrum_software_api_sets_prompted) {
    fake_dev_t f = { .dev_baud = 115200, .reply = "km.version()\r\nkmbox: Ferrum\r\n>>> " };
    proto_link_t l = fake_link(&f);
    proto_state_t s; proto_init(&s, DEV_FERRUM);
    proto_connect_result_t r = proto_connect(&s, &l, 0);
    ASSERT_EQ_INT(r.identity, PROTO_ID_FERRUM);
    ASSERT(s.prompted == true);
    // no km.baud on the Software API's virtual port
    proto_init(&s, DEV_FERRUM);
    fake_dev_t g = f; g.ntx = 0; g.nopens = 0; g.dev_baud = 115200;
    l = fake_link(&g);
    r = proto_connect(&s, &l, 2000000);
    ASSERT_EQ_INT(r.baud, 115200);
    ASSERT_EQ_INT(tx_count(&g, "km.baud(", 8), 0);
}

// ============================================================================
// Proto init tests
// ============================================================================

TEST(proto_init_kmbox_ascii) {
    proto_state_t s;
    proto_init(&s, DEV_KMBOX);
    ASSERT_EQ_INT(s.type, PROTO_ASCII);
    ASSERT(s.profile != NULL);
    ASSERT_STR_EQ(s.profile->short_name, "kmbox");
    ASSERT(s.ops.fmt_move != NULL);
    ASSERT(s.ops.fmt_button != NULL);
    ASSERT(s.ops.fmt_scroll != NULL);
    ASSERT(s.ops.fmt_transform != NULL);
    ASSERT(s.ops.parse_response != NULL);
    ASSERT(s.ops.reset_parser != NULL);
}

TEST(proto_init_ferrum_ascii) {
    proto_state_t s;
    proto_init(&s, DEV_FERRUM);
    ASSERT_EQ_INT(s.type, PROTO_ASCII);
    ASSERT_STR_EQ(s.profile->short_name, "ferrum");
}

TEST(proto_init_makcu_text) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    ASSERT_EQ_INT(s.type, PROTO_ASCII);
    ASSERT_STR_EQ(s.profile->short_name, "makcu");
    ASSERT(s.ops.fmt_transform == NULL);  // MAKCU uses bypass, not transform
}

TEST(proto_init_invalid_defaults_to_kmbox) {
    proto_state_t s;
    proto_init(&s, DEV_COUNT);  // Out of range
    ASSERT_EQ_INT(s.type, PROTO_ASCII);
    ASSERT_STR_EQ(s.profile->short_name, "kmbox");
}

TEST(proto_init_zeroes_state) {
    proto_state_t s;
    memset(&s, 0xFF, sizeof(s));  // Fill with garbage
    proto_init(&s, DEV_KMBOX);
    ASSERT_EQ_INT(s.rx_pos, 0);
    ASSERT_EQ_INT(s.parse_state, 0);
    ASSERT_EQ_INT(s.parse_expect, 0);
}

// ============================================================================
// Ferrum == KMBox format compatibility tests
// ============================================================================

TEST(ferrum_same_format_as_kmbox) {
    // Ferrum is a KMBox drop-in; both should produce identical output
    proto_state_t km, fe;
    proto_init(&km, DEV_KMBOX);
    proto_init(&fe, DEV_FERRUM);
    uint8_t buf_km[64], buf_fe[64];

    int len_km = proto_fmt_move(&km, buf_km, sizeof(buf_km), 42, -17);
    int len_fe = proto_fmt_move(&fe, buf_fe, sizeof(buf_fe), 42, -17);
    ASSERT_EQ_INT(len_km, len_fe);
    ASSERT(memcmp(buf_km, buf_fe, len_km) == 0);

    len_km = proto_fmt_button(&km, buf_km, sizeof(buf_km), "left", 1);
    len_fe = proto_fmt_button(&fe, buf_fe, sizeof(buf_fe), "left", 1);
    ASSERT_EQ_INT(len_km, len_fe);
    ASSERT(memcmp(buf_km, buf_fe, len_km) == 0);
}

// ============================================================================
// Main
// ============================================================================

int main(void) {
    printf("── Protocol Unit Tests ──\n\n");
    printf("Device Profiles:\n");
    run_test_profile_count();
    run_test_profile_kmbox();
    run_test_profile_ferrum();
    run_test_profile_makcu();
    run_test_device_from_name_short();
    run_test_device_from_name_full();
    run_test_device_from_name_case_insensitive();
    run_test_device_from_name_null_and_unknown();

    printf("\nASCII Format:\n");
    run_test_ascii_fmt_move_basic();
    run_test_ascii_fmt_move_zero();
    run_test_ascii_fmt_move_extremes();
    run_test_ascii_fmt_move_buffer_too_small();
    run_test_ascii_fmt_button();
    run_test_ascii_fmt_scroll();
    run_test_ascii_fmt_transform();
    run_test_makcu_no_transform();

    printf("\nReply Parser:\n");
    run_test_parse_query_reply_prompt_without_newline();
    run_test_parse_err_after_prompt_is_error();
    run_test_parse_ok_then_err_then_ok();
    run_test_parse_echo_on_reply_is_one_reply();
    run_test_parse_echo_result_prompt();
    run_test_parse_echo_then_err_is_error_reply();
    run_test_parse_bytewise_same_as_bulk();
    run_test_parse_prompt_split_across_reads();
    run_test_parse_legacy_prompt_with_crlf();
    run_test_parse_lf_only_and_cr_only();
    run_test_parse_empty_lines_ignored();
    run_test_parse_null_callback();
    run_test_parse_reset_drops_partial_line();
    run_test_parse_long_line_truncated();
    run_test_parse_button_callback_mask_bytes();
    run_test_parse_v2_frames_and_text();
    run_test_parse_v2_oversized_length_resyncs();

    printf("\nMAKCU Format:\n");
    run_test_makcu_default_is_v4_text();
    run_test_makapi_fmt_move();
    run_test_makapi_fmt_buttons();
    run_test_makapi_fmt_wheel();
    run_test_makcu_v2_fmt_move();
    run_test_makcu_v2_fmt_buttons();
    run_test_makcu_v2_fmt_wheel();
    run_test_makcu_set_baud_frame();
    run_test_makcu_modes_rejected_on_other_devices();
    run_test_proto_type_names();

    printf("\nMAK_API Parse:\n");
    run_test_parse_makapi_get_reply();
    run_test_parse_makapi_reject();
    run_test_parse_makapi_interpolate_auto_is_not_reject();
    run_test_parse_makapi_stream_event_is_callback();
    run_test_parse_makapi_mixed_with_text_bytewise();
    run_test_parse_makapi_zero_length_and_oversize();
    run_test_parse_text_mode_ignores_0x50();

    printf("\nFerrum:\n");
    run_test_ferrum_no_transform();
    run_test_ferrum_legacy_api_no_echo();
    run_test_ferrum_software_api_echo_and_prompt();
    run_test_ferrum_legacy_switches_to_prompted_on_prompt();
    run_test_ferrum_button_callback_prompt_is_not_a_reply();
    run_test_ferrum_axes_keys_callbacks();
    run_test_ferrum_catch_xy_format();
    run_test_ferrum_catch_xy_result();
    run_test_ferrum_catch_xy_reply_through_parser();
    run_test_ferrum_baud_format();

    printf("\nIdentification:\n");
    run_test_version_probe_bytes();
    run_test_identify_lines();
    run_test_identify_makcu_reply_stream();

    printf("\nConnect:\n");
    run_test_connect_makcu_default_115200();
    run_test_connect_makcu_switch_to_4m();
    run_test_connect_makcu_already_at_4m();
    run_test_connect_makcu_switch_refused_falls_back();
    run_test_connect_makcu_unsupported_rate_opened_as_asked();
    run_test_connect_no_reply_stays_at_target();
    run_test_connect_ferrum_legacy_switch();
    run_test_connect_ferrum_software_api_sets_prompted();

    printf("\nProto Init:\n");
    run_test_proto_init_kmbox_ascii();
    run_test_proto_init_ferrum_ascii();
    run_test_proto_init_makcu_text();
    run_test_proto_init_invalid_defaults_to_kmbox();
    run_test_proto_init_zeroes_state();

    printf("\nCross-Device:\n");
    run_test_ferrum_same_format_as_kmbox();

    printf("\n── %d passed, %d failed, %d total ──\n",
           g_tests_passed, g_tests_failed, g_tests_run);

    return g_tests_failed > 0 ? 1 : 0;
}
