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
    ASSERT_EQ_INT(p->default_baud, 2000000);
    ASSERT(p->has_transform == true);
    ASSERT(p->has_binary_v2 == false);
}

TEST(profile_makcu) {
    const device_profile_t* p = proto_get_profile(DEV_MAKCU);
    ASSERT_STR_EQ(p->short_name, "makcu");
    ASSERT_EQ_INT(p->default_baud, 921600);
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
    s.type = PROTO_MAKCU_BIN;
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
    s.type = PROTO_MAKCU_BIN;
    parse_log_t log = {0};
    const uint8_t in[] = { 0x50,0x08,0xFF,0xFF, '1','\r','\n','>','>','>',' ' };
    feed(&s, &log, in, sizeof(in));
    ASSERT_EQ_INT(count_kind(&log, PROTO_EV_REPLY, PROTO_OK), 1);
    ASSERT_STR_EQ(log.data[0], "1");
}

// ============================================================================
// MAKCU binary format tests
// ============================================================================

TEST(makcu_bin_fmt_move_falls_back_to_ascii) {
    // MAKCU binary move is undocumented; uses short ASCII .move() (no km prefix)
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];
    int len = proto_fmt_move(&s, buf, sizeof(buf), 10, -5);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, ".move(10,-5)\r\n");
}

TEST(makcu_bin_fmt_button_left) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];
    int len = proto_fmt_button(&s, buf, sizeof(buf), "left", 1);
    ASSERT_EQ_INT(len, 5);  // [0x50][CMD][LEN_LO][LEN_HI][state]
    ASSERT_EQ_INT(buf[0], 0x50);
    ASSERT_EQ_INT(buf[1], 0x08);  // MAKCU_CMD_LEFT
    ASSERT_EQ_INT(buf[2], 1);     // payload length low
    ASSERT_EQ_INT(buf[3], 0);     // payload length high
    ASSERT_EQ_INT(buf[4], 1);     // state = down
}

TEST(makcu_bin_fmt_button_right) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];
    int len = proto_fmt_button(&s, buf, sizeof(buf), "right", 0);
    ASSERT_EQ_INT(len, 5);
    ASSERT_EQ_INT(buf[1], 0x11);  // MAKCU_CMD_RIGHT
    ASSERT_EQ_INT(buf[4], 0);     // state = release
}

TEST(makcu_bin_fmt_button_middle) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];
    int len = proto_fmt_button(&s, buf, sizeof(buf), "middle", 2);
    ASSERT_EQ_INT(len, 5);
    ASSERT_EQ_INT(buf[1], 0x0A);  // MAKCU_CMD_MIDDLE
    ASSERT_EQ_INT(buf[4], 2);     // state = silent_release
}

TEST(makcu_bin_fmt_button_side) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];

    int len = proto_fmt_button(&s, buf, sizeof(buf), "side1", 1);
    ASSERT_EQ_INT(len, 5);
    ASSERT_EQ_INT(buf[1], 0x12);  // MAKCU_CMD_SIDE1

    len = proto_fmt_button(&s, buf, sizeof(buf), "side2", 1);
    ASSERT_EQ_INT(len, 5);
    ASSERT_EQ_INT(buf[1], 0x13);  // MAKCU_CMD_SIDE2
}

TEST(makcu_bin_fmt_button_unknown_falls_back_to_ascii) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];
    int len = proto_fmt_button(&s, buf, sizeof(buf), "unknown_btn", 1);
    ASSERT(len > 0);
    // Should fall back to ASCII format
    ASSERT_STR_EQ((char*)buf, "km.unknown_btn(1)\r\n");
}

TEST(makcu_bin_fmt_scroll_falls_back_to_ascii) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    uint8_t buf[64];
    int len = proto_fmt_scroll(&s, buf, sizeof(buf), 1);
    ASSERT(len > 0);
    ASSERT_STR_EQ((char*)buf, "km.wheel(1)\r\n");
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

TEST(proto_init_makcu_binary) {
    proto_state_t s;
    proto_init(&s, DEV_MAKCU);
    ASSERT_EQ_INT(s.type, PROTO_MAKCU_BIN);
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

    printf("\nMAKCU Binary Format:\n");
    run_test_makcu_bin_fmt_move_falls_back_to_ascii();
    run_test_makcu_bin_fmt_button_left();
    run_test_makcu_bin_fmt_button_right();
    run_test_makcu_bin_fmt_button_middle();
    run_test_makcu_bin_fmt_button_side();
    run_test_makcu_bin_fmt_button_unknown_falls_back_to_ascii();
    run_test_makcu_bin_fmt_scroll_falls_back_to_ascii();

    printf("\nProto Init:\n");
    run_test_proto_init_kmbox_ascii();
    run_test_proto_init_ferrum_ascii();
    run_test_proto_init_makcu_binary();
    run_test_proto_init_invalid_defaults_to_kmbox();
    run_test_proto_init_zeroes_state();

    printf("\nCross-Device:\n");
    run_test_ferrum_same_format_as_kmbox();

    printf("\n── %d passed, %d failed, %d total ──\n",
           g_tests_passed, g_tests_failed, g_tests_run);

    return g_tests_failed > 0 ? 1 : 0;
}
