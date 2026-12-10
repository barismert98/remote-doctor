#include <stdio.h>
#include <string.h>

#include "../core/rd_buttons.h"
#include "../core/rd_hold.h"
#include "../core/rd_meter.h"
#include "../core/rd_protocols.h"
#include "../core/rd_shape.h"
#include "../core/rd_signal.h"
#include "../core/rd_verdict.h"
#include "../helpers/rd_samples.h"

static int checks_run = 0;
static int checks_failed = 0;

#define CHECK(condition)                                               \
    do {                                                               \
        checks_run++;                                                  \
        if(!(condition)) {                                             \
            checks_failed++;                                           \
            printf("FAIL %s:%d %s\n", __func__, __LINE__, #condition); \
        }                                                              \
    } while(0)

#define CHECK_TEXT(actual, expected) CHECK(strcmp((actual), (expected)) == 0)

/* FontSecondary on 128x64, less a small indent. */
#define SCREEN_LINE_CHARS_MAX 24

/* Nominal timings, as the firmware's encoders send them. */
#define NEC_HEADER_MARK   9000
#define NEC_HEADER_SPACE  4500
#define NEC_MARK          560
#define NEC_ZERO_SPACE    560
#define NEC_ONE_SPACE     1690
#define NEC_REPEAT_PERIOD 110000
#define NEC_REPEAT_MARK   9000
#define NEC_REPEAT_SPACE  2250
#define SIRC_HEADER_MARK  2400
#define SIRC_SPACE        600
#define SIRC_ZERO_MARK    600
#define SIRC_ONE_MARK     1200
#define SIRC_PERIOD       45000
#define RC5_UNIT          888
#define NOMINAL           100 /* percent: no drift */

/* ---- pulse builder ---- */

#define BUILD_PULSES_MAX 4096

static int32_t built[BUILD_PULSES_MAX];
static uint16_t built_count;

static void build_reset(void) {
    built_count = 0;
}

static int32_t scaled(uint32_t duration, uint32_t percent) {
    return (int32_t)((duration * percent + NOMINAL / 2) / NOMINAL);
}

static void add_mark(uint32_t duration, uint32_t percent) {
    built[built_count++] = scaled(duration, percent);
}

static void add_space(uint32_t duration, uint32_t percent) {
    built[built_count++] = -scaled(duration, percent);
}

static uint32_t built_duration_since(uint16_t first) {
    uint32_t total = 0;
    for(uint16_t i = first; i < built_count; i++)
        total += (uint32_t)(built[i] < 0 ? -built[i] : built[i]);
    return total;
}

static void add_nec_frame(uint8_t address, uint8_t command, uint32_t percent) {
    const uint8_t bytes[] = {address, (uint8_t)~address, command, (uint8_t)~command};
    add_mark(NEC_HEADER_MARK, percent);
    add_space(NEC_HEADER_SPACE, percent);
    for(int byte = 0; byte < 4; byte++) {
        for(int bit = 0; bit < 8; bit++) {
            add_mark(NEC_MARK, percent);
            add_space((bytes[byte] >> bit) & 1 ? NEC_ONE_SPACE : NEC_ZERO_SPACE, percent);
        }
    }
    add_mark(NEC_MARK, percent);
}

/* A frame, then repeat codes every 110 ms. */
static void add_nec_hold(uint8_t address, uint8_t command, uint16_t repeats) {
    uint16_t frame_first = built_count;
    add_nec_frame(address, command, NOMINAL);
    for(uint16_t i = 0; i < repeats; i++) {
        add_space(NEC_REPEAT_PERIOD - built_duration_since(frame_first), NOMINAL);
        frame_first = built_count;
        add_mark(NEC_REPEAT_MARK, NOMINAL);
        add_space(NEC_REPEAT_SPACE, NOMINAL);
        add_mark(NEC_MARK, NOMINAL);
    }
}

/* 7 command bits then 5 address bits, LSB first, pulse width coded. */
static void add_sirc_frame(uint8_t command, uint8_t address, uint32_t percent) {
    const uint16_t bits = (uint16_t)(command | (address << 7));
    add_mark(SIRC_HEADER_MARK, percent);
    for(int bit = 0; bit < 12; bit++) {
        add_space(SIRC_SPACE, percent);
        add_mark((bits >> bit) & 1 ? SIRC_ONE_MARK : SIRC_ZERO_MARK, percent);
    }
}

static void add_sirc_hold(uint8_t command, uint8_t address, uint16_t frames, uint32_t percent) {
    for(uint16_t i = 0; i < frames; i++) {
        const uint16_t frame_first = built_count;
        add_sirc_frame(command, address, percent);
        if(i + 1 < frames)
            add_space(
                scaled(SIRC_PERIOD, percent) - built_duration_since(frame_first), NOMINAL);
    }
}

static void feed_meter(RdMeter* meter) {
    rd_meter_reset(meter);
    for(uint16_t i = 0; i < built_count; i++) {
        const int32_t pulse = built[i];
        rd_meter_feed(meter, pulse > 0, (uint32_t)(pulse > 0 ? pulse : -pulse));
    }
    rd_meter_finish(meter);
}

static RdSignal test_signal; /* too big for comfort on the stack */

static RdSignal* signal_from_built(const char* protocol, uint32_t address, uint32_t command) {
    rd_signal_reset(&test_signal);
    feed_meter(&test_signal.meter);
    if(protocol) {
        strcpy(test_signal.protocol, protocol);
        test_signal.is_decoded = true;
        test_signal.address = address;
        test_signal.command = command;
        test_signal.address_bits = 8;
        test_signal.command_bits = 8;
        test_signal.decoded_frames = test_signal.meter.frame_count;
    }
    return &test_signal;
}

static RdSignal* nec_press(uint8_t address, uint8_t command) {
    build_reset();
    add_nec_frame(address, command, NOMINAL);
    return signal_from_built("NEC", address, command);
}

/* An undecoded made-up AC frame: an unknown 6000/3000 header and 112 bits. */
static RdSignal* ac_press(uint8_t seed) {
    build_reset();
    add_mark(6000, NOMINAL);
    add_space(3000, NOMINAL);
    for(int bit = 0; bit < 112; bit++) {
        add_mark(500, NOMINAL);
        add_space((bit * 7 + seed) % 3 ? 1500 : 500, NOMINAL);
    }
    add_mark(500, NOMINAL);
    return signal_from_built(NULL, 0, 0);
}

/* A Sony frame with one mark of a length no bit has: the firmware rejects it. */
static RdSignal* broken_sirc_press(void) {
    build_reset();
    add_sirc_frame(0x12, 0x01, NOMINAL);
    built[4] = 1800;
    return signal_from_built(NULL, 0, 0);
}

/* Every mark and space the same length: no coding can be read. */
static RdSignal* noise_press(void) {
    build_reset();
    for(int i = 0; i < 40; i++) {
        add_mark(700, NOMINAL);
        add_space(700, NOMINAL);
    }
    return signal_from_built(NULL, 0, 0);
}

/* ---- meter ---- */

static void test_meter_empty(void) {
    RdMeter meter;
    build_reset();
    feed_meter(&meter);
    CHECK(meter.frame_count == 0);
    CHECK(rd_meter_average_interval_us(&meter) == 0);
    CHECK(rd_meter_span_us(&meter) == 0);
    CHECK(meter.first_frame_count == 0);
}

static void test_meter_single_frame(void) {
    RdMeter meter;
    build_reset();
    add_space(50000, NOMINAL); /* the wait before the button */
    add_nec_frame(0x2A, 0x10, NOMINAL);
    feed_meter(&meter);
    CHECK(meter.frame_count == 1);
    CHECK(meter.first_frame_count == 67);
    CHECK(meter.first_frame[0] == NEC_HEADER_MARK);
    CHECK(rd_meter_average_interval_us(&meter) == 0);
    CHECK(rd_meter_span_us(&meter) == built_duration_since(1));
}

static void test_meter_hold(void) {
    RdMeter meter;
    build_reset();
    add_nec_hold(0x2A, 0x11, 3);
    feed_meter(&meter);
    CHECK(meter.frame_count == 4);
    CHECK(rd_meter_average_interval_us(&meter) == NEC_REPEAT_PERIOD);
    CHECK(rd_meter_span_us(&meter) == built_duration_since(0));
    CHECK(meter.first_frame_count == 67); /* the repeat codes are not part of it */
}

static void test_meter_skips_glitch(void) {
    RdMeter meter;
    build_reset();
    add_mark(100, NOMINAL);
    add_space(20000, NOMINAL);
    add_nec_frame(0x2A, 0x10, NOMINAL);
    feed_meter(&meter);
    CHECK(meter.frame_count == 1);
    CHECK(meter.first_frame_count == 67);
    CHECK(meter.first_frame[0] == NEC_HEADER_MARK);
    CHECK(rd_meter_span_us(&meter) == built_duration_since(2));
}

static void test_meter_cuts_long_frame(void) {
    RdMeter meter;
    build_reset();
    for(int i = 0; i < 200; i++) {
        add_mark(500, NOMINAL);
        add_space(1500, NOMINAL);
    }
    add_mark(500, NOMINAL);
    feed_meter(&meter);
    CHECK(meter.frame_count == 1);
    CHECK(meter.first_frame_count == RD_FRAME_PULSES_MAX);
    CHECK(meter.is_first_frame_cut);
}

/* ---- shape ---- */

static void test_shape_nec(void) {
    RdShape shape;
    build_reset();
    add_nec_frame(0x2A, 0x10, NOMINAL);
    CHECK(rd_shape_guess(built, built_count, &shape));
    CHECK(shape.coding == RdCodingDistance);
    CHECK(shape.bit_count == 32);
    CHECK(shape.header_mark_us == NEC_HEADER_MARK);
    CHECK(shape.header_space_us == NEC_HEADER_SPACE);
}

static void test_shape_sirc(void) {
    RdShape shape;
    build_reset();
    add_sirc_frame(0x12, 0x01, NOMINAL);
    CHECK(rd_shape_guess(built, built_count, &shape));
    CHECK(shape.coding == RdCodingWidth);
    CHECK(shape.bit_count == 12);
    CHECK(shape.header_mark_us == SIRC_HEADER_MARK);
}

static void test_shape_fingerprint(void) {
    RdShape first;
    RdShape again;
    RdShape other;
    build_reset();
    add_nec_frame(0x2A, 0x10, NOMINAL);
    rd_shape_guess(built, built_count, &first);
    build_reset();
    add_nec_frame(0x2A, 0x10, 103); /* jitter must not change it */
    rd_shape_guess(built, built_count, &again);
    build_reset();
    add_nec_frame(0x2A, 0x11, NOMINAL);
    rd_shape_guess(built, built_count, &other);
    CHECK(first.fingerprint == again.fingerprint);
    CHECK(first.fingerprint != other.fingerprint);
}

static void test_shape_unreadable(void) {
    RdShape shape;
    CHECK(!rd_shape_guess(built, 0, &shape));
    CHECK(shape.coding == RdCodingUnknown);
    noise_press();
    CHECK(!rd_shape_guess(built, built_count, &shape));
    CHECK(shape.bit_count == 0);
}

/* ---- protocols ---- */

static void test_protocol_lookup(void) {
    const RdProtocolTiming* nec = rd_protocol_timing("NEC");
    CHECK(nec != NULL);
    if(nec) {
        CHECK(nec->header_mark_us == NEC_HEADER_MARK);
        CHECK(nec->header_space_us == NEC_HEADER_SPACE);
        CHECK(nec->repeat_period_us == NEC_REPEAT_PERIOD);
    }
    CHECK(rd_protocol_timing("NECext") != NULL);
    CHECK(rd_protocol_timing("SIRC20") != NULL);
    CHECK(rd_protocol_timing("Bogus") == NULL);
    CHECK(rd_protocol_timing("") == NULL);
}

static void test_timing_deviation_header(void) {
    const RdProtocolTiming* nec = rd_protocol_timing("NEC");
    int16_t percent = 99;
    build_reset();
    add_nec_frame(0x2A, 0x10, NOMINAL);
    CHECK(rd_timing_deviation_percent(nec, built, built_count, &percent));
    CHECK(percent == 0);
    build_reset();
    add_nec_frame(0x2A, 0x10, 105);
    CHECK(rd_timing_deviation_percent(nec, built, built_count, &percent));
    CHECK(percent == 5);
    build_reset();
    add_nec_frame(0x2A, 0x10, 96);
    CHECK(rd_timing_deviation_percent(nec, built, built_count, &percent));
    CHECK(percent == -4);
    CHECK(!rd_timing_deviation_percent(nec, built, 1, &percent));
    CHECK(!rd_timing_deviation_percent(NULL, built, built_count, &percent));
}

static void test_timing_deviation_without_header(void) {
    const RdProtocolTiming* rc5 = rd_protocol_timing("RC5");
    int16_t percent = 99;
    CHECK(rc5 != NULL);
    build_reset();
    for(int i = 0; i < 10; i++) {
        add_mark(RC5_UNIT, 103);
        add_space(RC5_UNIT, 103);
        add_mark(2 * RC5_UNIT, 103); /* double cells are not used */
        add_space(RC5_UNIT, 103);
    }
    CHECK(rd_timing_deviation_percent(rc5, built, built_count, &percent));
    CHECK(percent == 3);
}

static void test_header_known(void) {
    CHECK(rd_header_is_known(NEC_HEADER_MARK, NEC_HEADER_SPACE));
    CHECK(rd_header_is_known(2450, 600)); /* Sony, a little slow */
    CHECK(!rd_header_is_known(6000, 3000));
    CHECK(!rd_header_is_known(0, 0));
}

/* ---- signal ---- */

static void test_signal_garbled_frames(void) {
    build_reset();
    add_sirc_hold(0x12, 0x01, 5, NOMINAL);
    RdSignal* signal = signal_from_built("SIRC", 0x01, 0x12);
    CHECK(signal->meter.frame_count == 5);
    signal->decoded_frames = 3;
    CHECK(rd_signal_garbled_frames(signal) == 2);
    signal->decoded_frames = 7; /* never below zero */
    CHECK(rd_signal_garbled_frames(signal) == 0);
}

/* ---- button test ---- */

static RdButtonTest buttons;

static void test_buttons_empty(void) {
    rd_buttons_reset(&buttons);
    CHECK(rd_buttons_distinct(&buttons) == 0);
    CHECK(buttons.presses == 0);
    CHECK(buttons.code_count == 0);
}

static void test_buttons_count_presses(void) {
    rd_buttons_reset(&buttons);
    CHECK(rd_buttons_add(&buttons, nec_press(0x2A, 0x10)) == RdPressDecoded);
    CHECK(rd_buttons_add(&buttons, nec_press(0x2A, 0x10)) == RdPressDecoded);
    CHECK(rd_buttons_add(&buttons, nec_press(0x2A, 0x11)) == RdPressDecoded);
    CHECK(buttons.presses == 3);
    CHECK(buttons.code_count == 2);
    CHECK(rd_buttons_distinct(&buttons) == 2);
    CHECK(buttons.codes[0].press_count == 2);
    CHECK(buttons.codes[1].press_count == 1);
    char label[RD_CODE_LABEL_MAX];
    rd_buttons_format_code(&buttons.codes[0], label, sizeof(label));
    CHECK_TEXT(label, "NEC 2A 10");
}

static void test_buttons_undecoded_code(void) {
    rd_buttons_reset(&buttons);
    CHECK(rd_buttons_add(&buttons, ac_press(1)) == RdPressUndecoded);
    CHECK(rd_buttons_add(&buttons, ac_press(1)) == RdPressUndecoded);
    CHECK(rd_buttons_add(&buttons, ac_press(2)) == RdPressUndecoded);
    CHECK(buttons.code_count == 2);
    CHECK(buttons.codes[0].press_count == 2);
    CHECK(buttons.garbled_presses == 0);
    char label[RD_CODE_LABEL_MAX];
    rd_buttons_format_code(&buttons.codes[0], label, sizeof(label));
    CHECK_TEXT(label, "112 bits, distance");
}

static void test_buttons_garbled(void) {
    rd_buttons_reset(&buttons);
    CHECK(rd_buttons_add(&buttons, broken_sirc_press()) == RdPressGarbled);
    CHECK(rd_buttons_add(&buttons, noise_press()) == RdPressGarbled);
    CHECK(buttons.presses == 2);
    CHECK(buttons.garbled_presses == 2);
    CHECK(buttons.code_count == 0);
}

static void test_buttons_ignored(void) {
    rd_buttons_reset(&buttons);
    build_reset();
    CHECK(rd_buttons_add(&buttons, signal_from_built(NULL, 0, 0)) == RdPressIgnored);
    /* Only repeat codes: the hold began before listening, no code to file it under. */
    build_reset();
    add_mark(NEC_REPEAT_MARK, NOMINAL);
    add_space(NEC_REPEAT_SPACE, NOMINAL);
    add_mark(NEC_MARK, NOMINAL);
    RdSignal* repeats = signal_from_built(NULL, 0, 0);
    repeats->decoded_frames = 1;
    CHECK(rd_buttons_add(&buttons, repeats) == RdPressIgnored);
    CHECK(buttons.presses == 0);
}

static void test_buttons_overflow(void) {
    rd_buttons_reset(&buttons);
    for(int command = 0; command < 70; command++)
        rd_buttons_add(&buttons, nec_press(0x2A, (uint8_t)command));
    rd_buttons_add(&buttons, nec_press(0x2A, 20)); /* a hidden code again */
    CHECK(buttons.code_count == RD_CODES_SHOWN_MAX);
    CHECK(rd_buttons_distinct(&buttons) == RD_CODES_TRACKED_MAX);
    CHECK(buttons.presses == 71);
}

static void test_buttons_label_short_fields(void) {
    RdButtonCode code = {0};
    strcpy(code.protocol, "SIRC");
    code.is_decoded = true;
    code.address = 0x01;
    code.address_bits = 5;
    code.command = 0x12;
    code.command_bits = 7;
    char label[RD_CODE_LABEL_MAX];
    rd_buttons_format_code(&code, label, sizeof(label));
    CHECK_TEXT(label, "SIRC 01 12");
    strcpy(code.protocol, "Samsung32");
    code.address = 0x0707;
    code.address_bits = 16;
    code.command = 0x2;
    code.command_bits = 8;
    rd_buttons_format_code(&code, label, sizeof(label));
    CHECK_TEXT(label, "Samsung32 0707 02");
    code.is_decoded = false;
    code.shape.bit_count = 48;
    code.shape.coding = RdCodingWidth;
    rd_buttons_format_code(&code, label, sizeof(label));
    CHECK_TEXT(label, "48 bits, width");
}

/* ---- hold test ---- */

static RdHoldResult hold;

static void check_hold_lines(void) {
    char lines[RD_HOLD_LINES_MAX][RD_HOLD_LINE_TEXT_MAX];
    const uint8_t count = rd_hold_format_lines(&hold, lines);
    CHECK(count > 0 && count <= RD_HOLD_LINES_MAX);
    for(uint8_t i = 0; i < count; i++) {
        CHECK(strlen(lines[i]) <= SCREEN_LINE_CHARS_MAX);
        if(strlen(lines[i]) > SCREEN_LINE_CHARS_MAX) printf("  too long: %s\n", lines[i]);
    }
}

static void test_hold_nothing(void) {
    build_reset();
    rd_hold_measure(signal_from_built(NULL, 0, 0), &hold);
    CHECK(hold.frames == 0);
    CHECK(!hold.has_interval);
    CHECK(!hold.has_timing);
    CHECK(hold.span_ms == 0);
    CHECK(hold.garbled_percent == 0);
    check_hold_lines();
}

static void test_hold_healthy_nec(void) {
    build_reset();
    add_nec_hold(0x2A, 0x11, 27);
    rd_hold_measure(signal_from_built("NEC", 0x2A, 0x11), &hold);
    CHECK(hold.frames == 28);
    CHECK(hold.decoded_frames == 28);
    CHECK(hold.repeat_frames == 27);
    CHECK(hold.garbled_frames == 0);
    CHECK(hold.has_interval);
    CHECK(hold.interval_us == NEC_REPEAT_PERIOD);
    CHECK(hold.interval_percent == 0);
    CHECK(hold.has_timing);
    CHECK(hold.timing_percent == 0);
    CHECK(hold.span_ms >= 2900 && hold.span_ms <= 3000);
    CHECK_TEXT(hold.protocol, "NEC");
    check_hold_lines();
}

static void test_hold_worn_sirc(void) {
    build_reset();
    add_sirc_hold(0x12, 0x01, 30, 105);
    RdSignal* signal = signal_from_built("SIRC", 0x01, 0x12);
    signal->decoded_frames = 25;
    rd_hold_measure(signal, &hold);
    CHECK(hold.frames == 30);
    CHECK(hold.garbled_frames == 5);
    CHECK(hold.garbled_percent == 17);
    CHECK(hold.timing_percent == 5);
    CHECK(hold.interval_percent == 5);
    check_hold_lines();
}

static void test_hold_single_frame(void) {
    build_reset();
    add_nec_frame(0x2A, 0x11, NOMINAL);
    rd_hold_measure(signal_from_built("NEC", 0x2A, 0x11), &hold);
    CHECK(hold.frames == 1);
    CHECK(hold.repeat_frames == 0);
    CHECK(!hold.has_interval);
    check_hold_lines();
}

static void test_hold_all_garbled(void) {
    build_reset();
    add_sirc_hold(0x12, 0x01, 10, NOMINAL);
    rd_hold_measure(signal_from_built(NULL, 0, 0), &hold);
    CHECK(hold.frames == 10);
    CHECK(hold.garbled_frames == 10);
    CHECK(hold.garbled_percent == 100);
    CHECK(!hold.has_timing); /* no protocol, so no nominal timing */
    CHECK(hold.protocol[0] == '\0');
    check_hold_lines();
}

/* ---- verdict ---- */

static RdVerdict verdict;

static void check_reasons_fit(void) {
    CHECK(verdict.reason_count >= 1 && verdict.reason_count <= RD_REASONS_MAX);
    for(uint8_t i = 0; i < verdict.reason_count; i++) {
        CHECK(strlen(verdict.reasons[i]) <= SCREEN_LINE_CHARS_MAX);
        if(strlen(verdict.reasons[i]) > SCREEN_LINE_CHARS_MAX)
            printf("  too long: %s\n", verdict.reasons[i]);
    }
}

static bool has_reason(const char* text) {
    for(uint8_t i = 0; i < verdict.reason_count; i++)
        if(strcmp(verdict.reasons[i], text) == 0) return true;
    return false;
}

static void fill_clean_buttons(uint16_t presses) {
    rd_buttons_reset(&buttons);
    for(uint16_t i = 0; i < presses; i++)
        rd_buttons_add(&buttons, nec_press(0x2A, (uint8_t)(0x10 + i % 5)));
}

static void fill_healthy_hold(void) {
    build_reset();
    add_nec_hold(0x2A, 0x11, 27);
    rd_hold_measure(signal_from_built("NEC", 0x2A, 0x11), &hold);
}

static void test_verdict_nothing(void) {
    rd_verdict_judge(NULL, NULL, &verdict);
    CHECK(verdict.kind == RdVerdictNotEnoughData);
    check_reasons_fit();
    fill_clean_buttons(2);
    rd_verdict_judge(&buttons, NULL, &verdict);
    CHECK(verdict.kind == RdVerdictNotEnoughData);
    check_reasons_fit();
    build_reset();
    add_nec_frame(0x2A, 0x11, NOMINAL);
    rd_hold_measure(signal_from_built("NEC", 0x2A, 0x11), &hold);
    rd_verdict_judge(NULL, &hold, &verdict);
    CHECK(verdict.kind == RdVerdictNotEnoughData);
    check_reasons_fit();
}

static void test_verdict_healthy(void) {
    fill_clean_buttons(8);
    fill_healthy_hold();
    rd_verdict_judge(&buttons, &hold, &verdict);
    CHECK(verdict.kind == RdVerdictHealthy);
    CHECK(verdict.reason_count >= 2);
    check_reasons_fit();
    rd_verdict_judge(&buttons, NULL, &verdict);
    CHECK(verdict.kind == RdVerdictHealthy);
    CHECK(has_reason("No hold test yet"));
    check_reasons_fit();
}

static void test_verdict_faulty_button(void) {
    fill_clean_buttons(6);
    rd_buttons_add(&buttons, broken_sirc_press());
    rd_buttons_add(&buttons, broken_sirc_press());
    fill_healthy_hold();
    rd_verdict_judge(&buttons, &hold, &verdict);
    CHECK(verdict.kind == RdVerdictFaultyButton);
    CHECK(has_reason("2 of 8 presses garbled"));
    check_reasons_fit();
}

static void test_verdict_all_garbled_is_battery(void) {
    rd_buttons_reset(&buttons);
    for(int i = 0; i < 5; i++)
        rd_buttons_add(&buttons, broken_sirc_press());
    rd_verdict_judge(&buttons, NULL, &verdict);
    CHECK(verdict.kind == RdVerdictCheckBattery);
    CHECK(has_reason("5 of 5 presses garbled"));
    check_reasons_fit();
}

static void test_verdict_slow_timing(void) {
    fill_clean_buttons(8);
    build_reset();
    add_sirc_hold(0x12, 0x01, 66, 105);
    rd_hold_measure(signal_from_built("SIRC", 0x01, 0x12), &hold);
    rd_verdict_judge(&buttons, &hold, &verdict);
    CHECK(verdict.kind == RdVerdictCheckBattery);
    CHECK(has_reason("Timing 5% slow"));
    check_reasons_fit();
}

static void test_verdict_stops_early(void) {
    build_reset();
    add_nec_hold(0x2A, 0x11, 14);
    rd_hold_measure(signal_from_built("NEC", 0x2A, 0x11), &hold);
    rd_verdict_judge(NULL, &hold, &verdict);
    CHECK(verdict.kind == RdVerdictCheckBattery);
    CHECK(has_reason("Repeats stop at 1.6 s"));
    check_reasons_fit();
}

static void test_verdict_garbled_frames(void) {
    build_reset();
    add_sirc_hold(0x12, 0x01, 66, NOMINAL);
    RdSignal* signal = signal_from_built("SIRC", 0x01, 0x12);
    signal->decoded_frames = 55;
    rd_hold_measure(signal, &hold);
    rd_verdict_judge(NULL, &hold, &verdict);
    CHECK(verdict.kind == RdVerdictCheckBattery);
    CHECK(has_reason("17% frames garbled"));
    check_reasons_fit();
}

static void test_verdict_worst_wins(void) {
    fill_clean_buttons(6);
    rd_buttons_add(&buttons, broken_sirc_press());
    rd_buttons_add(&buttons, broken_sirc_press());
    build_reset();
    add_sirc_hold(0x12, 0x01, 66, 105);
    rd_hold_measure(signal_from_built("SIRC", 0x01, 0x12), &hold);
    rd_verdict_judge(&buttons, &hold, &verdict);
    CHECK(verdict.kind == RdVerdictFaultyButton);
    CHECK(has_reason("2 of 8 presses garbled"));
    CHECK(has_reason("Timing 5% slow"));
    check_reasons_fit();
}

static void test_verdict_titles(void) {
    CHECK_TEXT(rd_verdict_title(RdVerdictHealthy), "Healthy");
    CHECK_TEXT(rd_verdict_title(RdVerdictCheckBattery), "Check battery");
    CHECK_TEXT(rd_verdict_title(RdVerdictFaultyButton), "Faulty button");
    CHECK_TEXT(rd_verdict_title(RdVerdictNotEnoughData), "Not enough data");
}

/* ---- demo remotes ---- */

static RdSignal* signal_from_sample(const RdSample* sample) {
    build_reset();
    for(uint16_t i = 0; i < sample->pulse_count; i++)
        built[built_count++] = sample->pulses[i];
    return signal_from_built(NULL, 0, 0);
}

static void test_demo_healthy_hold(void) {
    const RdDemoRemote* remote = rd_demo_remote_get(RdDemoRemoteHealthy);
    RdSignal* signal = signal_from_sample(&remote->hold);
    strcpy(signal->protocol, "NEC");
    signal->is_decoded = true;
    signal->decoded_frames = signal->meter.frame_count;
    rd_hold_measure(signal, &hold);
    CHECK(hold.frames == 28);
    CHECK(hold.timing_percent == 0);
    CHECK(hold.interval_percent == 0);
    CHECK(hold.span_ms >= 2900);
}

static void test_demo_worn_hold(void) {
    const RdDemoRemote* remote = rd_demo_remote_get(RdDemoRemoteWorn);
    RdSignal* signal = signal_from_sample(&remote->hold);
    strcpy(signal->protocol, "SIRC");
    signal->is_decoded = true;
    signal->decoded_frames = 29; /* 5 of the 34 frames are broken */
    rd_hold_measure(signal, &hold);
    CHECK(hold.frames == 34);
    CHECK(hold.timing_percent == 5);
    CHECK(hold.interval_percent == 5);
    CHECK(hold.span_ms >= 1500 && hold.span_ms < 1650);
}

static void test_demo_worn_bad_button_is_garbled(void) {
    const RdDemoRemote* remote = rd_demo_remote_get(RdDemoRemoteWorn);
    rd_buttons_reset(&buttons);
    CHECK(rd_buttons_add(&buttons, signal_from_sample(&remote->presses[2])) == RdPressGarbled);
    CHECK(remote->press_count == 8);
    CHECK(rd_demo_remote_count() == RdDemoRemoteCount);
    CHECK(rd_demo_remote_get(RdDemoRemoteCount) == NULL);
}

int main(void) {
    test_meter_empty();
    test_meter_single_frame();
    test_meter_hold();
    test_meter_skips_glitch();
    test_meter_cuts_long_frame();
    test_shape_nec();
    test_shape_sirc();
    test_shape_fingerprint();
    test_shape_unreadable();
    test_protocol_lookup();
    test_timing_deviation_header();
    test_timing_deviation_without_header();
    test_header_known();
    test_signal_garbled_frames();
    test_buttons_empty();
    test_buttons_count_presses();
    test_buttons_undecoded_code();
    test_buttons_garbled();
    test_buttons_ignored();
    test_buttons_overflow();
    test_buttons_label_short_fields();
    test_hold_nothing();
    test_hold_healthy_nec();
    test_hold_worn_sirc();
    test_hold_single_frame();
    test_hold_all_garbled();
    test_verdict_nothing();
    test_verdict_healthy();
    test_verdict_faulty_button();
    test_verdict_all_garbled_is_battery();
    test_verdict_slow_timing();
    test_verdict_stops_early();
    test_verdict_garbled_frames();
    test_verdict_worst_wins();
    test_verdict_titles();
    test_demo_healthy_hold();
    test_demo_worn_hold();
    test_demo_worn_bad_button_is_garbled();
    printf("%d checks, %d failed\n", checks_run, checks_failed);
    return checks_failed ? 1 : 0;
}
