"""Generate helpers/rd_samples.c and .h: two made-up demo remotes.

Pulse layouts mirror the encoders in flipperzero-firmware:
  lib/infrared/encoder_decoder/nec/infrared_encoder_nec.c    frame, repeat code
  lib/infrared/encoder_decoder/sirc/infrared_encoder_sirc.c  frame, 3 per press
Every byte goes out LSB first. Pulses are microseconds: + is light on, - is
light off. The codes are made up and belong to no real remote.

Usage:
  py tools/make_samples.py          write the C files
  py tools/make_samples.py --check  fail when the C files are out of date
"""

import sys
from pathlib import Path

HELPERS = Path(__file__).resolve().parent.parent / "helpers"
OUTPUT_C = HELPERS / "rd_samples.c"
OUTPUT_H = HELPERS / "rd_samples.h"
PULSES_PER_LINE = 12
NOMINAL_PERCENT = 100

# infrared_protocol_nec_i.h
NEC_HEADER_MARK = 9000
NEC_HEADER_SPACE = 4500
NEC_MARK = 560
NEC_ZERO_SPACE = 560
NEC_ONE_SPACE = 1690
NEC_REPEAT_PERIOD = 110000
NEC_REPEAT_MARK = 9000
NEC_REPEAT_SPACE = 2250

# infrared_protocol_sirc_i.h
SIRC_HEADER_MARK = 2400
SIRC_SPACE = 600
SIRC_ZERO_MARK = 600
SIRC_ONE_MARK = 1200
SIRC_REPEAT_PERIOD = 45000
SIRC_FRAMES_PER_PRESS = 3
SIRC_COMMAND_BITS = 7
SIRC_ADDRESS_BITS = 5

# The healthy remote: NEC at nominal timing, a 3 second hold.
HEALTHY_ADDRESS = 0x5E
HEALTHY_PRESSES = [0x01, 0x02, 0x02, 0x03, 0x04, 0x05, 0x06, 0x01]
HEALTHY_HOLD_COMMAND = 0x02
HEALTHY_HOLD_REPEATS = 27  # 28 frames, 110 ms apart: just under 3 s

# The worn remote: Sony-style, its clock 5 percent slow (still inside what the
# firmware accepts), one button whose frames come out broken, and a hold whose
# repeats stop after about 1.6 s with some frames broken.
WORN_ADDRESS = 0x01
WORN_SLOW_PERCENT = 105
WORN_BAD_COMMAND = 0x10
WORN_PRESSES = [0x15, 0x12, WORN_BAD_COMMAND, 0x13, WORN_BAD_COMMAND, 0x11, 0x12, 0x15]
WORN_HOLD_COMMAND = 0x12
WORN_HOLD_FRAMES = 34
WORN_HOLD_BROKEN_EVERY = 6  # every 6th frame is broken
# A mark no SIRC bit has (600 or 1200 us): the firmware rejects the frame.
BROKEN_MARK = 1800
BROKEN_MARK_INDEX = 4  # the second data mark


def scaled(duration, percent):
    return (duration * percent + NOMINAL_PERCENT // 2) // NOMINAL_PERCENT


def bits_lsb_first(value, count):
    return [(value >> i) & 1 for i in range(count)]


def nec_frame(address, command):
    data = [address, ~address & 0xFF, command, ~command & 0xFF]
    frame = [NEC_HEADER_MARK, -NEC_HEADER_SPACE]
    for byte in data:
        for bit in bits_lsb_first(byte, 8):
            frame += [NEC_MARK, -(NEC_ONE_SPACE if bit else NEC_ZERO_SPACE)]
    return frame + [NEC_MARK]


def nec_hold(address, command, repeats):
    frame = nec_frame(address, command)
    pulses = list(frame)
    gap = NEC_REPEAT_PERIOD - sum(abs(p) for p in frame)
    repeat_gap = NEC_REPEAT_PERIOD - NEC_REPEAT_MARK - NEC_REPEAT_SPACE - NEC_MARK
    for _ in range(repeats):
        pulses += [-gap, NEC_REPEAT_MARK, -NEC_REPEAT_SPACE, NEC_MARK]
        gap = repeat_gap
    return pulses


def sirc_frame(address, command, percent, is_broken):
    bits = bits_lsb_first(command, SIRC_COMMAND_BITS) + bits_lsb_first(address, SIRC_ADDRESS_BITS)
    frame = [SIRC_HEADER_MARK]
    for bit in bits:
        frame += [-SIRC_SPACE, SIRC_ONE_MARK if bit else SIRC_ZERO_MARK]
    if is_broken:
        frame[BROKEN_MARK_INDEX] = BROKEN_MARK
    return [scaled(p, percent) if p > 0 else -scaled(-p, percent) for p in frame]


def sirc_frames(address, command, percent, count, broken_every=0, always_broken=False):
    pulses = []
    period = scaled(SIRC_REPEAT_PERIOD, percent)
    for index in range(count):
        is_broken = always_broken or (broken_every and index % broken_every == broken_every - 1)
        frame = sirc_frame(address, command, percent, is_broken)
        if index:
            pulses.append(-(period - previous_length))
        pulses += frame
        previous_length = sum(abs(p) for p in frame)
    return pulses


def healthy_remote():
    presses = {f"healthy_{c:02x}": nec_frame(HEALTHY_ADDRESS, c) for c in HEALTHY_PRESSES}
    order = [f"healthy_{c:02x}" for c in HEALTHY_PRESSES]
    hold = nec_hold(HEALTHY_ADDRESS, HEALTHY_HOLD_COMMAND, HEALTHY_HOLD_REPEATS)
    return "Healthy remote", presses, order, ("healthy_hold", hold)


def worn_remote():
    presses = {}
    for command in WORN_PRESSES:
        presses[f"worn_{command:02x}"] = sirc_frames(
            WORN_ADDRESS,
            command,
            WORN_SLOW_PERCENT,
            SIRC_FRAMES_PER_PRESS,
            always_broken=command == WORN_BAD_COMMAND,
        )
    order = [f"worn_{c:02x}" for c in WORN_PRESSES]
    hold = sirc_frames(
        WORN_ADDRESS, WORN_HOLD_COMMAND, WORN_SLOW_PERCENT, WORN_HOLD_FRAMES, WORN_HOLD_BROKEN_EVERY
    )
    return "Worn remote", presses, order, ("worn_hold", hold)


def c_array(name, pulses):
    lines = [f"static const int32_t {name}[] = {{"]
    for start in range(0, len(pulses), PULSES_PER_LINE):
        chunk = pulses[start : start + PULSES_PER_LINE]
        lines.append("    " + ", ".join(str(p) for p in chunk) + ",")
    lines.append("};")
    return "\n".join(lines)


def render_c(remotes):
    parts = [
        "/* Generated by tools/make_samples.py. Do not edit by hand.",
        " * The codes are made up and belong to no real remote. */",
        '#include "rd_samples.h"',
        "",
        "#define SAMPLE(array) {(array), sizeof(array) / sizeof((array)[0])}",
        "",
        "/* clang-format off */",
    ]
    for _, presses, _, (hold_name, hold) in remotes:
        for name, pulses in presses.items():
            parts += [c_array(name, pulses), ""]
        parts += [c_array(hold_name, hold), ""]
    parts.append("/* clang-format on */")
    parts.append("")
    for index, (_, _, order, _) in enumerate(remotes):
        parts.append(f"static const RdSample presses_{index}[] = {{")
        for name in order:
            parts.append(f"    SAMPLE({name}),")
        parts += ["};", ""]
    parts.append("static const RdDemoRemote remotes[] = {")
    for index, (title, _, order, (hold_name, _)) in enumerate(remotes):
        parts.append(
            f'    {{"{title}", presses_{index}, {len(order)}, SAMPLE({hold_name})}},'
        )
    parts += [
        "};",
        "",
        "size_t rd_demo_remote_count(void) {",
        "    return sizeof(remotes) / sizeof(remotes[0]);",
        "}",
        "",
        "const RdDemoRemote* rd_demo_remote_get(size_t index) {",
        "    return index < rd_demo_remote_count() ? &remotes[index] : NULL;",
        "}",
        "",
    ]
    return "\n".join(parts)


HEADER = """/* Generated by tools/make_samples.py. Do not edit by hand. */
#pragma once

#include <stddef.h>
#include <stdint.h>

/* Order of the remotes in rd_demo_remote_get. */
typedef enum {
    RdDemoRemoteHealthy,
    RdDemoRemoteWorn,
    RdDemoRemoteCount,
} RdDemoRemoteId;

/* One signal as an IR receiver would deliver it. */
typedef struct {
    const int32_t* pulses; /* microseconds; + is light on, - is light off */
    uint16_t pulse_count;
} RdSample;

/* A made-up remote: some button presses, one at a time, and a 3 second hold. */
typedef struct {
    const char* title;
    const RdSample* presses;
    uint8_t press_count;
    RdSample hold;
} RdDemoRemote;

size_t rd_demo_remote_count(void);
const RdDemoRemote* rd_demo_remote_get(size_t index);
"""


def main():
    remotes = [healthy_remote(), worn_remote()]
    outputs = {OUTPUT_C: render_c(remotes), OUTPUT_H: HEADER}
    if "--check" in sys.argv:
        stale = [p.name for p, text in outputs.items() if p.read_text() != text]
        if stale:
            sys.exit("out of date: " + ", ".join(stale))
        print("samples are current")
        return
    for path, text in outputs.items():
        path.write_text(text, newline="\n")
    print("wrote", ", ".join(p.name for p in outputs))


if __name__ == "__main__":
    main()
