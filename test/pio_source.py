# SPDX-License-Identifier: Apache-2.0
"""Assembles the programs in programs/*.pio for the tests.

adafruit_pioasm takes one .program at a time and doesn't know this chip's one
extension: `crc` as a MOV destination (reserved code 011) or source (reserved
code 100) is the helper CRC. Those lines are assembled with x / null in that
field, then the field is patched.
"""

import re
from pathlib import Path

import adafruit_pioasm

PROGRAM_DIR = Path(__file__).parent.parent / "programs"
CRC_DEST = re.compile(r"^(\s*mov\s+)crc\b")                 # mov crc, <src>
CRC_SRC = re.compile(r"^(\s*mov\s+\w+\s*,\s*[~!:]*)crc\b")  # mov <dst>, [~ or ::]crc


def load(filename):
    """-> {name: dict(words, wrap_target, wrap, labels)}, each assembled as if at address 0."""
    programs = {}
    text = (PROGRAM_DIR / filename).read_text()
    for part in re.split(r"(?m)^(?=\.program\s)", text):
        if not part.startswith(".program"):
            continue
        lines, patches = part.split("\n"), {}
        for number, line in enumerate(lines):
            code = line.split(";")[0]
            if CRC_DEST.match(code):
                lines[number], patches[number] = CRC_DEST.sub(r"\1x", code), (0x00E0, 0x0060)
            elif CRC_SRC.match(code):
                lines[number], patches[number] = CRC_SRC.sub(r"\1null", code), (0x0007, 0x0004)
        program = adafruit_pioasm.Program("\n".join(lines), build_debuginfo=True)
        words = list(program.assembled)
        for index, number in enumerate(program.debuginfo[0]):
            if number in patches:
                mask, value = patches[number]
                words[index] = (words[index] & ~mask) | value
        kwargs = program.pio_kwargs
        programs[part.split()[1]] = dict(words=words, wrap_target=kwargs.get("wrap_target", 0),
                                         wrap=kwargs.get("wrap", len(words) - 1), labels=program.public_labels)
    return programs


def relocate(words, offset):
    """JMP targets are absolute, so a program loaded at `offset` needs them moved (like pio_add_program)."""
    return [(w & ~0x1F) | ((w & 0x1F) + offset) if w >> 13 == 0 else w for w in words]
