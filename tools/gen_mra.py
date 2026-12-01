#!/usr/bin/env python3
"""Generate MRAs for the TaitoSJ core straight from MAME source. Engine: RodimusCoresMaster_MiSTer/tools/mra_lib.py
(its docstring has the release layout, the ioctl index map and the game-ID block).

Usage:
    gen_mra.py <releases_dir> [set ...]      (no sets: every supported set)
    gen_mra.py --check                       every GAME() in DRIVERS accounted for, every ROM_START parsed
    gen_mra.py --rom-budget                  block-RAM pages the index-0 map touches vs max-game packing

Index 0 (the dispatcher's Shared ROM blocks, address-only load decode):
    0x00000-0x14FFF  packed store (84 KB = the largest set): per set, five windows packed in this order, each rounded
                     up to 4 KB, base / size in 4 KB pages in the game-ID core bytes (CFG_AT = 84, two bytes per window):
                       0 maincpu 0x00000-0x07FFF   main Z80 0000-7FFF (bank 0 at 6000-7FFF)
                       1 maincpu 0x0E000-0x0FFFF   main Z80 E000-FFFF
                       2 maincpu 0x10000-0x11FFF   main Z80 6000-7FFF, bank 1 (d50e bit 7)
                       3 audiocpu 0x0000-0x3FFF    sound Z80 0000-3FFF
                       4 gfx 0x0000-0x7FFF         graphics ROM, read by the main Z80 through d404 (EXRHR)
                     A window offset past its size reads 00 (MAME's unloaded region bytes).
    0x15000-0x157FF  68705 program -> the mc68705p3's internal EPROM (rom_wr), mcu / kikstart sets
    0x16000-0x160FF  layer priority PROM (256 x 4) -> its own block
Game-ID block: byte 0 variant (1 = Taito SJ board), 2 core byte = per-set protection / init (DECODE), 3 flags2 =
machine config ([0] 68705 fitted, [1] Kick Start map + video, [2] ROT180: the board turns its picture 180 degrees,
crt_flip on top, [3] IN4 bits 7-4 from the sound CPU).
"""
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "RodimusCoresMaster_MiSTer", "tools"))
import mra_lib

PAGE = 0x1000
WINDOWS = [("maincpu", 0x00000, 0x8000), ("maincpu", 0x0E000, 0x2000), ("maincpu", 0x10000, 0x2000),
           ("audiocpu", 0x0000, 0x4000), ("gfx", 0x0000, 0x8000)]
STORE = 0x15000
MCU_AT, PROM_AT = 0x15000, 0x16000
FLAGS2 = {"nomcu": 0x00, "mcu": 0x01, "kikstart": 0x03}


class Core(mra_lib.Core):
    RBF = "TaitoSJ"
    DRIVERS = ["taito/taitosj.cpp"]
    MACRO_HEADERS = []
    CLK_HZ, FRAME_HZ = 48_000_000, 6_000_000 / (384 * 264)
    ART_NATIVE = (256, 224)
    REGIONS = {"maincpu": (0x20000, 0x12000), "audiocpu": (0x40000, 0x4000), "gfx": (0x50000, 0x8000),
               "bmcu:mcu": (MCU_AT, 0x800), "proms": (PROM_AT, 0x100)}
    IGNORED_REGIONS = {"pal", "plds"}
    ROM_PARALLEL = {"bmcu:mcu": "68705 program: the mc68705p3's own EPROM, fetched by the MCU while both Z80s fetch "
                                "from the packed store",
                    "proms": "layer priority PROM, read every pixel by the video mixer while both Z80s use both ports "
                             "of the packed store"}
    SUPPORTED = {("nomcu", "init_taitosj"): 1, ("nomcu", "init_spacecr"): 1, ("nomcu", "init_alpine"): 1,
                 ("nomcu", "init_alpinea"): 1, ("nomcu", "init_junglhbr"): 1, ("mcu", "init_taitosj"): 1,
                 ("kikstart", "init_taitosj"): 1}
    DECODE = {"init_spacecr": (1,), "init_alpine": (2,), "init_alpinea": (3,), "init_junglhbr": (4,)}
    PORTS = [("IN0",), ("IN1",), ("IN2",), ("IN3",), ("IN4",), ("DSW1",), ("DSW2",), ("DSW3",)]
    # last boot-time write to each hiscore.dat table, headless MAME frames (the mcu sets and kikstart reboot once through
    # the watchdog and write their table again after it)
    HISCORE_INIT_FRAME = {"spaceskr": 9, "spacecr": 0, "junglek": 8, "piratpet": 8, "alpine": 16, "timetunl": 17,
                          "wwestern": 369, "frontlin": 194, "elevator": 132, "tinstar": 213, "waterski": 0,
                          "bioatack": 2, "sfposeid": 193, "hwrace": 6, "kikstart": 132}
    FOUR_PLAYERS = True
    PORT_SLOTS = 8

    def flags2(self, g):
        """[3]: IN4 bits 7-4 read AY IC49 port A (the set's IN4 uses input_port_4_f0_r; the WWEST_INPUT2 sets and
        Kick Start read their port defaults there)."""
        snd = any(f.get("custom") == "input_port_4_f0_r" for f in self.ports(g).get("IN4", []))
        return FLAGS2[g["machine"]] | (0x04 if g["rot"] == "ROT180" else 0) | (0x08 if snd else 0)

    # Kick Start: MAME's fake GEARP1 / GEARP2 ports (outside the 8 port slots; the board reads them through ext_btn) name
    # buttons 2-4 the three gears; button 1 is the accelerator (driver notes: "button/pedal (accel)")
    BUTTONS_BY_MACHINE = {"kikstart": {1: "Accelerate", 2: "1st Gear", 3: "2nd Gear", 4: "3rd Gear"}}

    def art_zip(self, g):
        """No artwork MRAs for the ROT180 sets (Jungle King family): the master art_mra has no ROT180 layout."""
        return None if g["rot"] == "ROT180" else super().art_zip(g)

    def port_fixup(self, g, ports):
        """piratpet "Skip Next Level" (IPT_OTHER) is the button 2 line of IN0 (P1) / IN1 (P2)."""
        pl = {"IN0": 1, "IN1": 2}
        return {t: [dict(f, type="BUTTON2", player=pl[t]) if t in pl and f["kind"] == "input" and f["type"] == "OTHER"
                    else f for f in fs] for t, fs in ports.items()}

    def index0(self, segs, g, variant):
        """virtual REGIONS placement -> the packed store (per-set window bases / sizes as game-ID core bytes)."""
        def window(s):
            off = s["addr"] - self.REGIONS[s["region"]][0]
            for k, (reg, lo, size) in enumerate(WINDOWS):
                if reg == s["region"] and lo <= off < lo + size:
                    if off + s["len"] > lo + size:
                        raise SystemExit(f'{g["name"]}: {s["name"]} crosses ROM window {k}')
                    return k, off - lo
            raise SystemExit(f'{g["name"]}: {s["name"]} at {s["region"]} {off:#x} is in no ROM window')
        packed = [(s, *window(s)) for s in segs if s["region"] not in ("bmcu:mcu", "proms")]
        ext = [0] * len(WINDOWS)
        for s, k, off in packed:
            ext[k] = max(ext[k], -(-(off + s["len"]) // PAGE) * PAGE)
        base, at = [], 0
        for e in ext:
            base.append(at)
            at += e
        if at > STORE:
            raise SystemExit(f'{g["name"]}: packed ROM {at:#x} > store {STORE:#x}')
        out = [dict(s, addr=base[k] + off) for s, k, off in packed]
        out += [s for s in segs if s["region"] in ("bmcu:mcu", "proms")]
        out.sort(key=lambda s: s["addr"])
        tail = []
        for b, e in zip(base, ext):
            tail += [b // PAGE, e // PAGE]
        return out, tail


if __name__ == "__main__":
    Core().main(sys.argv)
