#!/usr/bin/env python3
"""Generate MRAs for the TaitoSJ core straight from MAME source. Engine: RodimusCoresMaster_MiSTer/tools/mra_lib.py
(its docstring has the release layout, the ioctl index map and the game-ID block).

Usage:
    gen_mra.py <releases_dir> [set ...]      (no sets: every supported set)
    gen_mra.py --check                       every GAME() in DRIVERS accounted for, every ROM_START parsed
    gen_mra.py --rom-budget                  block-RAM pages the index-0 map touches vs max-game packing

Boards (game-ID byte 0): 1 = Taito SJ (taito/taitosj.cpp), 2 = Round-Up / The Pit family (taito/roundup.cpp),
3 = Chack'n Pop / Mini Vaders (taito/chaknpop.cpp, taito/minivadr.cpp; flags2 [0] = minivadr), 4 = Change Lanes
(taito/changela.cpp), 5 = Return of the Invaders (taito/retofinv.cpp), 6 = Super Speed Race Junior (taito/ssrj.cpp),
7 = Pit & Run / Jump Kun (taito/pitnrun.cpp).

Index 0 (the dispatcher's Shared ROM blocks, address-only load decode):
    0x00000-0x14FFF  packed store (84 KB = the largest set): per set, the board's windows packed in order, each rounded
                     up to 4 KB, base / size in 4 KB pages in the game-ID core bytes (CFG_AT = 84, two bytes per window):
                     Taito SJ:
                       0 maincpu 0x00000-0x07FFF   main Z80 0000-7FFF (bank 0 at 6000-7FFF)
                       1 maincpu 0x0E000-0x0FFFF   main Z80 E000-FFFF
                       2 maincpu 0x10000-0x11FFF   main Z80 6000-7FFF, bank 1 (d50e bit 7)
                       3 audiocpu 0x0000-0x3FFF    sound Z80 0000-3FFF
                       4 gfx 0x0000-0x7FFF         graphics ROM, read by the main Z80 through d404 (EXRHR)
                     Round-Up:
                       0 maincpu 0x00000-0x07FFF   main Z80 0000-7FFF
                       1 audiocpu 0x0000-0x1FFF    sound Z80 0000-1FFF
                     Change Lanes:
                       0 maincpu 0x00000-0x07FFF   main Z80 0000-7FFF
                       1 maincpu 0x0B000-0x0BFFF   main Z80 B000-BFFF
                       2 slope 0x0000-0x0FFF       main Z80 C000-C7FF, memory device 5 (a copy; the video reads its own)
                       3 tree 0x0000-0x07FF        main Z80 C000-C7FF, memory device 4 (a copy; the video reads its own)
                     Return of the Invaders:
                       0 maincpu 0x0000-0x7FFF     main Z80 0000-7FFF
                       1 sub 0x0000-0x7FFF         sub Z80 0000-7FFF
                       2 audiocpu 0x0000-0xFFFF    sound Z80 0000-FFFF
                     Chack'n Pop:
                       0 maincpu 0x0000-0x7FFF     main Z80 0000-7FFF
                       1 maincpu 0xA000-0xBFFF     main Z80 A000-BFFF
                     Super Speed Race Junior:
                       0 maincpu 0x0000-0x7FFF     main Z80 0000-7FFF
                     Pit & Run / Jump Kun:
                       0 maincpu 0x0000-0x7FFF     main Z80 0000-7FFF
                       1 audiocpu 0x0000-0x1FFF    sound Z80 0000-1FFF
                     A window offset past its size reads 00 (MAME's unloaded region bytes).
    0x15000-0x157FF  68705 program -> the mc68705p3's internal EPROM (rom_wr), Taito SJ mcu / kikstart sets
    0x16000-0x167FF  Taito SJ layer priority PROM (256 x 4) / Round-Up colour PROM(s) / Return of the Invaders
                     palette PROMs (red 000, green 100, blue 200) / Chack'n Pop palette PROMs (000, 400) -> one block
    0x18000-0x1AFFF  Round-Up graphics ROM ("gfx", here "vgfx") -> its own block, read by the video
    0x20000-0x30FFF  video ROM store (68 KB = the largest set, two read ports), per board:
                     Change Lanes: obj0 0x00000, tiles 0x08000, tree 0x0C000, obj1 0x0F000, slope 0x10000
                     Return of the Invaders: sprites 0x00000, bgtiles 0x08000, fgtiles 0x0C000, colour lookup low
                     nibble (bootleg: the 8-bit PROM) 0x0E000, high nibble 0x0E800
                     Chack'n Pop: sprites 0x00000, chars 0x04000
                     Super Speed Race Junior: tiles 0x00000 (its colour PROM is not dumped: not loaded)
                     Pit & Run: sprites 0x00000, bgtiles 0x06000, fgtiles 0x0A000, spot 0x0C000
    0x40000-0x7FFFF  Romar Triv question ROMs -> DDR3 (ddr_rom byte port; ROM_OFFCHIP)
Game-ID block: byte 0 variant, 2 core byte = per-set protection / init (DECODE), 3 flags2 = machine config.
  Taito SJ flags2: [0] 68705 fitted, [1] Kick Start map + video, [2] ROT180: the board turns its picture 180 degrees,
  crt_flip on top, [3] IN4 bits 7-4 from the sound CPU.
  Round-Up flags2 [2:0]: 0 roundup, 1 thepit, 2 desertdn, 3 intrepid, 4 dockmanb, 5 theportr, 6 suprmous, 7 rtriv.
  Change Lanes flags2: [0] ROT180 (the dispatcher's flip frame buffer turns the picture, CRT flip on top).
  Return of the Invaders flags2: [0] 68705 fitted, [1] bootleg colour lookup PROM (bl_palette).
  Chack'n Pop / Mini Vaders flags2: [0] Mini Vaders. Super Speed Race Junior: none. Pit & Run: [0] 68705 fitted.
"""
import os
import re
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "RodimusCoresMaster_MiSTer", "tools"))
import mra_lib

PAGE = 0x1000
WINDOWS = [("maincpu", 0x00000, 0x8000), ("maincpu", 0x0E000, 0x2000), ("maincpu", 0x10000, 0x2000),
           ("audiocpu", 0x0000, 0x4000), ("gfx", 0x0000, 0x8000)]
WINDOWS_RU = [("maincpu", 0x00000, 0x8000), ("audiocpu", 0x0000, 0x2000)]
STORE = 0x15000
MCU_AT, PROM_AT, GFX_AT = 0x15000, 0x16000, 0x18000
QUEST_V, QUEST_AT = 0x80000, 0x40000          # questions: virtual placement, final index-0 address (DDR3)
FLAGS2 = {"nomcu": 0x00, "mcu": 0x01, "kikstart": 0x03}
RU = "taito/roundup.cpp"
MV = "taito/minivadr.cpp"
CL = "taito/changela.cpp"
RV = "taito/retofinv.cpp"
CP = "taito/chaknpop.cpp"
CP_REGION = {"sprites": "cp_spr", "chars": "cp_chr", "proms": "cp_prom"}
SS = "taito/ssrj.cpp"
PN = "taito/pitnrun.cpp"
PN_REGION = {"sprites": "pn_spr", "bgtiles": "pn_bg", "fgtiles": "pn_fg", "spot": "pn_spot"}
RV_CFG = {"retofinv": 0x01, "retofinvb1": 0x03, "retofinvb1_nomcu": 0x02, "retofinvb_nomcu": 0x00}
RV_REGION = {"sprites": "rv_spr", "bgtiles": "rv_bg", "fgtiles": "rv_fg", "clut_nlo": "rv_clo", "clut": "rv_clo",
             "clut_nhi": "rv_chi", "palette": "rv_pal", "68705:mcu": "mcu"}
WINDOWS_BY_DRV = {MV: [("maincpu", 0x00000, 0x2000)],
                  CL: [("maincpu", 0x00000, 0x8000), ("maincpu", 0x0B000, 0x1000), ("slope", 0x0000, 0x1000),
                       ("tree", 0x0000, 0x0800)],
                  RV: [("maincpu", 0x00000, 0x8000), ("sub", 0x0000, 0x8000), ("audiocpu", 0x0000, 0x10000)],
                  CP: [("maincpu", 0x00000, 0x8000), ("maincpu", 0x0A000, 0x2000)],
                  SS: [("maincpu", 0x00000, 0x8000)],
                  PN: [("maincpu", 0x00000, 0x8000), ("audiocpu", 0x0000, 0x2000)]}
VS_V, VS_AT = 0xC0000, 0x20000                # video ROM store: virtual placement, final index-0 address
VSTORE = {"obj0": (0x00000, 0x8000), "tiles": (0x08000, 0x4000), "tree": (0x0C000, 0x3000), "obj1": (0x0F000, 0x1000),
          "slope": (0x10000, 0x1000), "rv_spr": (0x00000, 0x8000), "rv_bg": (0x08000, 0x4000),
          "rv_fg": (0x0C000, 0x2000), "rv_clo": (0x0E000, 0x0800), "rv_chi": (0x0E800, 0x0800),
          "cp_spr": (0x00000, 0x4000), "cp_chr": (0x04000, 0x4000), "ss_gfx": (0x00000, 0x6000),
          "pn_spr": (0x00000, 0x6000), "pn_bg": (0x06000, 0x4000), "pn_fg": (0x0A000, 0x2000), "pn_spot": (0x0C000, 0x2000)}
CPU_COPY = {CL: ("slope", "tree")}            # regions the main Z80 also reads: a second copy in the packed store
RU_CFG = {"roundup": 0, "thepit": 1, "desertdn": 2, "intrepid": 3, "dockmanb": 4, "theportr": 5, "suprmous": 6,
          "rtriv": 7}
FIXED = ("bmcu:mcu", "mcu", "proms", "rv_pal", "cp_prom", "vgfx", "questions") + tuple(VSTORE)


class Core(mra_lib.Core):
    RBF = "TaitoSJ"
    DRIVERS = ["taito/taitosj.cpp", RU, MV, CL, RV, CP, SS, PN]
    PER_DRIVER = True
    MACRO_HEADERS = []
    CLK_HZ, FRAME_HZ = 48_000_000, 6_000_000 / (384 * 264)
    ART_NATIVE = (256, 224)
    REGIONS = {"maincpu": (0x20000, 0x12000), "audiocpu": (0x40000, 0x10000), "gfx": (0x50000, 0x8000),
               "sub": (0x60000, 0x8000), "rv_pal": (PROM_AT, 0x300), "cp_prom": (PROM_AT, 0x800),
               "bmcu:mcu": (MCU_AT, 0x800), "proms": (PROM_AT, 0x100), "vgfx": (GFX_AT, 0x3000),
               "questions": (QUEST_V, 0x40000), "mcu": (MCU_AT, 0x800),
               **{r: (VS_V + o, n) for r, (o, n) in VSTORE.items()}}
    IGNORED_REGIONS = {"pal", "plds"}
    ROM_PARALLEL = {"bmcu:mcu": "68705 program: the mc68705p3's own EPROM, fetched by the MCU while both Z80s fetch "
                                "from the packed store",
                    "mcu": "68705 program (Change Lanes, Return of the Invaders): the mc68705p3's own EPROM",
                    "rv_pal": "Return of the Invaders palette PROMs, read every pixel by the video (PROM block)",
                    "cp_prom": "Chack'n Pop palette PROMs, read every pixel by the video (PROM block)",
                    **{r: "video ROM store: read by the video through two ports while the Z80 uses the packed store"
                       for r in VSTORE},
                    "proms": "Taito SJ layer priority PROM / Round-Up colour PROM, read every pixel by the video while "
                             "both Z80s use both ports of the packed store",
                    "vgfx": "Round-Up graphics ROM, read by the video (tiles and sprites) while both Z80s use both ports "
                            "of the packed store"}
    ROM_OFFCHIP = {"questions": "Romar Triv question ROMs (256 KB): DDR3 through ddr_rom's byte port"}
    SUPPORTED = {("nomcu", "init_taitosj"): 1, ("nomcu", "init_spacecr"): 1, ("nomcu", "init_alpine"): 1,
                 ("nomcu", "init_alpinea"): 1, ("nomcu", "init_junglhbr"): 1, ("mcu", "init_taitosj"): 1,
                 ("kikstart", "init_taitosj"): 1,
                 **{(RU, m, "empty_init"): 2 for m in RU_CFG},
                 (MV, "minivadr", "empty_init"): 3, (CP, "chaknpop", "empty_init"): 3, (CL, "changela", "empty_init"): 4,
                 (SS, "ssrj", "empty_init"): 6, (PN, "pitnrun_mcu", "empty_init"): 7, (PN, "pitnrun", "empty_init"): 7,
                 **{(RV, m, "empty_init"): 5 for m in RV_CFG}}
    # MAME MACHINE_NOT_WORKING, same hardware as their working siblings: built (theportr: colours wrong in MAME too)
    WORKING_HERE = {"zaryavos", "theportr"}
    DECODE = {"init_spacecr": (1,), "init_alpine": (2,), "init_alpinea": (3,), "init_junglhbr": (4,)}
    PORTS = [("IN0",), ("IN1",), ("IN2",), ("IN3",), ("IN4",), ("DSW1",), ("DSW2",), ("DSW3",)]
    PORTS_BY_MACHINE = {**{m: [("IN0",), ("IN1",), ("DSW",), ("IN2",)] for m in RU_CFG}, "minivadr": [("INPUTS",)],
                        "changela": [("MCU",), ("IN0",), ("IN1",), ("DSWA",), ("DSWB",), ("DSWC",), ("DSWD",)],
                        **{m: [("P1",), ("P2",), ("SYSTEM",), ("DSW1",), ("DSW2",), ("DSW3",)] for m in RV_CFG},
                        "chaknpop": [("P1",), ("P2",), ("SYSTEM",), ("DSWA",), ("DSWB",), ("DSWC",)],
                        "ssrj": [("IN0",), ("IN2",), ("IN3",)],
                        **{m: [("SYSTEM",), ("INPUTS",), ("COCKTAIL",), ("DSW",), ("TILT",)] for m in ("pitnrun_mcu", "pitnrun")}}
    MAX_DIP_PORTS = 4               # Change Lanes: DSWA-DSWD, all four default bytes in the MRA switches default
    # last boot-time write to each hiscore.dat table, headless MAME frames (the mcu sets and kikstart reboot once through
    # the watchdog and write their table again after it)
    HISCORE_INIT_FRAME = {"spaceskr": 9, "spacecr": 0, "junglek": 8, "piratpet": 8, "alpine": 16, "timetunl": 17,
                          "wwestern": 369, "frontlin": 194, "elevator": 132, "tinstar": 213, "waterski": 0,
                          "bioatack": 2, "sfposeid": 193, "hwrace": 6, "kikstart": 132,
                          # Round-Up board: last table write before a 300-frame quiet gap, or the first frame its start /
                          # end bytes hold (tables in video RAM written through the other mirror), headless MAME 0.289
                          "roundup": 2, "fitter": 2, "fitterbl": 2, "ttfitter": 2, "thepit": 0, "thepitu1": 0,
                          "thepitu2": 0, "thepitj": 0, "thehole": 0, "intrepid": 319, "intrepid2": 392, "intrepidb": 319,
                          "intrepidb2": 319, "intrepidb3": 319, "dockman": 204, "dockmanb": 158, "dockmanc": 158,
                          "portman": 204, "portmanj": 204, "theportr": 2, "suprmous": 195, "funnymou": 195,
                          "machomou": 195, "desertdn": 163,
                          # Return of the Invaders: last boot-time table write = first frame both sentinels hold (MAME 0.289)
                          "retofinv": 49, "retofinvb1": 46, "retofinvb2": 11, "retofinvb3": 11,
                          # Chack'n Pop: first frame both sentinels hold = the last boot-time table write (MAME 0.289)
                          "chaknpop": 29,
                          # Pit & Run: first frame every sentinel holds = the last boot-time table write (MAME 0.289)
                          "pitnrun": 19, "pitnruna": 19, "pitnrunb": 19}
    # Pit & Run clones (no hiscore.dat entry): the parent's table; its sentinels hold in both from frame 19 (MAME 0.289)
    HISCORE_FROM = {"pitnruna": "pitnrun", "pitnrunb": "pitnrun"}
    HISCORE_OWN_FIRST = True        # clones share tables but not boot timing (intrepid / intrepid2, dockman / dockmanb)
    FOUR_PLAYERS = True
    PORT_SLOTS = 8

    def flags2(self, g):
        """Taito SJ [3]: IN4 bits 7-4 read AY IC49 port A (the set's IN4 uses input_port_4_f0_r; the WWEST_INPUT2 sets
        and Kick Start read their port defaults there). Round-Up: the machine config."""
        if g["drv"] == RU:
            return RU_CFG[g["machine"]]
        if g["drv"] == MV:
            return 0x01
        if g["drv"] in (CP, SS):
            return 0x00
        if g["drv"] == PN:
            return 0x01 if g["machine"] == "pitnrun_mcu" else 0x00
        if g["drv"] == CL:
            return 0x01 if g["rot"] == "ROT180" else 0x00
        if g["drv"] == RV:
            return RV_CFG[g["machine"]]
        snd = any(f.get("custom") == "input_port_4_f0_r" for f in self.ports(g).get("IN4", []))
        return FLAGS2[g["machine"]] | (0x04 if g["rot"] == "ROT180" else 0) | (0x08 if snd else 0)

    # Kick Start: MAME's fake GEARP1 / GEARP2 ports (outside the 8 port slots; the board reads them through ext_btn) name
    # buttons 2-4 the three gears; button 1 is the accelerator (driver notes: "button/pedal (accel)")
    BUTTONS_BY_MACHINE = {"kikstart": {1: "Accelerate", 2: "1st Gear", 3: "2nd Gear", 4: "3rd Gear"},
                          "changela": {1: "Accelerate", 2: "Gear Shift"}, "ssrj": {1: "Accelerate"}}

    def driver_src(self, g):
        """Pit & Run: the TILT port's PORT_WRITE_LINE_MEMBER (tilt_w: reset of every device) is behaviour, not an input
        field; the board resets itself on the tilt input."""
        s = super().driver_src(g)
        return re.sub(r"\s*PORT_WRITE_LINE_MEMBER\([^)]*\)\)", "", s) if g["drv"] == PN else s

    def players_text(self, g, n):
        """Super Speed Race Junior: one player; its four start buttons (controls types 2-4) pick the difficulty."""
        return "1" if g["drv"] == SS else super().players_text(g, n)

    def art_zip(self, g):
        """No artwork MRAs for the ROT180 sets (Jungle King family): the master art_mra has no ROT180 layout."""
        return None if g["rot"] == "ROT180" else super().art_zip(g)

    def port_fixup(self, g, ports):
        """piratpet "Skip Next Level" (IPT_OTHER) is the button 2 line of IN0 (P1) / IN1 (P2). Change Lanes: the pedal
        (GAS, steering-wheel mode) and the gear shift toggle (GEAR) are no port slot; the board reads them from IN0 bits
        0 / 1 (no MAME field there; the board returns MAME's read for those bits)."""
        if g["drv"] == CL:
            extra = [dict(f, mask=m, default=m, type=t, player=1) for f in ports["IN0"] if f["kind"] == "input" and f["type"] ==
                     "JOYSTICK_RIGHT" for m, t in ((0x01, "BUTTON1"), (0x02, "BUTTON2"))]
            assert len(extra) == 2, extra
            return dict(ports, IN0=ports["IN0"] + extra)
        if g["drv"] == SS:
            # Super Speed Race Junior: the pedal (IN0 bits 7-5) comes from the top level's ctl_pedal on button 1; the MRA
            # names that button through a field on IN0 bit 4 (no reference field there; the board reads it as 0); the
            # PEDAL field itself is no port slot input
            extra = [dict(f, mask=0x10, default=0x00, type="BUTTON1", player=1) for f in ports["IN0"] if f["kind"] ==
                     "input" and f["type"] == "TILT"]
            assert len(extra) == 1, extra
            return dict(ports, IN0=[f for f in ports["IN0"] if f.get("type") != "PEDAL"] + extra)
        pl = {"IN0": 1, "IN1": 2}
        return {t: [dict(f, type="BUTTON2", player=pl[t]) if t in pl and f["kind"] == "input" and f["type"] == "OTHER"
                    else f for f in fs] for t, fs in ports.items()}

    def pre_place(self, segs, g, variant):
        """Round-Up: its "gfx" region is the video's graphics ROM block ("vgfx"), not Taito SJ's CPU-read gfx window.
        Return of the Invaders: its video regions go to the video ROM store / PROM block under their own names."""
        if g["drv"] == RV:
            return [dict(s, region=RV_REGION.get(s["region"], s["region"])) for s in segs]
        if g["drv"] == CP:
            return [dict(s, region=CP_REGION.get(s["region"], s["region"])) for s in segs]
        if g["drv"] == SS:
            return [dict(s, region="ss_gfx") if s["region"] == "gfx" else s for s in segs if s["region"] != "proms"]
        if g["drv"] == PN:
            return [dict(s, region=PN_REGION.get(s["region"], s["region"])) for s in segs]
        if g["drv"] != RU:
            return segs
        return [dict(s, region="vgfx") if s["region"] == "gfx" else s for s in segs]

    def index0(self, segs, g, variant):
        """virtual REGIONS placement -> the packed store (per-set window bases / sizes as game-ID core bytes)."""
        windows = WINDOWS_RU if g["drv"] == RU else WINDOWS_BY_DRV.get(g["drv"], WINDOWS)
        copies = CPU_COPY.get(g["drv"], ())
        segs = segs + [dict(s, region=s["region"] + ":cpu") for s in segs if s["region"] in copies and
                       any(r == s["region"] and lo <= s["addr"] - self.REGIONS[r][0] < lo + n for r, lo, n in windows)]

        def window(s):
            reg_s = s["region"].removesuffix(":cpu")
            off = s["addr"] - self.REGIONS[reg_s][0]
            for k, (reg, lo, size) in enumerate(windows):
                if reg == reg_s and lo <= off < lo + size:
                    if off + s["len"] > lo + size:
                        raise SystemExit(f'{g["name"]}: {s["name"]} crosses ROM window {k}')
                    return k, off - lo
            raise SystemExit(f'{g["name"]}: {s["name"]} at {s["region"]} {off:#x} is in no ROM window')
        packed = [(s, *window(s)) for s in segs if s["region"] not in FIXED]
        ext = [0] * len(windows)
        for s, k, off in packed:
            ext[k] = max(ext[k], -(-(off + s["len"]) // PAGE) * PAGE)
        base, at = [], 0
        for e in ext:
            base.append(at)
            at += e
        if at > STORE:
            raise SystemExit(f'{g["name"]}: packed ROM {at:#x} > store {STORE:#x}')
        out = [dict(s, addr=base[k] + off) for s, k, off in packed]
        out += [dict(s, addr=s["addr"] - QUEST_V + QUEST_AT) if s["region"] == "questions" else
                dict(s, addr=s["addr"] - VS_V + VS_AT) if s["region"] in VSTORE else s
                for s in segs if s["region"] in FIXED]
        out.sort(key=lambda s: s["addr"])
        tail = []
        for b, e in zip(base, ext):
            tail += [b // PAGE, e // PAGE]
        return out, tail


if __name__ == "__main__":
    Core().main(sys.argv)
