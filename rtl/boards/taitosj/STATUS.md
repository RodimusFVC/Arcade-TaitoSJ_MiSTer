# Taito SJ board: status

## State

Done: board, sound, mixer, video wiring, AY swap (ay8910sv), fixed mc68705p3 (chips repo md5 2da567a8), MRAs + hiscore,
lockstep against MAME on every config (nomcu, mcu, kikstart), pictures, audio, mutants, gate (passaudit PASS).

## Built

| File | What |
|---|---|
| `taitosj_board.sv` | 48 MHz enables (main Z80 4 MHz p/n, sound Z80 3 MHz p/n, AY 1.5 MHz, 68705 3 MHz, sound IRQ 12 MHz / 327680), watchdog reset (AYs included), video instance (held 24 lines after the core reset so its raster is at line 240 of a frame that began at the reset, MAME's power-on beam; not reset by the watchdog, as MAME's screen), AY wiring, RAM pool + hiscore routing |
| `taitosj_main.sv` | main Z80 map nomcu / mcu / kikstart, ROM windows + bank + gfx ROM port, spacecr / alpine / alpinea / junglhbr, inputs + Kick Start gear latch, watchdog, coin lockout (D50E bit 0 sampled at vblank start, `coin_lock` to the top level), sound latch writes, video registers (kept through a watchdog reset, as MAME's RAM shares), IRQ HOLD_LINE at vblank start, 68705 interface (taitosjsec) |
| `taitosj_sound.sv` | sound Z80 map, latch / semaphores / NMI, periodic IRQ, AY bus, IN4 7-4 latch from IC49's port-A strobe |
| `taitosj_mix.sv` | gains on the ay8910sv outputs: IC53 `ch_val` x 0.15 each, IC51 / IC49 `mix` x 0.5, IC50 `mix` x 1.0, DAC (IC51 port A) x volume ladder (IC51 port B, 8 constant weights) x 0.15, SOUND STOP; shift-adds only, 0 DSP |
| `video/` | the video agent's `taitosj_video` (its STATUS: verilator_local_files/Arcade-TaitoSJ_MiSTer/video/STATUS.md) |
| dispatcher | ay_0..3 = `ay8910sv_fleet` (ay_0 PORTA/B_PINS 1, ay_1..3 MIX3D 1; built-in tables = MAME legacy 1K / single output 1K), RAM pool 9 blocks (block 8 = 256), `ext_btn`, `coin_lock` |
| top level | `ext_btn = {ctl[16:14], ctl[8:6]}`, coin ids 17 / 18 / 23 masked while `coin_lock`, `pause #(8,8,8,48)` |
| `tools/gen_mra.py` | 48 MHz, flags2 [3] (IN4 7-4 from the sound CPU), no artwork MRAs for ROT180 sets, HISCORE_INIT_FRAME (MAME, last boot-time table write) |

## Verification (tools in verilator_local_files/Arcade-TaitoSJ_MiSTer: `mame/run.sh` + `mame/lua/tsj_trace.lua`,
`tools/cmp_trace.py`, `cmp_pix.py`, `audio_cmp.py`, `dac_cmp.py`, `mutants.py`)

Frame numbers = MAME `frame_number()` (counts vblank ends). Harness press frame = MAME press frame + 1. MAME
`screen:pixels()` at frame_done n = harness snapshot frame n. Sim runs from `verilator/`.

- Lockstep, 600 frames, coin 300 / start 360, every nomcu init: junglek, alpine, alpinea, spacecr, junglehbr, timetunl,
  waterski, bioatack (+ junglek 900 frames): main bus identical for 73 k-448 k accesses until either an IX / IY /
  A power-on value (T80 00, MAME FF) or the vblank IRQ taken one instruction later in a wait loop; per-frame register
  write counts identical on every set and frame; char / tile / column scroll / sprite / palette RAM identical at 300 and
  600 on all eight; AY register streams identical (data of the first 5001 write = power-on A).
- Pictures: junglek, alpine, alpinea, spacecr, junglehbr, timetunl, waterski, bioatack at frames 100-600: 48 / 48
  pixel-identical (ROT180 compared turned back). mcu sets: below.
- Audio (MAME -wavwrite, 1-15 s, coin 300 / start 360, AC RMS level difference): jt49 + the first mixer: junglek -0.39 dB,
  alpine -5.24 dB, waterski +1.76 dB; ay8910sv + gains from MAME: junglek +0.27 dB, alpine +0.03 dB, waterski +0.01 dB
  (DC 9146.7 / 9146.6, 10074 / 10076, 7002 / 7008). DAC data / volume values = MAME's port callbacks derived from its AY
  register stream: junglek 205,899 / 184,828, waterski 182,518 / 181,060 identical.
- Collisions: a frame where the game moves sprites parked in the off-screen bands during vblank reads different
  D400-D403 (alpine 309, alpinea 303): MAME evaluates the whole plane at vblank start after those writes, the video
  module evaluates plane lines 240-255 / 0-15 on raster 247-14 while the game writes. Visible-area collisions match.
- Space Cruiser, 3040 frames attract: 147,139 register writes identical in order; D48B protection reads FF / 00 at frames
  2993 / 2994 as MAME (within 0.6 us).
- Mutants (`tools/mutants.py` in the work folder; each = a copy of the sources with one edit, run on a set that exercises
  it, caught when its trace / RAM dumps / WAV / snapshots differ from the unmutated run): 45 / 45, covering the main map,
  protections, banking, gfx ROM port, inputs / lockout / IN4, collision read / clear, video registers, watchdog,
  68705 interface, sound latch / semaphore / NMI / IRQ, AY wiring and clock, mixer gains and the DAC. Logic no game
  exercises in the traced windows (latch bit-7 clear, NMI enable) is caught by the directed test `verilator/snd/`
  (`make OBJ=<dir> && <dir>/Vtb_snd`: 23 checks of the latch / semaphore / NMI / IRQ handlers). Equivalent forms replaced:
  the AY read code (ay8910sv's dout does not depend on it), coins pressed while locked (games lock only at boot, before
  reading coins), IN4 sound flag forced on (the sets without it never send a nonzero nibble or idle those bits at 1).
- Hiscore init frames: spaceskr 9, spacecr 0, junglek family 8, piratpet 8, alpine 16, timetunl 17, wwestern 369,
  frontlin 194, elevator 132, tinstar 213, waterski 0, bioatack 2, sfposeid 193, hwrace 6, kikstart 132 (no entry:
  junglekj2a, adcanoe, frontlina). The mcu sets reboot in the same frame as MAME with the fixed 68705 (per-frame 68705
  events identical on elevator / tinstar / kikstart).

## MCU sets (fixed mc68705p3, 600 frames, coin 300 / start 360)

| Set | Main bus (30 frames) | 68705 timer / vector / register events | 68705 strobes | MCU accesses to Z80 RAM | Pictures |
|---|---|---|---|---|---|
| tinstar | 475,734 identical | 2,965 identical, per frame too | 784 identical | - | 6 / 6 |
| kikstart | 423,221 identical | 2,137 identical | 850 identical | - | 6 / 6 |
| elevator | to #37,870 (push of a power-on register) | 3,397 identical | 861 identical | - | 6 / 6 |
| frontlin | from #3 (`LD (8801),A` with power-on A; ignored in LATCH mode) | to #3,587 (frame 413: timer and host /IRQ serviced in the other order) | 5,426 identical | 1,618 identical | 4 / 6 (200: the sim one frame late in the post-reboot screen build-up; 600: 158 px) |
| sfposeid | to #90,167 (IX / IY power-on push) | per-frame differences from frame 176 (reboot area) | 4 frames differ | - | 5 / 6 (300: 64 px) |

Elevator / frontlin register writes in identical order (frontlin all 79,197); the rest is Z80 / MCU interleave timing
(MAME runs the 68705 in quanta with perfect_quantum after host accesses): status polls that see the MCU's 68LRD earlier
or later, one more or less wait-loop iteration. Both MAME and the sim reboot elevator / frontlin / tinstar / sfposeid /
kikstart once through the watchdog after the first exchange, as MAME does.

## Open differences from MAME

- Coins: lockout masks coin ids at the top level (MAME blocks coin fields); same frame granularity.
- Character RAM reads return 0 (MAME has no read handler).
- IC50 RC filter not modelled (MAME neither).
- Z80 power-on registers (T80) and the IRQ-acceptance instruction boundary differ from MAME's Z80 (CPU chip).
- Collision evaluation timing of the off-screen bands (above, video module).
- Z80 / 68705 interleave (above) on the mcu sets.
- Owner-pending: Kick Start buttons 3-4 naming in the MRA; IN4 bits 7-4 follow MAME per set (flags2 [3]).
