# RP2040 <-> Iota serial protocol

Reference for the C firmware (pico-sdk: core 0 = I2C + USB CDC, core 1 =
Lighthouse capture/solve later). The Python model is `rp2040_bridge/simulator.py`
and the Python codec is `rp2040_bridge/protocol.py`; the tests there are the
conformance suite. All integers are little-endian.

## Transport and framing

USB CDC (`/dev/ttyACM0`, baudrate irrelevant). One frame on the wire:

    COBS(packet) + 0x00

    packet = type u8 | seq u8 | payload | crc16 u16

- COBS: standard Consistent Overhead Byte Stuffing (max block 254 data bytes,
  code 0xFF = 254 bytes with no implied zero). The 0x00 delimiter ends a frame.
- CRC16-CCITT: poly 0x1021, init 0xFFFF, no reflection, no final xor, computed
  over `type + seq + payload`, stored low byte first. (`"123456789"` -> 0x29B1.)
- Receiver: accumulate bytes until 0x00; empty frames are ignored; a frame that
  fails COBS, CRC, type or length checks is dropped (count it) and decoding
  resumes at the next 0x00. Cap frame length at 1024 bytes.
- `seq` is a per-sender counter (wraps at 256). ACK echoes the host's `seq`.

## Host -> RP2040

| type | name | payload |
|---|---|---|
| 0x01 | CONFIG | `n u8`, n x (`id u8, port u8, pin u8`) pumps; `m u8`, m x (`channel u8, min_us u16, max_us u16`) PWM; `cord_pin u8, cord_pulled_level u8, cord_debounce_ms u16`; `match_total_ms u32` |
| 0x02 | PUMP | `id u8, on u8` |
| 0x03 | PWM | `channel u8, pulse_us u16` (0 = output off) |
| 0x04 | HEARTBEAT | empty, every 100 ms |
| 0x05 | MATCH_START | `elapsed_ms u32`: time already elapsed since the match start, per the host's game_state_manager |
| 0x06 | MATCH_RESET | empty |

`config_hash` = `zlib.crc32` (the standard CRC-32) of the CONFIG **payload**
bytes (without type/seq/crc). The firmware computes it over the payload it
received and reports it in every STATUS (0 when never configured). The host
resends CONFIG every 0.5 s until the reported hash matches its own, so a reboot
of the board is repaired automatically. Pump ids and PWM channels are 0..15
(they index 16-bit masks). Pump `port` 0/1 = MCP23017 GPIOA/GPIOB, `pin` 0..7.

## RP2040 -> Host

| type | name | payload |
|---|---|---|
| 0x81 | STATUS (50 Hz) | `uptime_us u64`, `flags u8` (bit0 power_on = safety button released, bit1 cord_inserted, bit2 match_timer_running), `pump_mask u16` (bit = pump id), `pwm_on_mask u16` (bit = channel), `i2c_errors u16`, `config_hash u32` |
| 0x82 | EVENT | `uptime_us u64`, `kind u8`, `value u16` |
| 0x83 | POSE | `uptime_us u64` (capture time), `x f32, y f32, yaw f32` (map frame, m / rad), `quality f32` (0..1), `bases u8`, `residual_m f32` |
| 0x84 | ACK | `acked_seq u8, ok u8` |
| 0x85 | LOG | utf-8 text (no terminator) |

EVENT kinds: 1 cord_pulled, 2 cord_inserted, 3 power_cut, 4 power_restored,
5 i2c_fault, 6 match_timer_pumps_off (`value` = pump_mask that was cleared).
`uptime_us` is the microsecond time since boot, taken at the moment the event
or pose was captured (not when it is sent). The host maps it to its own clock
with the minimum (receive time - uptime) over a 10 s window.

Every PUMP, PWM and CONFIG gets exactly one ACK. When the firmware refuses a
command it sends ACK `ok=0` followed by a LOG with a short reason (`pump 7:
unknown id`, `pump 1: no power`, `pwm 0: pulse 100 out of range`). Refused:
unknown id/channel (not in CONFIG, or not configured yet), output ON while power
is off, PWM pulse outside the channel's CONFIG limits, unexpected packet type.
Switching an output off is always accepted. MATCH_START / MATCH_RESET get no ACK
(STATUS bit2 shows the timer).

## Firmware behaviour

- **Power state.** The safety button cuts power to pumps, arms and motors in
  hardware; software has no safety role. The firmware reads the button pin and
  reports `power_on`. On a power-cut edge it clears all its pump outputs (MCP23017
  latch) and all PWM outputs (PCA9685 channels fully off) and sends EVENT
  power_cut. On release it sends EVENT power_restored and leaves every output
  **off** (nothing re-energizes by itself). While power is off, PUMP on / PWM
  with a non-zero pulse are refused (ACK ok=0 + LOG). This is a clean state for
  the host reset, not a safety feature.
- **USB link loss.** If no HEARTBEAT arrives for 0.5 s the firmware **holds** all
  outputs (boxes must not drop) and sends LOG once; it logs again when
  heartbeats resume. STATUS keeps being produced if USB still works.
- **Match timer** (pump cut at `match_total_ms`, independent of the host once
  started). Started by MATCH_START: deadline = now + (`match_total_ms` -
  `elapsed_ms`), replacing any running timer; the host is the authority, so
  matches started without the cord (GUI button, `/game/start_match`) work.
  Fallback for a dead Iota: the start-cord pull edge (after `cord_debounce_ms`;
  pin level equal to `cord_pulled_level` means pulled) sends EVENT cord_pulled
  and starts the timer if none is running. Inserting the cord cancels the timer,
  MATCH_RESET stops/clears it. While it runs flag bit2 is set. At the deadline
  it turns **all pumps off once** (EVENT match_timer_pumps_off), clears bit2, and
  that is all: no lock, later PUMP ON commands are accepted normally.
  The bridge sends MATCH_START when `/game/phase` goes from SETUP/FINISHED to a
  running phase (with `elapsed_ms` from `/game/match_time`, clamped >= 0; also
  after a reconnect/reboot once CONFIG is back), MATCH_RESET on entering SETUP.
- **PWM.** PCA9685 at 0x40, 50 Hz; a PWM command sets the channel pulse width
  in microseconds (ticks = pulse_us / 20000 * 4096); 0 = channel full off.
- **Pumps.** MCP23017 at 0x20, pins as outputs, one pin per pump, shadowed latch.
- **I2C errors** increment `i2c_errors` and send EVENT i2c_fault.
- **STATUS** every 20 ms; **POSE** whenever a new Lighthouse solution exists.
