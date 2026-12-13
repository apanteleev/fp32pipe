# Link Protocol (v1, binary)

The UART link (board J4, **115200 8N1**) carries **values, not text**: a
fixed 11-byte request in, a fixed 7-byte response out, little-endian
32-bit words. There are no start/length/escape bytes — the receive path is a
byte counter + a checksum register, and the send path is a 7-byte register
streamed through the `uart_tx` handshake.

Design rules:

- **Strict lockstep.** The host sends one 11-byte request and reads exactly
  one 7-byte response. *Every* request — corrupted or not — produces exactly
  one response (a corrupted one just gets `BAD_CHK`), so the host's
  send-11 / read-7 discipline can never drift: there is no resync logic to
  write. The host must never send before reading the response it expects
  (a violation is answered `BUSY` — a host bug, not a hardware fault).
- **Checksum, not framing, is the integrity mechanism.** `chk` is the
  **8-bit sum (mod 256)** of all preceding bytes. A sum (not XOR) also
  detects duplicated and swapped bytes (XOR can't: `x^x = 0` and XOR is
  commutative) — byte-level glitches are the realistic failure mode.
  Checksum is detection, not correction: a bad frame is reported and the
  operation is re-issued (a bad `WROW_ADD`/`WROW_MUL` is simply re-sent — the pointer held;
  a failed `EXEC` aborts that run and the buffer persists for a re-`EXEC`).
- **Every RX byte belongs to a binary frame** — there is no ASCII path to
  demux. A stray byte just becomes the `cmd` of a malformed request and is
  answered `BAD_CMD`/`BAD_CHK`; lockstep keeps the host in sync afterward.

## Request — 11 bytes

| bytes | role |
|---|---|
| 0 | `cmd` — the command code (table below) |
| 1–4 | `a[31:0]`, little-endian — operand 1 (for `EXEC`: the **start** index) |
| 5–8 | `b[31:0]`, little-endian — operand 2 (for `EXEC`: the **count**) |
| 9 | three packed fields — bits `[3:0]` `ex[3:0]` input exception flags; bits `[5:4]` `mode[1:0]` rounding mode (0 RNE, 1 RUP, 2 RDN, 3 RTZ); bits `[7:6]` `op[1:0]` operation — on a `WROW_ADD` (adder) row: the `fpu_add` code verbatim (0 ADD, 1 SUB, 2 MIN, 3 MAX); on a `WROW_MUL` row: ignored, send 0 |
| 10 | `chk` — 8-bit sum (mod 256) of bytes 0–9 |

The DUT latches `mode` with the operands (IBUF stage) and pipelines it to the
last-stage rounder, so the mode travels with the vector — rows can be fed
back-to-back in any order. The row's **unit is selected by the command**:
`WROW_ADD` rows go to `fpu_add` (byte 9's `op` = the `fpu_add` code: 0 ADD,
1 SUB, 2 MIN, 3 MAX); `WROW_MUL` rows go to `fpu_mul` (byte 9's `op` is
ignored, send 0). SUB is the native adder op — `fpu_add` inverts op2's sign
bit at its input, so the host sends `b` unmodified (`ref_model.fsub` =
`fadd(a, b ^ sign)`).

Bytes 1–9 are **exactly one row of the row RAM** — the `WROW_ADD` /
`WROW_MUL` frame *is* the row, there is no separate row format:

```
row[72]    = unit bit: 1 = MUL row (WROW_MUL), 0 = adder row (WROW_ADD)
row[71:40] = a[31:0]        row[39:8] = b[31:0]      row[7:0] = byte 9
```

The RAM is `ROWS` deep (default 64; the sim uses 8), the write pointer wraps
mod `ROWS`.

## Response — 7 bytes

| bytes | role |
|---|---|
| 0 | `status` — 0x00 OK · 0x01 BAD_CHK · 0x02 BAD_CMD · 0x03 BUSY · 0x04 DONE |
| 1–4 | `res[31:0]`, little-endian — command-dependent (see below) |
| 5 | `flg[3:0]` output exception flags (low nibble; high nibble 0) |
| 6 | `chk` — 8-bit sum (mod 256) of bytes 0–5 |

## Commands

| cmd | name | payload | response |
|---|---|---|---|
| `0x00` | PING | `a`, `b` arbitrary | `OK`, `res = a ^ b`, `flg = 0`. Depends on **both** operands, so a full 32-bit data path is exercised in each direction. The liveness probe. |
| `0x06` | SNAP | ignored | `OK`, the **current** DUT outputs (`res_out`/`exceptions_out` of the last-used unit). 0/0 after a hard reset (the DUTs have no reset; replay's post-reset idle-row flush converges their pipelines); after an `EXEC`, the held LAST row's result — the idle-hold contract made host-observable: `WROW_ADD`/`WROW_MUL` → EXEC {r,1} → R, SNAP → R, SNAP → R. |
| `0x07` | RESET | ignored | `OK`, `res` = the command counter **before** the clear, then counter ← 0 (the RESET itself is not counted). A machine-readable readout of the 7-seg value. |
| `0x09` | WCLR | ignored | `OK`, `res` = the write pointer **before** the clear, then pointer ← 0. Touches nothing else — in particular the command counter keeps running through the whole suite. |
| `0x10` | WROW_ADD | bytes 1–9 = one **adder** row (`a`, `b`, `ex·mode·op` with `op` = the `fpu_add` code: 0 ADD, 1 SUB, 2 MIN, 3 MAX) | `OK`, `res` = the address written; pointer advances (wraps mod `ROWS`). A `BAD_CHK` row is **not written and the pointer does not advance** — the host re-sends that one row. |
| `0x12` | WROW_MUL | bytes 1–9 = one **MUL** row (`a`, `b`, `ex·mode`; byte 9's `op` field is 0 and ignored) | Same as `WROW_ADD` — the two commands share the write port and pointer; the command alone selects the unit (stored as the row's `row[72]` bit). |
| `0x11` | EXEC | `a` = start, `b` = count, `ex` = 0; requires `1 ≤ count` and `start + count ≤ ROWS` | The response **is the stream**: exactly `count` result frames (`OK`), in order, then ONE `DONE` (`res` = the count streamed) — no leading ACK (the first result frame is the acceptance signal). A range violation answers a single `BAD_CMD` and streams nothing. |
| `0x01`–`0x05` | — retired — | — | `BAD_CMD`. The old single-shot `MUL` (0x01) and its neighbors are retired: the row-RAM path is the only path, so nothing can mask a regression. |
| `0x08` | — undefined — | — | `BAD_CMD`. Deliberately left undefined as the link test's `BAD_CMD` probe. |
| other | — | — | `BAD_CMD`, `res[7:0]` = the offending `cmd`. |
| (any `cmd`) | bad checksum | — | `BAD_CHK`, payload zeroed. Checked **before** `cmd`, so a corrupted `WROW_ADD`/`WROW_MUL` never reaches the write port. |

`BUSY` (0x03) is the defensive answer to a request that completes while a
response is still in flight. Over real UART framing it is unreachable for
single-frame commands — a request takes ~955 µs to arrive on the wire, longer
than the ~608 µs a response takes to send — but it **is** reachable while an
`EXEC` stream is in flight: such a request is queued and served only
**after** the `DONE` frame, so the result frames stay contiguous. (Verified
in sim, `tb_link`.)

## Command counter (on-board monitor)

A 16-bit counter in `link.v` (`cmd_cnt`), shown as 4 hex digits on the
7-segment display (`seg7.v`, 250 Hz, active-LOW, `an[0]` = rightmost digit):

- **+1 for every request answered OK** — PING, SNAP, WCLR, WROW_ADD, WROW_MUL, EXEC.
  `BAD_CHK`/`BAD_CMD`/`BUSY` do **not** count. An `EXEC` counts **once**
  (its streamed result frames are not requests).
- **WCLR does not clear it** (WCLR resets only the write pointer), so it
  keeps running through the whole suite — during a slow run the display
  climbs `0000 → 09D4` and you can watch the test advance.
- **RESET** (0x07) reads it back in `res` and clears it; BTNC (hard reset)
  clears it too. Wraps mod 2¹⁶. The display is dark while reset is held.

The suites verify it over the wire (e.g. `ram-test` ends with RESET reading
84; `mul-fast` 200; `add-fast` 266; the 20k-row fuzz 20626 = 312×66 + 34).

## Robustness notes

- **The RX collector counts every delivered frame — framing errors
  included** — so the 11→7 invariant holds under any line condition; a
  framing-glitched byte simply lands as a wrong value and the checksum
  rejects it.
- **Phase-offset desync** (observed): bytes delivered at a mismatched baud
  leave the RX collector's 11-byte phase offset — afterwards every
  well-formed request is read rotated and answered `BAD_CHK`, forever.
  The 11→7 invariant still holds (one 7-byte response per 11 received
  bytes), so the host stays in accounting-sync even while every frame is
  bad. Recovery: BTNC, or `host/realign.py` (each 12-byte "stray+PING"
  probe shifts the offset by +1 mod 11 and succeeds exactly when the
  offset is 10). **Never send at a mismatched baud** — the board speaks
  115200 only.
- **FTDI stray byte** on port (re)open: becomes the `cmd` of a malformed
  request → `BAD_CMD`/`BAD_CHK`; the next PING is clean.

## Implementation map

Where the constants this document specifies are defined. Paths are relative
to `hw/`; `..` is the repo root.

| concept | Verilog (device) | Python (host) |
|---|---|---|
| `cmd` codes | `defines.v` (this dir) — `CMD_PING` … `CMD_WROW_MUL`, consumed by `rtl/link.v` | `host/link.py` — `CMD_*` |
| `status` codes | `defines.v` (this dir) — `ST_OK` … `ST_DONE`, consumed by `rtl/link.v` + `rtl/replay.v` | `host/link.py` — `ST_*` |
| request framing, byte 9 packing (`ex`·`mode`·`op`) | `rtl/link.v` — 11-byte collector + decode | `host/link.py` — `pack_request()` |
| checksum | `rtl/link.v` — `chk_run` (request, per-byte running sum) + the response adder | `host/link.py` — `bchk()` |
| row format, `ROWS` | `rtl/replay.v`, `rtl/hw_top.v` (`ROWS` parameter, default 64) | `host/link.py` — `ROWS`, `--rows` |
| capture timing | `rtl/replay.v` — `PIPE_STAGES = 6` (7-edge flight: `fpu_add` is 7 stages, `fpu_mul` 6 + one pad register in `rtl/hw_top.v`) | — (asserted in `test/tb_link.v`) |
| `op` codes (ADD/SUB/MIN/MAX) | `../rtl/defines.v` — `FPADD_ADD` / `FPADD_SUB` / `FPADD_MIN` / `FPADD_MAX` | `host/fpu.py` — the suite rows (`OP_SUB` … `OP_MAX`) |
| rounding-mode codes | `../rtl/defines.v` — `FP_ROUND_TIES_TO_EVEN` … `FP_ROUND_TOWARDS_ZERO` | `../test/ref_model.py` — `RNE` / `RUP` / `RDN` / `RTZ` |
| exception-flag bits (`flg`) | `../rtl/defines.v` — `FP_EXCEPTIONS_*` | `../test/ref_model.py` — the flags returned by `fmul()` / `compute()` |
| golden model (host-side compare) | — | `../test/ref_model.py` — `fmul()`, `compute()` |
| sim-side protocol checks | `test/tb_link.v` (unit), `test/tb_hw_top.v` (e2e) | — |
| shared Verilog constants (one spelling, device + sim) | `defines.v` (this dir) — backticked `` `CMD_* `` / `` `ST_* `` / `` `MODE_* `` / `` `OP_* `` / `` `EX_* ``; consumed by `rtl/link.v`, `rtl/replay.v` and both TBs | — |
