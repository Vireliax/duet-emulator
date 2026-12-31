# Game Card hardware (Milestone 9)

This document is the reference for Duet's platform-neutral Game Card controller, cartridge/ROM abstraction, KEY1/KEY2 encryption, timing, interrupts, DMA integration, and save-memory plan. The implementation lives in `native/include/duet/cart/` and `native/src/cart/`; `SystemBus` maps its registers and `Machine` ticks it on the shared master clock.

Duet bundles no ROMs, BIOS images, key tables, or firmware. Every cartridge and key table is supplied at runtime by the host.

## Clean-room scope

The behavior is implemented from public Nintendo DS hardware documentation (principally GBATEK's DS Cartridge sections, including the KEY1/KEY2 descriptions and command tables) and exercised with synthetic ROM images and independently generated cipher/stream vectors. Other emulators were used only as behavioral reference for documented hardware questions, not as a source to copy code or as proof of hardware accuracy.

## Cartridge abstraction

`duet::cart::Cartridge` is the storage-side interface:

- `size()` returns the readable ROM size in bytes.
- `readByte(offset)` returns the byte at `offset`, or `0xFF` outside `[0, size())`.
- `chipId()` returns the four-byte header chip ID at ROM offset `0x60` in little-endian order, or `0xFFFFFFFF` when the image lacks a complete header.
- `reset()` resets cartridge-side protocol state without erasing save data.
- `backupMemory()` optionally exposes an SPI save chip.

`duet::cart::RomImage` is a non-owning view over caller-provided bytes. Setting an image copies no ROM data. A null pointer, zero size, or size larger than the 32-bit ROM address space clears the view rather than storing a partial image. The caller must keep the bytes alive while the view is mounted.

Storage stays in the cartridge and hardware state (registers, timing, transfer FIFO, ownership, encryption) stays in `GameCardController`. Future save-memory chips attach through `BackupMemory` without changing the controller or register model.

Typical host mounting through a `Machine`:

```cpp
std::vector<std::uint8_t> rom = loadUserSuppliedRom();
duet::cart::RomImage image;
image.setImage(rom.data(), rom.size());
machine.gameCard().mount(&image);      // non-owning; image must outlive the mount
// machine.gameCard().unmount();
```

`mountRom(data, size)` is a convenience wrapper that keeps a non-owning `RomImage` view inside the controller and returns `false` without changing the slot for an empty, null, or oversized image.

## Register map and access rules

The controller exposes two private CPU register banks (slot 0 = ARM9, slot 1 = ARM7). `SystemBus` accepts only the native widths below; other widths miss and fall through to the ordinary unmapped/bus path.

| Address | Register | Width | CPUs | Behavior |
|---|---|---|---|---|
| `0x040001A0` | `AUXSPICNT` | 16-bit (plus byte lanes at `+0`/`+1`) | per CPU | Stored mask `0xE043`; bit 7 is live SPI-busy status. Byte reads/writes access one byte of the same 16-bit register; a byte write merges with the other byte before the mask and SPI side effects apply. 32-bit accesses are rejected. |
| `0x040001A2` | `AUXSPIDATA` | 8-bit | per CPU | SPI data latch; reading returns the last completed received byte. |
| `0x040001A4` | `ROMCTRL` | 32-bit | per CPU | Stored mask `0x7F7F7FFF`; see bit details below. |
| `0x040001A8-0x040001AF` | `CARD_COMMAND[0..7]` | 8-bit each | per CPU | Write-only command bytes; reads return zero. |
| `0x040001B0` / `0x040001B4` | KEY2 seed 0/1 low | 32-bit | per CPU | Seed low words. |
| `0x040001B8` / `0x040001BA` | KEY2 seed 0/1 high | 16-bit | per CPU | Only bits 0-6 are stored (39-bit seeds). |
| `0x04000204` | `EXMEMCNT` | 16-bit | both CPUs | Reset `0x6000`; local low bits per CPU, upper shared bits owned by ARM9. |
| `0x04100010` | Game Card data port | 32-bit | per CPU | Two-word FIFO pop; reads `0xFFFFFFFF` when inactive, empty, or not owned. Writes are accepted and ignored. |

### AUXSPICNT, AUXSPIDATA, and SPI transport

- `AUXSPICNT` stores `value & 0xE043` (`enable` bit 15, transfer-IRQ enable bit 14, SPI mode bit 13, CS hold bit 6, baud bits 0-1). Bit 7 reads set while an SPI byte transfer is in progress and is not writable. Byte accesses at `0x040001A0` (low byte) and `0x040001A1` (high byte) read/write the corresponding half of the same per-CPU register; the high-byte write used by HeartGold's card setup (`0xC0` to `+1`) updates bits 8-15 and preserves the low byte. 32-bit accesses to AUXSPICNT remain rejected.
- An `AUXSPIDATA` write starts a byte transfer only for the CPU that owns the card, with the slot enabled and in SPI mode (bit 13 set), and only when no SPI byte is already in progress. The byte duration is `64 << baud` master cycles. On completion the selected `BackupMemory` exchanges one byte through `transfer()`; if no cartridge or backup chip is mounted the received byte is `0xFF`.
- While CS hold (bit 6) is set, the first completed byte selects the backup chip and it stays selected across later bytes. Clearing CS hold after a transfer deselects it. Disabling the slot, leaving SPI mode on the owning CPU, losing card ownership, resetting, mounting, or unmounting cancels a pending SPI byte and deselects a held chip.

### ROMCTRL

`ROMCTRL` stores writes under mask `0x7F7F7FFF` and layers live/sticky bits on reads:

- Bits 0-12: `gap1` byte-clock delay.
- Bit 13: KEY2 data output mode, as implemented by this emulator: set makes KEY2 responses visible to the CPU as plaintext; clear returns the KEY2-encrypted stream. (GBATEK labels this bit as enabling KEY2 encryption for data; see "Accuracy limitations".)
- Bits 16-21: `gap2` byte-clock delay inserted after each 0x200-byte boundary.
- Bit 22: KEY2 command mode. Set means the eight CPU-written command bytes are plaintext; clear means they are XORed with the KEY2 stream to recover the command.
- Bit 23 (read-only): data FIFO is non-empty (DRQ/ready status).
- Bits 24-26: block length `N`. `N = 0` is a zero-length transfer; `N = 1..6` transfers `0x100 << N` bytes (0x200..0x4000); `N = 7` transfers 4 bytes.
- Bit 27: byte clock select (`0` = 5 master cycles per byte, `1` = 8).
- Bit 28: 1T-ROM / gap-clock timing, not modeled.
- Bit 29: RESB release. Sticky once written set; start gating requires it.
- Bit 30: write transfer (WR). WR=1 is unsupported: the transfer completes deterministically at `cmdDelay` with no data and no command-side effect.
- Bit 31: start request and live busy flag. Writing 1 while the card is idle, slot-enabled, ROM mode (bit 13 clear), RESB released, and owned starts a transfer; reading returns 1 while a transfer owned by this slot is active. This is request-level gating rather than an edge detector.

### EXMEMCNT and ownership

`EXMEMCNT` resets to `0x6000`. ARM9 writes use `(value & 0x88FF) | 0x6000` and update the shared upper bits for both CPU views; ARM7 writes affect only local bits 0-6. Bit 11 selects the card owner (`0` = ARM9, `1` = ARM7).

Both CPUs still have private copies of `AUXSPICNT`, `AUXSPIDATA`, `ROMCTRL`, command bytes, and seeds. A CPU that does not own the card keeps its private register values, but its SPI data writes and seed-apply writes are ignored, its ROMCTRL start cannot run, and its data port reads return `0xFFFFFFFF`. Changing bit 11 cancels any active transfer and SPI operation without raising completion IRQ 19.

## Command protocol

Unencrypted commands are decoded from the eight command bytes while the controller is in the unencrypted phase:

| Opcode | Behavior |
|---|---|
| `9F` | HIGH-Z response (`0xFF`) with no state change. |
| `00` | Header-region read. Address is command bytes 1-4 big-endian; response byte `i` is ROM byte `(address + i) & 0xFFF`, or `0xFF` outside the image. |
| `90` | Chip ID read. The four-byte `chipId()` repeats little-endian every four bytes. |
| `3C` | Enter KEY1 mode. With a loaded key table, builds the KEY1 schedule from the header gamecode (little-endian word at `0x0C`). Response is the KEY1 dummy stream. |
| `3D`, `3E`, `A0`, debug, and any other opcode | Unsupported DSi/3DS/debug/unknown command: returns `0xFF` with no state change. |

No cartridge mounted gives a HIGH-Z response.

### KEY1

A user-supplied key table must be exactly `0x1048` bytes: 18 P-array words followed by four 256-word S boxes, decoded as little-endian 32-bit words. It is loaded through `loadKeyTable(data, size)`; `clearKeyTable()` removes it. It is retained across `reset()` and mounting.

The key schedule follows the documented Blowfish-like NDS variant:

1. Copy the raw table into the working schedule.
2. Form the three-word keycode `{idcode, idcode / 2, idcode * 2}` from the gamecode word.
3. Apply `apply_keycode` twice with modulo 2: encrypt the high pair and low pair in place, XOR the first 18 schedule words with the byte-swapped key words, then regenerate all `0x1048 / 8` blocks by repeatedly encrypting a zero pair and storing the swapped halves.

The 8-byte encrypted command is decrypted as one 64-bit block with command byte 0 as its most significant byte.

**Secure-area helper (Milestone 13):** `decryptSecureArea(secureArea, size, gameCode)` decrypts the first `0x800` bytes of a DS cartridge secure area in place for direct boot. It works on a caller-supplied copy (direct boot passes a temporary copy of ROM `0x4000..0x47FF`), builds the gamecode schedule from the header word, decrypts the first 8 bytes with the level-2 schedule, and checks them against `"encryObj"`. An already plain or BIOS-destroyed ID (`"encryObj"` or `E7FFDEFFh` twice) or an all-zero first 8-byte block is accepted and left untouched, returning true even without a key table. Otherwise the remaining `0x7F8` bytes are decrypted with the level-3 schedule (apply the keycode twice more with the documented `keycode[1] <<= 1`, `keycode[2] >>= 1` mutation before the third apply) and the verified ID is replaced with `E7FFDEFFh` twice. Without a loaded key table, or when the decrypted ID check fails, the bytes are left unchanged and the function returns false. The live KEY1 command schedule is saved and restored around the call so an active cartridge protocol state is unaffected.

Every valid KEY1 command first emits the `0x910`-byte dummy stream. Byte 0 of the dummy is HIGH-Z (`0xFF`) and still advances the KEY2 stream; the remaining `0x90F` bytes are KEY2 stream mask bytes. Any phase or seed change scheduled by the command takes effect only after all `0x910` dummy bytes have been generated, so a transfer shorter than the dummy leaves the key state unchanged.

| KEY1 command class | Behavior after dummy |
|---|---|
| `1x` | Chip ID read, encrypted through KEY2, repeating every four bytes. |
| `2x` | Secure-area block read of `bbbb << 12`. If chip-ID bit 31 is set: eight 0x200-byte data chunks each followed by `0x18` zero bytes (period `0x218`, total `0x10C0`), wrapping. Otherwise one 0x1000-byte data block followed by `0x18` zeros (total `0x1018`), wrapping. Payload bytes are KEY2-encrypted. |
| `4x` | Seed change then KEY2 mode. Seed 0 becomes `((mmmnnn << 15) + 0x6000 + seedByte) & 0x7FFFFFFFFF`, where `mmmnnn` comes from the plaintext command fields and `seedByte` is selected by header byte `0x13 & 7` from `{E8,4D,5A,B1,17,8F,99,D5}`. Seed 1 becomes `0x5C879B9B05`. Payload is KEY2-encrypted zero bytes. |
| `6x` | Zero-length transition to `Key2Disabled`: after dummy, raw zero bytes. |
| `Ax` | Enter KEY2 mode after dummy; payload is KEY2-encrypted zero bytes. |
| Any other KEY1 opcode | Stays in KEY1 mode; payload is KEY2-encrypted zero bytes. |

Without a loaded key table, `3C` still enters KEY1 mode, but encrypted KEY1/KEY2 commands cannot be decoded. Every KEY1 command deterministically returns the dummy stream followed by KEY2-encrypted zero bytes (or raw zeros for unsupported transitions), never fabricated ROM data.

### KEY2

KEY2 uses two 39-bit x/y state registers and the documented update:

- Reset seeds are `0x58C56DE0E8` and `0x5C879B9B05`, reversed bit-wise into 39-bit x/y.
- Each step updates x from shifts 5, 17, 18, 31 and y from shifts 5, 23, 18, 31, masks each to 39 bits, and returns `(x ^ y) & 0xFF`.
- A KEY2-active command consumes eight stream bytes. With ROMCTRL bit 22 set, the CPU-written command bytes are used as plaintext; with bit 22 clear they are XORed with the stream to decode the command.
- Every response byte advances the stream once. With ROMCTRL bit 13 set the CPU sees the plaintext byte; with bit 13 clear it sees the plaintext XOR stream byte.

| Decoded command | Behavior |
|---|---|
| `B7 aaaaaaaa 000000` | Data read. Address bytes are in command bytes 1-4, most-significant byte first. The 12-bit offset wraps inside the addressed 4 KiB block. Addresses below `0x8000` map to `0x8000 + (address & 0x1FF)`. A power-of-two ROM size is masked with `size - 1`; a non-power-of-two image returns `0xFF` outside the image. Response bytes are KEY2-encrypted. |
| `B8` | Chip ID read, KEY2-encrypted. |
| Any other decoded command | Enters `Key2Stuck`: responds with KEY2-encrypted zero bytes; later commands do not consume command stream bytes, though every response byte still advances the stream. |

## Transfer timing, FIFO, and interrupts

- The byte clock is 5 master cycles when ROMCTRL bit 27 is clear and 8 when set.
- `cmdDelay = 8 + gap1 + (length != 0 ? gap2 : 0)` byte clocks.
- For a non-zero read, the first word is due at `start + byteClock * (cmdDelay + 4)`. Each later word is due at the previous due time plus `byteClock * (4 + gap2 when the next byte offset is a multiple of 0x200)`.
- Words are produced into a two-word FIFO. When the FIFO is full, production stalls; later due words catch up from their scheduled due times once reads free slots.
- A non-zero transfer completes when the final word has been produced and then read from the FIFO. A zero-length transfer completes at `start + byteClock * cmdDelay`. A WR=1 transfer completes at that same `cmdDelay` endpoint with no data.
- Completion raises IRQ 19 only for the CPU that owns the transfer and only when that CPU's `AUXSPICNT` bit 14 is set.
- Mounting or unmounting raises IRQ 20 (media change) on both CPUs. Both IRQ lines go through each CPU's existing `InterruptController`, so `IF`, `IE`, `IME`, and the CPU IRQ input behave like every other source.

## Machine and DMA integration

`Machine` owns one `GameCardController` and advances it once per master tick before DMA and CPU slots. After the controller tick, if `dataReady(slot)` is true, `Machine` calls the existing `DmaController::trigger(Trigger::DsCartridge, cycle)` for that CPU. The existing DMA controller remains the only DMA controller and scheduler: it applies channel priorities, pass timing, CPU skipping, address/count updates, and DMA IRQs unchanged.

The documented DS Game Card DMA setup is:

- `DMASAD = 0x04100010` (Game Card data port)
- source control fixed
- count = 1 word per DRQ pass
- 32-bit transfer unit
- repeat enabled
- ARM9 trigger mode 5 / ARM7 trigger mode 2 (DS cartridge)

Because DRQ is treated as level-like while card data is ready, a repeat cartridge-DMA channel is re-triggered for each available word. Counts greater than 1 also work through the existing controller, but count 1 with repeat is the documented pattern for streaming the FIFO word by word.

## Reset, mount, unmount, and ownership changes

- `GameCardController::reset()` clears both private register banks, EXMEMCNT (back to `0x6000`), protocol phase, KEY2 state, active transfer, SPI state, and FIFO state. It retains the mounted cartridge and a loaded key table, and resets the mounted cartridge and its backup through `Cartridge::reset()` / `BackupMemory::reset()`.
- `mount()` resets/deselects any previous cartridge, replaces the non-owning pointer, resets the new cartridge and backup, and raises IRQ 20 on both CPUs. `unmount()` cancels transfers/SPI, resets and deselects the cartridge, clears the pointer and internal ROM view, and raises IRQ 20 on both CPUs.
- A write that changes EXMEMCNT bit 11 cancels any active transfer and SPI byte without raising IRQ 19. The newly owning CPU can start its own transfers with its own register bank.

## Save memory

Save-memory transport is implemented; concrete save chips are deferred.

`BackupMemory` exposes the SPI device boundary used by `GameCardController`:

- `reset()`: power-on/reset state (deselect, clear command state).
- `setChipSelect(bool selected)`: `/CS` assertion/deassertion, which aborts a command when deselected.
- `transfer(std::uint8_t out)`: exchange one byte on MOSI/MISO while selected.

The controller handles chip-select hold (AUXSPICNT bit 6), byte timing (`64 << baud` cycles), cancellation, and open-bus `0xFF` when no chip is mounted. It does not decode save addresses or fabricate save data. No save chip is bundled with a ROM view.

Follow-up save-memory work (separate from this milestone):

1. Add concrete SPI save devices implementing `BackupMemory`: EEPROM (byte/block addressing with device-size configuration), FRAM, and FLASH (read, write-enable, program, sector/block erase, status polling). Each must model its documented command sets, address width, busy behavior, write protection, and power-on/reset state.
2. Add an explicit host backing-store/persistence interface so save bytes survive runs; keep persistence outside the Game Card controller and never fabricate save contents when no backing store is supplied.
3. Add save-size/chip selection configuration and deterministic tests for command framing, chip-select aborts, busy status, boundary addresses, erase/program sequencing, reset preservation, and integration through `AUXSPICNT`/`AUXSPIDATA` with the existing byte timing.
4. Document unsupported storage types (for example NAND and infrared/rumble) separately rather than silently treating them as generic SPI memory.

## Accuracy limitations and deliberate choices

- KEY1 assumes the user supplies the raw 0x1048-byte BIOS key table; the controller performs the documented level-2 gamecode initialization itself.
- `decryptSecureArea()` is a direct-boot helper rather than a card-bus command: it decrypts only the first `0x800` bytes, never rewrites the stored ROM, treats plain/destroyed/all-zero ID blocks as success, and leaves bytes untouched when the key table is missing or the `"encryobj"` check fails. Encrypted direct boot therefore requires a user-supplied key table; firmware boot relies on the user-supplied BIOS, and BIOS-driven encrypted KEY1 card traffic in this implementation also requires the user-supplied key table.
- The `00` header command mirrors addresses within 0xFFF, and the `B7` rule for addresses below `0x8000` is an emulator-defined mapping rule; both are deterministic and documented rather than claimed as measured silicon behavior.
- ROMCTRL bit 28 (1T-ROM/gap-clock repeated-command behavior) is stored but not modeled.
- IRQ 19 is routed only to the transfer-owning CPU when its `AUXSPICNT` bit 14 is set. This is an emulator choice for ownership handoff; IRQ 20 goes to both CPUs.
- Cancelling an active transfer/SPI on ownership change is a deterministic ownership policy; no completion IRQ is raised by the cancellation.
- ROMCTRL bit 31 starts on a request level (writing 1 while idle/eligible), not on a strict 0-to-1 edge.
- KEY2 bit 13 output semantics follow Duet's recorded decision (set exposes plaintext, clear exposes the encrypted stream). GBATEK labels the bit as enabling KEY2 encryption for data; this naming difference is retained and tested.
- DSi command `3D`, 3DS commands `3E`/`A0`, debug/unknown unencrypted opcodes, and WR=1 write transfers are unsupported and return deterministic no-data/zero/HIGH-Z behavior without state changes.
- Timing is a deterministic master-cycle model for command delay, byte clock, FIFO readiness, and SPI duration. It is not a claim of cycle-accurate card-bus electrical timing.
- No firmware boot path, frontend game loader, JIT change, 3D engine, or save-chip implementation is included in this milestone.

## Tests and vectors

`native/tests/cart_tests.cpp` drives `GameCardController` and `Cartridge` directly with synthetic ROM images, a test backup chip, an independent KEY1/KEY2 vector generator, and an independent KEY2 stream model. It covers register masks and access rules, start gating, bytes/words/timing/FIFO stalls, unencrypted commands and boundaries, KEY1 ciphertext vectors, secure-block layouts, KEY2 seed changes and B7/B8/stuck behavior, mount/unmount/reset/ownership cancellation, SPI timing/CS/cancellation, and backup reset interaction. Milestone 13 adds `testSecureAreaDecryption()` using shared synthetic KEY1 helpers (`native/tests/key1_fixture.h`): plain, BIOS-destroyed, and all-zero blocks are accepted unchanged without a key table; encrypted blocks round-trip when the key table and gamecode are correct; the ID marker is written; wrong gamecode, missing key table, and wrong-size inputs are rejected; and the live KEY1 command schedule is preserved across the helper call (schedule vectors `813AC5FF`, `B72EE3D5`, `FDB31E7B`).

Recorded independent KEY1 ciphertext vectors for the synthetic key table include:

```text
1x: 1D 22 BF B0 7C BC 99 BC
2x: 3C 3F 04 60 57 EF 38 01
4x: 35 17 F4 7A 05 50 46 D9
6x: A7 53 BB 4B E7 31 2D 5A
Ax: C5 56 8C 7A FC 22 16 28
bad: A9 9F 7F 9C 8A 59 BE 53
```

`native/tests/system_tests.cpp` adds Machine-level coverage for per-CPU Game Card MMIO banks/widths/EXMEMCNT, IRQ 19/20 routing through `IF` and CPU IRQ lines, ARM9 and ARM7 cartridge DMA transfers (0x200-byte streaming and 4-byte chip-ID reads), repeat/final-word completion, higher-priority DMA channel pausing cartridge DMA, ownership change mid-transfer, reset/mount/unmount behavior and key-table retention, and split-scheduler determinism comparing one-shot and varied-chunk runs.
