# LAZ Decompression Specification & License Gate (Tier L, Stage 0)

Status: **Stage 0 specification & license gate** (`2026-12-27`). Stage 1 ships the pluggable `g3.ILazDecompressor` hook in [io/ILazDecompressor.cs](../../../io/ILazDecompressor.cs) and [io/LasReader.cs](../../../io/LasReader.cs). Stage 2 (a pure-C# chunked LAZ decoder) has not started and must pass the license and oracle gates below before implementation.

Related user docs: [File Formats & I/O](../../guides/file-formats.md) · [Sources](../../sources/terrain-analysis-and-spatial.md).

---

## 1. Purpose & Staged Plan

| Stage | Scope | Status |
|---|---|---|
| Stage 0 | Verified license matrix, wire-format spec, memory caps, determinism plan, and Tier L hand-mutant list (this document). | Complete (`2026-12-27`) |
| Stage 1 | Pluggable `ILazDecompressor` interface + `LasReadOptions.LazDecompressor` and `LasReadOptions.Cancel` hooks; default `null` preserves `LasStatus.Compressed`. | In this branch |
| Stage 2 | Pure-C# chunked LAZ decoder (formats 0–3, 6–8; v2 and v3/v4 layered items; formats 4, 5, 9, 10 rejected because waveform payloads are out of scope). | Planned (gated) |

Stage 2 is **Tier L** (bit-exact wire codec, integer arithmetic, untrusted compressed input, parallel chunk decoding). It requires an independent review with hand-applied mutants and differential verification against uncompressed `.las` references before merge.

---

## 2. Verified License Matrix & Pre-Stage-2 Checklist

Only permissive MIT / Apache-2.0 / BSD-licensed implementations or public specifications may be consulted or ported. Legacy LGPL-2.x `LASzip`, `LASlib` / `LAStools`, and `laszip.net` are **strictly prohibited**.

| Project / Document | License | Allowed Use | Notes |
|---|---|---|---|
| `laz-rs` (`github.com/laz-rs/laz-rs`) | Apache-2.0 | Reference / optional port with `THIRD-PARTY-NOTICES.txt` & `docs/SOURCES.md` attribution | Pure-Rust LAZ encoder/decoder with parallel chunked decode (`laz-rs-python` bindings are MIT). |
| `LASzip` 3.x (`github.com/LASzip/LASzip`, v3.5+) | Apache-2.0 | Reference / optional port with attribution | Relicensed by rapidlasso GmbH (Apache-2.0 grant dated 2021-10-18, confirmed Jan 2022) **only** for `github.com/LASzip/LASzip`. |
| `laspy` (PyPI / GitHub) | BSD-2-Clause | External differential oracle / test validation only | Not a runtime or build dependency; no fixtures committed. |
| ASPRS *LAS Specification 1.4 - R15* / *1.5 - R00* | Public standard | Clean-room implementation | Defines Public Header Block, VLR/EVLR framing, and PDRFs 0–10. |
| rapidlasso *LAZ Specification 1.4 - R1* | Public specification | Clean-room implementation | Defines LAZ VLR (record ID `22204`), chunk table, range coder, and item predictors. |
| Legacy `LASzip` 2.x archives | LGPL-2.1 | **PROHIBITED** | Do not read, inspect, or port. |
| `LASlib` / `LAStools` (`github.com/LAStools/LAStools`) | LGPL-2.1 | **PROHIBITED** | Excluded from the Apache-2.0 grant even where filenames match `LASzip`. Do not read, inspect, or port. |
| `laszip.net` | LGPL-2.1 | **PROHIBITED** | Do not read, inspect, or port. |
| GPL / AGPL point-cloud packages | GPL / AGPL | **PROHIBITED** | Do not read, inspect, or port. |

Pre-Stage-2 license verification checklist (must be completed before writing Stage 2 code):

- Verify and archive the exact upstream `LICENSE` text, release tag/version, and commit SHA of any consulted `laz-rs` or `LASzip` 3.x revision in `docs/SOURCES.md` and `THIRD-PARTY-NOTICES.txt` (do not rely on repository summaries alone).
- Confirm every copied or ported file came exclusively from `github.com/laz-rs/laz-rs` or `github.com/LASzip/LASzip` under Apache-2.0, never from `github.com/LAStools/LAStools`, `laszip.net`, or pre-relicense `LASzip` 2.x.
- If an author has inspected any prohibited LGPL source, a clean-room agent must implement Stage 2.

---

## 3. Binary Format & Decoder Specification

All multi-byte fields are little-endian. All arithmetic in the decoder uses integer types (`int`, `uint`, `long`, `ulong`) with zero `float`/`double` and zero `libm` calls.

### 3.1 Detection & `laszip encoded` VLR (`Record ID 22204`)

`LasReader` treats an input as LAZ when either bit 7 (`0x80`) of the header point data record format byte is set, or a VLR/EVLR with User ID `"laszip encoded"` and Record ID `22204` is present. After stripping bit 7, `rawFormat = pointFormat & 0x7F` gives the underlying ASPRS PDRF (0–10).

The `laszip encoded` VLR payload header (34 bytes minimum, followed by `6 * numItems` bytes) contains:

| Field | Type | Meaning |
|---|---|---|
| `compressor` | `uint16` | `0` = none, `1` = pointwise, `2` = pointwise + chunked, `3` = layered + chunked (LAS 1.4). |
| `coder` | `uint16` | `0` = arithmetic range coder (only defined coder). |
| `versionMajor`, `versionMinor`, `versionRevision` | `uint8`, `uint8`, `uint16` | LAZ format version (e.g. `3.4`). |
| `options` | `uint32` | Bit flags; bit 0 (`options & 1`) selects LAS 1.4 compatibility mode (Stage 2 rejects with `LasStatus.UnsupportedPointFormat` unless a follow-up adds compatibility unwrapping). |
| `chunkSize` | `uint32` | Points per fixed chunk (default `50,000`); `0xFFFFFFFF` selects variable-size chunks; **`0` is invalid** (`LasStatus.BadHeader`). |
| `numberOfSpecialEvlrs` | `int64` | Count of special EVLRs (`-1` if none). |
| `offsetToSpecialEvlrs` | `int64` | File offset of special EVLRs (`-1` if none). |
| `numItems` | `uint16` | Number of compressed item descriptors following this header. |

Each item descriptor (6 bytes) stores `(type: uint16, size: uint16, version: uint16)`. Validate that the sum of item sizes matches `pointRecordLength` and reject unknown item types or unsupported versions with `LasStatus.UnsupportedPointFormat` (never silently drop bytes).

Numeric item type table (types `1..5` are deprecated legacy primitives unused in standard LAS):

| Type | Name | Size (bytes) | Version | PDRFs & Stage 2 Disposition |
|---|---|---|---|---|
| `0` | `Byte` | variable (`>= 1`) | v2 | PDRFs 0–5 extra bytes; skipped after validating length (supported). |
| `6` | `Point10` | `20` | v2 | PDRFs 0–3 base record (supported). |
| `7` | `GpsTime11` | `8` | v2 | PDRFs 1, 3 GPS time (supported). |
| `8` | `Rgb12` | `6` | v2 | PDRFs 2, 3 RGB color (supported). |
| `9` | `Wavepacket13` | `29` | v1 | PDRFs 4, 5 wave packets (**out of scope** — reject with `UnsupportedPointFormat`). |
| `10` | `Point14` | `30` | v3/v4 | PDRFs 6–8 base record (supported). |
| `11` | `Rgb14` | `6` | v3/v4 | PDRF 7 RGB color (supported). |
| `12` | `Byte14` | variable (`>= 1`) | v3/v4 | PDRFs 6–8 extra bytes; skipped after validating length (supported). |
| `13` | `RgbNir14` | `8` | v3/v4 | PDRF 8 combined RGB (6 B) + NIR (2 B) (supported). |
| `14` | `Wavepacket14` | `29` | v3/v4 | PDRFs 9, 10 wave packets (**out of scope** — reject with `UnsupportedPointFormat`). |

Legacy v1 streams for `Point10`/`GpsTime11`/`Rgb12`/`Byte` must fail explicitly with `LasStatus.UnsupportedPointFormat` rather than silently producing corrupt coordinates.

### 3.2 Chunk Table Layout

For chunked modes (`compressor == 2` or `3`), the 8 bytes at `OffsetToPointData` hold a signed little-endian `int64 chunkTableOffset`, immediately preceding chunk 0 at `OffsetToPointData + 8`:

- Reject `chunkSize == 0` with `LasStatus.BadHeader` before reading the chunk table.
- If `chunkTableOffset >= 0`: validate `chunkTableOffset >= OffsetToPointData + 8` and `chunkTableOffset <= stream.Length - initialPos`, then seek to `initialPos + chunkTableOffset`.
- If `chunkTableOffset == -1`: unindexed stream. Follow the LAZ 1.4 `EOF - 8` fallback convention by reading the final 8 bytes of the file for an `int64` table start offset; if that offset is also invalid or the stream is non-seekable, fail with `LasStatus.BadHeader` or `LasStatus.Truncated`.
- Chunk table header: `version: uint32` (must be `0`), `numberOfChunks: uint32`.
- Table body: entries compressed with **`IntegerCompressor(32, 2)`** using the adaptive arithmetic coder. Fixed-size mode stores `chunkByteSize[c]`; variable-size mode (`chunkSize == 0xFFFFFFFF`) stores `(chunkPointCount[c], chunkByteSize[c])` pairs.
- Validate before allocating output arrays:
  - `numberOfChunks <= MaxChunks` (reject `0` chunks when `TotalPointCount > 0`, and `numberOfChunks > TotalPointCount`).
  - Every `chunkByteSize[c] <= MaxChunkBytes`.
  - Sum of `chunkByteSize[c]` does not overflow `ulong` and stays inside the remaining stream length.
  - Chunks are contiguous, non-overlapping, and cumulative `chunkPointCount[c]` equals header `TotalPointCount`.

### 3.3 Arithmetic Range Coder & Integer Compressor

The LAZ coder is a 32-bit range coder (`uint value`, `uint length`, initialized from the first 4 bytes of a chunk bitstream):

- Renormalize whenever `length < 0x01000000` (`AC_MIN_LENGTH`): shift `length <<= 8`, shift `value = (value << 8) | nextByte`. Guard reads against chunk end so truncation returns `LasStatus.Truncated` instead of zero-filling.
- Adaptive models use rescale ceilings `BM__MaxCount = 8192` (binary models) and `DM__MaxCount = 8192` (distribution models). Rescaling halves symbol counts with floor `>= 1` (`(count + 1) >> 1`) so `totalCount <= 8192` and `length / totalCount` never divides by zero or overflows.
- Signed/unsigned integer compressors (`k`-bits selector + small-difference symbol + overflow raw bits) decode `8`-bit, `16`-bit, and `32`-bit residuals identically on every runtime.

### 3.4 Item Predictors, Contexts & `Point14` Layer-Size Table

| Item (Type) | Version | Key State & Predictors |
|---|---|---|
| `Point10` (`6`) | v2 | `last_x_diff_median5`, `last_y_diff_median5`, `last_height` (`k`-contexted by return/number-of-returns), `last_intensity` (4 contexts), flags/return byte, classification, scan angle rank, user data, point source ID. |
| `GpsTime11` (`7`) | v2 | 4-slot ring cache (`last`, `last_diff`, `multi`, `multi_extreme`) predicting `int64` bit patterns of IEEE 754 `double` GPS times (exact bit preservation). |
| `Rgb12` (`8`) | v2 | Separate lower/upper byte residual predictors for R, G, B conditioned on previous RGB bytes. |
| `Point14` (`10`) | v3/v4 | Layered independent byte streams per channel conditioned on 4 scanner-channel contexts (`0..3`); see layer-size header below. |
| `Rgb14` (`11`) | v3/v4 | Layered RGB channel streams (6 B) per scanner-channel context. |
| `Byte14` (`12`) | v3/v4 | Layered extra-byte streams (`size >= 1` B) per extra-byte slot. |
| `RgbNir14` (`13`) | v3/v4 | Layered combined RGB (6 B) + NIR (2 B) streams (8 B total) per scanner-channel context. |

For v3/v4 layered chunks (`compressor == 3`), each chunk begins with a leading `uint32 chunkPointCount` followed by the `uint32` compressed byte-size table for every channel layer: `channel_returns_XY`, `Z`, `classification`, `flags`, `intensity`, `scan_angle`, `user_data`, `point_source`, `gps_time`, plus optional `rgb`/`rgbnir`/`byte` layers. Validate that the sum of all layer byte sizes (checked in `ulong` with overflow guards) equals the remaining chunk byte length **before** allocating any per-layer buffer.

---

## 4. Bounded Memory Caps & Untrusted Input Guards

Every size derived from the LAZ stream is checked before allocation:

- `MaxPoints`: inherits `LasReadOptions.MaxPoints` (default `50,000,000`, hard cap `80,000,000` matching `LasReader` so arrays remain below .NET Framework's 2 GB single-object limit).
- `MaxChunkBytes`: default `64 * 1024 * 1024` (`67,108,864` bytes compressed chunk cap); rejects crafted chunk table entries before allocating chunk read buffers.
- `MaxChunkPoints`: reject variable chunks claiming more points than `TotalPointCount - cumulativePoints` or `MaxPoints`.
- `MaxChunks`: default `1,000,000`; also reject zero-point chunks (`chunkPointCount[c] == 0`), `numberOfChunks == 0` when `TotalPointCount > 0`, and `numberOfChunks > TotalPointCount`.
- `MaxExpansionRatio`: default `100`× total compressed point payload bytes with a `1 MiB` (`1,048,576` byte) minimum slack for tiny files. Track **total decoded points and bytes before `Classes` filtering** so a zip-bomb cannot bypass caps by discarding points during class filtering.
- Stream safety: leave `lazStream` open; capture `lazStream.Position` (`initialPos`, which may be `> 0`); require `lazStream.CanSeek` for chunk-table access (return `LasStatus.Compressed` with a clear diagnostic on non-seekable streams).
- Cancellation contract: Stage 2 adds `LasStatus.Cancelled` (non-throwing status matching `LasReader`'s no-throw contract and `LasWriteStatus.Cancelled`), checking `options.Cancel.IsCancellationRequested` before each chunk and periodically inside item decode loops.

---

## 5. Deterministic Parallel Chunk Decode

Chunked LAZ modes (`compressor == 2` or `3`) reset predictor and range-coder state at every chunk boundary, so chunks are fully independent:

1. Read and validate the chunk table sequentially on the caller thread, recording `(offset[c], byteLen[c], startPoint[c], count[c])` for `c = 0 .. numberOfChunks - 1`.
2. Pre-allocate the target `LasPointCloud` arrays when unfiltered and within `MaxPoints` (for class-filtered reads, decode per chunk into reusable bounded buffers, record matched counts, compute prefix sums, and scatter deterministically).
3. Decode chunks in parallel (via `gParallel` or bounded worker tasks with per-worker chunk buffers). Each worker writes strictly into its disjoint `[startPoint[c], startPoint[c] + count[c])` output slice and records its per-chunk `(minX/Y/Z, maxX/Y/Z)`.
4. Combine chunk bounds sequentially in ascending chunk index order `0 .. numberOfChunks - 1` (zero floating-point reductions across threads, zero shared mutable coder state).
5. Parallel and serial execution must yield **bit-for-bit identical** arrays, bounds, metadata, and error statuses on repeated runs.

---

## 6. Differential Oracle & Verification Plan

Stage 2 tests must include:

- **Bit-exact round-trip oracle:** compress procedural LAS 1.2/1.4 clouds (formats 0–3, 6–8, including UTM `1e8`, GPS times, RGB, NIR, extra bytes, variable chunks, and multi-chunk files > 50,000 points) externally via BSD-2-Clause `laspy` / Apache-2.0 `laz-rs` or `LASzip` 3.x CLI in local verification; compare every decoded field bit-for-bit against `LasReader` output on the uncompressed `.las` reference.
- **No committed mesh/point-cloud binaries:** keep procedural generators in tests (no `.laz` or `.las` files committed to git).
- **Fuzz integration:** extend `tests/geometry3Sharp.Tests/ReaderFuzzTests.cs` with mutated LAZ headers, VLR 22204 payloads, chunk tables, `Point14` layer-size tables, and truncated bitstreams verifying no crashes, bounded allocations, and exact seekable/status consistency.
- **Serial vs. parallel determinism test:** verify identical bytes/fields across repeated runs and thread counts.
- **Cross-target build:** pure integer codec, zero `libm`, explicit LE packing, tested on `net10.0` and built for `netstandard2.0` and `net48`.

---

## 7. Tier L Hand-Mutant Matrix (Required for Stage 2 Review)

| # | Mutant | Killing Test / Input |
|---|---|---|
| 1 | Range coder renorm condition `< 0x01000000` changed to `<= 0x01000000` | Procedural multi-chunk cloud hitting exact `length == 0x01000000` boundary; bit-exact diff vs `.las` oracle. |
| 2 | Signed/unsigned overflow or wrong sign in `Point10` `median5` / height predictor | Cloud with alternating `±10^7` jumps and negative Z deltas. |
| 3 | Missing `last_intensity` / context update on return-number transition | Multi-return pulses (`1/3`, `2/3`, `3/3`) with distinct intensities per return. |
| 4 | `GpsTime11` 4-slot ring index shift / wrap error | Non-monotonic interleaved GPS timestamps spanning > 500 points (including exact repeats and large jumps). |
| 5 | Chunk table offset read from `OffsetToPointData + 8` instead of `OffsetToPointData` (or signedness bug) | Multi-chunk file with valid chunk table and `-1` unindexed `EOF - 8` fallback sentinel test. |
| 6 | Variable chunk point-count sum check removed (`sum != TotalPointCount`) | Crafted header claiming `TotalPointCount = N + 1` or `N - 1` vs chunk table sum `N`. |
| 7 | `MaxChunkBytes` comparison `>` changed to `>=` | Exact-boundary test pinning the **shipped 64 MiB (`67,108,864` byte) default**: `64 MiB` Ok vs `64 MiB + 1` `TooLarge`. |
| 8 | Missing `CancellationToken` check inside chunk loop | Multi-chunk input where token cancels after chunk 0 finishes (returns `LasStatus.Cancelled`, not `Ok`). |
| 9 | Parallel merge writes or bounds combined out of chunk order | Multi-chunk cloud with shuffled point extents across chunks; serial == parallel bit-for-bit. |
| 10 | `Rgb14` or `RgbNir14` upper-byte residual shift/mask off-by-one | Format 7 and 8 clouds exercising full `0..65535` range in R, G, B, and NIR across scanner channels 0–3. |
| 11 | Truncated chunk bitstream silently zero-filled instead of returning `Truncated` | Truncate 1 byte off the last chunk payload; must return `LasStatus.Truncated`, never `Ok`. |
| 12 | `Point14` layer-size sum check skipped or overflows `uint32` | Crafted v3/v4 chunk whose layer byte sizes sum past chunk length or wrap `uint32`; must fail without allocating layer buffers. |
