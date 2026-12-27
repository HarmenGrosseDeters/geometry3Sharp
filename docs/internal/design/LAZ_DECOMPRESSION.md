# LAZ Decompression Specification & License Gate (Tier L, Stage 0)

Status: **Stage 0 specification & license gate** (`2026-12-27`). Stage 1 ships the pluggable `g3.ILazDecompressor` hook in [io/ILazDecompressor.cs](../../../io/ILazDecompressor.cs) and [io/LasReader.cs](../../../io/LasReader.cs). Stage 2 (a pure-C# chunked LAZ decoder) has not started and must pass the license and oracle gates below before implementation.

Related user docs: [File Formats & I/O](../../guides/file-formats.md) · [Sources](../../sources/terrain-analysis-and-spatial.md).

---

## 1. Purpose & Staged Plan

| Stage | Scope | Status |
|---|---|---|
| Stage 0 | Verified license matrix, wire-format spec, memory caps, determinism plan, and Tier L hand-mutant list (this document). | Complete (`2026-12-27`) |
| Stage 1 | Pluggable `ILazDecompressor` interface + `LasReadOptions.LazDecompressor` and `LasReadOptions.Cancel` hooks; default `null` preserves `LasStatus.Compressed`. | In this branch |
| Stage 2 | Pure-C# chunked LAZ decoder (formats 0–3, 6–8, 10; v2 and v3/v4 layered items) implementing `ILazDecompressor` behind bounded memory caps. | Planned (gated) |

Stage 2 is **Tier L** (bit-exact wire codec, integer arithmetic, untrusted compressed input, parallel chunk decoding). It requires an independent review with hand-applied mutants and differential verification against uncompressed `.las` references before merge.

---

## 2. Verified License Matrix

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

Rules for Stage 2 authors:

- Record the exact upstream repository URL, commit SHA/tag, and license in `docs/SOURCES.md` and `THIRD-PARTY-NOTICES.txt` if any routine is ported from `laz-rs` or `LASzip` 3.x.
- Never open files from `LAStools`, `laszip.net`, or pre-relicense `LASzip` 2.x; if an author has inspected them, a clean-room agent must write Stage 2.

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
| `options` | `uint32` | Bit flags (e.g. bit 0 = compatibility mode for legacy readers). |
| `chunkSize` | `uint32` | Points per fixed chunk (default `50,000`); `0xFFFFFFFF` selects variable-size chunks. |
| `numberOfSpecialEvlrs` | `int64` | Count of special EVLRs (`-1` if none). |
| `offsetToSpecialEvlrs` | `int64` | File offset of special EVLRs (`-1` if none). |
| `numItems` | `uint16` | Number of compressed item descriptors following this header. |

Each item descriptor (6 bytes) stores `(type: uint16, size: uint16, version: uint16)`. Validate that the sum of item sizes matches `pointRecordLength` and reject unknown item types or unsupported versions with `LasStatus.UnsupportedPointFormat` (never silently drop bytes).

### 3.2 Chunk Table Layout

For chunked modes (`compressor == 2` or `3`), `OffsetToPointData` holds an 8-byte signed little-endian `int64 chunkTableOffset` immediately preceding chunk 0's payload bytes:

- If `chunkTableOffset >= 0`: seek to `initialPos + chunkTableOffset`. Validate `chunkTableOffset` lies after `OffsetToPointData + 8` and within `stream.Length - initialPos`.
- If `chunkTableOffset == -1`: unindexed stream (optional sequential fallback if total points fit in one chunk or bounded streaming mode; otherwise fail with `LasStatus.BadHeader` or `LasStatus.Truncated`).
- Chunk table header: `version: uint32` (must be `0`), `numberOfChunks: uint32`.
- Table body: integer-compressed 32-bit values using the adaptive arithmetic coder. Fixed-size mode stores `chunkByteSize[c]`; variable-size mode (`chunkSize == 0xFFFFFFFF`) stores `(chunkPointCount[c], chunkByteSize[c])` pairs.
- Validate before allocating output arrays:
  - `numberOfChunks <= MaxChunks` (reject `0` chunks when `TotalPointCount > 0`).
  - Every `chunkByteSize[c] <= MaxChunkBytes`.
  - Sum of `chunkByteSize[c]` does not overflow `ulong` and stays inside the remaining stream length.
  - Chunks are contiguous, non-overlapping, and cumulative `chunkPointCount[c]` equals header `TotalPointCount`.

### 3.3 Arithmetic Range Coder & Integer Compressor

The LAZ coder is a 32-bit range coder (`uint value`, `uint length`, initialized from the first 4 bytes of a chunk bitstream):

- Renormalize whenever `length < 0x01000000` (`AC_MIN_LENGTH`): shift `length <<= 8`, shift `value = (value << 8) | nextByte`. Guard reads against chunk end so truncation returns `LasStatus.Truncated` instead of zero-filling.
- Adaptive symbol models (`uint[] distribution`, `uint totalCount`, `uint updateCycle`, `uint symbolsUntilUpdate`) rescale counts when `totalCount` approaches the precision ceiling so `length / totalCount` never divides by zero or overflows.
- Signed/unsigned integer compressors (`k`-bits selector + small-difference symbol + overflow raw bits) decode `8`-bit, `16`-bit, and `32`-bit residuals identically on every runtime.

### 3.4 Item Predictors & Contexts

| Item | Version | Key State & Predictors |
|---|---|---|
| `Point10` | v2 | `last_x_diff_median5`, `last_y_diff_median5`, `last_height` (`k`-contexted by return/number-of-returns), `last_intensity` (4 contexts), flags/return byte, classification, scan angle rank, user data, point source ID. |
| `GpsTime11` | v2 | 4-slot ring cache (`last`, `last_diff`, `multi`, `multi_extreme`) predicting `int64` bit patterns of IEEE 754 `double` GPS times (exact bit preservation). |
| `Rgb12` | v2 | Separate lower/upper byte residual predictors for R, G, B conditioned on previous RGB bytes. |
| `Point14` | v3/v4 | Layered independent byte streams per channel (core XY/Z, intensity, return/flags, classification, scan angle, user data, point source, GPS time) conditioned on 4 scanner-channel contexts (`0..3`). |
| `Rgb14` | v3/v4 | Layered RGB channel streams per scanner-channel context (supports optional channel skip when only XYZ is requested). |
| `Nir14` | v3/v4 | Layered 16-bit NIR channel stream per scanner-channel context (`last_nir` lower/upper byte residuals). |
| `Byte14` | v3/v4 | Layered extra-byte streams per extra-byte slot (validated against `pointRecordLength`). |

Legacy v1 streams (if encountered) must fail explicitly with `LasStatus.UnsupportedPointFormat` rather than silently producing corrupt coordinates.

---

## 4. Bounded Memory Caps & Untrusted Input Guards

Every size derived from the LAZ stream is checked before allocation:

- `MaxPoints`: inherits `LasReadOptions.MaxPoints` (default `50,000,000`, hard cap `80,000,000` matching `LasReader` so arrays remain below .NET Framework's 2 GB single-object limit).
- `MaxChunkBytes`: default `64 * 1024 * 1024` (64 MiB compressed chunk cap); rejects crafted chunk table entries before allocating chunk read buffers.
- `MaxChunkPoints`: reject variable chunks claiming more points than `TotalPointCount - cumulativePoints` or `MaxPoints`.
- `MaxChunks`: reject zero-point chunk storms (require `chunkPointCount[c] > 0` and `numberOfChunks <= TotalPointCount` when `TotalPointCount > 0`).
- `MaxExpansionRatio`: verify `chunkPointCount[c] * pointRecordLength` does not overflow `ulong` and respects remaining `MaxPoints` budget.
- Stream safety: leave `lazStream` open; require `lazStream.CanSeek` for chunk-table access (return `LasStatus.Compressed` with a clear diagnostic on non-seekable streams).
- Cancellation: check `options.Cancel.IsCancellationRequested` before each chunk and periodically inside item decode loops.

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
- **Fuzz integration:** extend `tests/geometry3Sharp.Tests/ReaderFuzzTests.cs` with mutated LAZ headers, VLR 22204 payloads, chunk tables, and truncated bitstreams verifying no crashes, bounded allocations, and exact seekable/status consistency.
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
| 5 | Chunk table offset read from `OffsetToPointData` instead of `OffsetToPointData - 8` (or signedness bug) | Multi-chunk file with valid chunk table and `-1` unindexed sentinel test. |
| 6 | Variable chunk point-count sum check removed (`sum != TotalPointCount`) | Crafted header claiming `TotalPointCount = N + 1` or `N - 1` vs chunk table sum `N`. |
| 7 | `MaxChunkBytes` comparison `>` changed to `>=` | Exact-boundary test at `chunkBytes == MaxChunkBytes` (Ok) and `MaxChunkBytes + 1` (`TooLarge`). |
| 8 | Missing `CancellationToken` check inside chunk loop | Multi-chunk input where token cancels after chunk 0 finishes (returns cancelled, not `Ok`). |
| 9 | Parallel merge writes or bounds combined out of chunk order | Multi-chunk cloud with shuffled point extents across chunks; serial == parallel bit-for-bit. |
| 10 | `Rgb14` or `Nir14` upper-byte residual shift/mask off-by-one | Format 8 cloud exercising full `0..65535` range in R, G, B, and NIR across scanner channels 0–3. |
| 11 | Truncated chunk bitstream silently zero-filled instead of returning `Truncated` | Truncate 1 byte off the last chunk payload; must return `LasStatus.Truncated`, never `Ok`. |
