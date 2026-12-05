# Exact-Kernel Cost Table (`#2153` Item 7)

Micro-benchmark measuring the per-operation cost of the core exact-arithmetic primitives in `geometry3Sharp` across operand bit widths and batch sizes, providing an empirical upper bound before investing in exact-kernel speedups.

## Command

```bash
dotnet run --project benchmarks/ExactKernelCostTable/ExactKernelCostTable.csproj -c Release -m:1 -p:BuildInParallel=false --disable-build-servers
```

## Measured Cost Table

Recorded on the 2-vCPU Linux VM (`.NET 10.0.15`, `X64`, Release, median of 3 adaptive-iteration samples after 3-pass warmup):

### 1. `ExactPredicates` (Filter-Decided vs. Full-53b Exact Fallback)

Every Filter-Decided sample is verified to pass the fast floating-point filter directly (zero Stage D hits), and every Exact Fallback sample is a distinct full-53-bit odd-mantissa exact degenerate tuple verified to miss the filter, return `0`, and reach the named exact stage on 100% of samples (`AdaptivePredicates.StageDCount == NPred` for Stage D rows; `ExactPredicates.orient3d_int == true` for the 64-bit `Orient3d` row; non-zero differences on all 12 coordinates for `InSphere`).

| Predicate | Filter-Decided (ns/op) | Exact Fallback (ns/op) | Exact / Filter |
|---|---:|---:|---:|
| `ExactPredicates.Orient2d` (Stage D) | 6.2 | 222.5 | 35.6× |
| `ExactPredicates.Orient3d` (`orient3d_int` 64b) | 20.9 | 148.6 | 7.1× |
| `ExactPredicates.Orient3d` (Stage D) | 20.9 | 1,587.6 | 76.0× |
| `ExactPredicates.InCircle` (Stage D) | 24.6 | 5,518.0 | 224.2× |
| `ExactPredicates.InSphere` (`BigInteger`) | 52.5 | 5,747.9 | 109.5× |

### 2. Exact 3×3 Determinant (`ExactPoint3.Det3` vs. `FixedArith.Orient` by Operand Bit Width)

| Operand Width (bits) | `ExactPoint3.Det3` (ns/op) | `FixedArith.Orient` (ns/op) | Speedup (BigInt / Fixed) |
|---:|---:|---:|---:|
| 32 | 703.0 | 312.3 | 2.25× |
| 64 | 922.2 | 351.3 | 2.63× |
| 128 | 1,183.0 | 519.9 | 2.28× |
| 255 | 2,058.6 | 1,065.2 | 1.93× |
| 256 | 2,095.7 | n/a (>255b) | — |
| 512 | 5,668.0 | n/a (>255b) | — |
| 1024 | 17,966.7 | n/a (>255b) | — |
| 2048 | 60,920.4 | n/a (>255b) | — |

### 3. Exact Rational Addition (GCD-Reduced `num/den`): Left-to-Right vs. Balanced Pairwise Sum

| Terms ($N$) | Den Width (bits) | Left-to-Right (µs/sum) | Balanced Pairwise (µs/sum) | Speedup | Final Den Bits |
|---:|---:|---:|---:|---:|---:|
| 8 | 32 | 16.3 | 10.0 | 1.63× | 236 |
| 32 | 32 | 236.1 | 79.3 | 2.98× | 959 |
| 128 | 32 | 4,018.1 | 457.8 | 8.78× | 3,438 |
| 512 | 32 | 90,628.5 | 2,982.0 | 30.39× | 12,939 |
| 1024 | 32 | 493,468.0 | 7,262.3 | 67.95× | 24,614 |
| 8 | 64 | 29.8 | 20.6 | 1.44× | 496 |
| 32 | 64 | 529.8 | 157.5 | 3.36× | 1,947 |
| 128 | 64 | 10,808.3 | 1,109.4 | 9.74× | 7,605 |
| 512 | 64 | 319,643.6 | 8,066.7 | 39.62× | 29,236 |
| 1024 | 64 | 2,033,336.1 | 24,369.0 | **83.44×** | 57,396 |

### 3b. `BigInteger` Integer Summation: Left-to-Right vs. Balanced Pairwise Sum

| Terms ($N$) | Distribution | Left-to-Right (µs/sum) | Balanced Pairwise (µs/sum) | Speedup |
|---:|---|---:|---:|---:|
| 64 | Uniform 256b | 4.1 | 4.3 | 0.95× |
| 64 | 1× 4096b + $(N-1)\times$ 128b | 13.7 | 4.2 | 3.28× |
| 512 | Uniform 256b | 33.9 | 36.7 | 0.92× |
| 512 | 1× 4096b + $(N-1)\times$ 128b | 108.8 | 31.5 | 3.45× |
| 4096 | Uniform 256b | 256.2 | 313.1 | 0.82× |
| 4096 | 1× 4096b + $(N-1)\times$ 128b | 873.0 | 281.4 | 3.10× |

### 4. Exact Shell Volume (`ExactPredicates.VolumeSignFilter` vs. `VolumeSignExact`)

| Triangles ($F$) | Coord Regime | Filter (µs/mesh) | Exact (µs/mesh) | Exact / Filter | Exact (ns/tri) |
|---:|---|---:|---:|---:|---:|
| 32 | Uniform (~10) | 0.4 | 33.4 | 74.3× | 1,042.8 |
| 128 | Uniform (~10) | 1.5 | 163.5 | 106.2× | 1,277.6 |
| 512 | Uniform (~10) | 6.0 | 706.2 | 118.3× | 1,379.3 |
| 512 | Wide exp (`1e6`, `1e-12`) | 5.9 | 963.7 | 164.2× | 1,882.3 |
| 2048 | Uniform (~10) | 23.5 | 2,858.0 | 121.8× | 1,395.5 |
| 2048 | Wide exp (`1e6`, `1e-12`) | 23.4 | 3,578.8 | 153.2× | 1,747.4 |
| 8192 | Uniform (~10) | 93.7 | 15,500.0 | 165.3× | 1,892.1 |

### 5. `ExactPoint3` Construction / Rounding & `ExactInterval` Arithmetic

| Operation | Operand Width (bits) | Cost (ns/op) |
|---|---:|---:|
| `ExactPoint3.Create` (GCD-reduced) | 64 | 1,153.3 |
| `ExactPoint3.CreateUnreduced` | 64 | 7.6 |
| `ExactPoint3.ToVector3d` (exact round) | 64 | 727.4 |
| `ExactPoint3.ApproxVector3d` | 64 | 41.2 |
| `ExactPoint3.Create` (GCD-reduced) | 192 | 4,839.1 |
| `ExactPoint3.CreateUnreduced` | 192 | 7.6 |
| `ExactPoint3.ToVector3d` (exact round) | 192 | 954.5 |
| `ExactPoint3.ApproxVector3d` | 192 | 42.3 |
| `ExactPoint3.Create` (GCD-reduced) | 512 | 14,273.2 |
| `ExactPoint3.CreateUnreduced` | 512 | 7.5 |
| `ExactPoint3.ToVector3d` (exact round) | 512 | 1,611.6 |
| `ExactPoint3.ApproxVector3d` | 512 | 43.5 |
| `ExactPoint3.Create` (GCD-reduced) | 1024 | 30,170.5 |
| `ExactPoint3.CreateUnreduced` | 1024 | 7.6 |
| `ExactPoint3.ToVector3d` (exact round) | 1024 | 2,437.3 |
| `ExactPoint3.ApproxVector3d` | 1024 | 43.9 |
| `ExactInterval` `+` | 64 (IEEE) | 7.9 |
| `ExactInterval` `*` | 64 (IEEE) | 19.7 |
| `ExactInterval` `/` | 64 (IEEE) | 25.6 |
| `ExactInterval.Sqrt` | 64 (IEEE) | 13.0 |

Note on `ApproxVector3d`: `(double)W` stays finite up to `1024` bits (`~44 ns/op`); at `>= 1025` bits `(double)W` overflows to `Infinity` and `ApproxVector3d` falls back to exact `ToVector3d(0)` (`>= 2,400 ns/op`).

## Key Takeaways for Upper-Bound Checks (and `#2153` Item 3 Audit)

- **Exact predicate fallbacks:** `Orient3d`'s 64-bit `orient3d_int` stage runs in `148.6 ns` (`7.1×` over filter), roughly `10.7×` faster than full `AdaptivePredicates` Stage D (`1,587.6 ns`, `76.0×` over filter). Full Stage D `InCircle` (`5,518.0 ns`, `224.2×`) approaches `BigInteger` `InSphere` (`5,747.9 ns`, `109.5×`).
- **Rational summation vs. integer summation:** Left-to-right GCD-reduced rational addition blows up quadratically (`83.4×` slower at $N = 1024$, 64-bit denominators: `2.03 s` vs. `24.4 ms`) because each step multiplies and GCD-reduces against the growing product of all prior denominators. By contrast, uniform-width `BigInteger` integer summation is faster left-to-right (`0.82–0.95×` for balanced due to array copies/passes), and balanced pairwise summation only helps `BigInteger` sums when a few terms are much wider than the rest (`3.1–3.5×` when one 4096-bit term mixes with 128-bit terms).
- **`#2153` Item 3 audit on `master`:**
  - **Open follow-up target on `master`:** `ExactMeshPartition.compute_cell_exact_volume_and_area` (`mesh_ops/ExactMeshPartition.cs:1126–1156`, called when exact cell metrics are requested) accumulates `v6Num / v6Den` with an unfiltered left-to-right GCD-reduced `BigInteger` rational loop — the exact pattern that blows up quadratically in Section 3 above. Converting it to balanced pairwise summation (or an `ExactInterval` fast-path with balanced fallback) is a clear follow-up PR once `#2148` merges on `ExactMeshPartition.cs`.
  - **Already guarded on `master`:** `ExactPredicates.VolumeSign` and `TryCompareAbsVolume6` sit behind proven floating-point filters (`VolumeSignFilter` / `VolumeCompareFilter`, `74–165×` faster than `VolumeSignExact`), `BooleanVolumeGradient` / `Moments` accumulate in `ExactInterval`, and `VolumeSignExact` / `TryVolumeSum6Exact` sum uniform-exponent `BigInteger` terms (`to_integers`) where balanced summation is slower (`0.82–0.95×`).
- **Exact shell volume (`VolumeSign`):** `VolumeSignFilter` runs in `~12 ns/tri` (`0.4–93.7 µs` for 32–8,192 triangles), while `VolumeSignExact` costs `1,043–1,892 ns/tri` (`74–165×` slower). Repeated full-shell exact volume checks over thousands of probes hit seconds immediately unless filtered or updated incrementally (`#2148`).
- **GCD & rounding overhead:** `ExactPoint3.Create` (4-component GCD via 3 `BigInteger.GreatestCommonDivisor` calls) costs `1.2–30.2 µs` vs. `7.6 ns` for `CreateUnreduced`; `ToVector3d` (correctly rounded) costs `0.73–2.44 µs` vs. `41–44 ns` for `ApproxVector3d`; `ExactInterval` operations cost `7.9–25.6 ns` — 2–3 orders of magnitude below exact `BigInteger` arithmetic.
