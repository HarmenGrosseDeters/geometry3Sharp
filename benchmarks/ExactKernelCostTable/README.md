# Exact-Kernel Cost Table (`#2153` Item 7)

Micro-benchmark measuring the per-operation cost of the core exact-arithmetic primitives in `geometry3Sharp` across operand bit widths and batch sizes, providing an empirical upper bound before investing in exact-kernel speedups.

## Command

```bash
dotnet run --project benchmarks/ExactKernelCostTable/ExactKernelCostTable.csproj -c Release -m:1 -p:BuildInParallel=false --disable-build-servers
```

## Measured Cost Table

Recorded on the 2-vCPU Linux VM (`.NET 10.0.15`, `X64`, Release, median of 3 adaptive-iteration samples after 3-pass warmup):

### 1. `ExactPredicates` (Filter-Decided vs. Full-53b Exact Fallback)

Every Filter-Decided sample is verified to pass the fast floating-point filter (`!= 0`), and every Exact Fallback sample is a distinct full-53-bit exact degenerate tuple (exact collinear / cocircular / coplanar / cospherical) verified to miss the filter and return `0`.

| Predicate | Filter-Decided (ns/op) | Exact Fallback (ns/op) | Exact / Filter |
|---|---:|---:|---:|
| `ExactPredicates.Orient2d` | 9.9 | 138.2 | 14.0× |
| `ExactPredicates.Orient3d` | 20.4 | 852.6 | 41.9× |
| `ExactPredicates.InCircle` | 24.0 | 921.6 | 38.4× |
| `ExactPredicates.InSphere` | 52.9 | 5,114.8 | 96.6× |

### 2. Exact 3×3 Determinant (`ExactPoint3.Det3` vs. `FixedArith.Orient` by Operand Bit Width)

| Operand Width (bits) | `ExactPoint3.Det3` (ns/op) | `FixedArith.Orient` (ns/op) | Speedup (Fixed / BigInt) |
|---:|---:|---:|---:|
| 32 | 741.5 | 309.1 | 2.40× |
| 64 | 790.1 | 347.7 | 2.27× |
| 128 | 1,117.9 | 517.6 | 2.16× |
| 255 | 2,062.9 | 1,049.1 | 1.97× |
| 256 | 2,080.9 | n/a (>255b) | — |
| 512 | 5,637.3 | n/a (>255b) | — |
| 1024 | 18,430.8 | n/a (>255b) | — |
| 2048 | 59,375.0 | n/a (>255b) | — |

### 3. Exact Rational Addition (GCD-Reduced `num/den`): Left-to-Right vs. Balanced Pairwise Sum

| Terms ($N$) | Den Width (bits) | Left-to-Right (µs/sum) | Balanced Pairwise (µs/sum) | Speedup | Final Den Bits |
|---:|---:|---:|---:|---:|---:|
| 8 | 32 | 15.1 | 11.4 | 1.33× | 247 |
| 32 | 32 | 279.3 | 68.3 | 4.09× | 900 |
| 128 | 32 | 3,960.3 | 472.4 | 8.38× | 3,352 |
| 512 | 32 | 89,698.4 | 2,971.1 | 30.19× | 12,942 |
| 1024 | 32 | 498,869.1 | 7,761.1 | 64.28× | 24,597 |
| 8 | 64 | 29.5 | 20.7 | 1.42× | 499 |
| 32 | 64 | 523.2 | 151.0 | 3.46× | 1,955 |
| 128 | 64 | 10,515.9 | 1,119.7 | 9.39× | 7,509 |
| 512 | 64 | 316,212.9 | 8,082.8 | 39.12× | 29,036 |
| 1024 | 64 | 2,043,966.7 | 23,669.0 | **86.36×** | 57,615 |

### 3b. `BigInteger` Integer Summation: Left-to-Right vs. Balanced Pairwise Sum

| Terms ($N$) | Distribution | Left-to-Right (µs/sum) | Balanced Pairwise (µs/sum) | Speedup |
|---:|---|---:|---:|---:|
| 64 | Uniform 256b | 3.9 | 4.2 | 0.94× |
| 64 | 1× 4096b + $(N-1)\times$ 128b | 13.4 | 4.6 | 2.90× |
| 512 | Uniform 256b | 31.8 | 35.7 | 0.89× |
| 512 | 1× 4096b + $(N-1)\times$ 128b | 107.7 | 32.0 | 3.36× |
| 4096 | Uniform 256b | 256.5 | 318.3 | 0.81× |
| 4096 | 1× 4096b + $(N-1)\times$ 128b | 883.2 | 284.4 | 3.11× |

### 4. Exact Shell Volume (`ExactPredicates.VolumeSignFilter` vs. `VolumeSignExact`)

| Triangles ($F$) | Coord Regime | Filter (µs/mesh) | Exact (µs/mesh) | Exact / Filter | Exact (ns/tri) |
|---:|---|---:|---:|---:|---:|
| 32 | Uniform (~10) | 0.4 | 33.5 | 75.5× | 1,045.7 |
| 128 | Uniform (~10) | 1.5 | 161.5 | 104.5× | 1,261.8 |
| 512 | Uniform (~10) | 6.1 | 683.6 | 111.5× | 1,335.1 |
| 512 | Wide exp (`1e6`, `1e-12`) | 5.9 | 884.5 | 149.7× | 1,727.5 |
| 2048 | Uniform (~10) | 23.2 | 2,709.3 | 116.8× | 1,322.9 |
| 2048 | Wide exp (`1e6`, `1e-12`) | 24.2 | 3,506.4 | 145.1× | 1,712.1 |
| 8192 | Uniform (~10) | 93.6 | 14,320.2 | 153.0× | 1,748.1 |

### 5. `ExactPoint3` Construction / Rounding & `ExactInterval` Arithmetic

| Operation | Operand Width (bits) | Cost (ns/op) |
|---|---:|---:|
| `ExactPoint3.Create` (GCD-reduced) | 64 | 1,119.7 |
| `ExactPoint3.CreateUnreduced` | 64 | 3.6 |
| `ExactPoint3.ToVector3d` (exact round) | 64 | 780.2 |
| `ExactPoint3.ApproxVector3d` | 64 | 39.2 |
| `ExactPoint3.Create` (GCD-reduced) | 192 | 4,784.8 |
| `ExactPoint3.CreateUnreduced` | 192 | 3.6 |
| `ExactPoint3.ToVector3d` (exact round) | 192 | 1,001.5 |
| `ExactPoint3.ApproxVector3d` | 192 | 40.6 |
| `ExactPoint3.Create` (GCD-reduced) | 512 | 13,958.4 |
| `ExactPoint3.CreateUnreduced` | 512 | 3.6 |
| `ExactPoint3.ToVector3d` (exact round) | 512 | 1,584.8 |
| `ExactPoint3.ApproxVector3d` | 512 | 40.7 |
| `ExactPoint3.Create` (GCD-reduced) | 1024 | 29,596.4 |
| `ExactPoint3.CreateUnreduced` | 1024 | 3.6 |
| `ExactPoint3.ToVector3d` (exact round) | 1024 | 2,381.6 |
| `ExactPoint3.ApproxVector3d` | 1024 | 43.4 |
| `ExactInterval` `+` | 64 (IEEE) | 7.7 |
| `ExactInterval` `*` | 64 (IEEE) | 18.6 |
| `ExactInterval` `/` | 64 (IEEE) | 24.2 |
| `ExactInterval.Sqrt` | 64 (IEEE) | 12.6 |

## Key Takeaways for Upper-Bound Checks (and `#2153` Item 3 Audit)

- **Rational summation vs. integer summation:** Left-to-right GCD-reduced rational addition blows up quadratically (`86.4×` slower at $N = 1024$, 64-bit denominators: `2.04 s` vs. `23.7 ms`) because each step multiplies and GCD-reduces against the growing product of all prior denominators. By contrast, uniform-width `BigInteger` integer summation is faster left-to-right (`0.81–0.94×` for balanced due to array copies/passes), and balanced pairwise summation only helps `BigInteger` sums when a few terms are much wider than the rest (`~3×` when one 4096-bit term mixes with 128-bit terms).
- **`#2153` Item 3 audit on `master`:** No `ExactRational` type exists on `master` (it lives only in `#2139`, already balanced there). On `master`, `ExactPredicates.VolumeSign` and `TryCompareAbsVolume6` already sit behind proven floating-point filters (`VolumeSignFilter` / `VolumeCompareFilter`, `76–153×` faster than `VolumeSignExact`), `BooleanVolumeGradient` / `Moments` already accumulate in `ExactInterval`, and `VolumeSignExact` / `TryVolumeSum6Exact` sum uniform-exponent `BigInteger` terms (`to_integers`) where balanced summation is slower (`0.81–0.94×`). No library edit on `master` is warranted.
- **Exact shell volume (`VolumeSign`):** `VolumeSignFilter` runs in `~12 ns/tri` (`0.4–93.6 µs` for 32–8,192 triangles), while `VolumeSignExact` costs `1,046–1,748 ns/tri` (`76–153×` slower). Repeated full-shell exact volume checks over thousands of probes hit seconds immediately unless filtered or updated incrementally (`#2148`).
- **GCD & rounding overhead:** `ExactPoint3.Create` (4-component GCD via 3 `BigInteger.GreatestCommonDivisor` calls) costs `1.1–29.6 µs` vs. `3.6 ns` for `CreateUnreduced`; `ToVector3d` (correctly rounded) costs `0.78–2.4 µs` vs. `39–43 ns` for `ApproxVector3d`; `ExactInterval` operations cost `7.7–24.2 ns` — 2–3 orders of magnitude below exact `BigInteger` arithmetic.
