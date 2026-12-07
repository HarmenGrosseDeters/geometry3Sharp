# ExactToDoubleBenchmark

`ExactPoint3.ToDouble(num, den, scaleExp)` in isolation (random `BigInteger` numerators and denominators of 1 to 300 bits, results
normal and subnormal) and `ExactPoint3.ToVector3d`. Issue #1410: the conversion was a 64-bit truncated quotient and a truncating
`(double)BigInteger` (up to 1 ulp off); it is now the correctly rounded value (one division, integer rounding on 64 bits).

Run: `DOTNET_TieredCompilation=0 DOTNET_TieredPGO=0 dotnet run -c Release`. The numbers are ns per call, the minimum of 9
repetitions, net10.0, three alternating runs of the old and the new build on a quiet machine (the range of the three).

| case | before (truncating) | after (correctly rounded) |
|---|---|---|
| num 100 bit / den 100 bit | 234 to 237 ns | 234 to 238 ns |
| num 200 bit / den 150 bit | 268 to 271 ns | 253 to 256 ns |
| num 60 bit / den 1 bit (W = 1) | 142 ns | 135 to 143 ns |
| num 300 bit / den 290 bit | 337 to 341 ns | 303 to 350 ns |
| subnormal results | 252 to 260 ns | 200 to 341 ns |
| `ExactPoint3.ToVector3d(-30)` | 698 to 709 ns | 690 to 732 ns |

## #2261: `ApproxVector3d` with the library's correctly rounded conversion

`ApproxVector3d` converts X, Y, Z and W with `ExactPoint3.ToDoubleNearest` (nearest, ties to even, the same bits on every
runtime) instead of the runtime cast `(double)BigInteger` (truncation on .NET 10 / 4.8, nearest on .NET 11). Same command,
net10.0, 4-vCPU container (noisy), three alternating runs of master `b468f5d3` and the branch, ns per call:

| case | before (runtime cast) | after (`ToDoubleNearest`) |
|---|---|---|
| `ApproxVector3d`, X 120 bit, W = 1 | 37 to 55 ns | 181 to 234 ns |
| `ApproxVector3d`, X 120 bit, W 100 bit | 46 to 108 ns | 275 to 349 ns |
| `ToVector3d(-30)` (unchanged) | 735 to 1087 ns | 734 to 989 ns |

The cast reads the BigInteger's limbs directly; the library can only reach them through `TryWriteBytes` (about 45 ns
for 120 bits; a BigInteger shift, the netstandard2.0 path, about 90 ns). Values up to 64 bits cost about the same as the
cast (one `(ulong)` conversion). End to end the difference does not show: `BooleanComparison profile --repeat 3 --exact
grid:10 spheres:20`, 3 interleaved rounds (base, branch; branch, base; base, branch), the faster of 3 runs: grid:10
3444 / 3578 / 3231 ms before, 3408 / 3134 / 3540 ms after; spheres:20 256 / 235 / 279 ms before, 229 / 220 / 294 ms
after; the result hashes (with the exact vertices) are equal.
