#!/usr/bin/env bash
# Linux part of ci.yml for one commit, run from the root of a clean worktree of it. Usage: linux_ci.sh OUTDIR [bugfix-head ...]
set -u
OUT=$(mkdir -p "$1" && cd "$1" && pwd); shift
export DOTNET_NOLOGO=true DOTNET_CLI_TELEMETRY_OPTOUT=true
: > "$OUT/steps.tsv"
step() { local n=$1; shift; local s=$SECONDS; if ( set -e; "$@" ) > "$OUT/$n.log" 2>&1; then r=ok; else r=FAIL; fi; printf '%s\t%s\t%ss\n' "$n" "$r" $((SECONDS-s)) | tee -a "$OUT/steps.tsv"; }
git rev-parse HEAD | tee "$OUT/commit.txt"
base=$(git merge-base origin/master HEAD)
git diff --name-only --no-renames "$base" HEAD > "$OUT/changed.txt"
step build dotnet build geometry3Sharp_netstandard.csproj -c Release
tier() { dotnet build tools/DeterminismReach -c Release; R="tools/DeterminismReach/bin/Release/net10.0/DeterminismReach.dll"; dotnet $R self-test; dotnet $R tier bin/Release/net10.0/geometry3Sharp.dll --docs docs/OPERATIONS.md --docs docs/guides --baseline tools/DeterminismReach/tier1.txt; }
step tier-rule tier
shard() { f=$(python3 tools/ci_scope.py --linux $1 </dev/null | sed -n 's/^filter=//p'); [ -n "$f" ]; dotnet test tests/geometry3Sharp.Tests -c Release --filter "$f" --logger "trx;LogFileName=net10-$1.trx" --results-directory "$OUT/trx" --blame-hang --blame-hang-timeout 10m; }
step test-build dotnet build tests/geometry3Sharp.Tests -c Release
for s in a b c; do step shard-$s shard $s; done
step g3cli dotnet test tests/g3cli.Tests -c Release --logger "trx;LogFileName=g3cli.trx" --results-directory "$OUT/trx"
pack() { rm -rf "$OUT/artifacts" ~/.nuget/packages/geometry3sharp*/1.0.0-ci.1; dotnet pack geometry3Sharp_netstandard.csproj -c Release -o "$OUT/artifacts" -p:Version=1.0.0-ci.1; dotnet build addons/geometry3Sharp.Clipper2/geometry3Sharp.Clipper2.csproj -c Release; dotnet run --project tests/PackageSmokeTest -c Release -p:G3PackageVersion=1.0.0-ci.1 -p:G3PackageSource="$OUT/artifacts" -- "$OUT/artifacts/geometry3Sharp.Robust.1.0.0-ci.1.nupkg"; }
step pack pack
tools() { for t in ci_scope master_batch trx_durations changed_line_coverage runtime_watch schedule_guard blame_summary gate_check review_triggers check_docs dispatch_guard; do python3 -m unittest discover -s tools -p "test_$t.py"; done; python3 tools/check_docs.py; }
step tool-tests tools
others() { for p in benchmarks/*/*.csproj tools/PredicateCompiler/*.csproj tools/ErrorBoundAudit/Adversarial/*.csproj; do dotnet build "$p" -c Release -f net10.0; done; dotnet build demos/G3Demos -c Release; dotnet build demos/LigniteDesktop -c Release -p:EnableWindowsTargeting=true; dotnet build demos/PrintPrep/src/PrintPrep.Cli -c Release; dotnet build demos/PrintPrep/tests/PrintPrep.Tests -c Release; }
step benchmarks-demos others
printprep() { python3 -m unittest discover -s demos/PrintPrep/tools -p 'test_*.py'; dotnet test demos/PrintPrep/tests/PrintPrep.Tests -c Release --no-build; }
step printprep printprep
audit() { python3 -m unittest discover -s tools/ErrorBoundAudit -p 'test_*.py'; dotnet run --project tools/ErrorBoundAudit/Adversarial -c Release -f net10.0 --no-build -- 2000 1; }
step error-bound-audit audit
golden() { for f in $( (ls benchmarks/Meshing2Benchmark/golden/*.json; git ls-tree --name-only $base benchmarks/Meshing2Benchmark/golden/) | sort -u); do e='{"format": 1, "rows": [], "removed": []}'; git show "$base:$f" > "$OUT/golden-base.json" 2>/dev/null || echo "$e" > "$OUT/golden-base.json"; if [ -f "$f" ]; then cp "$f" "$OUT/golden-current.json"; else echo "$e" > "$OUT/golden-current.json"; fi; dotnet run --project benchmarks/Meshing2Benchmark -c Release -f net10.0 --no-build -- golden verify-changes --base "$OUT/golden-base.json" --current "$OUT/golden-current.json"; done; }
step golden-rows golden
bench() { python3 benchmarks/MeshRepairBenchmark/test_analysis.py; python3 benchmarks/MeshRepairBenchmark/test_alpha_defaults.py; python3 -m unittest discover -s benchmarks/UVAtlasBenchmark -p 'test_compare_report.py'; for t in thingi_pairs thingi_pairs_runs thingi_contact thingi_imprint certify_thingi abc_chained abc_pairs strata strata_families t6 geogram; do python3 -m unittest discover -s benchmarks/BooleanComparison -p "test_$t.py"; done; python3 -m unittest discover -s benchmarks/net48-compare -p 'test_report.py'; python3 -m unittest discover -s tools/FPTaylorPilot -p 'test_*.py'; python3 -m unittest discover -s benchmarks/OracleSourcePilot -p 'test_*.py'; python3 -m unittest discover -s benchmarks/Meshing2Benchmark/corpus -p 'test_*.py'; TERRAIN_BENCHMARK_DLL="$PWD/benchmarks/TerrainBenchmark/bin/Release/net10.0/TerrainBenchmark.dll" python3 -m unittest discover -s benchmarks/TerrainBenchmark -p 'test_*.py'; }
if python3 tools/ci_scope.py < "$OUT/changed.txt" | grep -qx bench=true; then step benchmark-analysis bench; fi
determinism() { dotnet build tools/DeterminismHarness -c Release -f net10.0; H="tools/DeterminismHarness/bin/Release/net10.0/DeterminismHarness.dll"; T="$OUT/traces"; dotnet $H run --out $T/linux-net10-parallel; dotnet $H run --out $T/linux-net10-parallel2; dotnet $H run --out $T/linux-net10-serial --serial; for n in 1 2 3 8; do DOTNET_PROCESSOR_COUNT=$n dotnet $H run --out $T/linux-net10-cpu$n; done; DOTNET_EnableHWIntrinsic=0 dotnet $H run --out $T/linux-net10-jit-nohw --serial; DOTNET_EnableAVX2=0 dotnet $H run --out $T/linux-net10-jit-noavx2 --serial; DOTNET_TieredCompilation=0 dotnet $H run --out $T/linux-net10-jit-notiered --serial; DOTNET_JITMinOpts=1 dotnet $H run --out $T/linux-net10-jit-minopts --serial; dotnet $H adversary --seeds 5; dotnet build tools/DeterminismReach -c Release; R="tools/DeterminismReach/bin/Release/net10.0/DeterminismReach.dll"; B=tools/DeterminismHarness/bin/Release/net10.0; dotnet $R report $B/geometry3Sharp.dll --docs docs/OPERATIONS.md --docs docs/guides --harness $B/DeterminismHarness.dll; dotnet $R tier $B/geometry3Sharp.dll --docs docs/OPERATIONS.md --docs docs/guides --baseline tools/DeterminismReach/tier1.txt; python3 -m unittest discover -s tools/DeterminismHarness -p 'test_scope_report.py'; python3 -m unittest discover -s tools/DeterminismHarness -p 'test_cross_matrix.py'; }
if python3 tools/ci_scope.py < "$OUT/changed.txt" | grep -qx determinism=true; then step determinism-linux determinism; fi
newtests() { DOTNET_GCHeapHardLimit=0x100000000 python3 tools/new_tests_on_base.py --base origin/master --head "$1" --require-failing --work "$OUT/ntob-$1" ; }
for h in "$@"; do step new-tests-${h:0:8} newtests $h; done
echo DONE
