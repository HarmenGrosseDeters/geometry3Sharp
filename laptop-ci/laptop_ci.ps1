$ErrorActionPreference = 'Continue'
$commit = '3c69963bb3644b1c10c8aeec90d85486635359c2'
$base = '04272c6d79bbfccd3cc8f3bbd3094f9a9ce91081'
$env:DOTNET_NOLOGO = 'true'; $env:DOTNET_CLI_TELEMETRY_OPTOUT = 'true'
$repo = (git rev-parse --show-toplevel)
$work = Join-Path $env:TEMP ('g3ci-' + (Get-Date -Format 'MMddHHmm'))
$res = Join-Path $work 'results'; $src = Join-Path $work 'src'
New-Item -ItemType Directory -Force $res | Out-Null
git -C $repo fetch origin claude/project-thread-gz1rqf
git -C $repo worktree add --detach $src $commit
Set-Location $src
if ((git rev-parse HEAD) -ne $commit) { Write-Host 'wrong commit, stop'; exit 1 }
$sdk = "$(dotnet --version 2>$null)"
if ($LASTEXITCODE -ne 0 -or $sdk -notlike '10.*') { Write-Host 'Stop: global.json needs the .NET SDK 10. Install it (winget install Microsoft.DotNet.SDK.10), open a new terminal and start again.'; exit 1 }
if (-not ("$(python --version 2>&1)" -like 'Python 3*')) { Write-Host 'Stop: Python 3 is not available as python.'; exit 1 }

$steps = [System.Collections.ArrayList]@()
function Step($name, [scriptblock]$body) {
  Write-Host "=== $name"
  $t = Get-Date; $global:LASTEXITCODE = 0; $ok = $true
  try { & $body 2>&1 | ForEach-Object { "$_" } | Tee-Object "$res\$name.log" | Out-Host; if ($LASTEXITCODE -ne 0) { $ok = $false } } catch { $ok = $false; "$_" | Out-Host }
  $r = if ($ok) { 'ok' } else { 'FAIL' }
  [void]$steps.Add(("| {0} | {1} | {2:n0} |" -f $name, $r, ((Get-Date) - $t).TotalMinutes))
}

# failed tests run once more, one after the other, as CI judges slow tests; the first result stays in the summary
function Repeat-Failed($n, $proj, $tfm) {
  $p = "$res\$n.trx"
  if (-not (Test-Path $p)) { return }
  $x = [xml](Get-Content -Raw -Encoding UTF8 $p)
  $names = @($x.TestRun.Results.UnitTestResult | Where-Object { $_.outcome -ne 'Passed' -and $_.outcome -ne 'NotExecuted' } | ForEach-Object { ($_.testName -split '\(')[0] } | Sort-Object -Unique)
  if ($names.Count -eq 0) { return }
  if ($names.Count -gt 20) { [void]$steps.Add("| $n-alone | not run ($($names.Count) failed tests) | 0 |"); return }
  $f = ($names | ForEach-Object { "FullyQualifiedName=$_" }) -join '|'
  Step "$n-alone" { dotnet test $proj -c Release -f $tfm --no-build --blame-hang --blame-hang-timeout 10m --filter $f --logger "trx;LogFileName=$n-alone.trx" --results-directory $res '--' xUnit.ParallelizeTestCollections=false }
}

git diff --name-only --no-renames $base HEAD | Set-Content -Encoding ascii "$work\changed.txt"
function Get-Filter($scopeArgs, $in) {
  $lines = Get-Content $in | python tools/ci_scope.py @scopeArgs --summary "$work\scope.md"
  (($lines | Where-Object { $_ -like 'filter=*' }) -replace '^filter=', '') -join ''
}
New-Item -ItemType File "$work\empty.txt" | Out-Null

# job netstandard (complete net48 suite, as on master)
foreach ($s in 'a', 'b', 'c') {
  $f = Get-Filter @('--net48', $s) "$work\empty.txt"
  if (-not $f) { Step "net48-$s" { cmd /c exit 1 }; continue }
  Step "net48-$s" { dotnet test tests/geometry3Sharp.Tests -c Release -f net48 --blame --blame-hang --blame-hang-timeout 10m --blame-hang-dump-type mini --filter $f --logger "trx;LogFileName=net48-$s.trx" --results-directory $res }
  Repeat-Failed "net48-$s" tests/geometry3Sharp.Tests net48
}
Step 'clipper2-net48' { dotnet test tests/geometry3Sharp.Clipper2.Tests -c Release -f net48 --blame --blame-hang --blame-hang-timeout 10m --blame-hang-dump-type mini --logger "trx;LogFileName=clipper2-net48.trx" --results-directory $res }
Step 'bench-reporting' { powershell -NoProfile -ExecutionPolicy Bypass -File benchmarks/MeshRepairBenchmark/test_validity_reporting.ps1 }
Step 'net48-bench-smoke' { powershell -NoProfile -ExecutionPolicy Bypass -File benchmarks/net48-compare/run.ps1 -Smoke -OutDir "$work\smoke" }
if (Get-Command pwsh -ErrorAction SilentlyContinue) {
  Step 'net48-bench-smoke-pwsh' { pwsh -NoProfile -File benchmarks/net48-compare/run.ps1 -Smoke -NoBuild -OutDir "$work\smoke-pwsh" }
} else { [void]$steps.Add('| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |') }

# job windows-net10
Step 'build-net10' { dotnet build tests/geometry3Sharp.Tests -c Release -f net10.0 }
$f = Get-Filter @('--platform') "$work\changed.txt"
Step 'windows-net10' { dotnet test tests/geometry3Sharp.Tests -c Release -f net10.0 --no-build --blame-hang --blame-hang-timeout 10m --filter $f --logger "trx;LogFileName=windows-net10.trx" --results-directory $res }
Repeat-Failed 'windows-net10' tests/geometry3Sharp.Tests net10.0

# determinism, job windows
$traces = "$res\traces"; $B = 'tools/DeterminismHarness/bin/Release'
Step 'det-build' { dotnet build tools/DeterminismHarness -c Release }
$dll = "$B/net10.0/DeterminismHarness.dll"; $exe = "$B/net48/DeterminismHarness.exe"
Step 'det-net10-parallel' { dotnet $dll run --out "$traces\windows-net10-parallel" }
Step 'det-net10-serial' { dotnet $dll run --out "$traces\windows-net10-serial" --serial }
$env:DOTNET_EnableHWIntrinsic = '0'
Step 'det-net10-nohw' { dotnet $dll run --out "$traces\windows-net10-jit-nohw" --serial }
Remove-Item Env:DOTNET_EnableHWIntrinsic
$env:DOTNET_TieredCompilation = '0'
Step 'det-net10-notiered' { dotnet $dll run --out "$traces\windows-net10-jit-notiered" --serial }
Remove-Item Env:DOTNET_TieredCompilation
Step 'det-net48-parallel' { & $exe run --out "$traces\windows-net48-parallel" }
Step 'det-net48-parallel2' { & $exe run --out "$traces\windows-net48-parallel2" }
Step 'det-net48-serial' { & $exe run --out "$traces\windows-net48-serial" --serial }
Step 'det-x86-build' { dotnet build tools/DeterminismHarness -c Release -f net48 -p:PlatformTarget=x86 -o tools/DeterminismHarness/bin/x86 }
Step 'det-net48-x86' { tools/DeterminismHarness/bin/x86/DeterminismHarness.exe run --out "$traces\windows-net48x86-serial" --serial }
Step 'det-adversary-net48' { & $exe adversary --seeds 3 }

# summary
$md = @("# Laptop CI, Windows part", "", "commit: $commit", "dotnet: $(dotnet --version)", "processors: $env:NUMBER_OF_PROCESSORS", "", "| step | result | minutes |", "|---|---|---|") + $steps
$md += @("", "| result file | total | passed | failed | not run | outcome |", "|---|---|---|---|---|---|")
$bad = @()
foreach ($n in 'net48-a', 'net48-b', 'net48-c', 'clipper2-net48', 'windows-net10') {
  $p = "$res\$n.trx"
  if (-not (Test-Path $p)) { $md += "| $n | MISSING | | | | FAIL |"; continue }
  $x = [xml](Get-Content -Raw -Encoding UTF8 $p)
  $c = $x.TestRun.ResultSummary.Counters
  $md += "| $n | $($c.total) | $($c.passed) | $($c.failed) | $([int]$c.total - [int]$c.executed) | $($x.TestRun.ResultSummary.outcome) |"
  $bad += $x.TestRun.Results.UnitTestResult | Where-Object { $_.outcome -ne 'Passed' -and $_.outcome -ne 'NotExecuted' } | ForEach-Object { "- ${n}: $($_.outcome): $($_.testName)" }
}
foreach ($a in @(Get-ChildItem "$res\*-alone.trx" -ErrorAction SilentlyContinue)) {
  $x = [xml](Get-Content -Raw -Encoding UTF8 $a.FullName)
  $md += @("", "Repeated alone, $($a.BaseName):")
  $md += $x.TestRun.Results.UnitTestResult | ForEach-Object { "- $($_.outcome), $($_.duration): $($_.testName)" }
}
$md += @("", "Failures of the first run by name:", "") + $(if ($bad) { $bad } else { 'none in the result files' })
$md += @("", "Hang or crash (from the logs):", "")
$hang = Get-ChildItem "$res\*.log" | Select-String -Pattern 'Test Run Aborted|test host process crashed|inactivity time|active test run was aborted' | ForEach-Object { "- $($_.Filename): $($_.Line.Trim())" }
$md += $(if ($hang) { $hang } else { 'none' })

function Scrub($text) {
  foreach ($s in @($work, ($work -replace '\\', '/'), $repo, $env:USERPROFILE, ($env:USERPROFILE -replace '\\', '/'), $env:COMPUTERNAME, $env:USERNAME)) {
    if ($s -and $s.Length -ge 3) { $text = $text -replace [regex]::Escape($s), '<removed>' }
  }
  ($text -replace '(?i)[a-z]:(\\{1,2}|/)Users(\\{1,2}|/)[^\\/\s"|]+', '<removed>')
}
$out = "$src\laptop-ci"; New-Item -ItemType Directory -Force $out | Out-Null
Set-Content -Encoding UTF8 "$out\summary.md" (Scrub ($md -join "`n"))
foreach ($d in @(Get-ChildItem -Directory $traces -ErrorAction SilentlyContinue)) {
  New-Item -ItemType Directory -Force "$out\traces\$($d.Name)" | Out-Null
  Set-Content -Encoding ascii "$out\traces\$($d.Name)\summary.txt" (Scrub ([IO.File]::ReadAllText("$($d.FullName)\summary.txt")))
}
$branch = 'runs/laptop-ci-' + (Get-Date -Format 'yyyy-MM-dd')
if (git ls-remote --heads origin $branch) { $branch += '-' + (Get-Date -Format 'HHmm') }
git switch -c $branch
git add -f laptop-ci
# a neutral identity: the branch is public, the personal git identity of the machine must not be in it
git -c user.name=laptop-ci -c user.email=laptop-ci@invalid -c commit.gpgsign=false commit -q -m "Laptop CI, Windows part, at $commit"
git push -u origin $branch
Get-Content "$out\summary.md"
Write-Host "pushed: $branch    local logs (do not share): $res"
