# Does the block limit of PR 4722 (#4570) gain more with many cores than with 4?
# Both versions of the library (merge base and PR head), 4/8/16/20/28 threads, hash of every result compared,
# load of the three triangle loops. Writes each run at once; started again it goes on where it stopped.
# Windows PowerShell 5.1 or 7. Settings (environment): G3_MINUTES (100), G3_ROOT (D:/g3/cores4722), G3_THREADS,
# G3_MODELS (comma list), G3_ROUNDS (3), G3_FORCE (start on a busy machine), G3_NOPUSH.
$ErrorActionPreference = "Continue"
$ProgressPreference = "SilentlyContinue"
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
$inv = [Globalization.CultureInfo]::InvariantCulture
$baseSha = "9e3e7403dac5f349daef07c32f1709bb589d9d1e"      # merge base of PR 4722
$newSha  = "5cd7cb1ab9222411789cced7faadc6b7a433fea8"      # head of PR 4722
function Setting($name, $default) { $v = [Environment]::GetEnvironmentVariable($name); if ($v) { $v } else { $default } }
$root = Setting "G3_ROOT" "D:/g3/cores4722"
$minutes = [double](Setting "G3_MINUTES" 100)
$rounds = [int](Setting "G3_ROUNDS" 3)
$threadList = @((Setting "G3_THREADS" "4,28,20,8,16") -split ',' | ForEach-Object { [int]$_ })
$here = $PSScriptRoot
$harness = "$(git -C $here rev-parse HEAD 2>$null)"

# name, free GB needed, Thingi10K id ('' = the 30 boolean pairs of pairs.tsv), expected hash (linux, merge base), guess of seconds
$table = @(
    @("pairs", 1.5, "", "3901B5C6ED9E9FE9", 15),
    @("260537", 2.5, "260537", "460ACB6B22A2AAE3", 25),
    @("79241", 3.5, "79241", "5AC9731ABB685AC1", 20),
    @("815474", 3.5, "815474", "876882C4E391DCBF", 35),
    @("87690", 4.0, "87690", "81C9077AA9CF48BE", 70),
    @("94059", 5.0, "94059", "015875FE9178454C", 40),
    @("76391", 10.5, "76391", "350AC4713EF3D10F", 140),
    @("366279", 8.5, "366279", "24DE7460931C163A", 110),
    @("66480", 15.0, "66480", "42FBAF55CC57F36C", 180))
$only = Setting "G3_MODELS" ""
if ($only) { $table = @($table | Where-Object { ($only -split ',') -contains $_[0] }) }

function FreeGB {
    if (Get-Command Get-CimInstance -ErrorAction SilentlyContinue) {
        return (Get-CimInstance Win32_OperatingSystem).FreePhysicalMemory / 1MB
    }
    $line = Get-Content /proc/meminfo | Where-Object { $_ -like 'MemAvailable:*' }
    return [double]($line -split '\s+')[1] / 1MB
}

# refuse a machine that is busy: the times would say nothing, and another run would be disturbed
if (-not (Setting "G3_FORCE" "") -and (Get-Command Get-CimInstance -ErrorAction SilentlyContinue)) {
    if (Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*laptop_rates.py* run *' }) {
        "NOT started: the repair run is still going. Paste again when it says DONE."; return
    }
    $load = 0; 1..3 | ForEach-Object { $load += (Get-CimInstance Win32_Processor | Measure-Object LoadPercentage -Average).Average / 3; Start-Sleep 2 }
    if ($load -gt 30) { "NOT started: the processor is busy ($([int]$load) %). Close what runs, or set `$env:G3_FORCE = 1."; return }
}

$data = "$root/data"; $models = "$root/models"
New-Item -ItemType Directory -Force $data, $models, "$root/tmp" | Out-Null
$env:TEMP = "$root/tmp"; $env:TMP = "$root/tmp"
$shared = Split-Path $root -Parent
$env:NUGET_PACKAGES = "$shared/nuget"; $env:NUGET_HTTP_CACHE_PATH = "$shared/nuget-http"; $env:NUGET_PLUGINS_CACHE_PATH = "$shared/nuget-plugins"
$env:DOTNET_CLI_HOME = "$shared/dotnet-home"; $env:DOTNET_CLI_TELEMETRY_OPTOUT = "1"
$env:MSBUILDDISABLENODEREUSE = "1"; $env:UseSharedCompilation = "false"
$csv = "$data/results.csv"; $loopCsv = "$data/loops.csv"
if (-not (Test-Path $csv)) { Set-Content -Encoding ascii $csv "model,version,threads,round,status,hash,out_tris,wall_s,cpu_s,peak_mb,process_s" }
if (-not (Test-Path $loopCsv)) { Set-Content -Encoding ascii $loopCsv "model,version,threads,round,at,parts,wall_ms,sum_busy_ms" }

Push-Location $root
try {
    $sdk = "$(dotnet --version 2>$null)"
    if ($sdk -notlike '1[01].*') { "STOPPED: no installed .NET SDK 10 or 11 found. Send me this line."; return }
    $rt = @(dotnet --list-runtimes | Where-Object { $_ -like 'Microsoft.NETCore.App *' } | ForEach-Object { ($_ -split ' ')[1] })
    if (-not ($rt -like '10.*')) { $env:DOTNET_ROLL_FORWARD = 'Major' }

    $repo = "$(git -C $here rev-parse --show-toplevel)"
    foreach ($v in @(@("base", $baseSha), @("new", $newSha))) {
        $name = $v[0]; $sha = $v[1]; $wt = "$root/$name"; $app = "$root/app-$name"
        if (Test-Path "$app/built-$sha-$harness.txt") { continue }
        "building the $name version ($($sha.Substring(0,8)))"
        git -C $repo fetch -q origin $sha
        if (-not (Test-Path "$wt/.git")) { git -C $repo worktree add -q --force --detach $wt $sha }
        git -C $wt checkout -q --force --detach $sha
        if ($LASTEXITCODE -ne 0) { "STOPPED: checkout of $sha failed"; return }
        git -C $wt apply --whitespace=nowarn "$here/logger-$name.patch"
        if ($LASTEXITCODE -ne 0) { "STOPPED: the logger patch does not apply ($name)"; return }
        New-Item -ItemType Directory -Force "$wt/benchmarks/Cap128Cores" | Out-Null
        Copy-Item "$here/Bench.cs", "$here/Bench.csproj" "$wt/benchmarks/Cap128Cores/"
        if (Test-Path $app) { Remove-Item -Recurse -Force $app }
        # (the analyzers pin method bodies and would reject the logger)
        dotnet build "$wt/benchmarks/Cap128Cores/Bench.csproj" -c Release -o $app -v q -clp:ErrorsOnly -p:RunAnalyzers=false
        if ($LASTEXITCODE -ne 0) { "STOPPED: build failed ($name)"; return }
        Set-Content "$app/built-$sha-$harness.txt" ""
    }
    foreach ($name in "base", "new") {
        $said = dotnet "$root/app-$name/Bench.dll" canary
        "$name version: $said (two boxes, volume must be 15)"
        if ($LASTEXITCODE -ne 0) { "STOPPED: the known case is wrong. Send me this."; return }
    }

    # models: public Thingi10K files, kept in $models until the results are read
    $ids = @($table | ForEach-Object { $_[2] } | Where-Object { $_ })
    if ($table | Where-Object { $_[0] -eq "pairs" }) {
        $ids += @(Get-Content "$here/pairs.tsv" | Where-Object { $_ -and $_[0] -ne '#' } | ForEach-Object { $p = $_ -split "`t"; $p[2]; $p[3] })
    }
    $url = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/2d5d3b2f3cd3711028ad75b12788c13b25559ec6/raw_meshes"
    $ids = @($ids | Sort-Object -Unique)
    "fetching $($ids.Count) models (only those not there yet)"
    foreach ($id in $ids) {
        $dst = "$models/$id.stl"
        if (Test-Path $dst) { continue }
        for ($try = 1; -not (Test-Path $dst); $try++) {
            try { Invoke-WebRequest -Uri "$url/$id.stl" -OutFile "$dst.part" -UseBasicParsing -TimeoutSec 300; Move-Item -Force "$dst.part" $dst }
            catch {
                if ($try -ge 8) { "STOPPED: model $id cannot be fetched. Paste again later."; return }
                Start-Sleep ([Math]::Min(30 * $try, 180))
            }
        }
    }

    function Num($s) { [double]::Parse($s, $inv) }
    function Median($values) {
        $s = @($values | Sort-Object); if ($s.Count -eq 0) { return $null }
        if ($s.Count % 2) { return $s[($s.Count - 1) / 2] }
        return ($s[$s.Count / 2 - 1] + $s[$s.Count / 2]) / 2
    }
    function Summary {
        $rows = @(Import-Csv $csv | Where-Object { $_.status -notlike 'Exception*' -and $_.status -ne 'Crash' })
        $loops = @(Import-Csv $loopCsv | Where-Object { $_.at -match '^ExactMeshArrangement\.cs:(747|777|967|971)$' })
        $out = @("# PR 4722: block limit of the three triangle loops, by thread count", "",
            "merge base $($baseSha.Substring(0,8)) against PR head $($newSha.Substring(0,8)). Median wall time in seconds. 'load' is how busy the threads are in the three triangle loops.", "")
        foreach ($t in $table) {
            $m = $t[0]; $mine = @($rows | Where-Object { $_.model -eq $m }); if ($mine.Count -eq 0) { continue }
            $out += "## $m", "", "| threads | runs | base s | new s | new vs base | base: times faster than at 4 | new: times faster than at 4 | base load | new load | base MB | new MB |", "|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"
            $at4 = @{}
            foreach ($v in "base", "new") { $at4[$v] = Median @($mine | Where-Object { $_.version -eq $v -and [int]$_.threads -eq 4 } | ForEach-Object { Num $_.wall_s }) }
            foreach ($n in ($threadList | Sort-Object)) {
                $c = @{}
                foreach ($v in "base", "new") {
                    $r = @($mine | Where-Object { $_.version -eq $v -and [int]$_.threads -eq $n })
                    $l = @($loops | Where-Object { $_.model -eq $m -and $_.version -eq $v -and [int]$_.threads -eq $n })
                    $busy = 0.0; $room = 0.0
                    foreach ($x in $l) { $busy += Num $x.sum_busy_ms; $room += (Num $x.wall_ms) * (Num $x.parts) }
                    $c[$v] = @{ n = $r.Count; wall = (Median @($r | ForEach-Object { Num $_.wall_s })); mb = (Median @($r | ForEach-Object { Num $_.peak_mb })); load = $(if ($room -gt 0) { "{0:F0} %" -f (100 * $busy / $room) } else { "-" }) }
                }
                if ($c.base.n -eq 0 -and $c.new.n -eq 0) { continue }
                $f = @{}
                foreach ($v in "base", "new") {
                    $f[$v] = if ($c[$v].n) { "{0:F2}" -f $c[$v].wall } else { "-" }
                    $f["s$v"] = if ($c[$v].n -and $at4[$v]) { "{0:F2}x" -f ($at4[$v] / $c[$v].wall) } else { "-" }
                    $f["m$v"] = if ($c[$v].n) { "{0:F0}" -f $c[$v].mb } else { "-" }
                }
                $delta = if ($c.base.n -and $c.new.n) { "{0:+0.0;-0.0;0.0} %" -f (100 * ($c.new.wall / $c.base.wall - 1)) } else { "-" }
                $out += "| $n | $($c.base.n)/$($c.new.n) | $($f.base) | $($f.new) | $delta | $($f.sbase) | $($f.snew) | $($c.base.load) | $($c.new.load) | $($f.mbase) | $($f.mnew) |"
            }
            $out += ""
        }
        Set-Content -Encoding ascii "$data/summary.md" $out
    }

    function RunOne($model, $version, $threads) {
        $env:DOTNET_PROCESSOR_COUNT = "$threads"; $env:G3_LOG_LOOP_THREADS = "1"
        $psi = New-Object Diagnostics.ProcessStartInfo
        $psi.FileName = "dotnet"; $psi.UseShellExecute = $false; $psi.RedirectStandardOutput = $true
        $psi.Arguments = if ($model -eq "pairs") { "`"$root/app-$version/Bench.dll`" pairs `"$here/pairs.tsv`" `"$models`"" }
                         else { "`"$root/app-$version/Bench.dll`" sweep `"$models/$model.stl`"" }
        $p = [Diagnostics.Process]::Start($psi)
        $read = $p.StandardOutput.ReadToEndAsync()
        try {
            $ended = $p.WaitForExit(20 * 60 * 1000)
        } finally {
            if (-not $p.HasExited) { $p.Kill() }        # also on Ctrl+C
        }
        $env:DOTNET_PROCESSOR_COUNT = $null; $env:G3_LOG_LOOP_THREADS = $null
        if (-not $ended) { return @{ result = "RESULT;Crash;TooSlow;0;0;0;0;$threads"; loops = @() } }
        $lines = @($read.Result -split "`n" | ForEach-Object { $_.TrimEnd() })
        $result = @($lines | Where-Object { $_ -like 'RESULT;*' })
        if ($result.Count -eq 0) { $result = @("RESULT;Crash;;0;0;0;0;$threads") }
        return @{ result = $result[0]; loops = @($lines | Where-Object { $_ -like '`[LOOP`]*' }) }
    }

    if (Get-Command Get-CimInstance -ErrorAction SilentlyContinue) {
        # no sleep while this session measures
        $keep = Add-Type -Name Awake -Namespace G3 -PassThru -MemberDefinition '[DllImport("kernel32.dll")] public static extern uint SetThreadExecutionState(uint flags);'
        [void]$keep::SetThreadExecutionState([uint32]"0x80000001")
    }
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $said = @{}
    # 4 and 28 threads of every model first, then 20, then 8 and 16; then again
    $order = @()
    for ($round = 1; $round -le $rounds; $round++) {
        $groups = @(@($threadList | Select-Object -First 2)) + @($threadList | Select-Object -Skip 2 | ForEach-Object { , @($_) })
        foreach ($group in $groups) {
            foreach ($t in $table) {
                foreach ($n in $group) {
                    $versions = if ($round % 2) { "base", "new" } else { "new", "base" }
                    foreach ($v in $versions) { $order += , @($t, $v, $n, $round) }
                }
            }
        }
    }
    "up to $minutes minutes; $($order.Count) runs planned over $rounds rounds. Ctrl+C is safe, pasting again goes on."
    foreach ($cell in $order) {
        $t = $cell[0]; $model = $t[0]; $v = $cell[1]; $n = $cell[2]; $round = $cell[3]
        $all = @(Import-Csv $csv)
        if ($all | Where-Object { $_.model -eq $model -and $_.version -eq $v -and [int]$_.threads -eq $n -and [int]$_.round -eq $round }) { continue }
        if ($all | Where-Object { $_.model -eq $model -and ($_.status -like 'Exception*' -or $_.status -eq 'Crash') }) { continue }
        $past = @($all | Where-Object { $_.model -eq $model } | ForEach-Object { Num $_.process_s })
        $guess = if ($past.Count) { ($past | Measure-Object -Maximum).Maximum } else { [double]$t[4] }
        if ($clock.Elapsed.TotalSeconds + $guess -gt 60 * $minutes) { continue }
        $free = FreeGB
        if ($free -lt $t[1]) {
            if (-not $said[$model]) { "SKIPPED $model : needs about $($t[1]) GB free memory, there are $("{0:F1}" -f $free) GB"; $said[$model] = 1 }
            continue
        }
        $one = [Diagnostics.Stopwatch]::StartNew()
        $r = RunOne $model $v $n
        $f = $r.result -split ';'
        $seconds = $one.Elapsed.TotalSeconds.ToString("F1", $inv)
        Add-Content -Encoding ascii $csv "$model,$v,$n,$round,$($f[1]),$($f[2]),$($f[3]),$($f[4]),$($f[5]),$($f[6]),$seconds"
        foreach ($line in $r.loops) {
            if ($line -match '^\[LOOP\] at=(\S+) .* parts=(\d+) .* wall=([\d.]+)ms sum_busy=([\d.]+)ms') {
                Add-Content -Encoding ascii $loopCsv "$model,$v,$n,$round,$($Matches[1]),$($Matches[2]),$($Matches[3]),$($Matches[4])"
            }
        }
        "{0,5:F0} min  {1,-7} {2,-4} {3,2} threads  round {4}: {5,8} s  {6} {7}" -f $clock.Elapsed.TotalMinutes, $model, $v, $n, $round, $f[4], $f[1], $f[2]
        if ($f[1] -like 'Exception*' -or $f[1] -eq 'Crash') { "  $model failed ($($f[1])); it is left out from here on"; continue }
        if ([int]$f[7] -ne $n) { "STOPPED: asked for $n threads, the program saw $($f[7]). Send me this."; return }
        if ($f[2] -ne $t[3]) { "STOPPED: wrong result for $model ($v, $n threads): hash $($f[2]), known $($t[3]). Send me this and $csv"; return }
        Summary
    }
    Summary
    if ($keep) { [void]$keep::SetThreadExecutionState([uint32]"0x80000000") }

    $stamp = Get-Date -Format yyyyMMddHHmmss
    $u = "$root/upload-$stamp"
    New-Item -ItemType Directory "$u/cap128-cores" -Force | Out-Null
    Copy-Item $csv, $loopCsv, "$data/summary.md" "$u/cap128-cores/"
    $cpu = if (Get-Command Get-CimInstance -ErrorAction SilentlyContinue) { "$((Get-CimInstance Win32_Processor).Name), $([int]((Get-CimInstance Win32_ComputerSystem).TotalPhysicalMemory / 1GB)) GB" } else { "not Windows" }
    Set-Content -Encoding ascii "$u/cap128-cores/environment.txt" "$cpu; $([Environment]::ProcessorCount) logical processors; SDK $sdk; base $baseSha; new $newSha; scripts $harness"
    Get-Content "$data/summary.md"
    if (Setting "G3_NOPUSH" "") { "DONE (not pushed): $data/summary.md"; return }
    $names = @($env:USERNAME, $env:COMPUTERNAME, ':\') | Where-Object { $_ }
    if (Select-String -Path "$u/cap128-cores/*" -SimpleMatch -Pattern $names -Quiet) { "NOT pushed: a name or a path in the results. Tell me."; return }
    $env:GIT_AUTHOR_NAME = "geometry3Sharp CI"; $env:GIT_COMMITTER_NAME = "geometry3Sharp CI"
    $env:GIT_AUTHOR_EMAIL = "ci@example.invalid"; $env:GIT_COMMITTER_EMAIL = "ci@example.invalid"
    git -C $u init -q; git -C $u add cap128-cores
    git -C $u -c commit.gpgsign=false commit -q -m "Block limit of the triangle loops: a local run by thread count"
    git -C $u push -q https://github.com/HarmenGrosseDeters/geometry3Sharp.git "HEAD:refs/heads/runs/cap128-cores-$stamp"
    if ($LASTEXITCODE -eq 0) { "DONE: results pushed" } else { "Push failed: send me $data/summary.md and $csv" }
} finally { Pop-Location }
