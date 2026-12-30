& {
$g = "D:/g3"; $jobs = 16; $hours = $(if ($g3hours) { $g3hours } else { 3 }); $files = 0      # $hours: how long it runs. $files: 0 = as many as fit
$library = "d1f6fefa39d13ca111ce3be61d33514323f6f991"  # the version that is measured
$harness = "e880452834a3664f85f05d07e03b849d7388267f"                               # the scripts that measure it
New-Item -ItemType Directory -Force "$g/tmp", "$g/rates" | Out-Null
$env:TEMP = "$g/tmp"; $env:TMP = "$g/tmp"
$env:NUGET_PACKAGES = "$g/nuget"; $env:NUGET_HTTP_CACHE_PATH = "$g/nuget-http"; $env:NUGET_PLUGINS_CACHE_PATH = "$g/nuget-plugins"
$env:PIP_CACHE_DIR = "$g/pip"; $env:ZIG_GLOBAL_CACHE_DIR = "$g/zig-cache"; $env:ZIG_LOCAL_CACHE_DIR = "$g/zig-cache"
$env:DOTNET_CLI_HOME = "$g/dotnet-home"; $env:MSBUILDDISABLENODEREUSE = "1"; $env:UseSharedCompilation = "false"; $env:PYTHONDONTWRITEBYTECODE = "1"
$env:GIT_AUTHOR_NAME = "geometry3Sharp CI"; $env:GIT_COMMITTER_NAME = "geometry3Sharp CI"
$env:GIT_AUTHOR_EMAIL = "ci@example.invalid"; $env:GIT_COMMITTER_EMAIL = "ci@example.invalid"
$run = "$g/rates/$($library.Substring(0,8))"; $src = "$run/src"; $data = "$run/data"; $rows = "$data/rows.jsonl"
$url = "https://github.com/HarmenGrosseDeters/geometry3Sharp.git"
New-Item -ItemType Directory -Force $run | Out-Null
if (-not (Test-Path "$src/.git")) { git clone -q --no-checkout -c core.autocrlf=false -c core.longpaths=true $url $src }
git -C $src fetch -q origin $library $harness
git -C $src checkout -q --force --detach $library
if ($LASTEXITCODE -ne 0) { "STOPPED: checkout failed"; return }
git -C $src checkout -q $harness -- benchmarks/MeshAutoRepairThingi benchmarks/RealDataModulesThingi/draw_web_list.py benchmarks/RealDataModulesThingi/scanned_sets.py
if ($LASTEXITCODE -ne 0) { "STOPPED: the scripts are missing"; return }
$oldRoll = $env:DOTNET_ROLL_FORWARD; $oldPath = $env:PYTHONPATH
# dotnet is called from outside the checkout with full paths: the installed SDK is used, nothing is downloaded
Push-Location $g
try {
  $sdk = "$(dotnet --version 2>$null)"
  if ($sdk -notlike '1[01].*') { "STOPPED: no installed .NET SDK 10 or 11 found. Send me this line."; return }
  $rt = @(dotnet --list-runtimes | Where-Object { $_ -like 'Microsoft.NETCore.App *' } | ForEach-Object { ($_ -split ' ')[1] })
  if (-not ($rt -like '10.*')) { $env:DOTNET_ROLL_FORWARD = 'Major' }
  "SDK $sdk; building"
  $bench = "$src/benchmarks/MeshAutoRepairThingi"
  dotnet build "$bench/MeshAutoRepairThingi.csproj" -c Release -v q -clp:ErrorsOnly -p:RunAnalyzers=false
  if ($LASTEXITCODE -ne 0) { "STOPPED: build failed"; return }
  # the judge is C++; the Zig compiler (MIT, from its Python package) builds it, installed under $g only
  $env:PYTHONPATH = "$g/zig"
  if (-not (Test-Path "$g/zig/ziglang")) { python -m pip install --quiet --disable-pip-version-check --target "$g/zig" ziglang==0.17.1 }
  $judge = "$run/judge.exe"
  python -m ziglang c++ -O3 -std=c++17 -ffp-contract=off -o $judge "$bench/judge_autorepair.cpp"
  if ($LASTEXITCODE -ne 0) { "STOPPED: the judge does not compile"; return }
  $env:PYTHONPATH = $oldPath
  python "$bench/laptop_rates.py" run --data $data --judge $judge --jobs $jobs --hours $hours --files $files
  if ($LASTEXITCODE -ne 0) { "STOPPED or wrong canary: send me the lines above. Pasting the block again goes on where it stopped."; return }
  $u = "$run/upload-$(Get-Date -Format yyyyMMddHHmmss)"
  New-Item -ItemType Directory "$u/repair-small-web" | Out-Null
  Copy-Item $rows "$u/repair-small-web/"
  python "$bench/laptop_rates.py" summary $rows | Set-Content -Encoding ascii "$u/repair-small-web/summary.md"
  Set-Content -Encoding ascii "$u/repair-small-web/environment.txt" "SDK $sdk; library $library; scripts $harness; $jobs jobs; $hours h"
  if (Select-String -Path "$u/repair-small-web/*" -SimpleMatch -Pattern $env:USERNAME, $env:COMPUTERNAME, ':\' -Quiet) { "NOT pushed: a name or a path in the rows. Tell me."; return }
  git -C $u init -q; git -C $u add repair-small-web
  git -C $u -c commit.gpgsign=false commit -q -m "Repair of small web models: a local run"
  git -C $u push -q $url "HEAD:refs/heads/runs/repair-small-web-$(Get-Date -Format yyyyMMddHHmmss)"
  if ($LASTEXITCODE -eq 0) { "DONE: results pushed" } else { "Push failed: send me the file $u/repair-small-web/summary.md and $rows" }
} finally { Pop-Location; $env:DOTNET_ROLL_FORWARD = $oldRoll; $env:PYTHONPATH = $oldPath }
}
