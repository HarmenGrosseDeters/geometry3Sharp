<#
.SYNOPSIS
  Plain-Windows (no WSL) scaling check for #4570: fetches the 12 boolean pairs
  (6 original + 6 ordinary) into %TEMP%, measures ExactMeshBoolean at 1, 2, 4
  and 8 threads pinned to separate performance cores, verifies identical hashes
  across all thread counts, prints one short table + continue/close verdict,
  and deletes the downloaded models unconditionally.

.USAGE (one command in PowerShell, <= 10 min):
  powershell -NoProfile -ExecutionPolicy Bypass -Command "iwr https://raw.githubusercontent.com/HarmenGrosseDeters/geometry3Sharp/test/4570-cure2-four-runs/tools/cure2_bench/run_par_scaling_win.ps1 -UseBasicParsing | iex"
  # Or from a local checkout:
  powershell -NoProfile -ExecutionPolicy Bypass -File tools\cure2_bench\run_par_scaling_win.ps1
#>
param(
    [string]$Commit = "8f1a051341a34442a4abf706dcb10531dc2881cf",
    [int]$Reps = 3,
    [int]$MaxMinutes = 10
)

$ErrorActionPreference = "Stop"
$ProgressPreference = "SilentlyContinue"
$swAll = [System.Diagnostics.Stopwatch]::StartNew()
$deadline = [DateTime]::UtcNow.AddMinutes($MaxMinutes)

$work = Join-Path ([System.IO.Path]::GetTempPath()) ("g3_par4570_" + [Guid]::NewGuid().ToString("N").Substring(0, 8))
$modelsDir = Join-Path $work "models"
$srcDir = Join-Path $work "src"
$appDir = Join-Path $work "app"
New-Item -ItemType Directory -Force -Path $modelsDir, $srcDir, $appDir | Out-Null

$ids = @(
    "101330", "109015",
    "1514905", "200083",
    "37962", "398304",
    "50879", "548864",
    "668057", "697229",
    "77508", "789085",
    "112834", "112835"
)
$baseUrl = "https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/2d5d3b2f3cd3711028ad75b12788c13b25559ec6/raw_meshes"

try {
    if (-not (Get-Command dotnet -ErrorAction SilentlyContinue)) {
        throw "dotnet SDK 10.0+ is required on PATH."
    }

    Write-Host "Fetching source archive at $Commit ..."
    $zipPath = Join-Path $work "repo.zip"
    $tarUrl = "https://codeload.github.com/HarmenGrosseDeters/geometry3Sharp/zip/$Commit"
    Invoke-WebRequest -Uri $tarUrl -OutFile $zipPath -UseBasicParsing -TimeoutSec 120
    Expand-Archive -Path $zipPath -DestinationPath $srcDir -Force
    Remove-Item $zipPath -Force -ErrorAction SilentlyContinue
    $repoRoot = (Get-ChildItem -Path $srcDir -Directory | Select-Object -First 1).FullName

    Write-Host "Fetching 14 Thingi10K STL models into temp folder ..."
    foreach ($id in $ids) {
        if ([DateTime]::UtcNow -ge $deadline) { throw "Time limit ($MaxMinutes min) reached during download." }
        $dst = Join-Path $modelsDir "$id.stl"
        for ($a = 1; $a -le 3; $a++) {
            try {
                Invoke-WebRequest -Uri "$baseUrl/$id.stl" -OutFile $dst -UseBasicParsing -TimeoutSec 120
                if ((Get-Item $dst).Length -gt 0) { break }
            } catch {
                if ($a -eq 3) { throw }
                Start-Sleep -Seconds (2 * $a)
            }
        }
    }

    # Tiny self-contained C# harness with Win32 P-core pinning (GetSystemCpuSetInformation)
    $csproj = @"
<Project Sdk="Microsoft.NET.Sdk">
  <PropertyGroup>
    <OutputType>Exe</OutputType>
    <TargetFramework>net10.0</TargetFramework>
    <ImplicitUsings>disable</ImplicitUsings>
    <Nullable>disable</Nullable>
    <ServerGarbageCollection>false</ServerGarbageCollection>
    <AllowUnsafeBlocks>true</AllowUnsafeBlocks>
    <RunAnalyzers>false</RunAnalyzers>
  </PropertyGroup>
  <ItemGroup>
    <ProjectReference Include="$repoRoot\geometry3Sharp_netstandard.csproj" />
  </ItemGroup>
</Project>
"@
    Set-Content -Path (Join-Path $appDir "ParWin.csproj") -Value $csproj -Encoding UTF8

    $cs = @'
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using g3;

class ParWin
{
    [DllImport("kernel32.dll", SetLastError = true)]
    static extern bool GetSystemCpuSetInformation(IntPtr info, uint bufferLength, out uint returnedLength, IntPtr process, uint flags);

    record CpuEntry(ushort Group, byte LogicalIndex, byte CoreIndex, byte EfficiencyClass);
    record PairSpec(string Name, string Suite, string IdA, string IdB, ExactMeshBoolean.Operations Op, Vector3d OffsetB, double RotDegB);

    static List<CpuEntry> DetectCpuSets()
    {
        var list = new List<CpuEntry>();
        if (!RuntimeInformation.IsOSPlatform(OSPlatform.Windows))
            return list;
        uint needed = 0;
        GetSystemCpuSetInformation(IntPtr.Zero, 0, out needed, Process.GetCurrentProcess().Handle, 0);
        if (needed == 0) return list;
        IntPtr buf = Marshal.AllocHGlobal((int)needed);
        try {
            if (!GetSystemCpuSetInformation(buf, needed, out uint ret, Process.GetCurrentProcess().Handle, 0))
                return list;
            int off = 0;
            while (off + 20 <= ret) {
                int size = Marshal.ReadInt32(buf, off);
                int type = Marshal.ReadInt32(buf, off + 4);
                if (size <= 0) break;
                if (type == 0) { // CpuSetInformation
                    ushort group = (ushort)Marshal.ReadInt16(buf, off + 12);
                    byte logIdx = Marshal.ReadByte(buf, off + 14);
                    byte coreIdx = Marshal.ReadByte(buf, off + 15);
                    byte effClass = Marshal.ReadByte(buf, off + 18);
                    list.Add(new CpuEntry(group, logIdx, coreIdx, effClass));
                }
                off += size;
            }
        } finally {
            Marshal.FreeHGlobal(buf);
        }
        return list;
    }

    static List<int> SelectDistinctPCores(out string desc)
    {
        var entries = DetectCpuSets().Where(e => e.Group == 0 && e.LogicalIndex < 64).ToList();
        if (entries.Count > 0) {
            byte maxEff = entries.Max(e => e.EfficiencyClass);
            var pCores = entries
                .Where(e => e.EfficiencyClass == maxEff)
                .GroupBy(e => e.CoreIndex)
                .OrderBy(g => g.Key)
                .Select(g => (int)g.OrderBy(e => e.LogicalIndex).First().LogicalIndex)
                .ToList();
            int eCoreCount = entries.Where(e => e.EfficiencyClass < maxEff).Select(e => e.CoreIndex).Distinct().Count();
            desc = $"P-cores={pCores.Count} (eff={maxEff}, logical=[{string.Join(",", pCores)}]), E-cores={eCoreCount}, totalLogical={entries.Count}";
            return pCores;
        }
        int n = Math.Min(64, Environment.ProcessorCount);
        desc = $"fallback logicalCPUs={n}";
        return Enumerable.Range(0, n).ToList();
    }

    static DMesh3 CenterAndNormalize(DMesh3 src, Vector3d offset, double rotDeg)
    {
        var m = new DMesh3(src);
        var b = m.GetBounds();
        double scale = 1.0 / Math.Max(1e-9, b.MaxDim);
        Vector3d c = b.Center;
        bool hasRot = rotDeg != 0;
        Quaterniond q = hasRot ? Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, rotDeg) : Quaterniond.Identity;
        foreach (int vid in m.VertexIndices()) {
            Vector3d v = (m.GetVertex(vid) - c) * scale;
            if (hasRot) v = q * v;
            m.SetVertex(vid, v + offset);
        }
        return m;
    }

    static string MeshHash(DMesh3 m)
    {
        if (m == null) return "";
        using var sha = SHA256.Create();
        var buf = new byte[24];
        foreach (int vid in m.VertexIndices()) {
            Vector3d v = m.GetVertex(vid);
            Buffer.BlockCopy(BitConverter.GetBytes(v.x), 0, buf, 0, 8);
            Buffer.BlockCopy(BitConverter.GetBytes(v.y), 0, buf, 8, 8);
            Buffer.BlockCopy(BitConverter.GetBytes(v.z), 0, buf, 16, 8);
            sha.TransformBlock(buf, 0, 24, null, 0);
        }
        var tbuf = new byte[12];
        foreach (int tid in m.TriangleIndices()) {
            Index3i t = m.GetTriangle(tid);
            Buffer.BlockCopy(BitConverter.GetBytes(t.a), 0, tbuf, 0, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(t.b), 0, tbuf, 4, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(t.c), 0, tbuf, 8, 4);
            sha.TransformBlock(tbuf, 0, 12, null, 0);
        }
        sha.TransformFinalBlock(Array.Empty<byte>(), 0, 0);
        return Convert.ToHexString(sha.Hash).Substring(0, 16);
    }

    static PairSpec[] Pairs = new[] {
        new PairSpec("S_112834_r1",        "original", "112834",  "112834",  ExactMeshBoolean.Operations.Union,        Vector3d.Zero,              1),
        new PairSpec("S_668057_r13",       "original", "668057",  "668057",  ExactMeshBoolean.Operations.Intersection, new Vector3d(0.03,0.02,0.01),13),
        new PairSpec("S_77508_r1",         "original", "77508",   "77508",   ExactMeshBoolean.Operations.Difference,   Vector3d.Zero,              1),
        new PairSpec("S_50879_r1",         "original", "50879",   "50879",   ExactMeshBoolean.Operations.Union,        Vector3d.Zero,              1),
        new PairSpec("P_112834_112835_c",  "original", "112834",  "112835",  ExactMeshBoolean.Operations.Difference,   new Vector3d(0.02,0.01,0.01),11),
        new PairSpec("S_101330_r1",        "original", "101330",  "101330",  ExactMeshBoolean.Operations.Intersection, Vector3d.Zero,              1),
        new PairSpec("p20_101330_109015",  "ordinary", "101330",  "109015",  ExactMeshBoolean.Operations.Intersection, new Vector3d(0.25,0.20,0.15),0),
        new PairSpec("p21_1514905_200083", "ordinary", "1514905", "200083",  ExactMeshBoolean.Operations.Union,        new Vector3d(0.25,0.20,0.15),0),
        new PairSpec("p22_37962_398304",   "ordinary", "37962",   "398304",  ExactMeshBoolean.Operations.Difference,   new Vector3d(0.25,0.20,0.15),0),
        new PairSpec("p24_50879_548864",   "ordinary", "50879",   "548864",  ExactMeshBoolean.Operations.Union,        new Vector3d(0.25,0.20,0.15),0),
        new PairSpec("p26_668057_697229",  "ordinary", "668057",  "697229",  ExactMeshBoolean.Operations.Intersection, new Vector3d(0.25,0.20,0.15),0),
        new PairSpec("p28_77508_789085",   "ordinary", "77508",   "789085",  ExactMeshBoolean.Operations.Difference,   new Vector3d(0.25,0.20,0.15),0),
    };

    static int RunWorker(string modelsDir, int threads, int reps, string outTsv, string maskHex)
    {
        if (RuntimeInformation.IsOSPlatform(OSPlatform.Windows) && !string.IsNullOrEmpty(maskHex)) {
            ulong mask = ulong.Parse(maskHex, NumberStyles.HexNumber, CultureInfo.InvariantCulture);
            Process.GetCurrentProcess().ProcessorAffinity = (IntPtr)(long)mask;
        }
        var loaded = new Dictionary<string, DMesh3>();
        foreach (var s in Pairs) {
            foreach (var id in new[] { s.IdA, s.IdB }) {
                if (!loaded.ContainsKey(id))
                    loaded[id] = new DMesh3(StandardMeshReader.ReadMergedMesh(Path.Combine(modelsDir, id + ".stl")), true);
            }
        }
        var proc = Process.GetCurrentProcess();
        var lines = new List<string>();
        foreach (var s in Pairs) {
            DMesh3 a = CenterAndNormalize(loaded[s.IdA], Vector3d.Zero, 0);
            DMesh3 b = CenterAndNormalize(loaded[s.IdB], s.OffsetB, s.RotDegB);
            new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), s.Op).Compute(); // warm-up
            var walls = new List<double>();
            var cpus = new List<double>();
            string hash = "", status = "";
            for (int r = 0; r < reps; ++r) {
                var aRun = new DMesh3(a);
                var bRun = new DMesh3(b);
                GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
                var c0 = proc.TotalProcessorTime;
                var sw = Stopwatch.StartNew();
                var eb = new ExactMeshBoolean(aRun, bRun, s.Op);
                eb.Compute();
                sw.Stop();
                double w = sw.Elapsed.TotalMilliseconds;
                double c = (proc.TotalProcessorTime - c0).TotalMilliseconds;
                walls.Add(w);
                cpus.Add(c);
                status = eb.Status.ToString();
                string h = MeshHash(eb.Result);
                if (hash == "") hash = h;
                else if (hash != h) throw new InvalidOperationException($"Hash mismatch within t={threads} on {s.Name}");
            }
            walls.Sort(); cpus.Sort();
            double mw = walls[walls.Count / 2];
            double mc = cpus[cpus.Count / 2];
            lines.Add(string.Format(CultureInfo.InvariantCulture, "{0}\t{1}\t{2:F2}\t{3:F2}\t{4}\t{5}", s.Suite, s.Name, mw, mc, status, hash));
        }
        File.WriteAllLines(outTsv, lines);
        return 0;
    }

    static int Main(string[] args)
    {
        if (args[0] == "worker")
            return RunWorker(args[1], int.Parse(args[2]), int.Parse(args[3]), args[4], args.Length > 5 ? args[5] : "");

        string modelsDir = args[0];
        int reps = int.Parse(args[1]);
        double maxSec = double.Parse(args[2], CultureInfo.InvariantCulture) * 60.0;
        string selfDll = typeof(ParWin).Assembly.Location;
        var pCores = SelectDistinctPCores(out string topoDesc);
        Console.WriteLine($"CPU topology: {topoDesc}");
        Console.WriteLine($"Pre-registered rule (#4570): CONTINUE if S(4) < 3.0x or S(8) < 4.5x (12 pairs combined, 0 hash mismatches); else CLOSE normal-boolean parallelism follow-up.");
        Console.WriteLine();

        var swTotal = Stopwatch.StartNew();
        var refHashes = new Dictionary<string, string>();
        int mismatches = 0;
        double baseAll = 0, baseOrig = 0, baseOrd = 0;
        double s4 = -1, s8 = -1;
        string[] rows = new string[4];
        int rowIdx = 0;

        foreach (int t in new[] { 1, 2, 4, 8 }) {
            if (t > pCores.Count) {
                Console.WriteLine($"Skipping t={t}: only {pCores.Count} distinct P-cores detected.");
                continue;
            }
            if (swTotal.Elapsed.TotalSeconds > maxSec) {
                Console.WriteLine($"Stopping before t={t}: time budget reached.");
                break;
            }
            ulong mask = 0;
            for (int i = 0; i < t; ++i) mask |= 1UL << pCores[i];
            string outTsv = Path.Combine(Path.GetDirectoryName(selfDll), $"res_t{t}.tsv");
            var psi = new ProcessStartInfo("dotnet", $"\"{selfDll}\" worker \"{modelsDir}\" {t} {reps} \"{outTsv}\" {mask:X}") {
                UseShellExecute = false
            };
            psi.Environment["DOTNET_PROCESSOR_COUNT"] = t.ToString(CultureInfo.InvariantCulture);
            using var p = Process.Start(psi);
            int remainMs = Math.Max(1000, (int)((maxSec - swTotal.Elapsed.TotalSeconds) * 1000));
            if (!p.WaitForExit(remainMs)) {
                try { p.Kill(true); } catch { }
                Console.WriteLine($"Stopping at t={t}: timeout.");
                break;
            }
            if (p.ExitCode != 0) throw new InvalidOperationException($"Worker t={t} failed with exit code {p.ExitCode}");

            double wAll = 0, cAll = 0, wOrig = 0, wOrd = 0;
            int tm = 0;
            foreach (var ln in File.ReadAllLines(outTsv)) {
                var cols = ln.Split('\t');
                string suite = cols[0], name = cols[1], status = cols[4], hash = cols[5];
                double w = double.Parse(cols[2], CultureInfo.InvariantCulture);
                double c = double.Parse(cols[3], CultureInfo.InvariantCulture);
                wAll += w; cAll += c;
                if (suite == "original") wOrig += w; else wOrd += w;
                string sig = status + ":" + hash;
                if (!refHashes.ContainsKey(name)) refHashes[name] = sig;
                else if (refHashes[name] != sig) { tm++; mismatches++; }
            }
            if (t == 1) { baseAll = wAll; baseOrig = wOrig; baseOrd = wOrd; }
            double spAll = baseAll / wAll, spOrig = baseOrig / wOrig, spOrd = baseOrd / wOrd;
            if (t == 4) s4 = spAll;
            if (t == 8) s8 = spAll;
            rows[rowIdx++] = $"| {t,7} | {wAll/1000,7:F2}s | {cAll/1000,7:F2}s | {cAll/wAll,5:F2} | {spAll,6:F2}x | {spOrig,6:F2}x | {spOrd,6:F2}x | {tm,8} |";
        }

        Console.WriteLine("| threads | 12p wall | 12p CPU  | cores | S(all)  | S(orig) | S(ord)  | mismatch |");
        Console.WriteLine("|--------:|---------:|---------:|------:|--------:|--------:|--------:|---------:|");
        for (int i = 0; i < rowIdx; ++i) Console.WriteLine(rows[i]);
        Console.WriteLine();
        if (mismatches > 0) {
            Console.WriteLine($"VERDICT: INVALID ({mismatches} hash mismatches across thread counts).");
            return 1;
        }
        bool cont = (s4 > 0 && s4 < 3.0) || (s8 > 0 && s8 < 4.5);
        string s8txt = s8 > 0 ? $"S(8)={s8:F2}x" : "S(8)=n/a";
        Console.WriteLine($"VERDICT: {(cont ? "CONTINUE #4570" : "CLOSE #4570")} (S(4)={s4:F2}x, {s8txt}, elapsed={swTotal.Elapsed.TotalSeconds:F1}s, 0 hash mismatches).");
        return 0;
    }
}
'@
    Set-Content -Path (Join-Path $appDir "Program.cs") -Value $cs -Encoding UTF8

    Write-Host "Building harness (Release, net10.0) ..."
    $binDir = Join-Path $appDir "bin"
    dotnet build (Join-Path $appDir "ParWin.csproj") -c Release -p:RunAnalyzers=false -o $binDir --nologo -v quiet
    if ($LASTEXITCODE -ne 0) { throw "dotnet build failed." }

    $remainMin = [Math]::Max(0.5, $MaxMinutes - $swAll.Elapsed.TotalMinutes)
    dotnet (Join-Path $binDir "ParWin.dll") $modelsDir $Reps ($remainMin.ToString([System.Globalization.CultureInfo]::InvariantCulture))
    if ($LASTEXITCODE -ne 0) { throw "ParWin exited with code $LASTEXITCODE" }
}
finally {
    if (Test-Path $work) {
        Remove-Item -Path $work -Recurse -Force -ErrorAction SilentlyContinue
        Write-Host "Deleted temporary models and build files."
    }
}
