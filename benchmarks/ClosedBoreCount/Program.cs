// Measurement for PR 4839 (closed-bore warning, issue #3248): MeshRobustRepair with plain defaults on the same files, once with
// the base library (d7dd93a3) and once with the PR's. The two differ in one source file, kept here as base_LostPieces.cs.txt.
//   dotnet run --project benchmarks/ClosedBoreCount -c Release -- <thingi|web> <first> <count> <data folder>
// Prints ids, counts, marks and times only; no geometry.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Security.Cryptography;

string corpus = args[0];
int first = int.Parse(args[1]), count = int.Parse(args[2]);
string data = Path.GetFullPath(args[^1]);
var clock = Stopwatch.StartNew();
const double DeadlineS = 23 * 60, TimeoutS = 240;
string root = Directory.GetCurrentDirectory(), here = Path.Combine(root, "benchmarks", "ClosedBoreCount");
string tmp = Path.Combine(Path.GetTempPath(), "closedbore");
if (Directory.Exists(tmp)) Directory.Delete(tmp, true);

Copy(root, Path.Combine(tmp, "base"));
File.Copy(Path.Combine(here, "base_LostPieces.cs.txt"), Path.Combine(tmp, "base", "mesh_ops", "MeshRobustRepairLostPieces.cs"), true);
foreach (var (arm, src) in new[] { ("base", Path.Combine(tmp, "base")), ("new", root) }) {
    Build(Path.Combine(src, "geometry3Sharp_netstandard.csproj"), Path.Combine(tmp, "lib" + arm), "-f", "net10.0");
    string w = Path.Combine(tmp, "w" + arm);
    Directory.CreateDirectory(w);
    File.Copy(Path.Combine(here, "Worker.cs.txt"), Path.Combine(w, "Worker.cs"));
    File.WriteAllText(Path.Combine(w, "Worker.csproj"), "<Project Sdk=\"Microsoft.NET.Sdk\"><PropertyGroup><OutputType>Exe</OutputType><TargetFramework>net10.0</TargetFramework></PropertyGroup>" +
        "<ItemGroup><Reference Include=\"geometry3Sharp\"><HintPath>" + Path.Combine(tmp, "lib" + arm, "geometry3Sharp.dll") + "</HintPath></Reference></ItemGroup></Project>");
    Build(Path.Combine(w, "Worker.csproj"), Path.Combine(w, "out"));
    Console.WriteLine($"library {arm} sha256 {Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(Path.Combine(w, "out", "geometry3Sharp.dll"))))[..16]}");
}

var list = File.ReadAllLines(Path.Combine(here, corpus + ".csv")).Skip(1).Skip(first).Take(count).Select(l => l.Split(',')).ToList();
string files = Path.Combine(data, "cbc");
Directory.CreateDirectory(files);
var fetchArgs = new List<string> { "-I", Path.Combine(here, "fetch.py"), root, files, "raw_meshes/93704.stl", "raw_meshes/43636.stl" };
fetchArgs.AddRange(list.Select(r => r[2]));
Check(Exec("python3", fetchArgs, 900, out string fetched), "fetch failed: " + fetched);

// canaries: 93704 must be newly marked, 43636 (right, unmarked) must stay unmarked
var (cb, cn) = (Repair("base", "93704.stl"), Repair("new", "93704.stl"));
var (rb, rn) = (Repair("base", "43636.stl"), Repair("new", "43636.stl"));
Console.WriteLine($"canary 93704 base [{cb}] new [{cn}]");
Console.WriteLine($"canary 43636 base [{rb}] new [{rn}]");
bool canary = cb != null && cn != null && rb != null && rn != null && !cb.Losses.Contains("NarrowSpace") && cn.Losses.Contains("NarrowSpace")
    && cb.Hash == cn.Hash && rb.Losses == "None" && rn.Losses == "None" && rb.Hash == rn.Hash;
Console.WriteLine(canary ? "CANARY PASS" : "CANARY FAIL");

int passed = 0, failed = 0, notRun = 0, warned = 0, warnedUnmarked = 0, dropped = 0, meshDiff = 0;
double sumBase = 0, sumNew = 0;
object gate = new();
// (two files at once on web models: repair of many takes a minute; the two versions of one file run after each other)
System.Threading.Tasks.Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(list.Select((r, i) => (r, i)), System.Collections.Concurrent.EnumerablePartitionerOptions.NoBuffering),
    new System.Threading.Tasks.ParallelOptions { MaxDegreeOfParallelism = corpus == "web" ? 2 : 1 }, item => {
    var (r, index) = item;
    string name = Path.GetFileName(r[2]);
    if (clock.Elapsed.TotalSeconds > DeadlineS) { lock (gate) { notRun++; Console.WriteLine($"ROW pos={r[0]} id={r[1]} NOTRUN"); } return; }
    bool newFirst = index % 2 == 1;
    Result one = Repair(newFirst ? "new" : "base", name), two = Repair(newFirst ? "base" : "new", name);
    Result b = newFirst ? two : one, a = newFirst ? one : two;
    lock (gate) {
    if (a == null || b == null) { failed++; Console.WriteLine($"ROW pos={r[0]} id={r[1]} FAILED base=[{b?.ToString() ?? error.GetValueOrDefault("base" + name)}] new=[{a?.ToString() ?? error.GetValueOrDefault("new" + name)}]"); return; }
    passed++;
    sumBase += b.Seconds; sumNew += a.Seconds;
    var flags = new List<string>();
    if (a.Hash != b.Hash || a.Ok != b.Ok) { meshDiff++; flags.Add("MESHDIFF"); }
    var added = a.Losses.Split(", ").Except(b.Losses.Split(", ")).Where(x => x != "None").ToList();
    if (added.Count > 0) { warned++; flags.Add("NEWWARN:" + string.Join("+", added)); if (b.Losses == "None") { warnedUnmarked++; flags.Add("WAS-UNMARKED"); } }
    if (b.Losses.Split(", ").Except(a.Losses.Split(", ")).Any(x => x != "None")) { dropped++; flags.Add("DROPPED"); }
    Console.WriteLine($"ROW pos={r[0]} id={r[1]} base=[{b}] new=[{a}] {string.Join(' ', flags)}");
    }
});
Console.WriteLine($"COUNTS corpus={corpus} first={first} asked={list.Count} run={passed} failed={failed} notrun={notRun} newwarn={warned} newwarn_unmarked={warnedUnmarked} dropped={dropped} meshdiff={meshDiff} seconds_base={sumBase:F1} seconds_new={sumNew:F1}");
Console.WriteLine($"REAL-DATA SUMMARY: cases={list.Count} passed={passed}");

Result Repair(string arm, string name)
{
    error.TryRemove(arm + name, out _);
    if (!Exec("dotnet", new List<string> { Path.Combine(tmp, "w" + arm, "out", "Worker.dll"), Path.Combine(files, name) }, TimeoutS, out string o)) { error[arm + name] = o.Contains("TIMEOUT") ? "timeout" : "crash"; return null; }
    string line = o.Split('\n').LastOrDefault(l => l.StartsWith("R|"));
    if (line == null) { error[arm + name] = "no result"; return null; }
    var p = line.Trim().Split('|');
    return new Result(p[1] == "True", p[2], p[3], double.Parse(p[4], System.Globalization.CultureInfo.InvariantCulture), double.Parse(p[5], System.Globalization.CultureInfo.InvariantCulture), int.Parse(p[6]), int.Parse(p[7]), p[8], double.Parse(p[9], System.Globalization.CultureInfo.InvariantCulture));
}

static void Check(bool ok, string message) { if (!ok) { Console.WriteLine(message); Environment.Exit(1); } }

static void Build(string project, string outDir, params string[] extra)
{
    var a = new List<string> { "build", project, "-c", "Release", "-o", outDir, "--nologo", "-v", "q" };
    a.AddRange(extra);
    Check(Exec("dotnet", a, 900, out string o), "build failed: " + o);
}

static bool Exec(string file, List<string> a, double timeoutS, out string output)
{
    var info = new ProcessStartInfo(file) { RedirectStandardOutput = true, RedirectStandardError = true };
    foreach (string s in a) info.ArgumentList.Add(s);
    using var p = Process.Start(info);
    var o = p.StandardOutput.ReadToEndAsync();
    var e = p.StandardError.ReadToEndAsync();
    if (!p.WaitForExit((int)(timeoutS * 1000))) { p.Kill(true); output = "TIMEOUT"; return false; }
    output = o.Result + e.Result;
    return p.ExitCode == 0;
}

static void Copy(string from, string to)
{
    Directory.CreateDirectory(to);
    foreach (string f in Directory.GetFiles(from)) File.Copy(f, Path.Combine(to, Path.GetFileName(f)));
    foreach (string d in Directory.GetDirectories(from))
        if (Path.GetFileName(d) is not (".git" or "bin" or "obj" or "tests" or "benchmarks" or "demos"))
            Copy(d, Path.Combine(to, Path.GetFileName(d)));
}

partial class Program { static readonly System.Collections.Concurrent.ConcurrentDictionary<string, string> error = new(); }

record Result(bool Ok, string Path, string Losses, double Filled, double Lost, int TrisIn, int TrisOut, string Hash, double Seconds)
{
    public override string ToString() => FormattableString.Invariant($"ok={Ok} path={Path} losses={Losses} filled={Filled:F4} lost={Lost:F4} tris={TrisIn}>{TrisOut} mesh={Hash} s={Seconds:F2}");
}
