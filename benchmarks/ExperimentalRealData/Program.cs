// Success rates of experimental classes on real data (issue with the pre-registration: see README.md).
//   dotnet run -- [features=a,b,...] [webfirst=N] <data folder>
// Data folder: usgs_*.tif and thingi_* (tools/real_sample.py). Features on textured web models (tangents, materials) draw
// as many Objaverse .glb (CC BY / CC0) as there are thingi files, from row "webfirst" of demos/PrintPrep/data/web_random_order.csv,
// into a folder of their own. Every case runs in a child process with a time limit. The judges use none of the code under test.
// Nothing prints geometry or local paths.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;

static partial class Program
{
    const int CaseSeconds = 90;
    static readonly string[] UsgsFeatures = { "tiles", "pad" };
    static readonly string[] ThingiFeatures = { "overhang", "layout", "loop", "catmull", "godot", "nesting" };
    static readonly string[] WebFeatures = { "tangents", "materials" };
    static readonly string[] AllFeatures = UsgsFeatures.Concat(ThingiFeatures).Concat(WebFeatures).ToArray();

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        if (args.Length >= 3 && args[0] == "--case") return Child(args[1], args.Skip(2).ToArray());
        if (args.Length < 1) { Console.WriteLine("usage: [features=a,b] [webfirst=N] <data folder>"); return 2; }
        string data = args[^1];
        string[] features = AllFeatures;
        int webFirst = 1100;
        foreach (string a in args.Take(args.Length - 1)) {
            if (a.StartsWith("features=")) features = a.Substring(9).Split(',', StringSplitOptions.RemoveEmptyEntries);
            else if (a.StartsWith("webfirst=")) webFirst = int.Parse(a.Substring(9));
            else { Console.WriteLine("unknown argument"); return 2; }
        }
        if (features.Except(AllFeatures).Any()) { Console.WriteLine("unknown feature"); return 2; }

        bool canaryOk = true;
        foreach (string f in features) {
            bool ok = Canary(f, out string why);
            Console.WriteLine($"canary {f}: {(ok ? "ok (known case right, planted faults caught)" : "WRONG: " + why)}");
            canaryOk &= ok;
        }
        Console.WriteLine(canaryOk ? "CANARY PASS" : "CANARY FAIL");
        if (!canaryOk) return 1;

        string[] usgs = Directory.GetFiles(data, "usgs_*.tif").OrderBy(p => p, StringComparer.Ordinal).ToArray();
        string[] thingi = Directory.GetFiles(data, "thingi_*").OrderBy(p => p, StringComparer.Ordinal).ToArray();
        string[] web = Array.Empty<string>();
        string webDir = null;
        if (features.Intersect(WebFeatures).Any() && thingi.Length > 0) {
            webDir = Directory.CreateTempSubdirectory("g3web").FullName;
            web = FetchWeb(webDir, webFirst, thingi.Length);
        }

        var rows = new List<Row>();
        var total = Stopwatch.StartNew();
        try {
            foreach (string f in features) {
                var cases = new List<string[]>();
                if (UsgsFeatures.Contains(f)) {
                    // odd windows are in degrees with metre heights: slopes mean nothing there
                    foreach (string p in usgs) if (f != "pad" || int.Parse(Path.GetFileName(p).Split('_')[1]) % 2 == 0) cases.Add(new[] { p });
                } else if (f == "nesting") {
                    for (int i = 0; i + 10 <= thingi.Length || (i == 0 && thingi.Length > 0); i += 3)
                        cases.Add(thingi.Skip(i).Take(10).ToArray());
                } else foreach (string p in ThingiFeatures.Contains(f) ? thingi : web) cases.Add(new[] { p });
                int n = 0;
                foreach (string[] c in cases) {
                    Row r = total.Elapsed.TotalMinutes > 24 ? new Row { Feature = f, Status = "notrun", Detail = "time budget of the run" } : RunChild(f, c);
                    r.Case = f == "nesting" ? "set" + n : Id(c[0]);
                    r.Files = c.Select(Id).ToArray();
                    n++;
                    rows.Add(r);
                    Console.WriteLine($"row| {f} | {r.Case} | {r.Status} | {r.Ms} ms | {r.Detail}");
                }
            }
        } finally {
            if (webDir != null) Directory.Delete(webDir, true);
        }

        Console.WriteLine();
        Console.WriteLine("| feature | tested | right | wrong, no warning | refused or marked | crash or timeout | not applicable / not run | median ms | max ms |");
        Console.WriteLine("|---|---|---|---|---|---|---|---|---|");
        foreach (string f in features) {
            var g = rows.Where(r => r.Feature == f).ToList();
            int C(params string[] s) => g.Count(r => s.Contains(r.Status));
            var ms = g.Where(r => r.Status is "right" or "wrong" or "refused").Select(r => r.Ms).OrderBy(x => x).ToList();
            Console.WriteLine($"| {f} | {C("right", "wrong", "refused", "crash", "timeout")} | {C("right")} | {C("wrong")} | {C("refused")} | {C("crash", "timeout")} | {C("skip", "notrun")} | {(ms.Count > 0 ? ms[ms.Count / 2] : 0)} | {(ms.Count > 0 ? ms[^1] : 0)} |");
        }
        // a data file passes when no case that used it ended wrong, crashed, timed out or was not run
        var bad = new HashSet<string>(rows.Where(r => r.Status is "wrong" or "crash" or "timeout" or "notrun").SelectMany(r => r.Files));
        int files = usgs.Length + thingi.Length;
        int failed = usgs.Concat(thingi).Count(p => bad.Contains(Id(p)));
        // the workflow counts data files only (cases = usgs + thingi), so a failed or missing web model takes one pass away
        bool webRun = features.Intersect(WebFeatures).Any();
        var webBad = rows.Where(r => WebFeatures.Contains(r.Feature) && r.Status is "wrong" or "crash" or "timeout" or "notrun").Select(r => r.Case).Distinct().Count();
        int missing = webRun ? Math.Max(0, thingi.Length - web.Length) : 0;
        if (webBad + missing > 0) Console.WriteLine($"web models failed: {webBad}, not fetched: {missing}");
        Console.WriteLine($"REAL-DATA SUMMARY: cases={files} passed={Math.Max(0, files - failed - webBad - missing)}");
        return 0;
    }

    sealed class Row
    {
        public string Feature, Case, Status, Detail;
        public string[] Files = Array.Empty<string>();
        public long Ms;
    }

    static string Id(string path)
    {
        string n = Path.GetFileNameWithoutExtension(path);
        if (n.StartsWith("usgs_")) { var s = n.Split('_'); return "usgs_" + s[1] + "_" + s[2]; }
        return n;
    }

    static Row RunChild(string feature, string[] files)
    {
        var psi = new ProcessStartInfo(Environment.ProcessPath) { RedirectStandardOutput = true, RedirectStandardError = true, UseShellExecute = false };
        if (Path.GetFileNameWithoutExtension(Environment.ProcessPath) == "dotnet") psi.ArgumentList.Add(typeof(Program).Assembly.Location);
        psi.ArgumentList.Add("--case");
        psi.ArgumentList.Add(feature);
        foreach (string f in files) psi.ArgumentList.Add(f);
        var sw = Stopwatch.StartNew();
        using var p = Process.Start(psi);
        var so = p.StandardOutput.ReadToEndAsync();
        var se = p.StandardError.ReadToEndAsync();
        if (!p.WaitForExit(CaseSeconds * 1000)) {
            p.Kill(true);
            p.WaitForExit();
            return new Row { Feature = feature, Status = "timeout", Ms = sw.ElapsedMilliseconds, Detail = $"over {CaseSeconds} s" };
        }
        string line = so.Result.Split('\n').LastOrDefault(l => l.StartsWith("RESULT\t"));
        if (line == null) {
            string err = se.Result.Split('\n').FirstOrDefault(l => l.Contains("Exception") || l.Contains("Out of memory")) ?? "exit " + p.ExitCode;
            return new Row { Feature = feature, Status = "crash", Ms = sw.ElapsedMilliseconds, Detail = Clean(err) };
        }
        string[] s = line.TrimEnd().Split('\t');
        return new Row { Feature = feature, Status = s[1], Ms = long.Parse(s[2]), Detail = s[3] };
    }

    static string Clean(string s)
    {
        s = System.Text.RegularExpressions.Regex.Replace(s, @"(/[^\s/:'""]+){2,}/?", "<path>").Replace('\t', ' ').Replace('|', '/').Trim();
        return s.Length > 200 ? s.Substring(0, 200) : s;
    }

    /// <summary>Verdict of one case. Ms is the time of the library call only.</summary>
    sealed class Verdict
    {
        public string Status = "right";
        public string Detail = "";
        public long Ms;
        public static Verdict Right(long ms, string d = "") => new Verdict { Ms = ms, Detail = d };
        public static Verdict Wrong(long ms, string d) => new Verdict { Status = "wrong", Ms = ms, Detail = d };
        public static Verdict Refused(long ms, string d) => new Verdict { Status = "refused", Ms = ms, Detail = d };
        public static Verdict Skip(string d) => new Verdict { Status = "skip", Detail = d };
    }

    static int Child(string feature, string[] files)
    {
        Verdict v = Run(feature, files, 0);
        Console.WriteLine($"RESULT\t{v.Status}\t{v.Ms}\t{Clean(v.Detail)}");
        return 0;
    }

    static Verdict Run(string feature, string[] files, int plant) => feature switch {
        "tiles" => Tiles(LoadGrid(files[0]), plant),
        "pad" => Pads(LoadGrid(files[0]), Id(files[0]), plant),
        "overhang" => Overhang(LoadTris(files[0]), plant),
        "layout" => Layout(LoadTris(files[0]), plant),
        "loop" => Loop(LoadTris(files[0]), plant),
        "catmull" => Catmull(LoadTris(files[0]), plant),
        "godot" => GodotData(LoadTris(files[0]), plant),
        "nesting" => Nesting(files.Select(LoadTris).ToList(), plant),
        "tangents" => Tangents(Glb.Load(files[0]), plant),
        "materials" => Materials(files[0], plant),
        _ => throw new ArgumentException(feature),
    };

    static int Faults(string feature) => feature switch { "tiles" => 4, "pad" => 3, "materials" => 3, "loop" or "catmull" or "layout" or "nesting" => 2, _ => 1 };

    static bool Canary(string feature, out string why)
    {
        why = "";
        try {
            Verdict good = RunCanary(feature, 0);
            if (good.Status != "right") { why = "known case judged " + good.Status + ": " + good.Detail; return false; }
            for (int plant = 1; plant <= Faults(feature); plant++) {
                Verdict bad = RunCanary(feature, plant);
                if (bad.Status != "wrong") { why = $"planted fault {plant} judged {bad.Status}: {bad.Detail}"; return false; }
                Console.WriteLine($"  planted fault {plant} in {feature} caught: {bad.Detail}");
            }
            return true;
        } catch (Exception e) {
            why = Clean(e.GetType().Name + ": " + e.Message + " " + e.StackTrace);
            return false;
        }
    }
}
