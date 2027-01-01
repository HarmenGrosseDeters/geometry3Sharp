// Review of PR 4831 (#3201), not for merging: old against new library, in separate processes that alternate (old, new, new, old), on 4 threads and on 1.
//   --canary                       builds the libraries, checks that old and new agree and that a planted fault is seen, then times the bumpy sphere
//   <mesh> <Outward|Inward> <f>    one case, one JSON row: hashes, times, peak memory, whether the parallel path ran
using System; using System.Collections.Generic; using System.Diagnostics; using System.IO; using System.Linq; using System.Text.Json;
static class Program {
  static readonly string AB = Path.Combine(Path.GetTempPath(), "g3ab");
  static string Sh(string exe, string args, int threads = 0) {
    var p = new ProcessStartInfo(exe, args) { RedirectStandardOutput = true };
    if (threads > 0) p.Environment["DOTNET_PROCESSOR_COUNT"] = threads.ToString();
    using var q = Process.Start(p); string s = q.StandardOutput.ReadToEnd().Trim(); q.WaitForExit(); return q.ExitCode == 0 ? s : "exit" + q.ExitCode + " " + s;
  }
  static string One(string lib, string mesh, string f, int t, int reps) => Sh("dotnet", $"{AB}/p_{lib}/MetamorphicBugHunt.dll offset {mesh} {f} {t} {reps}", t);
  static Dictionary<string, object> Case(string mesh, string f, int reps) {
    var row = new Dictionary<string, object>(); var hashes = new HashSet<string>(); var clock = Stopwatch.StartNew();
    foreach (int t in new[] { 4, 1 }) {
      var ms = new Dictionary<string, List<double>> { ["old"] = new(), ["new"] = new() }; var peak = new Dictionary<string, List<double>> { ["old"] = new(), ["new"] = new() };
      int k = 0;
      foreach (string lib in new[] { "old", "new", "new", "old" }) {
        if (k++ == 2 && clock.Elapsed.TotalSeconds > (t == 4 ? 300 : 420)) break;
        string o = One(lib, mesh, f, t, reps); var w = o.Split(' '); hashes.Add(w[0]);
        int i = Array.IndexOf(w, "ms"); if (i < 0) { row["error"] = o.Length > 120 ? o.Substring(0, 120) : o; row["verdict"] = "error"; return row; }
        var x = w[i + 1].Split('/').Select(double.Parse).ToList(); ms[lib].AddRange(x.Count > 2 ? x.Skip(2) : x); peak[lib].Add(double.Parse(w[i + 3]));
        row["result"] = string.Join(" ", w.Skip(1).Take(3)); if (lib == "new") row["runs"] = w[4];
        row[$"ph_{lib}_{t}"] = o.Substring(o.IndexOf('|') + 2);
      }
      foreach (string lib in new[] { "old", "new" }) { var s = ms[lib].OrderBy(v => v).ToList(); row[$"ms_{lib}_{t}"] = Math.Round(s[s.Count / 2], 1); row[$"range_{lib}_{t}"] = $"{s[0]:0}-{s[^1]:0} n{s.Count}"; row[$"mb_{lib}_{t}"] = string.Join("/", peak[lib]); }
      row[$"ratio_{t}"] = Math.Round((double)row[$"ms_new_{t}"] / (double)row[$"ms_old_{t}"], 3);
    }
    row["hash"] = string.Join(",", hashes); row["verdict"] = hashes.Count == 1 && hashes.First().Length == 16 ? "ok" : "defect"; return row;
  }
  static int Main(string[] a) {
    System.Globalization.CultureInfo.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
    if (a[0] == "--canary") {
      string here = AppContext.BaseDirectory; while (!File.Exists(Path.Combine(here, "setup.sh"))) here = Path.GetDirectoryName(here.TrimEnd('/'));
      Console.WriteLine(Sh("bash", $"{here}/setup.sh {AB}"));
      string o = One("old", "bumpy12", "0.05", 4, 1).Split(' ')[0], n = One("new", "bumpy12", "0.05", 4, 1).Split(' ')[0], b = One("bad", "bumpy12", "0.05", 4, 1).Split(' ')[0];
      bool pass = o == n && o != b && o.Length == 16; Console.WriteLine($"CANARY {(pass ? "PASS" : "FAIL")} old {o} new {n} planted fault {b}"); if (!pass) return 1;
      if (a.Length == 1) Console.WriteLine("bumpy40 " + JsonSerializer.Serialize(Case("bumpy40", "0.005", 1)));
      return 0;
    }
    var row = Case(a[0], (a[1] == "Inward" ? "-" : "") + a[2], double.Parse(a[2]) < 0.01 ? 1 : 10); Console.WriteLine(JsonSerializer.Serialize(row)); return 0;
  }
}
