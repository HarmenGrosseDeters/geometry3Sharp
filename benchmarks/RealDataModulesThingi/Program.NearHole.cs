// Run branch only: which files have a closed shell whose reading as a hollow space depends on the limit beside a hole (MeshRobustRepairHollows, PR 4331), and what the repair gives with both limits
using System;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using g3;
using gs;

static partial class Program
{
    static readonly Type Hollows = typeof(MeshRobustRepair).Assembly.GetType("gs.MeshRobustRepairHollows");
    const BindingFlags Any = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Static | BindingFlags.Instance;
    static void Limit(double x) { Hollows.GetField("ClosedLimit", Any).SetValue(null, x); }

    static string[] Kinds(DMesh3 m)
    {
        var a = (Array)Hollows.GetMethod("judge", Any).Invoke(null, new object[] { m, m, m, true });
        return a.Cast<object>().Select(s => s.GetType().GetField("Kind").GetValue(s).ToString()).ToArray();
    }

    static void NearHole(DMesh3 mesh, double diag)
    {
        Limit(0.25); string[] old = Kinds(mesh);
        Limit(0.5); string[] now = Kinds(mesh);
        int[] other = Enumerable.Range(0, old.Length).Where(k => old[k] != now[k]).ToArray();
        row["shells"] = old.Length; row["other"] = other.Length;
        row["kinds"] = other.Take(5).Select(k => old[k] + ">" + now[k]).ToArray();
        if (other.Length == 0) return;
        double d3 = diag * diag * diag;
        foreach (bool cured in new[] { false, true }) {
            Limit(cured ? 0.5 : 0.25);
            var clock = Stopwatch.StartNew();
            var r = new MeshRobustRepair(new DMesh3(mesh)) { NewSurfaceFallback = true };
            bool ok = r.Apply();
            row[cured ? "new" : "old"] = new { ok, why = r.ResultReason, path = r.ResultPath.ToString(), vol = Math.Round(SignedVolume(r.Mesh) / d3, 9), tris = r.Mesh.TriangleCount, filled = r.HollowSpacesFilled, back = r.HollowSpacesPutBack, unclear = r.UnclearShellsFilled, loss = r.ResultLosses.ToString(), s = Math.Round(clock.Elapsed.TotalSeconds, 2) };
        }
        Defect("read-otherwise", other.Length);
    }
}
