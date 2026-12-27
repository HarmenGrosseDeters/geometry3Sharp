// Run branch only, never merge. Two questions for each file: does the repair change where a wall under a hole that lies only partly in the solid counts as a hollow space (PR 4331 against PR 4297),
// and does the number of inside-out parts change with the width of the triangles that are not asked (PR 4336: 0 is master, 1e-5 its first head, 0.1 the PR)
using System;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using g3;
using gs;

static partial class Program
{
    const BindingFlags Any = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Static | BindingFlags.Instance;
    static FieldInfo Lib(string type, string field) => typeof(MeshRobustRepair).Assembly.GetType(type).GetField(field, Any);

    static object Repaired(DMesh3 mesh, double d3, bool part, out int between, out string key)
    {
        Lib("gs.MeshRobustRepairHollows", "PartIsEnough").SetValue(null, part);
        Lib("gs.MeshRobustRepairHollows", "Between").SetValue(null, 0);
        var clock = Stopwatch.StartNew();
        var r = new MeshRobustRepair(new DMesh3(mesh)) { NewSurfaceFallback = true };
        bool ok = r.Apply();
        between = (int)Lib("gs.MeshRobustRepairHollows", "Between").GetValue(null);
        double vol = Math.Round(SignedVolume(r.Mesh) / d3, 9);
        key = ok + r.ResultReason + vol + " " + r.Mesh.TriangleCount + " " + r.HollowSpacesFilled;
        return new { ok, why = r.ResultReason, path = r.ResultPath.ToString(), vol, tris = r.Mesh.TriangleCount, filled = r.HollowSpacesFilled, back = r.HollowSpacesPutBack, unclear = r.UnclearShellsFilled, loss = r.ResultLosses.ToString(), s = Math.Round(clock.Elapsed.TotalSeconds, 2) };
    }

    static int InsideOut(DMesh3 m, double thin)
    {
        Lib("g3.ExactMeshBoolean", "ThinTriangleHeight").SetValue(null, thin);
        AxisAlignedBox3d b = MeshRepairMetrics.TriangleBounds(m);
        DMesh3 far = new TrivialBox3Generator { Box = new Box3d(b.Max + 2 * b.DiagonalLength * Vector3d.One, 0.1 * b.DiagonalLength * Vector3d.One) }.Generate().MakeDMesh();
        var op = new ExactMeshBoolean(m, far, ExactMeshBoolean.Operations.Union) { CountInsideOutCells = true, AllowOpenMeshes = true };
        op.Compute();
        return op.InsideOutCells;
    }

    static void NearHole(DMesh3 mesh, double diag)
    {
        double d3 = diag * diag * diag;
        bool closed = mesh.IsClosed(), canary = (string)row["id"] == "canary-hollow", nested = MeshRobustRepairHollowsHasInner(mesh);
        row["closed"] = closed; row["nested"] = nested;
        // (in a closed file every winding number is whole: the rule for a hole is never asked)
        if (!closed && nested) {
            object now = Repaired(mesh, d3, true, out int between, out string a);
            row["between"] = between; row["new"] = now;
            if (between > 0) {
                row["old"] = Repaired(mesh, d3, false, out _, out string b);
                if (a != b) Defect("repair-differs", 1);
            }
        }
        if (canary)
            row["prisms"] = new[] { false, true }.Select(inverted => Enumerable.Range(0, 180).Sum(k => InsideOut(PrismCanary(2 * k, inverted), 0))).Concat(new[] { false, true }.Select(inverted => Enumerable.Range(0, 180).Sum(k => InsideOut(PrismCanary(2 * k, inverted), 0.1)))).ToArray();
        if (closed) {
            var clock = Stopwatch.StartNew();
            int[] n = { InsideOut(mesh, 0), InsideOut(mesh, 1e-5), InsideOut(mesh, 0.1) };
            row["inside_out"] = n; row["s_io"] = Math.Round(clock.Elapsed.TotalSeconds, 2);
            if (n[0] != n[2] || n[1] != n[2]) Defect("inside-out-differs", 1);
        }
    }

    static bool MeshRobustRepairHollowsHasInner(DMesh3 m) => (bool)typeof(MeshRobustRepair).Assembly.GetType("gs.MeshRobustRepairHollows").GetMethod("HasInnerShell", Any).Invoke(null, new object[] { m });
}
