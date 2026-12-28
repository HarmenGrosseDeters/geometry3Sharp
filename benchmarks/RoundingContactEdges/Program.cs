using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using geometry3Sharp.Tests;
using Ops = g3.ExactMeshBoolean.Operations;

/// <summary>
/// Crossed contact edges of real models (#3379): a model against copies of itself that touch it along edges, each Boolean without and with the cure
/// (RoundingConflictSearch false and null). One line per result with counts, times and whether both results are the same bit for bit; no geometry.
///   canary                 a generated case that must be crossed without and clean with the cure
///   model file seed each   each placements of every kind, four operations
/// </summary>
static class Program
{
    static int Main(string[] a)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        if (a[0] == "canary")
            return Canary();
        DMesh3 m = StandardMeshReader.ReadMesh(a[1]);
        if (m == null || m.TriangleCount == 0) { Console.WriteLine("END not read"); return 0; }
        new MergeCoincidentEdges(m).Apply();
        m = new DMesh3(m, true);
        if (m.IsClosed() == false) { Console.WriteLine("END open"); return 0; }
        var r = new Random(int.Parse(a[2]));
        int each = int.Parse(a[3]);
        // (first run of the code: not timed)
        Both(m, m, Ops.Intersection);
        for (int k = 0; k < 6 * each; ++k) {
            DMesh3 b = Placed(m, k % 6, r);
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference })
                Row(k % 6, k, op + "", m, b, op);
            Row(k % 6, k, "Reversed", b, m, Ops.Difference);
        }
        Console.WriteLine("END ok");
        return 0;
    }

    // a copy that touches the model, by the kinds of the first real run
    static DMesh3 Placed(DMesh3 m, int kind, Random r)
    {
        int[] edges = m.EdgeIndices().ToArray();
        Index2i e = m.GetEdgeV(edges[r.Next(edges.Length)]);
        Vector3d p = m.GetVertex(e.a), q = m.GetVertex(e.b), axis = (q - p).Normalized;
        int c = r.Next(3);
        Func<Vector3d, Vector3d> f;
        bool mirror = false;
        AxisAlignedBox3d box = m.CachedBounds;
        if (kind == 0 || kind == 1) {
            double t = kind == 0 ? Math.PI : Math.Pow(10, -15 + 9 * r.NextDouble()), s = Math.Sin(t), h = 1 - Math.Cos(t);
            f = x => { Vector3d d = x - p, n = axis.Cross(d); return x == p || x == q ? x : x + s * n + h * axis.Cross(n); };
        } else if (kind == 2 || kind == 3) {
            double at = kind == 2 ? box.Max[c] : p[c];
            f = x => { x[c] = 2 * at - x[c]; return x; };
            mirror = true;
        } else {
            Vector3d shift = kind == 4 ? 0.5 * (q - p) : Vector3d.Zero;
            if (kind == 5) shift[c] = box.Max[c] - box.Min[c];
            f = x => x + shift;
        }
        var o = new DMesh3(m, false, MeshComponents.None);
        foreach (int v in o.VertexIndices()) o.SetVertex(v, f(o.GetVertex(v)));
        if (mirror) o.ReverseOrientation(false);
        return o;
    }

    static (ExactMeshBoolean, double) Timed(DMesh3 a, DMesh3 b, Ops op, bool? search)
    {
        var x = new ExactMeshBoolean(a, b, op) { RoundingConflictSearch = search };
        var w = Stopwatch.StartNew();
        x.Compute();
        return (x, w.Elapsed.TotalMilliseconds);
    }

    static (ExactMeshBoolean, ExactMeshBoolean, double, double) Both(DMesh3 a, DMesh3 b, Ops op, bool curedFirst = false)
    {
        (ExactMeshBoolean x, double t) = Timed(a, b, op, curedFirst ? null : false);
        (ExactMeshBoolean y, double u) = Timed(a, b, op, curedFirst ? false : null);
        return curedFirst ? (y, x, u, t) : (x, y, t, u);
    }

    static bool Same(DMesh3 a, DMesh3 b)
    {
        if (a == null || b == null) return a == b;
        return a.MaxVertexID == b.MaxVertexID && a.MaxTriangleID == b.MaxTriangleID && a.VertexCount == b.VertexCount && a.TriangleCount == b.TriangleCount
            && a.VertexIndices().All(v => b.IsVertex(v) && a.GetVertex(v) == b.GetVertex(v)) && a.TriangleIndices().All(t => b.IsTriangle(t) && a.GetTriangle(t) == b.GetTriangle(t));
    }

    static string Judge(DMesh3 m)
    {
        string c = BooleanOracle.CleanReason(m);
        if (c != "") return "not clean";
        if (ContactEdgeOrder.WrongEdges(m) > 0) return "crossed";
        var u = new ExactMeshBoolean(new[] { new DMesh3(m) }, x => x[0] > 0) { SafeRounding = false, ComputeExactVertices = true };
        return u.Compute() == false ? "self " + u.Status : SurfaceFingerprint.Difference(SurfaceFingerprint.Of(u.Result, u.ResultExactVertices), SurfaceFingerprint.Of(m)) == "" ? "right" : "self-union differs";
    }

    static int turn = 0;
    static string Row(int kind, int k, string name, DMesh3 a, DMesh3 b, Ops op)
    {
        (ExactMeshBoolean x, ExactMeshBoolean y, double t, double u) = Both(a, b, op, ++turn % 2 == 0);
        MeshRoundingRepair p = x.Rounding, q = y.Rounding;
        if (x.Result == null || y.Result == null || p == null || q == null) {
            Console.WriteLine($"ROW {kind} {k} {name} none {x.Status} {y.Status}");
            return "none";
        }
        bool same = Same(x.Result, y.Result);
        // (every result where the cure did something is judged, and every crossed or silently wrong one)
        string judge = same ? "-" : Judge(y.Result);
        int silent = y.RoundingClean && y.NonManifoldEdges > 0 && y.Result.TriangleCount < 100000 ? ContactEdgeOrder.WrongEdges(y.Result) : 0;
        string s = $"{(x.NonManifoldEdges > 0 ? 1 : 0)} {(x.RoundingClean ? 1 : 0)} {(y.RoundingClean ? 1 : 0)} {(same ? 1 : 0)} {p.InitialCrossedContacts} {p.crossed_left()} {q.crossed_left()} {silent} {judge.Replace(' ', '_')} {t:F1} {u:F1} {y.Result.TriangleCount} {q.MaxDrift / q.MaxLength:G3}";
        Console.WriteLine($"ROW {kind} {k} {name} {s}");
        return s;
    }

    static int Canary()
    {
        // step 2 of chain 20612 of the generated solids
        (DMesh3 a, DMesh3 b, Ops op) = Chain(20612, 2);
        string s = Row(9, 0, "canary", a, b, op);
        bool right = s.StartsWith("1 0 1 0 2 2 0 0 right ");
        Console.WriteLine("CANARY " + (right ? "right" : "WRONG"));
        return right ? 0 : 3;
    }

    static (DMesh3 a, DMesh3 b, Ops op) Chain(int seed, int last)
    {
        var r = new Random(unchecked(seed * 7919 + 99));
        int steps = r.Next(3, 11), reach = r.Next(3) == 0 ? r.Next(1, 5) : 0;
        DMesh3[] solids = Enumerable.Range(0, steps + 1).Select(_ => BooleanManySolidsCases.Lattice(r, 4)).ToArray();
        if (r.Next(3) == 0) solids = BooleanManySolidsCases.Moved(r, solids);
        if (reach > 0) solids = solids.Select(m => r.Next(2) == 0 ? BooleanManySolidsCases.Nudged(r, m, reach) : m).ToArray();
        DMesh3 x = solids[0];
        for (int k = 1; ; ++k) {
            Ops op = new[] { Ops.Union, Ops.Union, Ops.Union, Ops.Difference, Ops.Difference, Ops.Intersection }[r.Next(6)];
            if (r.Next(6) == 0) solids[k] = solids[r.Next(k)];
            if (k == last) return (x, solids[k], op);
            var b = new ExactMeshBoolean(new DMesh3(x), new DMesh3(solids[k]), op);
            b.Compute();
            x = b.Result;
        }
    }
}
