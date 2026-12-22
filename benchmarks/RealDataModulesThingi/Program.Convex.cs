// MeshConvexDecomposition with library defaults on one model (issue #3130): status, time, phase times and a hash of every
// piece, so two refs can be compared bit for bit. "canary-lbracket" is a procedural L-shaped prism: Success, 2 hulls.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;

static partial class Program
{
    static DMesh3 MakeLBracket()
    {
        var xy = new[] { new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 0.5), new Vector2d(0.5, 0.5), new Vector2d(0.5, 2), new Vector2d(0, 2) };
        var caps = new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 5) };
        var m = new DMesh3();
        foreach (double z in new[] { 0.0, 1.0 })
            foreach (Vector2d p in xy)
                m.AppendVertex(new Vector3d(p.x, p.y, z));
        foreach (Index3i t in caps) {
            m.AppendTriangle(t.a, t.c, t.b);
            m.AppendTriangle(6 + t.a, 6 + t.b, 6 + t.c);
        }
        for (int i = 0; i < 6; ++i) {
            int j = (i + 1) % 6;
            m.AppendTriangle(i, j, 6 + j);
            m.AppendTriangle(i, 6 + j, 6 + i);
        }
        return m;
    }

    static void Convex(DMesh3 mesh)
    {
        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(Math.Max(1.0, budgetS)));
        var op = new MeshConvexDecomposition(mesh) { Cancellation = cts.Token };
        long evals = 0, points = 0, ticks = 0;
        var distinct = new HashSet<(ulong, int)>();
        var gate = new object();
        var hook = typeof(MeshConvexDecomposition).GetField("ProbeHullHook", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
        hook.SetValue(null, new Action<IReadOnlyList<Vector3d>, long>((pts, t) => {
            ulong k = 1469598103934665603UL;
            for (int i = 0; i < pts.Count; ++i) {
                k = (k ^ (ulong)BitConverter.DoubleToInt64Bits(pts[i].x)) * 1099511628211UL;
                k = (k ^ (ulong)BitConverter.DoubleToInt64Bits(pts[i].y)) * 1099511628211UL;
                k = (k ^ (ulong)BitConverter.DoubleToInt64Bits(pts[i].z)) * 1099511628211UL;
            }
            lock (gate) { evals++; points += pts.Count; ticks += t; distinct.Add((k, pts.Count)); }
        }));
        var sw = Stopwatch.StartNew();
        bool ok = op.Compute();
        long ms = sw.ElapsedMilliseconds;
        row["convex_ms"] = ms;
        row["convex_status"] = op.Status.ToString();
        row["hulls"] = op.Hulls.Count;
        row["probe_hulls"] = evals;
        row["probe_hulls_distinct"] = distinct.Count;
        row["probe_points"] = points;
        row["probe_hull_ms"] = ticks * 1000 / Stopwatch.Frequency;
        row["counts"] = string.Join(" ", op.Counts.Select(kv => kv.Key + "=" + kv.Value));
        row["phases"] = string.Join(" ", op.PhaseMilliseconds.Select(kv => kv.Key + "=" + kv.Value));
        ulong h = 1469598103934665603UL;
        void Mix(long v) { h = (h ^ (ulong)v) * 1099511628211UL; }
        foreach (var piece in op.Pieces)
            foreach (DMesh3 part in new[] { piece.Hull, piece.Part }) {
                if (part == null) continue;
                Mix(part.TriangleCount);
                foreach (int v in part.VertexIndices()) {
                    Vector3d p = part.GetVertex(v);
                    Mix(BitConverter.DoubleToInt64Bits(p.x)); Mix(BitConverter.DoubleToInt64Bits(p.y)); Mix(BitConverter.DoubleToInt64Bits(p.z));
                }
            }
        row["pieces_hash"] = h.ToString("x16");
        if (ms > 20000) defects["convex_over_20s"] = ms / 1000.0;
        if (!ok) refused = op.Status.ToString();
    }
}
