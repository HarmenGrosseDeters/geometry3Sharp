using System;
using System.Diagnostics;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    // #2979 probe (env G3_2979=L): smooth terrain block (25 m cells), Outward 2 m; prints status, time, repair log. Skipped without the variable.
    public class Terrain2979ProbeTests
    {
        readonly ITestOutputHelper o;
        public Terrain2979ProbeTests(ITestOutputHelper o) { this.o = o; }

        static void Tri(DMesh3 m, int a, int b, int c) { if (m.AppendTriangle(a, b, c) < 0) throw new Exception("append failed"); }

        internal static DMesh3 TerrainBlock(double L, double cell = 25.0, double zBottom = -50.0)
        {
            int n = (int)Math.Round(L / cell);
            var m = new DMesh3();
            int[,] vid = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = i * cell, y = j * cell;
                    vid[i, j] = m.AppendVertex(new Vector3d(x, y, 120 + 8 * Math.Sin(x / 300) * Math.Cos(y / 410)));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = vid[i, j], b = vid[i + 1, j], c = vid[i + 1, j + 1], d = vid[i, j + 1];
                    if (((i + j) & 1) == 0) { Tri(m, a, b, c); Tri(m, a, c, d); }
                    else { Tri(m, a, b, d); Tri(m, b, c, d); }
                }
            // bottom ring + sides + fan
            var bot = new List<int>();
            var ring = new List<int>();
            for (int i = 0; i < n; ++i) ring.Add(vid[i, 0]);
            for (int j = 0; j < n; ++j) ring.Add(vid[n, j]);
            for (int i = n; i > 0; --i) ring.Add(vid[i, n]);
            for (int j = n; j > 0; --j) ring.Add(vid[0, j]);
            foreach (int v in ring) { var p = m.GetVertex(v); bot.Add(m.AppendVertex(new Vector3d(p.x, p.y, zBottom))); }
            // (the boundary ring of the grid runs along the grid's boundary edges; if the ring order is opposite to the triangles' boundary direction the side orientation is flipped)
            int centre = m.AppendVertex(new Vector3d(0.5 * L, 0.5 * L, zBottom));
            int K = ring.Count;
            for (int k = 0; k < K; ++k) {
                int k2 = (k + 1) % K;
                // side quad: top ring edge (ring[k], ring[k2]) is oriented with the terrain triangles (boundary of the grid, CCW seen from above)
                Tri(m, ring[k2], ring[k], bot[k]);
                Tri(m, ring[k2], bot[k], bot[k2]);
                Tri(m, bot[k2], bot[k], centre);
            }
            if (!m.CheckValidity(false, FailMode.ReturnOnly)) throw new Exception("invalid block");
            return m;
        }

        [Fact]
        public void Run()
        {
            string s = Environment.GetEnvironmentVariable("G3_2979");
            if (string.IsNullOrEmpty(s)) return;
            double L = double.Parse(s, System.Globalization.CultureInfo.InvariantCulture);
            var mesh = TerrainBlock(L);
            o.WriteLine($"L={L} tris={mesh.TriangleCount} closed={mesh.IsClosed()} vol={MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x:F1}");
            string bf = Environment.GetEnvironmentVariable("G3_2979_BF"), vr = Environment.GetEnvironmentVariable("G3_2979_VAR");
            if (!string.IsNullOrEmpty(bf)) MiteredOffsetHooks.SetProbeBoundFactor(double.Parse(bf, System.Globalization.CultureInfo.InvariantCulture));
            if (!string.IsNullOrEmpty(vr)) MiteredOffsetHooks.SetProbeVariant(int.Parse(vr));
            var log = new List<string>();
            MiteredOffsetHooks.SetRepairLog(l => log.Add(l));
            var op = new MeshMiteredOffset { Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 2.0, MaxPieces = 40_000_000 };
            var sw = Stopwatch.StartNew();
            bool ok = op.Compute();
            MiteredOffsetHooks.SetRepairLog(null); MiteredOffsetHooks.SetProbeBoundFactor(1); MiteredOffsetHooks.SetProbeVariant(0);
            o.WriteLine($"ok={ok} status={op.Status} ms={sw.ElapsedMilliseconds} err={op.Error}");
            foreach (var l in log) o.WriteLine(l);
            if (ok) o.WriteLine($"result tris={op.Result.TriangleCount}");
        }
    }
}
