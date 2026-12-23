using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3297: the two internal options of TetMeshImprover for a tet mesh whose boundary is the input surface. InPlaneInsertion adds points on the edges and
    /// faces of the boundary, without moving it; StopAtFirstPercentile ends the adding of points once the 1st percentile of the smallest dihedral angles is
    /// reached. Input: a flat plate of cubes cut into six tets each, whose angles are bad because its cells are far wider than thick.
    /// </summary>
    public class TetImproverInPlaneInsertionTests
    {
        const double Thick = 0.05;

        static TetMesh3 Plate(Similarity s, int n = 2)
        {
            var m = new TetMesh3();
            int Id(int i, int j, int k) => i + (n + 1) * (j + (n + 1) * k);
            for (int k = 0; k < 2; ++k) for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) m.Vertices.Add(s.Apply(new Vector3d((double)i / n, (double)j / n, k * Thick)));
            int[][] orders = { new[] { 0, 1, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 0, 2, 1 }, new[] { 2, 1, 0 }, new[] { 1, 0, 2 } };
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i)
                foreach (int[] o in orders) {
                    var c = new[] { i, j, 0 }; var v = new int[4]; v[0] = Id(c[0], c[1], c[2]);
                    for (int a = 0; a < 3; ++a) { c[o[a]]++; v[a + 1] = Id(c[0], c[1], c[2]); }
                    if (Volume(m, new Index4i(v[0], v[1], v[2], v[3])) < 0) { int x = v[2]; v[2] = v[3]; v[3] = x; }
                    m.Tets.Add(new Index4i(v[0], v[1], v[2], v[3]));
                }
            foreach (var f in Faces(m).Values) if (f.Count == 1) m.BoundaryTriangles.Add(f[0]);
            return m;
        }

        static double Volume(TetMesh3 m, Index4i t)
        {
            Vector3d a = m.Vertices[t.a];
            return (m.Vertices[t.b] - a).Dot((m.Vertices[t.c] - a).Cross(m.Vertices[t.d] - a)) / 6;
        }

        // the faces, outward for a positive tet, by their sorted vertices
        static Dictionary<(int, int, int), List<Index3i>> Faces(TetMesh3 m)
        {
            var r = new Dictionary<(int, int, int), List<Index3i>>();
            foreach (Index4i t in m.Tets)
                foreach (var f in new[] { new Index3i(t.b, t.c, t.d), new Index3i(t.a, t.d, t.c), new Index3i(t.a, t.b, t.d), new Index3i(t.a, t.c, t.b) }) {
                    int[] k = { f.a, f.b, f.c }; Array.Sort(k);
                    if (!r.TryGetValue((k[0], k[1], k[2]), out var l)) r[(k[0], k[1], k[2])] = l = new List<Index3i>();
                    l.Add(f);
                }
            return r;
        }

        static TetMeshImprover Improve(TetMesh3 m, bool inPlane, double stopAt)
        {
            var imp = new TetMeshImprover(m) { TargetDegrees = 10, Contraction = true, Insertion = true, MaxPasses = 10, RescuePasses = 5, InPlaneInsertion = inPlane, StopAtFirstPercentile = stopAt };
            imp.Run();
            return imp;
        }

        static double P1(TetMesh3 m) => TetMeshQuality.Measure(m).MinDihedral.Worst1Percent;

        static void AssertSound(TetMesh3 m, Similarity s)
        {
            double sum = 0;
            foreach (Index4i t in m.Tets) { double v = Volume(m, t); Assert.True(v > 0, "a tet is flat or inverted"); sum += v; }
            double unit = s.Scale * s.Scale * s.Scale;
            Assert.True(Math.Abs(sum / unit - Thick) < 1e-6, "volume " + sum / unit);
            var faces = Faces(m);
            Assert.True(faces.Values.All(f => f.Count <= 2));
            var open = new HashSet<(int, int, int)>(faces.Where(f => f.Value.Count == 1).Select(f => f.Key));
            Assert.Equal(open.Count, m.BoundaryTriangles.Count);
            double tol = 1e-12 + 64 * s.Resolution(1);
            foreach (Index3i t in m.BoundaryTriangles) {
                int[] k = { t.a, t.b, t.c }; Array.Sort(k);
                Assert.Contains((k[0], k[1], k[2]), open);
                Vector3d[] p = k.Select(i => s.Inverse(m.Vertices[i])).ToArray();
                bool onSide = Enumerable.Range(0, 3).Any(a => p.All(q => Math.Abs(q[a]) <= tol) || p.All(q => Math.Abs(q[a] - (a == 2 ? Thick : 1)) <= tol));
                Assert.True(onSide, "a boundary triangle left the sides of the plate");
            }
        }

        static void AssertSame(TetMesh3 a, TetMesh3 b, double scale)
        {
            Assert.Equal(a.Tets, b.Tets);
            Assert.Equal(a.Vertices.Select(v => v * scale), b.Vertices);
        }

        [Fact]
        public void InPlaneInsertionRemovesBadAnglesAndKeepsTheBoundary()
        {
            TetMesh3 plate = Plate(Similarity.Identity);
            Assert.True(P1(plate) < 6);
            TetMesh3 off = Improve(plate, false, 0).Result(), on = Improve(plate, true, 0).Result();
            AssertSound(off, Similarity.Identity); AssertSound(on, Similarity.Identity);
            Assert.True(P1(on) >= 8 && P1(on) > P1(off) + 2, "p1 " + P1(on) + ", without the option " + P1(off));
        }

        [Fact]
        public void StopAtFirstPercentileGivesFewerTetsAtTheTarget()
        {
            TetMesh3 plate = Plate(Similarity.Identity);
            TetMeshImprover full = Improve(plate, true, 0), stopped = Improve(plate, true, 7);
            TetMesh3 a = full.Result(), b = stopped.Result();
            AssertSound(b, Similarity.Identity);
            Assert.False(full.Counts.ContainsKey("target_reached")); Assert.True(stopped.Counts.ContainsKey("target_reached"));
            Assert.True(P1(b) >= 7, "p1 " + P1(b));
            Assert.True(b.Tets.Count < a.Tets.Count, b.Tets.Count + " tets, without the stop " + a.Tets.Count);
            // reached from the start: no point is added at all
            TetMesh3 none = Improve(plate, true, 0.01).Result();
            Assert.True(none.Vertices.Count <= plate.Vertices.Count);
        }

        [Fact]
        public void SameResultAgainAndUnderSimilarities()
        {
            TetMesh3 first = Improve(Plate(Similarity.Identity), true, 7).Result();
            AssertSame(first, Improve(Plate(Similarity.Identity), true, 7).Result(), 1);
            foreach (Similarity s in Similarity.All()) {
                TetMesh3 r = Improve(Plate(s), true, 7).Result();
                AssertSound(r, s);
                Assert.True(P1(r) >= 6.9, s + ": p1 " + P1(r));
                if (s.IsExact) AssertSame(first, r, s.Scale);
            }
        }
    }
}
