using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>#3250: MaxDrift bounds the distance between the surface before and after the repair, with every option that adds an edit.</summary>
    public class MeshRoundingRepairOptionDriftTests
    {
        // a lower estimate of the Hausdorff distance: sampled points of each triangle against the other mesh
        static double Measured(DMesh3 from, DMesh3 to, int n)
        {
            var tris = to.TriangleIndices().Select(t => { Index3i i = to.GetTriangle(t); return new Triangle3d(to.GetVertex(i.a), to.GetVertex(i.b), to.GetVertex(i.c)); }).ToArray();
            double worst = 0;
            foreach (int t in from.TriangleIndices()) {
                Index3i i = from.GetTriangle(t);
                Vector3d a = from.GetVertex(i.a), b = from.GetVertex(i.b), c = from.GetVertex(i.c);
                for (int u = 0; u <= n; ++u) for (int v = 0; v <= n - u; ++v) {
                    Vector3d p = a + (b - a) * (u / (double)n) + (c - a) * (v / (double)n);
                    double best = double.MaxValue;
                    foreach (Triangle3d T in tris) {
                        var d = new DistPoint3Triangle3(p, T); d.GetSquared();
                        best = Math.Min(best, p.Distance(d.TriangleClosest));
                        if (best <= worst) break;
                    }
                    worst = Math.Max(worst, best);
                }
            }
            return worst;
        }

        static double Hausdorff(DMesh3 x, DMesh3 y, int n) => Math.Max(Measured(x, y, n), Measured(y, x, n));

        // the patch of MeshRoundingRepairPocketRemovalTests: twins 3 and 7, the merge leaves the pair (3, 8, 4), (7, 4, 8)
        static DMesh3 Pocket(Func<int, Vector3d, Vector3d> move = null)
        {
            var m = new DMesh3();
            Vector3d[] p = {
                new Vector3d(-1, 2, 0), new Vector3d(1, 2, 0.5), new Vector3d(-2, 0, 0.25), new Vector3d(0, 0, 0), new Vector3d(-1, -1, 0.75),
                new Vector3d(2, 0, 0.125), new Vector3d(1, -1, 0.5), new Vector3d(0, 0, 0), new Vector3d(0.5, -2, 0.375) };
            for (int i = 0; i < p.Length; ++i) m.AppendVertex(move == null ? p[i] : move(i, p[i]));
            int[][] t = { new[]{0,1,3}, new[]{0,3,2}, new[]{2,3,4}, new[]{5,6,3}, new[]{5,3,1}, new[]{6,7,3}, new[]{6,4,7}, new[]{7,8,3}, new[]{7,4,8}, new[]{3,8,4} };
            foreach (var tr in t) Assert.True(m.AppendTriangle(tr[0], tr[1], tr[2]) >= 0);
            return m;
        }

        static MeshRoundingRepair Repair(DMesh3 m, double maxDisplacement)
        {
            var r = new MeshRoundingRepair(m) { FixedHard = true, FixedVertexF = v => true, LockedEdgeF = (a, b) => true, RemoveTinyComponents = false,
                AllowZeroVolumePocketRemoval = true, MaxDisplacement = maxDisplacement };
            r.Apply();
            return r;
        }

        [Fact]
        public void PocketMerge_TheUncoveredFoldIsInMaxDrift()
        {
            DMesh3 m = Pocket(), before = new DMesh3(m);
            var r = Repair(m, 1);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            double d = Hausdorff(before, m, 24);
            Assert.True(d > 1, "the fold's area is uncovered: " + d);
            Assert.True(d <= r.MaxDrift + 1e-9 && r.MaxDrift <= 2.5 * d, $"measured {d}, reported {r.MaxDrift}");
        }

        // two folds go in one merge (the pair of Pocket split at vertex 9): the larger one counts, whichever comes first
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void PocketMerge_TwoFolds_TheLargerCounts(bool swap)
        {
            DMesh3 p = Pocket();
            var m = new DMesh3();
            for (int v = 0; v < 9; ++v) m.AppendVertex(p.GetVertex(v));
            m.AppendVertex(new Vector3d(-0.3, -1.6, 0.8));
            // (the order of the triangles decides which fold the merge meets first)
            var tris = p.TriangleIndices().Take(8).Select(t => p.GetTriangle(t)).ToList();
            tris.AddRange(new[] { new Index3i(3, 8, 9), new Index3i(7, 9, 8), new Index3i(3, 9, 4), new Index3i(7, 4, 9) });
            if (swap) tris.Reverse();
            foreach (Index3i t in tris) Assert.True(m.AppendTriangle(t) >= 0);
            Vector3d b = p.GetVertex(3), v4 = m.GetVertex(4), v8 = m.GetVertex(8), v9 = m.GetVertex(9);
            DMesh3 before = new DMesh3(m);
            var r = Repair(m, 1);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(6, m.TriangleCount);
            double first = MeshRoundingRepair.RemovedFoldDistance(b, v8, v9, false, false), second = MeshRoundingRepair.RemovedFoldDistance(b, v9, v4, false, true);
            Assert.True(first > second);
            Assert.Equal(first, r.MaxDrift);
            Assert.True(Hausdorff(before, m, 12) <= r.MaxDrift);
        }

        // a triangle of the zero-length edge 0-1 whose third corner 2 no other triangle of its end has: the segment to 2 goes with it (review of #3254)
        static DMesh3 Hanging(bool closed)
        {
            var m = new DMesh3();
            Vector3d[] p = closed
                ? new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(0, 0, -1.5), new Vector3d(1, 0, 1), new Vector3d(0, 1, 1), new Vector3d(-1, -1, 1) }
                : new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(0, 0, 1.5), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0) };
            foreach (Vector3d v in p) m.AppendVertex(v);
            Index3i[] t = closed
                ? new[] { new Index3i(0, 4, 3), new Index3i(0, 5, 4), new Index3i(0, 3, 5), new Index3i(3, 4, 5), new Index3i(0, 1, 2), new Index3i(1, 0, 2) }        // a needle on a tetrahedron
                : new[] { new Index3i(0, 3, 4), new Index3i(0, 4, 5), new Index3i(1, 5, 6), new Index3i(1, 6, 3), new Index3i(0, 5, 1), new Index3i(0, 1, 2) };       // a flap in a slit
            foreach (Index3i i in t) Assert.True(m.AppendTriangle(i) >= 0);
            return m;
        }

        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void Merge_ASegmentThatGoesWithTheEdge_IsInMaxDrift_OrStays(bool closed)
        {
            DMesh3 before = Hanging(closed), m = Hanging(closed);
            var r = Repair(m, 1);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(1.5, Hausdorff(before, m, 12), 9);
            Assert.Equal(1.5, r.MaxDrift);
            m = Hanging(closed);
            r = Repair(m, 1e-5);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.True(Hausdorff(before, m, 12) <= r.MaxDrift + 1e-12);
        }

        // a fold and a hanging triangle go in one merge: the larger counts, and the fold does not excuse the other
        [Theory]
        [InlineData(0.3)] [InlineData(5.0)]
        public void Merge_FoldAndHangingTriangle_TheLargerCounts(double height)
        {
            DMesh3 m = Pocket();
            Assert.Equal(MeshResult.Ok, m.RemoveTriangle(5, false));        // (6, 7, 3)
            Assert.True(m.AppendTriangle(m.AppendVertex(new Vector3d(0, 0, height)), 7, 3) >= 0);
            Vector3d b = m.GetVertex(3), v4 = m.GetVertex(4), v8 = m.GetVertex(8);
            double fold = MeshRoundingRepair.RemovedFoldDistance(b, v8, v4, false, true);
            Assert.True(fold > 0.3 && fold < 5 && fold < b.Distance(v8));
            var before = new DMesh3(m);
            var r = Repair(m, 1);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(Math.Max(fold, height), r.MaxDrift);
            Assert.True(Hausdorff(before, m, 12) <= r.MaxDrift + 1e-12);
        }

        // two different hanging triangles, (0,1,2) and (1,0,6), go in one merge: the longer segment counts, whichever triangle comes first
        [Theory]
        [InlineData(1.5, 2.5)] [InlineData(2.5, 1.5)]
        public void Merge_TwoHangingTriangles_TheLongerSegmentCounts(double first, double second)
        {
            var before = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(0, 0, -first), new Vector3d(1, 0, 1), new Vector3d(0, 1, 1), new Vector3d(-1, -1, 1), new Vector3d(0, 0, -second) }) before.AppendVertex(v);
            foreach (Index3i i in new[] { new Index3i(0, 4, 3), new Index3i(0, 5, 4), new Index3i(0, 3, 5), new Index3i(3, 4, 5), new Index3i(0, 1, 2), new Index3i(1, 0, 6) }) Assert.True(before.AppendTriangle(i) >= 0);
            var m = new DMesh3(before);
            var r = Repair(m, 1);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(2.5, Hausdorff(before, m, 12), 9);
            Assert.Equal(2.5, r.MaxDrift);
        }

        // a fold on each side of the edge, each with the segment of one hanging triangle: either pair excuses its own segment, so only the folds are charged
        [Fact]
        public void Merge_TwoFoldsWithTheSegments_ChargeOnlyTheFolds()
        {
            var before = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(1, 0.2, 2), new Vector3d(1, 0, 0.1), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(-1, 0.2, 1.5), new Vector3d(0, -1, 0) }) before.AppendVertex(v);
            foreach (Index3i i in new[] { new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 5), new Index3i(0, 5, 6), new Index3i(1, 6, 5), new Index3i(1, 5, 7), new Index3i(1, 7, 3), new Index3i(1, 3, 2), new Index3i(0, 1, 2), new Index3i(1, 0, 6) }) Assert.True(before.AppendTriangle(i) >= 0);
            var m = new DMesh3(before);
            var r = Repair(m, 1);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            double folds = Math.Max(MeshRoundingRepair.RemovedFoldDistance(Vector3d.Zero, before.GetVertex(2), before.GetVertex(3), false, true), MeshRoundingRepair.RemovedFoldDistance(Vector3d.Zero, before.GetVertex(6), before.GetVertex(5), false, true));
            Assert.Equal(folds, r.MaxDrift);
            Assert.True(folds < before.GetVertex(2).Length);
            Assert.True(Hausdorff(before, m, 12) <= r.MaxDrift + 1e-12);
        }

        // a zero-length edge in a closed disc, whose two triangles hide under the others: nothing is uncovered, so nothing is charged
        [Fact]
        public void Merge_PlainZeroLengthEdge_ChargesNothing()
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 6 }; g.Generate();
            DMesh3 m = g.MakeDMesh();
            int e = m.EdgeIndices().First(x => !m.IsBoundaryEdge(x));
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo info));
            m.SetVertex(info.vNew, m.GetVertex(m.GetEdgeV(e).a == info.vNew ? m.GetEdgeV(e).b : m.GetEdgeV(e).a));
            var before = new DMesh3(m);
            var r = Repair(m, 1e-5);
            Assert.Equal(1, r.ZeroLengthEdgesMerged);
            Assert.Equal(0, r.MaxDrift);
            Assert.True(Hausdorff(before, m, 4) <= 1e-12);
        }

        // random stars around a vertex split in two, open (up to two triangles missing), half with a fold hung in: whatever is merged, the distance is in MaxDrift
        [Fact]
        public void Merge_RandomSplitStars_DistanceIsInMaxDrift()
        {
            var r = new Random(5);
            int merges = 0, charged = 0;
            for (int it = 0; it < 4000; ++it) {
                int n = 3 + r.Next(5), cut = 1 + r.Next(n - 1);
                var m = new DMesh3();
                int a = m.AppendVertex(Vector3d.Zero), b = m.AppendVertex(Vector3d.Zero);
                var ring = new int[n];
                for (int i = 0; i < n; ++i) {
                    double f = 2 * Math.PI * (i + 0.4 * r.NextDouble()) / n, l = 0.3 + 1.2 * r.NextDouble();
                    ring[i] = m.AppendVertex(new Vector3d(l * Math.Cos(f), l * Math.Sin(f), r.NextDouble() - 0.5));
                }
                var t = new List<Index3i>();
                for (int i = 0; i < n; ++i) t.Add(new Index3i(i < cut ? a : b, ring[i], ring[(i + 1) % n]));       // b-ring[0] .. a .. ring[cut] .. b
                t.Add(new Index3i(a, ring[cut], b));
                if (r.Next(2) == 0) t.Add(new Index3i(b, ring[0], a));
                else {
                    int x = m.AppendVertex(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, 1.5 * r.NextDouble()));      // a flap, or a fold with a second point
                    if (r.Next(2) == 0) { t.Add(new Index3i(b, x, a)); if (r.Next(2) == 0) t.Add(new Index3i(b, ring[0], x)); }
                    else {
                        int y = m.AppendVertex(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, 1.5 * r.NextDouble()));
                        t.Add(new Index3i(b, x, a)); t.Add(new Index3i(a, x, y)); t.Add(new Index3i(b, y, x));
                    }
                }
                for (int k = r.Next(3); k > 0; --k) t.RemoveAt(r.Next(t.Count));
                bool ok = true;
                foreach (Index3i i in t) ok &= m.AppendTriangle(i) >= 0;
                if (ok == false) continue;
                var before = new DMesh3(m);
                var rep = Repair(m, 1);
                if (rep.ZeroLengthEdgesMerged == 0 || m.TriangleCount == 0) continue;
                merges++;
                if (rep.MaxDrift > 0) charged++;
                double d = Hausdorff(before, m, 8);
                Assert.True(d <= rep.MaxDrift + 1e-9, $"case {it}: measured {d}, reported {rep.MaxDrift}");
            }
            Assert.True(merges > 300 && charged > 50, $"merges {merges} charged {charged}");
        }

        [Fact]
        public void PocketMerge_AFoldBeyondTheDriftBound_Stays()
        {
            DMesh3 m = Pocket(), before = new DMesh3(m);
            var r = Repair(m, 1e-5);
            Assert.Equal(0, r.ZeroLengthEdgesMerged);
            Assert.Equal(0, r.MaxDrift);
            Assert.Equal("", Invariance.Difference(before, m));
        }

        [Fact]
        public void PocketMerge_RandomPockets_MaxDriftBoundsTheDistance()
        {
            var rnd = new Random(3250);
            int merged = 0;
            for (int k = 0; k < 40; ++k) {
                DMesh3 m = Pocket((i, p) => (i == 3 || i == 7) ? p : p + new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
                DMesh3 before = new DMesh3(m);
                var r = Repair(m, 1);
                merged += r.ZeroLengthEdgesMerged;
                double d = Hausdorff(before, m, 10);
                Assert.True(d <= r.MaxDrift + 1e-9, $"{k}: measured {d}, reported {r.MaxDrift}");
            }
            Assert.True(merged >= 20, "merged " + merged);
        }

        [Fact]
        public void RemovedFoldDistance_BoundsTheDistanceToWhatStays()
        {
            var rnd = new Random(5);
            Func<Vector3d> pt = () => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
            for (int k = 0; k < 400; ++k) {
                Vector3d b = pt(), x = pt(), y = pt();
                if (k % 4 == 1) y = x + 0.05 * (pt() - b);                      // thin at b
                if (k % 4 == 2) y = b - 0.7 * (x - b) + 0.05 * pt();            // b almost between x and y
                if (k % 4 == 3) y = b + 0.4 * (x - b) + 0.05 * pt();            // y almost on b-x
                foreach (bool keepX in new[] { false, true }) foreach (bool keepY in new[] { false, true }) {
                    double bound = MeshRoundingRepair.RemovedFoldDistance(b, x, y, keepX, keepY), worst = 0;
                    const int n = 16;
                    for (int u = 0; u <= n; ++u) for (int v = 0; v <= n - u; ++v) {
                        Vector3d p = b + (x - b) * (u / (double)n) + (y - b) * (v / (double)n);
                        double d = p.Distance(b);
                        if (keepX) d = Math.Min(d, Math.Sqrt(new Segment3d(b, x).DistanceSquared(p)));
                        if (keepY) d = Math.Min(d, Math.Sqrt(new Segment3d(b, y).DistanceSquared(p)));
                        worst = Math.Max(worst, d);
                    }
                    Assert.True(worst <= bound + 1e-12, $"{k} {keepX} {keepY}: {worst} > {bound}");
                    Assert.True(bound <= (keepX && keepY ? 3.5 : 1.01) * worst + 1e-12, $"{k} {keepX} {keepY}: loose, {bound} for {worst}");
                }
            }
            // (nothing is uncovered where the fold has no area)
            Assert.Equal(0, MeshRoundingRepair.RemovedFoldDistance(Vector3d.Zero, Vector3d.AxisX, -Vector3d.AxisX, true, true));
        }

        // spheres and boxes rounded to a coarse grid (coincident, degenerate and crossing triangles), repaired with each option on: the reported drift bounds the measured distance
        [Theory]
        [InlineData(0)] [InlineData(1)] [InlineData(2)] [InlineData(3)] [InlineData(4)]
        public void CoarselyRoundedMeshes_EveryOption_MaxDriftBoundsTheDistance(int option)
        {
            int edits = 0;
            for (int k = 0; k < 6; ++k) {
                var g = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 5 }; g.Generate();
                DMesh3 m = g.MakeDMesh();
                var rnd = new Random(100 + k);
                double grid = 0.3 + 0.04 * k;
                foreach (int v in m.VertexIndices().ToList()) {
                    Vector3d p = m.GetVertex(v) + 0.1 * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                    m.SetVertex(v, new Vector3d(Math.Round(p.x / grid) * grid, Math.Round(p.y / grid) * grid, Math.Round(p.z / grid) * grid));
                }
                DMesh3 before = new DMesh3(m);
                var r = new MeshRoundingRepair(m) { MaxDisplacement = 0.2, RemoveTinyComponents = false };
                if (option == 1 || option == 4) r.AllowZeroVolumePocketRemoval = true;
                if (option == 2 || option == 4) { r.AllowZeroAreaLockedFlips = true; r.LockedEdgeF = (a, b) => (a + b) % 5 == 0; }
                if (option == 3 || option == 4) r.RejectFoldingEdits = true;
                r.Apply();
                edits += r.Collapses + r.Flips + r.Moves + r.Zips + r.ZeroLengthEdgesMerged;
                if (m.TriangleCount == 0) continue;
                double d = Hausdorff(before, m, 6);
                Assert.True(d <= r.MaxDrift + 1e-9, $"option {option}, {k}: measured {d}, reported {r.MaxDrift}");
            }
            Assert.True(edits > 20, "edits " + edits);
        }
    }
}
