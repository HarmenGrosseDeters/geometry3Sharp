using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2429: MeshPostRepairCleanup asks all triangles and edges in parallel before its first edit and then only those that an edit has touched. The mesh is that of
    /// the loops that ask each one when its turn comes (AskAllInTurn), bit for bit, also where one edit makes the next one necessary or needless.
    /// </summary>
    public class MeshPostRepairCleanupAskFirstTests
    {
        // balls with needles, caps, folds, pairs of triangles on each other and places where surfaces touch at a corner; gaps in the ids
        static DMesh3 Damaged(int seed, int size)
        {
            var r = new Random(seed);
            var m = new DMesh3(false, false, false, false);
            for (int k = 0; k < 3; ++k) {
                DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = size, Radius = 1 }.Generate().MakeDMesh();
                MeshTransforms.Translate(ball, new Vector3d(2.5 * k, 0, 0));
                MeshEditor.Append(m, ball);
            }
            int[] edges = m.EdgeIndices().ToArray(), triangles = m.TriangleIndices().ToArray();
            for (int k = 0; k < edges.Length / 40; ++k) {
                int e = edges[r.Next(edges.Length)];
                if (!m.IsEdge(e)) continue;
                Index2i ev = m.GetEdgeV(e);
                double where = new[] { 0.5, 1e-9, 1e-7, 0.999999999 }[r.Next(4)];
                if (r.Next(2) == 0) {
                    if (m.SplitEdge(e, out DMesh3.EdgeSplitInfo info) == MeshResult.Ok)
                        m.SetVertex(info.vNew, Vector3d.Lerp(m.GetVertex(ev.a), m.GetVertex(ev.b), where));
                } else if (r.Next(2) == 0)
                    m.FlipEdge(e, out DMesh3.EdgeFlipInfo flip);
                else
                    m.SetVertex(ev.a, Vector3d.Lerp(m.GetVertex(ev.a), m.GetVertex(ev.b), r.Next(3) == 0 ? 1.4 : 1 - where));
            }
            foreach (int t in triangles.Where(t => r.Next(60) == 0))
                if (m.IsTriangle(t)) m.RemoveTriangle(t, true, false);
            for (int k = 0; k < 5; ++k) {
                int a = m.AppendVertex(new Vector3d(-3 - k, 0, 0)), b = m.AppendVertex(new Vector3d(-3 - k, 1, 0)), c = m.AppendVertex(new Vector3d(-3 - k, 0, 1));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(b, a, c);
            }
            return m;
        }

        static readonly Func<MeshPostRepairCleanup, int>[] Counts = {
            c => c.RemovedDuplicates, c => c.DisconnectedBowties, c => c.FixedDegenerate, c => c.FixedFolds, c => c.FlippedComponents, c => c.RefusedVolumeCollapses };

        static MeshPostRepairCleanup Cleaned(DMesh3 m, bool inTurn, bool serial = false)
        {
            var clean = new MeshPostRepairCleanup(m) { AskAllInTurn = inTurn, ModifiedTriangles = new HashSet<int>() };
            bool before = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = serial;
            try { clean.Apply(); } finally { gParallel.SerialOnThisThread = before; }
            return clean;
        }

        [Fact]
        public void SameMeshAsAskingEachInTurn()
        {
            var total = new int[Counts.Length];
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3 given = Damaged(seed, seed % 20 == 0 ? 60 : 6 + seed % 7), a = new DMesh3(given), b = new DMesh3(given), c = new DMesh3(given);
                MeshPostRepairCleanup inTurn = Cleaned(a, true), first = Cleaned(b, false), serial = Cleaned(c, false, true);
                Assert.Equal("", Invariance.Difference(a, b));
                Assert.Equal("", Invariance.Difference(a, c));
                Assert.True(inTurn.ModifiedTriangles.SetEquals(first.ModifiedTriangles));
                for (int k = 0; k < Counts.Length; ++k) {
                    Assert.Equal(Counts[k](inTurn), Counts[k](first));
                    Assert.Equal(Counts[k](inTurn), Counts[k](serial));
                    total[k] += Counts[k](first);
                }
                // again on the same instance
                first.Mesh = new DMesh3(given);
                first.Apply();
                Assert.Equal("", Invariance.Difference(a, first.Mesh));
            }
            // (each of the edits, all but the turned bodies and the refused collapses, did occur)
            Assert.All(total.Take(4), n => Assert.True(n >= 30, string.Join(" ", total)));
        }

        // a box whose vertices are pushed around within its sides, so that triangles lie over each other, with needles and caps
        static DMesh3 FoldedBox(int seed)
        {
            const int Size = 12;
            var r = new Random(seed);
            DMesh3 box = new GridBox3Generator { EdgeVertices = Size, NoSharedVertices = false, Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var m = new DMesh3(box, false, MeshComponents.None);
            double step = 1.5 * 2.0 / (Size + 1);
            foreach (int v in m.VertexIndices().ToArray()) {
                Vector3d p = m.GetVertex(v);
                if (r.Next(3) != 0 || Enumerable.Range(0, 3).Count(c => Math.Abs(p[c]) == 1) != 1)
                    continue;
                for (int c = 0; c < 3; ++c)
                    if (Math.Abs(p[c]) < 1)
                        p[c] = Math.Max(-.99, Math.Min(.99, p[c] + step * (r.NextDouble() - .5) * 2));
                m.SetVertex(v, p);
            }
            for (int k = 0; k < m.TriangleCount / 12; ++k) {
                int e = r.Next(m.MaxEdgeID);
                if (!m.IsEdge(e)) continue;
                Index2i ev = m.GetEdgeV(e);
                double where = r.Next(3) == 0 ? .5 : Math.Pow(10, -3 - 6 * r.NextDouble());
                if (r.Next(2) != 0)
                    m.SetVertex(ev.a, Vector3d.Lerp(m.GetVertex(ev.b), m.GetVertex(ev.a), where));
                else if (m.SplitEdge(e, out DMesh3.EdgeSplitInfo info) == MeshResult.Ok)
                    m.SetVertex(info.vNew, Vector3d.Lerp(m.GetVertex(ev.a), m.GetVertex(ev.b), where));
            }
            return m;
        }

        // here an edit makes the next one necessary, in the same pass or in a later one, or possible where it was refused before. (Each of these meshes comes out
        // different if one of the marks is left out: the edges of a flipped triangle, those around a collapse, a triangle or a fold whose edit was refused)
        [Theory]
        [InlineData(0)]
        [InlineData(14)]
        [InlineData(61)]
        [InlineData(67)]
        [InlineData(207)]
        public void EditsThatLeadToOthers_AreTheSame(int seed)
        {
            DMesh3 given = FoldedBox(seed), a = new DMesh3(given), b = new DMesh3(given);
            MeshPostRepairCleanup inTurn = Cleaned(a, true), first = Cleaned(b, false);
            Assert.Equal("", Invariance.Difference(a, b));
            Assert.True(inTurn.ModifiedTriangles.SetEquals(first.ModifiedTriangles));
            Assert.All(Counts, count => Assert.Equal(count(inTurn), count(first)));
            Assert.True(first.FixedFolds > 20 && first.FixedDegenerate > 20);
        }

        [Fact]
        public void TrianglesOnEachOther_AreRemovedInPairs()
        {
            DMesh3 m = Damaged(1, 6);
            var clean = Cleaned(m, false);
            Assert.True(clean.RemovedDuplicates >= 10);
            Assert.DoesNotContain(m.VertexIndices(), v => m.GetVertex(v).x < -2);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(10)]
        [InlineData(100000)]
        public void IdsWhere_AreAllAndInOrder(int count)
        {
            Assert.Equal(Enumerable.Range(0, count).Where(i => i % 7 == 3 || i > 99990), MeshIterators.where(count, i => i % 7 == 3 || i > 99990));
        }
    }
}
