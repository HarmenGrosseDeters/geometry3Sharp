using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    // the resolve of DualContouring moves a few vertices per round and keeps the tree of all other triangles (#2429): the same contour as with a tree of all triangles in every round
    public class DualContouringResolveRoundsTests
    {
        // a turned plate about a cell thick, so that both sides share cells; within reach of its middle the surface points and normals are arbitrary, so that the contour folds there. The middle has finer cells if asked
        static DualContouring Plate(int cells, double reach, bool finer, double maxMovedShare, double scale = 1, double jump = 4, int seed = 0)
        {
            Quaterniond turn = Quaterniond.AxisAngleD(new Vector3d(1, 1, 1).Normalized, 35), back = turn.Inverse();
            double cell = 2.0 / cells;
            Func<Vector3d, double> field = p => {
                Vector3d q = back * p;
                return scale * Math.Max(Math.Abs(q.z) - 0.55 * cell, Math.Max(Math.Abs(q.x), Math.Abs(q.y)) - 0.6);
            };
            var all = new List<Vector3i>();
            var middle = new List<Vector3i>();
            var fine = new List<Vector3i>();
            for (int k = 0; k < cells; ++k)
                for (int j = 0; j < cells; ++j)
                    for (int i = 0; i < cells; ++i) {
                        all.Add(new Vector3i(i, j, k));
                        if (finer == false || Math.Max(Math.Max(Math.Abs(i - cells / 2), Math.Abs(j - cells / 2)), Math.Abs(k - cells / 2)) > 2) continue;
                        middle.Add(new Vector3i(i, j, k));
                        for (int c = 0; c < 8; ++c)
                            fine.Add(new Vector3i(2 * i + (c & 1), 2 * j + ((c >> 1) & 1), 2 * k + (c >> 2)));
                    }
            var dc = new DualContouring() {
                Bounds = new AxisAlignedBox3d(-scale * Vector3d.One, scale * Vector3d.One), CellSize = scale * cell, InsideIsLess = true, MaxMovedShare = maxMovedShare,
                CandidateCells = all, NodeValueF = n => field(-Vector3d.One + cell * new Vector3d(n.x, n.y, n.z)),
                HermiteF = (Vector3d a, Vector3d b, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                    Vector3d p = crossing / scale, q = back * p;
                    hp = crossing;
                    hn = turn * (q.z >= 0 ? Vector3d.AxisZ : -Vector3d.AxisZ);
                    if (p.Length < reach) {
                        var rnd = new Random((int)Math.Round(1e6 * (p.x + 3 * p.y + 7 * p.z)) + seed);
                        Func<Vector3d> any = () => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                        hp = crossing + jump * scale * cell * any();
                        hn = any().Normalized;
                    }
                    return true;
                }
            };
            if (finer)
                dc.SetRefinement(2, middle, fine, n => field(-Vector3d.One + 0.5 * cell * new Vector3d(n.x, n.y, n.z)));
            dc.Generate();
            return dc;
        }
        static List<long> Bits(DMesh3 m)
        {
            var r = new List<long>();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                for (int k = 0; k < 3; ++k) r.Add(BitConverter.DoubleToInt64Bits(p[k]));
            }
            foreach (int t in m.TriangleIndices()) { Index3i i = m.GetTriangle(t); r.Add(i.a); r.Add(i.b); r.Add(i.c); }
            return r;
        }

        [Theory]
        [InlineData(24, 0.8, false)]
        [InlineData(24, 0.5, false)]
        [InlineData(24, 2.0, false)]
        [InlineData(40, 0.35, false)]
        [InlineData(24, 0.45, true)]
        [InlineData(24, 0.6, true)]
        [InlineData(40, 0.25, true)]
        // (triangles moved in an earlier round, not in the last one, intersect again)
        [InlineData(24, 0.35, false, 7, 51)]
        [InlineData(24, 2.0, false, 4, 26)]
        public void SameAsWithATreeOfAllTrianglesInEveryRound(int cells, double reach, bool finer, double jump = 4, int seed = 0)
        {
            DualContouring now = Plate(cells, reach, finer, 0.1, 1, jump, seed), kept = Plate(cells, reach, finer, 1, 1, jump, seed), every = Plate(cells, reach, finer, 0, 1, jump, seed);
            Assert.True(every.SelfIntersectionsFound > 0 && every.ResolveTreesOfAll > 2, every.SelfIntersectionsFound + " found, " + every.ResolveTreesOfAll + " trees");
            Assert.Equal(1, kept.ResolveTreesOfAll);
            foreach (DualContouring dc in new[] { now, kept }) {
                Assert.Equal(every.SelfIntersectionsFound, dc.SelfIntersectionsFound);
                Assert.Equal(every.SelfIntersectionsLeft, dc.SelfIntersectionsLeft);
                Assert.Equal(every.SelfIntersectionFree, dc.SelfIntersectionFree);
                Assert.Equal(Bits(every.Mesh), Bits(dc.Mesh));
            }
            // (not the other way round: the moves of the last round are not checked)
            if (now.SelfIntersectionFree)
                Assert.Equal(0, gs.MeshRepairMetrics.SelfIntersections(now.Mesh));
            Assert.True(now.Mesh.IsClosed() && Invariance.AllFinite(now.Mesh));
            if (cells == 40 && finer)      // (few enough of the triangles are at moved vertices)
                Assert.Equal(1, now.ResolveTreesOfAll);
        }

        [Fact]
        public void PowersOfTwo_SameBits()
        {
            DMesh3 one = Plate(24, 0.6, true, 0.1).Mesh;
            foreach (double scale in new[] { 1.0 / 1024, 1024 }) {
                DMesh3 m = new DMesh3(Plate(24, 0.6, true, 0.1, scale).Mesh);
                MeshTransforms.Scale(m, 1 / scale);
                Assert.Equal(Bits(one), Bits(m));
            }
        }
    }
}
