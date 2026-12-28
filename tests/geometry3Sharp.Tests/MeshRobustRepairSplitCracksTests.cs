using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4098: triangles split into four without their neighbours. Every split edge is a crack whose two sides have different corners. Where many of them met, their fills ran through each other
    // and the exact step made extra bodies and hollows of them, without a mark
    public class MeshRobustRepairSplitCracksTests
    {
        static DMesh3 Shape(string name)
        {
            switch (name) {
                case "torus": return new TorusGenerator().Make();
                case "ball": return new Sphere3Generator_NormalizedCube { Radius = 4, EdgeVertices = 8 }.Generate().MakeDMesh();
                case "box": return new GridBox3Generator { Box = new Box3d(new Vector3d(1, 2, 3), new Vector3d(2, 3, 5)), EdgeVertices = 6 }.Generate().MakeDMesh();
                default: throw new ArgumentException(name);
            }
        }

        sealed class TorusGenerator
        {
            public DMesh3 Make()
            {
                const int Slices = 20, Stacks = 12;
                var m = new DMesh3();
                for (int i = 0; i < Slices; ++i)
                    for (int j = 0; j < Stacks; ++j) {
                        double u = 2 * Math.PI * i / Slices, v = 2 * Math.PI * j / Stacks, r = 10 + 3 * Math.Cos(v);
                        m.AppendVertex(new Vector3d(r * Math.Cos(u), r * Math.Sin(u), 3 * Math.Sin(v)));
                    }
                for (int i = 0; i < Slices; ++i)
                    for (int j = 0; j < Stacks; ++j) {
                        int a = i * Stacks + j, b = (i + 1) % Slices * Stacks + j, c = (i + 1) % Slices * Stacks + (j + 1) % Stacks, d = i * Stacks + (j + 1) % Stacks;
                        m.AppendTriangle(a, b, c);
                        m.AppendTriangle(a, c, d);
                    }
                return m;
            }
        }

        static DMesh3 Welded(DMesh3 m)
        {
            var merge = new MergeCoincidentEdges(m);
            merge.Apply();
            return new DMesh3(m, true);
        }

        // every triangle with this chance becomes four, with corners of its own at the place t of each edge (NaN: another place for each triangle)
        static DMesh3 Split(DMesh3 m, double chance, double t, int seed, bool asFloat = false)
        {
            var random = new Random(seed);
            Vector3d P(Vector3d p) => asFloat ? new Vector3d((float)p.x, (float)p.y, (float)p.z) : p;
            var res = new DMesh3();
            for (int v = 0; v < m.MaxVertexID; ++v)
                res.AppendVertex(P(m.GetVertex(v)));
            foreach (int tid in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(tid);
                if (random.NextDouble() >= chance) {
                    res.AppendTriangle(tv);
                    continue;
                }
                double s = double.IsNaN(t) ? 0.2 + 0.6 * random.NextDouble() : t;
                Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                int ab = res.AppendVertex(P(a + (b - a) * s)), bc = res.AppendVertex(P(b + (c - b) * s)), ca = res.AppendVertex(P(c + (a - c) * s));
                res.AppendTriangle(tv.a, ab, ca);
                res.AppendTriangle(ab, tv.b, bc);
                res.AppendTriangle(ca, bc, tv.c);
                res.AppendTriangle(ab, bc, ca);
            }
            return res;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static void AssertSameSolid(DMesh3 clean, DMesh3 result, double tolerance)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, true));
            var parts = new MeshConnectedComponents(result);
            parts.FindConnectedT();
            Assert.Equal(1, parts.Count);
            Assert.Equal(clean.VertexCount - clean.EdgeCount + clean.TriangleCount, result.VertexCount - result.EdgeCount + result.TriangleCount);
            Assert.InRange(Volume(result) / Volume(clean), 1 - tolerance, 1 + tolerance);
        }

        public static IEnumerable<object[]> Cases()
        {
            foreach (string shape in new[] { "torus", "ball", "box" })
                foreach (double t in new[] { 0.5, 0.3, double.NaN })
                    foreach (bool asFloat in new[] { false, true })
                        yield return new object[] { shape, t, asFloat };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void ManySplitCracks_GiveTheSameSolidWithoutTheExactStep(string shape, double t, bool asFloat)
        {
            DMesh3 clean = Welded(Shape(shape));
            for (int seed = 0; seed < 3; ++seed) {
                var repair = new MeshRobustRepair(Split(clean, 0.4, t, seed, asFloat));
                Assert.True(repair.Apply());
                AssertSameSolid(clean, repair.Mesh, 1e-6);
                Assert.Equal("", repair.FallbackReason);
                Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
            }
        }

        [Fact]
        public void ManySplitCracks_AreClosedTheSameInEveryFrame()
        {
            DMesh3 clean = Welded(Shape("torus")), input = Split(clean, 0.4, double.NaN, 1), reference = null;
            foreach (Similarity s in Similarity.All()) {
                var repair = new MeshRobustRepair(Invariance.Transformed(input, s));
                Assert.True(repair.Apply());
                AssertSameSolid(Invariance.Transformed(clean, s), repair.Mesh, 1e-6);
                reference = reference ?? repair.Mesh;
                Assert.Equal(reference.TriangleCount, repair.Mesh.TriangleCount);
                if (s.IsExact)
                    foreach (int t in reference.TriangleIndices())
                        Assert.Equal(reference.GetTriangle(t), repair.Mesh.GetTriangle(t));
            }
        }

        // two open edges on one line that run the same way are no two sides of a crack: nothing is split
        [Fact]
        public void SheetsThatShareALineButFaceTheSameWay_AreNotSplit()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(4, 0, 0)), c = m.AppendVertex(new Vector3d(2, 3, 0));
            int d = m.AppendVertex(new Vector3d(1, 0, 0)), e = m.AppendVertex(new Vector3d(3, 0, 0)), f = m.AppendVertex(new Vector3d(2, 1, 2));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(d, e, f);
            Assert.Equal(0, new MeshAutoRepair(m).SplitCracksForTests());
            m.ReverseTriOrientation(1);
            Assert.Equal(2, new MeshAutoRepair(m).SplitCracksForTests());
            m.CheckValidity();
        }

        // ends inside each other: each edge is split once. Ends at the same place or edges that only touch: no split
        [Theory]
        [InlineData(1.0, 6.0, 0.0, 2)]
        [InlineData(0.0, 4.0, 0.0, 0)]
        [InlineData(4.0, 6.0, 0.0, 0)]
        [InlineData(1.0, 3.0, 0.01, 0)]
        [InlineData(-1.0, 5.0, 0.0, 2)]
        public void OnlyEdgesAlongEachOther_AreSplit(double from, double to, double aside, int splits)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(4, 0, 0)), c = m.AppendVertex(new Vector3d(2, 3, 0));
            int d = m.AppendVertex(new Vector3d(from, -aside, 0)), e = m.AppendVertex(new Vector3d(to, -aside, 0)), f = m.AppendVertex(new Vector3d(2, -3, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(e, d, f);
            Assert.Equal(splits, new MeshAutoRepair(m).SplitCracksForTests());
        }

        // a corner beside the edge by rounding to 32-bit numbers, and by the same distance in a file with 64-bit ones: far from the origin the distance is large, and there it is no rounding
        [Theory]
        [InlineData(0.0, 2)]
        [InlineData(1e-9, 0)]
        public void OnlyFloatCoordinates_AllowForTheirRounding(double shift, int splits)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(1024, 0, 0)), b = m.AppendVertex(new Vector3d(1028, 0, 0)), c = m.AppendVertex(new Vector3d(1026, 3 + shift, 0));
            int d = m.AppendVertex(new Vector3d(1025, -1.0 / 8192, 0)), e = m.AppendVertex(new Vector3d(1027, 0, 0)), f = m.AppendVertex(new Vector3d(1026, -3, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(e, d, f);
            Assert.Equal(splits, new MeshAutoRepair(m).SplitCracksForTests());
        }

        // 2,000 km from the origin that rounding is a quarter of a unit, as large as real detail of this mesh: at most 1/1000 of the median edge is allowed for
        [Fact]
        public void FarFromTheOrigin_TheAllowanceStaysSmall()
        {
            const double X = 1 << 21;
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(X, 0, 0)), b = m.AppendVertex(new Vector3d(X + 4, 0, 0)), c = m.AppendVertex(new Vector3d(X + 2, 3, 0));
            int d = m.AppendVertex(new Vector3d(X + 1, -0.25, 0)), e = m.AppendVertex(new Vector3d(X + 3, 0, 0)), f = m.AppendVertex(new Vector3d(X + 2, -3, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(e, d, f);
            Assert.Equal(0, new MeshAutoRepair(m).SplitCracksForTests());
        }

        // long slanted edges side by side: the box of each meets all others, but no end of one lies on another
        [Fact]
        public void LongSlantedEdgesSideBySide_AreSearchedByTheirEnds()
        {
            const int N = 3000;
            var m = new DMesh3();
            for (int i = 0; i < N; ++i) {
                var at = new Vector3d(0.02 * i, 0, 0);
                m.AppendTriangle(m.AppendVertex(at), m.AppendVertex(at + new Vector3d(700, 700, 0)), m.AppendVertex(at + new Vector3d(350, 350, 1)));
            }
            Assert.Equal(0, new MeshAutoRepair(m).SplitCracksForTests());
        }

        // a corner is the end of two edges of its side: the other side is split there once
        [Fact]
        public void ACornerBetweenTwoEdges_SplitsTheOtherSideOnce()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(4, 0, 0)), c = m.AppendVertex(new Vector3d(2, 3, 0));
            int d = m.AppendVertex(new Vector3d(0, 0, 0)), e = m.AppendVertex(new Vector3d(1, 0, 0)), f = m.AppendVertex(new Vector3d(4, 0, 0)), g = m.AppendVertex(new Vector3d(2, -3, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(e, d, g);
            m.AppendTriangle(f, e, g);
            Assert.Equal(1, new MeshAutoRepair(m).SplitCracksForTests());
        }

        // edges that cross at a small angle: one end lies on the other edge, but they do not run along each other
        [Fact]
        public void AnEdgeThatOnlyEndsOnAnother_IsNoCrack()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(4, 0, 0)), c = m.AppendVertex(new Vector3d(2, 3, 0));
            int d = m.AppendVertex(new Vector3d(1, 0, 0)), e = m.AppendVertex(new Vector3d(3, -0.5, 0)), f = m.AppendVertex(new Vector3d(2, -3, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(e, d, f);
            int g = m.AppendVertex(new Vector3d(7, 1, 0)), h = m.AppendVertex(new Vector3d(5, -3, 0)), i = m.AppendVertex(new Vector3d(3.5, 0, 0));
            m.AppendTriangle(g, i, h);
            Assert.Equal(0, new MeshAutoRepair(m).SplitCracksForTests());
        }

        // Two edges that run along each other, each split at the ends of the other. Without the crack step nothing has joined the new corners: they go, and the sheets are as before
        [Fact]
        public void ACornerThatJoinsNothing_IsTakenBack()
        {
            foreach (Similarity s in Similarity.All()) {
                var m = new DMesh3();
                int V(double x, double y, double z) => m.AppendVertex(s.Apply(new Vector3d(x, y, z)));
                m.AppendTriangle(V(0, 0, 0), V(4, 0, 0), V(2, 3, 0));
                m.AppendTriangle(V(3, 0, 0), V(1, 0, 0), V(2, -3, 0));
                var before = new DMesh3(m);
                var repair = new MeshAutoRepair(m);
                Assert.Equal(2, repair.SplitCracksForTests());
                Assert.Equal(4, m.TriangleCount);
                Assert.Equal(2, repair.UndoUselessSplitsForTests());
                Assert.Equal(before.TriangleCount, m.TriangleCount);
                Assert.Equal(before.VertexCount, m.VertexCount);
                foreach (int v in before.VertexIndices())
                    Assert.Equal(before.GetVertex(v), m.GetVertex(v));
                m.CheckValidity();
                Assert.Equal(0, repair.UndoUselessSplitsForTests());
            }
        }

        // A triangle with new corners in two of its edges, in either order. Both go if nothing has joined them. Where one has joined something, the other one can stay with it, and the sheet keeps its shape
        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void TwoNewCornersInOneTriangle_KeepItsShape(bool joined, bool mirrored)
        {
            var m = new DMesh3();
            Vector3d P(double x, double y, double z = 0) => mirrored ? new Vector3d(y, x, z) : new Vector3d(x, y, z);
            void Triangle(Vector3d u, Vector3d v, Vector3d w) => m.AppendTriangle(m.AppendVertex(u), mirrored ? m.AppendVertex(w) : m.AppendVertex(v), mirrored ? m.AppendVertex(v) : m.AppendVertex(w));
            Vector3d a = P(0, 0), b = P(4, 0), c = P(0, 4), p = P(2, 0), q = P(2, 2), below = P(1, 1, -3);
            Triangle(a, b, c);
            Triangle(p, a, below);
            Triangle(q, b, below);
            Triangle(c, q, below);
            var repair = new MeshAutoRepair(m);
            Assert.Equal(2, repair.SplitCracksForTests());
            Assert.Equal(6, m.TriangleCount);
            if (joined) {
                List<int> open = m.BoundaryEdgeIndices().Where(e => m.GetEdgePoint(e, 0.5).Distance((q + b) / 2) < 1e-9).ToList();
                Assert.Equal(2, open.Count);
                Assert.Equal(MeshResult.Ok, m.MergeEdges(open[0], open[1], out _));
            }
            int undone = joined == false ? 2 : mirrored ? 1 : 0;       // (mirrored, the edge ab was split last: its corner has three edges)
            Assert.Equal(undone, repair.UndoUselessSplitsForTests());
            Assert.Equal(6 - undone, m.TriangleCount);
            Assert.All(m.TriangleIndices(), t => Assert.True(m.GetTriArea(t) > 0.1));
        }

        // A box in 32-bit numbers, 1,000 from the origin: the lower edge of one side has a corner in its middle and lies one step of these numbers beside that of the bottom. That is near enough for a
        // corner in the bottom's edge, but its ends are too far apart to be joined. The corner would only make the crack's loop longer
        [Fact]
        public void WhereTheHalvesAreNotJoined_TheResultHasNoNewCorner()
        {
            const double Step = 1.0 / 8192;
            foreach (double scale in new[] { 1.0, 1024.0, 1.0 / 1024 }) {
                var m = new DMesh3();
                int V(double x, double y, double z) => m.AppendVertex(scale * new Vector3d(1024 + x, y, z));
                int a = V(0, 0, 0), b = V(4, 0, 0), c = V(4, 4, 0), d = V(0, 4, 0), e = V(0, 0, 4), f = V(4, 0, 4), g = V(4, 4, 4), h = V(0, 4, 4);
                int p = V(0, -Step, Step), q = V(2, -Step, Step), r = V(4, -Step, Step);
                foreach (Index3i t in new[] { new Index3i(a, d, c), new Index3i(a, c, b), new Index3i(e, f, g), new Index3i(e, g, h), new Index3i(b, c, g), new Index3i(b, g, f), new Index3i(c, d, h),
                        new Index3i(c, h, g), new Index3i(d, a, e), new Index3i(d, e, h), new Index3i(p, q, e), new Index3i(q, f, e), new Index3i(q, r, f) })
                    m.AppendTriangle(t);
                var repair = new MeshAutoRepair(m);
                Assert.True(repair.Apply());
                Assert.True(repair.Mesh.IsClosed());
                Assert.Equal(11, repair.Mesh.VertexCount);
            }
        }
    }
}
