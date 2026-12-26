using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: with a TargetEdgeLength far below the edges of the rim almost every fill was declined, and a coarser one (up to the bare triangulation) returned
    // without a word. Now a coarse fill is made first and refined in place, and FillEdgeLength tells the length that was reached
    public class SmoothedHoleFillFineLengthTests
    {
        const double R = 0.35;
        static readonly Vector3d C = new Vector3d(0.95, 0.17, -0.17).Normalized;

        // a ball with waves on it, and the same with a hole
        static DMesh3 Waves()
        {
            DMesh3 full = new Sphere3Generator_NormalizedCube { EdgeVertices = 30, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in full.VertexIndices()) {
                Vector3d p = full.GetVertex(v);
                full.SetVertex(v, p * (1 + 0.02 * Math.Sin(8 * p.x + 1) * Math.Cos(8 * p.y + 2) * Math.Sin(8 * p.z - 1)));
            }
            return full;
        }

        static DMesh3 Holed()
        {
            DMesh3 m = Waves();
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).Distance(C) < R) m.RemoveTriangle(t, true, false);
            return m;
        }

        static DMesh3 Box()
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 0.3)), EdgeVertices = 8, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static EdgeLoop Hole(DMesh3 m) => Assert.Single(new MeshBoundaryLoops(m));

        static double Rim(DMesh3 m) { EdgeLoop l = Hole(m); return l.Edges.Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))); }

        static SmoothedHoleFill Fill(DMesh3 m, double factor) => new SmoothedHoleFill(m, Hole(m)) { TargetEdgeLength = factor * Rim(m) };

        static double InnerEdges(DMesh3 m, int[] tris)
        {
            var set = new HashSet<int>(tris);
            return tris.SelectMany(t => { Index3i e = m.GetTriEdges(t); return new[] { e.a, e.b, e.c }; }).Distinct()
                .Where(e => { Index2i t = m.GetEdgeT(e); return set.Contains(t.a) && set.Contains(t.b); })
                .Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b, Similarity s)
        {
            Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void AFineLength_IsReached_OnTheSurfaceThatWasThere(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 full = Waves(), a = Holed(), m = Invariance.Transformed(a, s);
            int before = m.TriangleCount;
            SmoothedHoleFill f = Fill(m, 0.25);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");     // (3 times it before)
            Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-9 * f.TargetEdgeLength + 1e-9);
            Assert.Equal(before + f.FillTriangles.Length, m.TriangleCount);
            Assert.True(f.FillVertices.Length > 0 && f.FillVertices.All(v => !m.IsBoundaryVertex(v) && m.VtxTrianglesItr(v).All(f.FillTriangles.Contains)));
            Assert.False(f.SurroundingsRemeshed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            var tree = new DMeshAABBTree3(m, true);
            double far = full.VertexIndices().Select(v => full.GetVertex(v)).Where(p => p.Distance(C) < R)
                .Max(p => Math.Sqrt(MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(s.Apply(p)), s.Apply(p)).DistanceSquared));
            Assert.True(far < 0.03 * 2 * R * s.Scale, $"{far / (2 * R * s.Scale)}");
            if (s.IsExact) {
                Assert.True(Fill(a, 0.25).Apply());
                AssertSameMesh(a, m, s);
            }
        }

        // the short edges make the triangles finer, not the shape
        [Fact]
        public void TheFineFill_LiesOnTheCoarseOne()
        {
            DMesh3 m = Holed(), coarse = Holed();
            SmoothedHoleFill f = Fill(m, 0.25), c = Fill(coarse, 0.75);
            Assert.True(f.Apply());
            Assert.True(c.Apply());
            var tree = new DMeshAABBTree3(coarse, true);
            double off = f.FillVertices.Max(v => Math.Sqrt(MeshQueries.TriangleDistance(coarse, tree.FindNearestTriangle(m.GetVertex(v)), m.GetVertex(v)).DistanceSquared));
            Assert.True(off < 1e-9, $"{off}");
        }

        // four edges around a hole of one cell in a flat or a curved face, 1.2 to 10 times as long as asked
        [Theory]
        [InlineData(true, 0.8)] [InlineData(true, 0.5)] [InlineData(true, 0.25)] [InlineData(true, 0.1)]
        [InlineData(false, 0.8)] [InlineData(false, 0.5)] [InlineData(false, 0.25)] [InlineData(false, 0.1)]
        public void AHoleOfFourEdges_GetsTheAskedLengthToo(bool flat, double factor)
        {
            DMesh3 m = flat ? Box() : Waves();
            int t0 = m.TriangleIndices().First(t => !flat || (m.GetTriCentroid(t).z > 0.299 && m.GetTriCentroid(t).Length < 0.5)), longest = -1;
            for (int j = 0; j < 3; ++j) {
                int e = m.GetTriEdge(t0, j);
                if (longest < 0 || m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)) > m.GetEdgePoint(longest, 0).Distance(m.GetEdgePoint(longest, 1))) longest = e;
            }
            Index2i pair = m.GetEdgeT(longest);
            m.RemoveTriangle(pair.a, true, false); m.RemoveTriangle(pair.b, true, false);
            Assert.Equal(4, Hole(m).VertexCount);
            SmoothedHoleFill f = Fill(m, factor);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // a caller who wants no remeshing gets none
        [Fact]
        public void WithoutRemeshing_NothingIsRefined()
        {
            DMesh3 m = Holed();
            SmoothedHoleFill f = Fill(m, 0.25);
            f.RemeshBeforeSmooth = f.RemeshAfterSmooth = false;
            int n = f.FillLoop.VertexCount;
            Assert.True(f.Apply());
            Assert.True(f.FillTriangles.Length <= n, $"{f.FillTriangles.Length}");
        }

        // where the refined fill is not sound the coarse one stays, the same mesh as for a caller who asks for the coarse length
        [Fact]
        public void WithoutASoundRefinedFill_TheCoarseOneStays_AndItsLengthIsTold()
        {
            DMesh3 m = Holed(), coarse = Holed();
            SmoothedHoleFill f = Fill(m, 0.25), c = Fill(coarse, 0.75);
            f.DeclineRefinedForTests = f.ConstrainToHoleInterior = c.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.True(c.Apply());
            Assert.False(f.RestoreIncomplete);
            AssertSameMesh(coarse, m, Similarity.Identity);
            Assert.Equal(c.FillTriangles.OrderBy(t => t), f.FillTriangles.OrderBy(t => t));
            Assert.Equal(c.FillVertices.OrderBy(v => v), f.FillVertices.OrderBy(v => v));
            Assert.Equal(c.FillEdgeLength, f.FillEdgeLength);
            Assert.True(f.FillEdgeLength > 2 * f.TargetEdgeLength);
            Assert.True(f.MostTriangles > 5 * f.FillTriangles.Length);      // (the refined ones were made)
            Assert.Equal("", m.CheckValidity(eFailMode: FailMode.ReturnOnly) ? "" : "not valid");
        }

        [Theory]
        [InlineData("default")] [InlineData("constrained")] [InlineData("surroundings")] [InlineData("faired")] [InlineData("own remesher")]
        public void TheLengthIsTold_InEveryMode(string mode)
        {
            DMesh3 m = Holed();
            SmoothedHoleFill f = Fill(m, 1);
            if (mode == "constrained") f.ConstrainToHoleInterior = true;
            if (mode == "surroundings") f.KeepSurroundings = false;
            if (mode == "faired") f.RefineAndFair = true;
            if (mode == "own remesher") f.ConfigureRemesherF = (r, first) => { };
            Assert.True(double.IsNaN(f.FillEdgeLength));
            Assert.True(f.Apply());
            Assert.Equal(mode == "faired", f.RefinedAndFaired);
            Assert.Equal(mode == "surroundings", f.SurroundingsRemeshed);
            Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-12);
            Assert.InRange(f.FillEdgeLength, 0.5 * f.TargetEdgeLength, 1.5 * f.TargetEdgeLength);
        }

        // a caller who sets up the remeshing keeps the attempt with the length they asked for
        [Fact]
        public void WithAnOwnRemesher_TheAskedLengthIsTriedFirst()
        {
            DMesh3 m = Holed();
            SmoothedHoleFill f = Fill(m, 0.25);
            var asked = new List<double>();
            f.ConfigureRemesherF = (r, first) => { if (first) asked.Add(r.MaxEdgeLength); };
            f.Apply();
            var r0 = new Remesher(new DMesh3()); r0.SetTargetEdgeLength(f.TargetEdgeLength);
            Assert.Equal(r0.MaxEdgeLength, asked[0]);
        }

        [Fact]
        public void OneTriangle_AndAFailedFill_HaveNoLength()
        {
            DMesh3 m = Waves();
            int removed = m.TriangleIndices().First();
            m.RemoveTriangle(removed, true, false);
            var f = new SmoothedHoleFill(m, Hole(m)) { TargetEdgeLength = 0.01 };
            Assert.True(f.Apply());
            Assert.Single(f.FillTriangles);
            Assert.True(double.IsNaN(f.FillEdgeLength));

            DMesh3 h = Holed();
            SmoothedHoleFill g = Fill(h, 1);
            Assert.True(g.Apply());
            Assert.False(double.IsNaN(g.FillEdgeLength));
            g.FillLoop = null;
            Assert.False(g.Apply());        // (closed now)
            Assert.True(double.IsNaN(g.FillEdgeLength));
        }

        [Fact]
        public void TheSameInstance_Twice()
        {
            DMesh3 m = Holed(), n = Holed();
            SmoothedHoleFill f = Fill(m, 0.25);
            Assert.True(f.Apply());
            double length = f.FillEdgeLength, area = f.FillTriangles.Sum(t => m.GetTriArea(t));
            int count = f.FillTriangles.Length;
            f.Mesh = n; f.FillLoop = Hole(n);
            Assert.True(f.Apply());
            Assert.Equal(count, f.FillTriangles.Length);
            Assert.Equal(length, f.FillEdgeLength);
            Assert.Equal(area, f.FillTriangles.Sum(t => n.GetTriArea(t)));
            AssertSameMesh(m, n, Similarity.Identity);
        }

        // without the smoothing the fill of a flat hole stays in its plane, also with short edges
        [Fact]
        public void AFlatHole_WithoutSmoothing_StaysFlat()
        {
            DMesh3 m = Box();
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > 0.299 && Math.Abs(c.x) < 0.71 && Math.Abs(c.y) < 0.71) m.RemoveTriangle(t, true, false);
            }
            SmoothedHoleFill f = Fill(m, 0.2);
            f.EnableLaplacianSmooth = false;
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
            Assert.All(f.FillVertices, v => Assert.Equal(0.3, m.GetVertex(v).z, 1e-9));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Fact]
        public void AutoHoleFill_PassesTheLengthOn()
        {
            DMesh3 m = Holed(), open = new DMesh3(m);
            var f = new AutoHoleFill(m, Hole(m)) { TargetEdgeLength = 0.25 * Rim(m), SkipMinimal = true, LiepaMaxLoopVertices = 3 };
            Assert.True(double.IsNaN(f.FillEdgeLength));
            Assert.True(f.Apply());
            Assert.Equal("smoothed", f.UsedFill);
            Assert.Equal(InnerEdges(m, m.TriangleIndices().Where(t => !open.IsTriangle(t)).ToArray()), f.FillEdgeLength, 1e-12);
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
            DMesh3 n = Holed();
            f.Mesh = n; f.FillLoop = Hole(n); f.SkipMinimal = false;
            Assert.True(f.Apply());
            Assert.Equal("minimal", f.UsedFill);
            Assert.True(double.IsNaN(f.FillEdgeLength));
        }
    }
}
