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
            var fill = new HashSet<int>(f.FillTriangles);
            Assert.Equal(f.FillTriangles.SelectMany(t => m.GetTriangle(t).array).Distinct().Where(v => m.VtxTrianglesItr(v).All(fill.Contains)).OrderBy(v => v), f.FillVertices.OrderBy(v => v));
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
            // and its triangles are about equilateral (1: all are)
            double q = f.FillTriangles.Average(t => {
                Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), d = m.GetTriVertex(t, 2);
                return 4 * Math.Sqrt(3) * m.GetTriArea(t) / (a.DistanceSquared(b) + b.DistanceSquared(d) + d.DistanceSquared(a));
            });
            Assert.True(q > 0.94, $"{q}");      // (0.952)
        }

        // four edges around a hole of one cell in a flat or a curved face, 1.2 to 10 times as long as asked, also a cell four times as long as wide
        [Theory]
        [InlineData(true, 0.8)] [InlineData(true, 0.5)] [InlineData(true, 0.25)] [InlineData(true, 0.1)]
        [InlineData(false, 0.8)] [InlineData(false, 0.5)] [InlineData(false, 0.25)] [InlineData(false, 0.1)]
        [InlineData(true, 0.5, 4)] [InlineData(true, 0.25, 4)]
        public void AHoleOfFourEdges_GetsTheAskedLengthToo(bool flat, double factor, double stretch = 1)
        {
            // (as if the asked length had failed directly: the first way of the refinement splits so few triangles not at all)
            DMesh3 m = flat ? Box() : Waves();
            int t0 = m.TriangleIndices().First(t => !flat || (m.GetTriCentroid(t).z > 0.299 && m.GetTriCentroid(t).Length < 0.5)), longest = -1;
            for (int j = 0; j < 3; ++j) {
                int e = m.GetTriEdge(t0, j);
                if (longest < 0 || m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)) > m.GetEdgePoint(longest, 0).Distance(m.GetEdgePoint(longest, 1))) longest = e;
            }
            Index2i pair = m.GetEdgeT(longest);
            m.RemoveTriangle(pair.a, true, false); m.RemoveTriangle(pair.b, true, false);
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(stretch * p.x, p.y, p.z)); }
            Assert.Equal(4, Hole(m).VertexCount);
            SmoothedHoleFill f = Fill(m, factor);
            f.SmallFill = 0;
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // narrow holes with corners on straight stretches of the rim: the first way of the refinement gives flat triangles there; another one is taken if it has none, or else the coarse fill (found by the review)
        [Theory]
        [InlineData(5, 1, 3, 5, 0.1, 0.5, true)] [InlineData(5, 3, 3, 5, 0.05, 0.15, false)] [InlineData(5, 1, 2, 5, 0.05, 0.25, false)] [InlineData(6, 1, 3, 1, 0.05, 0.25, true)]
        public void ANarrowHole_GetsNoFlatTriangles(int corners, int nx, int ny, double sx, double sy, double factor, bool reached)
        {
            var g = new GridBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = corners, NoSharedVertices = false };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            double c = 1.0 / (corners - 1);
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d p = m.GetTriCentroid(t);
                if (p.z > 0.999 && p.x > c && p.x < (1 + nx) * c && p.y > c && p.y < (1 + ny) * c) m.RemoveTriangle(t, true, false);
            }
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(sx * p.x, sy * p.y, p.z)); }
            Assert.Equal(2 * (nx + ny), Hole(m).VertexCount);
            SmoothedHoleFill f = Fill(m, factor);
            Assert.True(f.Apply());
            Assert.Equal(reached, f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);     // (no way without flat triangles: the coarse fill stays)
            Assert.Equal(0, f.FlatTriangleCount);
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

        // a small fill is made at the asked length at once: that costs little, and it follows a curved surface better than a refined coarse one
        [Theory]
        [InlineData(0.5, 1, true)] [InlineData(0.12, 3, false)]
        public void OnlyASmallFill_IsTriedAtTheAskedLengthFirst(double factor, int cells, bool direct)
        {
            DMesh3 m = Box();
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > 0.299 && Math.Abs(c.x) < cells / 7.0 && Math.Abs(c.y) < cells / 7.0) m.RemoveTriangle(t, true, false);
            }
            SmoothedHoleFill f = Fill(m, factor);
            f.ConstrainToHoleInterior = f.DeclineRefinedForTests = true;
            Assert.True(f.Apply());
            Assert.Equal(1, f.AttemptCount);
            Assert.Equal(direct, f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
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

        // spikes of other bodies end closely under every corner of the coarse fill: the coarse one passes them, a refined one, which cuts the corners, does not
        [Fact]
        public void ARefinedFillThatCutsAnotherBody_IsNotTaken()
        {
            DMesh3 plain = Holed(), m = Holed();
            SmoothedHoleFill c = Fill(plain, 0.75);
            c.ConstrainToHoleInterior = true;
            Assert.True(c.Apply());
            double h = 0.1 * c.FillEdgeLength;
            foreach (int v in c.FillVertices) {
                Vector3d n = MeshNormals.QuickCompute(plain, v), x = n.UnitCross(Vector3d.AxisZ), y = n.Cross(x), tip = plain.GetVertex(v) - 1e-3 * h * n, foot = tip - h * n;
                int p = m.AppendVertex(tip), p0 = m.AppendVertex(foot + 0.1 * h * x), p1 = m.AppendVertex(foot + 0.1 * h * y), p2 = m.AppendVertex(foot - 0.1 * h * (x + y));
                m.AppendTriangle(p, p0, p1); m.AppendTriangle(p, p1, p2); m.AppendTriangle(p, p2, p0); m.AppendTriangle(p0, p2, p1);
            }
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            SmoothedHoleFill f = Fill(m, 0.25);
            f.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.Equal(c.FillEdgeLength, f.FillEdgeLength, 1e-9);
            Assert.True(f.MostTriangles > 5 * f.FillTriangles.Length);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            Assert.True(m.IsClosed());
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

        // the remeshed surroundings can reach another opening: its rim is not inside the fill, although no other triangle is on its other side
        [Fact]
        public void TheRimOfAnotherOpening_DoesNotCount()
        {
            DMesh3 plain = Holed();
            var rim = new HashSet<int>(Hole(plain).Vertices);
            var near = new HashSet<int>(rim.SelectMany(v => plain.VtxVerticesItr(v)));
            int reached = 0;
            foreach (int beside in plain.TriangleIndices().Where(t => plain.GetTriangle(t).array.All(v => near.Contains(v) && !rim.Contains(v)) || plain.GetTriangle(t).array.Count(near.Contains) == 2 && !plain.GetTriangle(t).array.Any(rim.Contains)).Take(12)) {
                DMesh3 m = Holed();
                SmoothedHoleFill f = Fill(m, 1);
                m.RemoveTriangle(beside, true, false);
                f.KeepSurroundings = f.FallBackToConstrained = false;
                if (!f.Apply()) continue;
                if (f.FillTriangles.Any(m.IsBoundaryTriangle)) reached++;
                Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-12);
            }
            Assert.True(reached > 0);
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
