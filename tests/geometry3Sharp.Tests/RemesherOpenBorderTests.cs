using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The Remesher with its defaults keeps the open border of a mesh where it is (#4590) </summary>
    public class RemesherOpenBorderTests
    {
        // a square sheet of 24 x 24 cells, bent along the middle by the given slope
        static DMesh3 Sheet(double slope, int n = 24)
        {
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i) for (int j = 0; j <= n; ++j)
                m.AppendVertex(new Vector3d(i, j, -slope * Math.Abs(i - n / 2)));
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
                int a = i * (n + 1) + j, b = a + n + 1;
                m.AppendTriangle(a, b, b + 1);
                m.AppendTriangle(a, b + 1, a + 1);
            }
            return m;
        }

        // a round disc with a round hole: the border is curved everywhere, one side outwards and one inwards
        static DMesh3 Ring(int around = 96, int rings = 12)
        {
            var m = new DMesh3();
            for (int i = 0; i <= rings; ++i) for (int k = 0; k < around; ++k) {
                double r = 6 + i, phi = 2 * Math.PI * k / around;
                m.AppendVertex(new Vector3d(r * PortableMath.Cos(phi), r * PortableMath.Sin(phi), 0));
            }
            for (int i = 0; i < rings; ++i) for (int k = 0; k < around; ++k) {
                int a = i * around + k, b = i * around + (k + 1) % around;
                m.AppendTriangle(a, a + around, b + around);
                m.AppendTriangle(a, b + around, b);
            }
            return m;
        }

        static double Length(DMesh3 m, int e) { Index2i ev = m.GetEdgeV(e); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }
        static double BorderLength(DMesh3 m) => m.BoundaryEdgeIndices().Sum(e => Length(m, e));

        static DMesh3 Remeshed(DMesh3 input, double edge, Action<Remesher> set = null)
        {
            var m = new DMesh3(input);
            var r = new Remesher(m);
            r.SetTargetEdgeLength(edge);
            set?.Invoke(r);
            for (int k = 0; k < 7; ++k)
                r.BasicRemeshPass();
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            return m;
        }

        // before: 87 % of the area of the flat sheet at 1.5 times the edge length, 59 % at 4 times
        [Theory]
        [InlineData(0, 1.7)]
        [InlineData(0, 2.8)]
        [InlineData(0, 4.5)]
        [InlineData(1, 1.7)]
        [InlineData(1, 2.8)]
        [InlineData(1, 4.5)]
        public void ASheetKeepsItsAreaAndBorder(double slope, double edge)
        {
            DMesh3 input = Sheet(slope), m = Remeshed(input, edge);
            Assert.InRange(Invariance.Area(m) / Invariance.Area(input), 0.99, 1.0001);
            Assert.InRange(BorderLength(m) / BorderLength(input), 0.99, 1.0001);
            var tree = new DMeshAABBTree3(m, true);
            Assert.InRange(input.Vertices().Max(p => MeshQueries.NearestPointDistance(m, tree, p)), 0, 0.25 * edge);
            Assert.True(m.TriangleCount < input.TriangleCount && new MeshBoundaryLoops(m).Count == 1);
        }

        [Theory]
        [InlineData(1.5)]
        [InlineData(2.5)]
        public void ARoundBorderStaysRound(double edge)
        {
            DMesh3 input = Ring(), m = Remeshed(input, edge);
            Assert.InRange(Invariance.Area(m) / Invariance.Area(input), 0.98, 1.02);
            foreach (int v in m.VertexIndices().Where(m.IsBoundaryVertex)) {
                double r = m.GetVertex(v).Length;
                Assert.True(Math.Abs(r - 6) < 0.05 * edge || Math.Abs(r - 18) < 0.05 * edge, $"border vertex at {r}");
            }
        }

        // a sheet with a wave across it, so that lengths and turns differ from place to place
        static DMesh3 Wave()
        {
            DMesh3 m = Sheet(0);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, new Vector3d(p.x, p.y, 1.5 * PortableMath.Sin(p.x * 0.4) * PortableMath.Cos(p.y * 0.3)));
            }
            return m;
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void TheCornersOfTheBorderStay(bool keepNarrowGaps)
        {
            foreach (double edge in new[] { 1.7, 2.8, 4.5, 7 }) {
                DMesh3 m = Remeshed(Sheet(0), edge, r => r.KeepNarrowGaps = keepNarrowGaps);
                foreach (Vector3d corner in new[] { new Vector3d(0, 0, 0), new Vector3d(24, 0, 0), new Vector3d(0, 24, 0), new Vector3d(24, 24, 0) })
                    Assert.Contains(corner, m.Vertices());
            }
        }

        // the classes that start without KeepNarrowGaps shrank faster: RemesherPro left 2 % of the area at 4 times the edge length
        [Theory]
        [InlineData(1.7)]
        [InlineData(4.5)]
        public void TheOtherRemeshersKeepTheBorderToo(double edge)
        {
            DMesh3 pro = Sheet(0), region = Sheet(0);
            var fast = new RemesherPro(pro);
            fast.SetTargetEdgeLength(edge);
            fast.FastestRemesh();
            Assert.Equal(576, Invariance.Area(pro), 6);

            var half = new RegionRemesher(region, region.TriangleIndices().Where(t => region.GetTriCentroid(t).x < 12).ToArray());
            half.SetTargetEdgeLength(edge);
            for (int k = 0; k < 7; ++k)
                half.BasicRemeshPass();
            Assert.True(half.BackPropropagate());
            Assert.Equal(576, Invariance.Area(region), 6);
            Assert.True(region.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }

        // the end that the border chooses is tested like any other: the collapse leaves no edge longer than MaxEdgeLength
        [Fact]
        public void CollapsesAtTheBorderLeaveNoLongEdge()
        {
            for (int seed = 0; seed < 6; ++seed) {
                DMesh3 m = Sheet(0);
                var random = new Random(seed);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, m.GetVertex(v) + 0.7 * new Vector3d(random.NextDouble(), random.NextDouble(), 0));
                var r = new Remesher(m) { EnableSplits = false, EnableFlips = false, EnableSmoothing = false };
                r.SetTargetEdgeLength(2);
                Assert.True(m.EdgeIndices().Max(e => Length(m, e)) <= r.MaxEdgeLength);
                for (int k = 0; k < 4; ++k)
                    r.BasicRemeshPass();
                Assert.True(m.TriangleCount < 1152 && m.EdgeIndices().Max(e => Length(m, e)) <= r.MaxEdgeLength);
            }
        }

        // a collapse along the border goes to one of its two ends, also with the rules that else take the middle, which would cut a round border shorter each time
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ACollapseMakesNoNewBorderPoint(bool keepNarrowGaps)
        {
            DMesh3 input = Ring();
            var before = new HashSet<Vector3d>(input.Vertices());
            DMesh3 m = Remeshed(input, 2.5, r => { r.EnableSplits = false; r.KeepNarrowGaps = keepNarrowGaps; });
            Assert.True(m.BoundaryEdgeIndices().Count() < 0.7 * input.BoundaryEdgeIndices().Count());
            Assert.All(m.VertexIndices().Where(m.IsBoundaryVertex), v => Assert.Contains(m.GetVertex(v), before));
        }

        // a fixed vertex one cell inside the border takes every short edge, also the one from the border
        [Fact]
        public void AFixedVertexInsideDoesNotTakeTheBorderAway()
        {
            foreach (int at in new[] { 1, 6, 12, 23 }) {
                DMesh3 m = Remeshed(Sheet(0), 4.5, r => {
                    var c = new MeshConstraints();
                    c.SetOrUpdateVertexConstraint(25 + at, VertexConstraint.Pinned);
                    r.SetExternalConstraints(c);
                });
                Assert.Contains(new Vector3d(1, at, 0), m.Vertices());
                Assert.Equal(576, Invariance.Area(m), 6);
            }
        }

        [Fact]
        public void WithFalseTheBorderShrinks()
        {
            Assert.InRange(Invariance.Area(Remeshed(Sheet(0), 2.8, r => r.KeepOpenBorders = false)), 0, 0.9 * 576);
        }

        // a caller's own smoothing decides about the border itself
        [Fact]
        public void ACustomSmoothingMovesTheBorder()
        {
            DMesh3 m = Remeshed(Sheet(0), 2.8, r => r.CustomSmoothF = (mesh, v, t) => mesh.GetVertex(v) + new Vector3d(0, 0, 1));
            Assert.All(m.Vertices(), p => Assert.True(p.z > 0));
        }

        [Fact]
        public void AClosedMeshGivesTheSameBits()
        {
            DMesh3 box = Ball();
            Assert.Equal("", Invariance.Difference(Remeshed(box, 0.7), Remeshed(box, 0.7, r => r.KeepOpenBorders = false)));
        }

        static DMesh3 Ball()
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 4, EdgeVertices = 14 };
            DMesh3 m = g.Generate().MakeDMesh();
            Assert.True(m.IsClosed());
            return m;
        }

        [Fact]
        public void TheSameInEveryFrame()
        {
            DMesh3 input = Wave(), baseline = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Remeshed(Invariance.Transformed(input, s), s.ApplyLength(2.8));
                DMesh3 back = Invariance.MappedBack(m, s);
                Assert.InRange(BorderLength(back) / BorderLength(input), 0.96, 1.0001);
                if (baseline == null) baseline = back;
                else if (s.IsExact) Assert.Equal("", Invariance.Difference(baseline, back));
            }
        }

        [Fact]
        public void ParallelAndSerialSmoothingAgree()
        {
            DMesh3 serial = Remeshed(Wave(), 0.6, r => r.EnableParallelSmooth = false);
            for (int k = 0; k < 2; ++k)
                Assert.Equal("", Invariance.Difference(serial, Remeshed(Wave(), 0.6, r => r.EnableParallelSmooth = true)));
        }
    }
}
