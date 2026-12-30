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
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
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

        // the seat of a chair, simplified: two corners of the sheet are cut off by a short piece of border at 45 degrees. Its two ends may each go onto the other, and with
        // either end allowed one always went: the border then lay 1.5 beside its old place.
        // (Each collapse is measured from the border as it is then, so several can add up: at 11 to 1.6)
        [Theory]
        [InlineData(5)]
        [InlineData(8)]
        public void AShortPieceOfBorderAtABendStays(double edge)
        {
            DMesh3 input = Sheet(0);
            foreach (int t in new List<int>(input.TriangleIndices())) {
                Vector3d c = input.GetTriCentroid(t);
                if (Math.Abs(c.x - c.y) > 21)
                    MeshEditor.RemoveTriangles(input, new[] { t });
            }
            input = new DMesh3(input, true);
            DMesh3 m = Remeshed(input, edge);
            var tree = new DMeshAABBTree3(m, true);
            Assert.InRange(input.Vertices().Max(p => MeshQueries.NearestPointDistance(m, tree, p)), 0, 0.2 * 0.66 * edge);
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

        // a sheet of side 1 with many holes: missing cells (0), a checkerboard of them (1) or a winding slit (2)
        static DMesh3 Holed(int seed, int kind, out double edge)
        {
            var random = new Random(seed);
            int n = 12 + random.Next(12), size = 1 + random.Next(3);
            double jitter = 0.3 * random.NextDouble();
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i) for (int j = 0; j <= n; ++j)
                m.AppendVertex(new Vector3d(i + jitter * (random.NextDouble() - 0.5), j + jitter * (random.NextDouble() - 0.5), 0) / n);
            var gone = new bool[n + 1, n + 1];
            for (int i = 0; i <= n; ++i) for (int j = 0; j <= n; ++j)
                gone[i, j] = random.NextDouble() < 0.3;
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
                if (kind == 0 ? gone[i / size, j / size] : kind == 1 ? (i / size + j / size) % 2 == 1 && (i / size) % 3 != 0
                        : Math.Abs(j - n / 2 - n / 3.0 * PortableMath.Sin(i * 0.6)) < 0.6 + 0.4 * size)
                    continue;
                int a = i * (n + 1) + j, b = a + n + 1;
                m.AppendTriangle(a, b, b + 1);
                m.AppendTriangle(a, b + 1, a + 1);
            }
            foreach (int v in m.VertexIndices().Where(v => m.GetVtxEdgeCount(v) == 0).ToArray())
                m.RemoveVertex(v);
            edge = (1 + 4 * random.NextDouble()) / n;
            return new DMesh3(m, true);
        }

        // a border cut short across a corner must not run through the next piece of border
        [Theory]
        [InlineData("defaults")]
        [InlineData("one sweep")]
        [InlineData("collapses only")]      // (with border edges far above MaxEdgeLength)
        [InlineData("projected")]
        [InlineData("pro")]
        [InlineData("pro projected")]
        [InlineData("pro sharp projected")]
        public void BordersDoNotCrossEachOther(string how)
        {
            var crossed = new List<string>();
            for (int seed = 0; seed < 40; ++seed) for (int kind = 0; kind < 3; ++kind) {
                DMesh3 input = Holed(seed, kind, out double edge), m = new DMesh3(input);
                Remesher r = how.StartsWith("pro ") || how == "pro" ? new RemesherPro(m) : new Remesher(m);
                r.SetTargetEdgeLength(edge);
                if (how.EndsWith("projected")) r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                if (how == "one sweep") r.SeparateSweeps = r.KeepNarrowGaps = false;
                if (how == "collapses only") {
                    r.SeparateSweeps = r.KeepNarrowGaps = r.EnableSplits = false;
                    r.MaxEdgeLength = 0.01 * edge;
                }
                if (how == "pro sharp projected") ((RemesherPro)r).SharpEdgeReprojectionRemesh(10, 5);
                else if (r is RemesherPro pro) pro.FastestRemesh();
                else for (int k = 0; k < 8; ++k) r.BasicRemeshPass();
                if (MeshRepairMetrics.HasSelfIntersections(m)) crossed.Add($"{kind}/{seed}");
            }
            Assert.True(crossed.Count == 0, string.Join(" ", crossed));
        }

        // on a bent surface the other border lies a little beside the plane of the triangle, here in the next cell of the grid
        [Theory]
        [InlineData(0.05, true)]
        [InlineData(-0.05, true)]
        [InlineData(0.3, false)]
        public void ABorderALittleBesideThePlaneCounts(double height, bool crosses)
        {
            var m = new DMesh3();
            foreach (double z in new[] { 0, height }) {
                double x = z == 0 ? 0 : 0.4, y = z == 0 ? 0 : 0.2, at = height > 0 ? 0.98 : 1.02;
                int a = m.AppendVertex(new Vector3d(x, y, at + z)), b = m.AppendVertex(new Vector3d(x + 1, y, at + z)), c = m.AppendVertex(new Vector3d(x + 0.5, y + 1, at + z));
                m.AppendTriangle(a, b, c);
            }
            var r = new Remesher(m) { MaxEdgeLength = 1 };
            Assert.Equal(crosses, r.border_would_cross(0, 1));
        }

        // the borders of another sheet, half an edge above, are no obstacle: the two come out about as fine as each alone
        [Fact]
        public void AnotherSheetAboveIsNoObstacle()
        {
            int alone = 0, both = 0;
            for (int seed = 0; seed < 10; ++seed) {
                DMesh3 one = Holed(seed, 0, out double edge), two = new DMesh3(one);
                MeshTransforms.Translate(two, 0.3 * edge, 0.2 * edge, 0.5 * edge);
                alone += 2 * Remeshed(one, edge).TriangleCount;
                MeshEditor.Append(two, one);
                both += Remeshed(two, edge).TriangleCount;
            }
            Assert.InRange(both / (double)alone, 0.98, 1.02);
        }

        // a corner is one also where a fixed vertex beside it would take it; the plain border beside a fixed vertex is coarsened as elsewhere
        [Fact]
        public void AFixedVertexOnTheBorderTakesItsNeighboursButNoCorner()
        {
            foreach (int at in new[] { 1, 12, 23 }) {
                DMesh3 m = Remeshed(Sheet(0), 4.5, r => {
                    var c = new MeshConstraints();
                    c.SetOrUpdateVertexConstraint(at, VertexConstraint.Pinned);
                    r.SetExternalConstraints(c);
                });
                var held = new Vector3d(0, at, 0);
                Assert.Contains(held, m.Vertices());
                foreach (Vector3d corner in new[] { new Vector3d(0, 0, 0), new Vector3d(0, 24, 0) })
                    Assert.Contains(corner, m.Vertices());
                if (at == 12)
                    Assert.True(m.VertexIndices().Where(m.IsBoundaryVertex).Select(m.GetVertex).Where(p => p != held).Min(p => p.Distance(held)) > 2);
            }
        }

        // borders that the caller holds are the caller's: the option changes nothing there
        [Theory]
        [InlineData("on their curve")]
        [InlineData("fixed")]
        [InlineData("fixed as one set")]        // (its vertices may be joined with each other)
        public void HeldBordersAreLeftToTheirConstraints(string how)
        {
            foreach (DMesh3 input in new[] { Ring(), Sheet(0) }) foreach (double edge in new[] { 0.6, 2.5 }) {
                DMesh3 with = Held(true), without = Held(false);
                Assert.Equal("", Invariance.Difference(without, with));
                DMesh3 Held(bool keep) => Remeshed(input, edge, r => {
                    r.KeepOpenBorders = keep;
                    if (how == "fixed") MeshConstraintUtil.FixAllBoundaryEdges(r);
                    else if (how == "fixed as one set") {
                        var c = new MeshConstraints();
                        foreach (int v in r.Mesh.VertexIndices().Where(r.Mesh.IsBoundaryVertex))
                            c.SetOrUpdateVertexConstraint(v, new VertexConstraint(true, 5));
                        r.SetExternalConstraints(c);
                        r.EnableSplits = false;     // (a new vertex on an edge without a constraint is free)
                    }
                    else MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
                });
            }
        }

        [Fact]
        public void ABorderThatPassesAVertexTwiceHasACornerThere()
        {
            // two pairs of squares that touch at the middle vertex; each border runs straight on there
            DMesh3 m = Sheet(0, 4);
            var r = new Remesher(m);
            Assert.Equal(0, r.border_rank(12));
            Assert.Equal(1, r.border_rank(2));
            Assert.Equal(2, r.border_rank(0));
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).x > 2 && m.GetTriCentroid(t).y < 2).ToArray())
                m.RemoveTriangle(t);
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).x < 2 && m.GetTriCentroid(t).y > 2).ToArray())
                m.RemoveTriangle(t);
            for (int seed = 0; seed < 10; ++seed) {        // (in any order of its edges)
                DMesh3 p = Invariance.Permuted(m, seed);
                int middle = p.VertexIndices().Single(v => p.GetVertex(v) == new Vector3d(2, 2, 0));
                Assert.True(p.IsBowtieVertex(middle));
                Assert.Equal(2, new Remesher(p).border_rank(middle));
            }
        }

        // a border on a bent surface is refined on that surface
        [Fact]
        public void NewBorderPointsAreProjected()
        {
            DMesh3 ball = Ball(), m = new DMesh3(ball);
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).z > 2.5).ToArray())
                m.RemoveTriangle(t);
            var r = new RemesherPro(m);
            r.SetTargetEdgeLength(0.15);
            r.SetProjectionTarget(new SphereTarget());
            r.FastestRemesh(6);
            Assert.True(m.VertexIndices().Count(m.IsBoundaryVertex) > 100);
            Assert.All(m.VertexIndices().Where(m.IsBoundaryVertex), v => Assert.InRange(m.GetVertex(v).Length, 3.9995, 4.0005));
        }

        sealed class SphereTarget : IProjectionTarget
        {
            public Vector3d Project(Vector3d p, int identifier = -1) => p * (4 / p.Length);
        }

        // the caller may move the mesh between two passes: the places of the border are found again
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AMeshMovedBetweenPassesIsReadAgain(bool usePro)
        {
            int changed = 0;
            for (int seed = 0; seed < 10; ++seed) {
                DMesh3 m = Holed(seed, 1, out double edge);
                Remesher r = Make(m);
                Pass(r);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, new Vector3d(m.GetVertex(v).y + 8, m.GetVertex(v).x, 0));
                var copy = new DMesh3(m);
                Remesher fresh = Make(copy);
                Pass(r); Pass(fresh);
                Assert.Equal("", Invariance.Difference(copy, m));
                if (r.ModifiedEdgesLastPass > 0) changed++;

                Remesher Make(DMesh3 x)
                {
                    Remesher n = usePro ? new RemesherPro(x) : new Remesher(x);
                    n.SetTargetEdgeLength(edge);
                    return n;
                }
                void Pass(Remesher x)
                {
                    if (x is RemesherPro pro) { pro.ResetQueue(); pro.RemeshIteration(); } else x.BasicRemeshPass();
                }
            }
            Assert.True(changed > 5);
        }
    }
}
