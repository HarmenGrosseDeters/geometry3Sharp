using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Reducer.PatchMode: the reduction in patches on all cores, against the one on one core </summary>
    public class ReducerPatchTests
    {
        const int Patch = 1500;         // (small patches, so that small meshes have many)

        static DMesh3 Bumpy(int n = 40)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = n, Radius = 10 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p * (1 + 0.04 * PortableMath.Sin(0.9 * p.x) * PortableMath.Cos(0.7 * p.y) + 0.02 * PortableMath.Sin(1.7 * p.z + p.x)));
            }
            return m;
        }

        // a wavy sheet with a hole, two groups, open borders
        static DMesh3 Sheet(int n = 90)
        {
            DMesh3 m = DMesh3.WithoutNormals();
            m.EnableTriangleGroups();
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x)
                    m.AppendVertex(new Vector3d(x, y, 1.5 * PortableMath.Sin(0.13 * x) * PortableMath.Cos(0.17 * y)));
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    if (Math.Abs(x - n / 2) < 6 && Math.Abs(y - n / 3) < 5) continue;
                    int a = y * (n + 1) + x, g = x < n / 2 ? 1 : 2;
                    m.AppendTriangle(a, a + 1, a + n + 2, g);
                    m.AppendTriangle(a, a + n + 2, a + n + 1, g);
                }
            var compact = new DMesh3(m, true);
            for (int v = compact.MaxVertexID - 1; v >= 0; --v)
                if (compact.IsVertex(v) && compact.GetVtxEdgeCount(v) == 0) compact.RemoveVertex(v);
            return new DMesh3(compact, true);
        }

        static Vector3d Direction(Random r) { return new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized; }

        static Reducer Make(DMesh3 m, ReducerPatchMode mode = ReducerPatchMode.On)
        {
            return new Reducer(m) { PatchMode = mode, PatchTriangles = Patch, KeepShape = false };
        }

        static DMesh3 Reduced(DMesh3 m, int count, Action<Reducer> set = null, ReducerPatchStatus expected = ReducerPatchStatus.Used)
        {
            var c = new DMesh3(m);
            Reducer r = Make(c);
            set?.Invoke(r);
            r.ReduceToTriangleCount(count);
            Assert.Equal(expected, r.PatchStatus);
            Assert.Equal("", r.PatchesNotUsedBecause);
            return c;
        }

        static DMesh3 OnOneCore(DMesh3 m, int count, Action<Reducer> set = null)
        {
            var c = new DMesh3(m);
            var r = new Reducer(c);
            set?.Invoke(r);
            r.ReduceToTriangleCount(count);
            return c;
        }

        // every vertex moved by a tiny part of an edge
        static DMesh3 Moved(DMesh3 m, int seed)
        {
            var r = new DMesh3(m);
            var random = new Random(seed);
            foreach (int v in r.VertexIndices())
                r.SetVertex(v, r.GetVertex(v) + 4e-4 * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5));
            return r;
        }

        // ids, positions and triangles, bit for bit
        static void AssertSame(DMesh3 a, DMesh3 b, double scale = 1)
        {
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertex(v) * scale, b.GetVertex(v));
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
        }

        static bool Same(DMesh3 a, DMesh3 b)
        {
            return a.VertexCount == b.VertexCount && a.TriangleIndices().SequenceEqual(b.TriangleIndices()) && a.VertexIndices().SequenceEqual(b.VertexIndices())
                && a.VertexIndices().All(v => a.GetVertex(v) == b.GetVertex(v));
        }

        [Theory]
        [InlineData(0.5, false)]
        [InlineData(0.1, false)]
        [InlineData(0.3, true)]
        public void SameResultWithAnyNumberOfThreadsAndInAnyOrder(double share, bool guard)
        {
            DMesh3 m = Bumpy();
            int count = (int)(m.TriangleCount * share);
            Action<Reducer> set = r => r.PreventSelfIntersections = guard;
            DMesh3 first = Reduced(m, count, set);
            try {
                foreach (int threads in new[] { 1, 2, 4, 8, 0, 0 }) {
                    gParallel.MaxThreadsOnThisThread = threads;
                    AssertSame(first, Reduced(m, count, set));
                }
                gParallel.MaxThreadsOnThisThread = 0;
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 11 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    AssertSame(first, Reduced(m, count, set));
                }
            } finally { gParallel.MaxThreadsOnThisThread = 0; gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(0.2)]
        [InlineData(0.07)]
        public void CountShapeAndTopologyAreThoseOfOneCore(double share)
        {
            DMesh3 m = Bumpy();
            int count = (int)(m.TriangleCount * share);
            DMesh3 one = OnOneCore(m, count), patches = Reduced(m, count);
            Assert.False(Same(one, patches));           // (else the patches did nothing)
            Assert.Equal(one.TriangleCount, patches.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(patches));
            Assert.True(patches.CheckValidity(eFailMode: FailMode.ReturnOnly));
            double a = Mean(Fidelity(m, one)), b = Mean(Fidelity(m, patches));
            for (int k = 0; k < 3; ++k) {               // (one input alone is off by up to 6 % either way)
                DMesh3 moved = Moved(m, k);
                a += Mean(Fidelity(moved, OnOneCore(moved, count)));
                b += Mean(Fidelity(moved, Reduced(moved, count)));
            }
            Assert.True(b <= 1.05 * a, $"mean {b / 4} against {a / 4}");
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(0.2)]
        [InlineData(0.07)]
        public void TheLargestDistanceIsThatOfOneCoreOnAverage(double share)
        {
            // one place decides it, and which collapses come first there is chance on one core too: so the average over inputs that differ by a tiny part of an edge
            double log = 0;
            const int Inputs = 10;
            for (int k = 0; k < Inputs; ++k) {
                DMesh3 m = Moved(Bumpy(28), k);
                int count = (int)(m.TriangleCount * share);
                Action<Reducer> set = r => { r.CheckSelfIntersections = false; r.PatchTriangles = 1000; };
                log += Math.Log(Hausdorff(m, Reduced(m, count, set)) / Hausdorff(m, OnOneCore(m, count, set)));
            }
            Assert.InRange(Math.Exp(log / Inputs), 0.8, 1.25);
        }
        static double Hausdorff(DMesh3 a, DMesh3 b)
        {
            var h = new MeshHausdorffDistance(a, b) { RelativeTolerance = 1e-4 };
            Assert.True(h.Compute() && h.Converged);
            return h.UpperBound;
        }

        static MeshFidelityMetrics Fidelity(DMesh3 m, DMesh3 r)
        {
            var f = new MeshFidelityMetrics(m, r) { SurfaceSamples = 10000, EdgeSamples = 2000, VolumeSamples = 0, Curvature = false, OuterSurface = false };
            f.Compute();
            return f;
        }
        static double Mean(MeshFidelityMetrics f) { return Math.Max(f.DistanceMeshToReference, f.DistanceReferenceToMesh); }

        [Theory]
        [InlineData(0.4)]
        [InlineData(0.1)]
        public void TheBordersOfThePatchesDoNotShow(double share)
        {
            // as many triangles near the borders as after the reduction on one core (dense borders would show as lines)
            DMesh3 m = Bumpy(60);
            int count = (int)(m.TriangleCount * share);
            var borders = new List<Vector3d>();
            DMesh3 patches = Reduced(m, count, r => r.BorderPositions = borders), one = OnOneCore(m, count);
            double radius = Math.Sqrt(MeshMeasurements.AreaT(m, m.TriangleIndices()) / count);
            var grid = new PointHashGrid3d<int>(radius, -1);
            for (int i = 0; i < borders.Count; ++i) grid.InsertPoint(i, borders[i]);
            int near(DMesh3 x) => x.TriangleIndices().Count(t => { Vector3d c = x.GetTriCentroid(t); return grid.FindNearestInRadius(c, radius, i => c.Distance(borders[i])).Key != -1; });
            int a = near(one), b = near(patches);
            Assert.InRange(a, count / 10, count * 9 / 10);
            Assert.InRange(b / (double)a, 0.95, 1.06);
        }

        [Fact]
        public void IdsGroupsAndOpenBordersAreKept()
        {
            DMesh3 m = Sheet();
            int count = m.TriangleCount / 5;
            DMesh3 r = Reduced(m, count), one = OnOneCore(m, count);
            Assert.InRange(r.TriangleCount, count - 1, count);
            foreach (int t in r.TriangleIndices()) Assert.Equal(m.GetTriangleGroup(t), r.GetTriangleGroup(t));
            // the border of the sheet and of its hole: two loops through vertices that stayed where they were
            var loops = new MeshBoundaryLoops(r);
            Assert.Equal(2, loops.Count);
            foreach (EdgeLoop loop in loops)
                foreach (int v in loop.Vertices) Assert.Equal(m.GetVertex(v), r.GetVertex(v));
            Assert.Equal(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y, MeshMeasurements.VolumeArea(r, r.TriangleIndices(), r.GetVertex).y, 0);
            foreach (EdgeLoop loop in loops) {
                AxisAlignedBox3d b = loop.GetBounds();
                Assert.Contains(new MeshBoundaryLoops(m), l => l.GetBounds().Min.xy == b.Min.xy && l.GetBounds().Max.xy == b.Max.xy);
            }
        }

        sealed class AskedTarget : IProjectionTarget
        {
            public readonly HashSet<int> Asked = new HashSet<int>();
            public Vector3d Project(Vector3d p, int identifier = -1) { lock (Asked) Asked.Add(identifier); return new Vector3d(p.x, p.y, 0.25); }
        }

        [Fact]
        public void ConstraintsHoldAndTheirTargetsAreAskedWithTheMeshsOwnIds()
        {
            DMesh3 m = Sheet();
            var target = new AskedTarget();
            var constraints = new MeshConstraints();
            var pinned = new List<int>(); var onTarget = new HashSet<int>();
            foreach (int v in m.VertexIndices()) {
                if (v % 97 == 5) { constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned); pinned.Add(v); }
                else if (m.GetVertex(v).x % 9 == 4 && !m.IsBoundaryVertex(v)) { constraints.SetOrUpdateVertexConstraint(v, new VertexConstraint(target)); onTarget.Add(v); }
            }
            // (lines on a target: their vertices and their edges)
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e);
                if (onTarget.Contains(ev.a) && onTarget.Contains(ev.b)) constraints.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip, target));
                else if (e % 211 == 0) constraints.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoCollapse));
            }
            DMesh3 r = Reduced(m, m.TriangleCount / 3, x => x.SetExternalConstraints(constraints));
            foreach (int v in pinned) { Assert.True(r.IsVertex(v)); Assert.Equal(m.GetVertex(v), r.GetVertex(v)); }
            Assert.True(target.Asked.Count > 50, target.Asked.Count + " asked");     // (two neighbours on a line are joined on its target)
            Assert.Subset(onTarget, target.Asked);
            Assert.Contains(target.Asked, v => v > m.MaxVertexID / 2);
            // (constraints of edges and vertices that are gone are gone too)
            for (int v = 0; v < m.MaxVertexID; ++v)
                if (!r.IsVertex(v)) Assert.False(constraints.HasVertexConstraint(v));
            for (int e = 0; e < m.MaxEdgeID; ++e)
                if (!r.IsEdge(e)) Assert.False(constraints.HasEdgeConstraint(e));
        }

        [Fact]
        public void ReduceToMaxQuadricErrorEndsWhereOneCoreDoes()
        {
            DMesh3 m = Bumpy();
            var a = new DMesh3(m); var b = new DMesh3(m);
            new Reducer(a).ReduceToMaxQuadricError(1e-3);
            Reducer r = Make(b);
            r.ReduceToMaxQuadricError(1e-3);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Assert.InRange(a.TriangleCount, m.TriangleCount / 20, m.TriangleCount * 3 / 4);
            Assert.InRange(b.TriangleCount / (double)a.TriangleCount, 0.97, 1.03);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
        }

        [Theory]
        [InlineData(100, 1e-3)]
        [InlineData(200, 1e-2)]
        [InlineData(700, 1e-2)]
        public void TheErrorLimitHoldsWherePatchesMeet(int patch, double limit)
        {
            // a border vertex takes collapses from all patches around it: the sum of their errors has to keep to the limit, not each on its own
            DMesh3 m = Bumpy(30);
            Reducer r = Make(m);
            r.PatchTriangles = patch;
            r.CheckSelfIntersections = false;
            r.ReduceToMaxQuadricError(limit);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            double worst = m.VertexIndices().Max(v => r.VertexErrorForTests(v));
            Assert.InRange(worst / limit, 0.9, 1 + 1e-9);
        }

        [Fact]
        public void ABorderVertexKnowsHowManyPatchesMeetThere()
        {
            // (that many share what the vertex has left of the error limit) six triangles around vertex 0
            DMesh3 m = DMesh3.WithoutNormals();
            m.AppendVertex(Vector3d.Zero);
            for (int k = 0; k < 6; ++k) m.AppendVertex(new Vector3d(PortableMath.Cos(k * Math.PI / 3), PortableMath.Sin(k * Math.PI / 3), 0));
            for (int k = 0; k < 6; ++k) m.AppendTriangle(0, 1 + k, 1 + (k + 1) % 6);
            Assert.Equal(new[] { 0, 0, 0, 0, 0, 0, 0 }, PatchCuts.Seam(m, new[] { 4, 4, 4, 4, 4, 4 }));
            Assert.Equal(new[] { 2, 2, 0, 0, 2, 0, 0 }, PatchCuts.Seam(m, new[] { 0, 0, 0, 1, 1, 1 }));
            Assert.Equal(new[] { 3, 2, 0, 2, 0, 2, 0 }, PatchCuts.Seam(m, new[] { 0, 0, 1, 1, 2, 2 }));
            Assert.Equal(new[] { 2, 1, 0, 2, 0, 1, 0 }, PatchCuts.Seam(m, new[] { 0, 0, 1, 1, -1, -1 }));      // (-1: in no patch, stays as it is)
        }

        /// <summary>
        /// Dense balls of which few triangles remain, among many small parts that keep theirs. A patch inside a ball has a dense border that it can't touch: without a
        /// lowest count of its own it was reduced far too much (a web model of 1,840 parts)
        /// </summary>
        [Fact]
        public void DensePartsAmongManySmallOnesStayRound()
        {
            double on = 0, off = 0;
            for (int k = 0; k < 4; ++k) {
                DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 36, Radius = 2 + 0.01 * k }.Generate().MakeDMesh(), m = new DMesh3(ball);
                int ballVertices = m.MaxVertexID;
                var random = new Random(k);
                for (int i = 0; i < 700; ++i) {
                    DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(10 + i % 30, i / 30, 0), 0.4 * Vector3d.One) }.Generate().MakeDMesh();
                    new MeshEditor(m).AppendMesh(box);
                }
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, m.GetVertex(v) + 1e-4 * Direction(random));
                int count = 700 * 12 + 120;
                foreach (bool patches in new[] { true, false }) {
                    Reducer used = null;
                    DMesh3 r = patches ? Reduced(m, count, x => used = x) : OnOneCore(m, count);
                    Assert.True(!patches || (used.FewestPerBorderVertex > 3.9 && used.FewestPerBorderVertex < 100), $"{used?.FewestPerBorderVertex} triangles for a held vertex");      // (a collapse takes 2 triangles)
                    var tree = new DMeshAABBTree3(r, true);
                    double sum = 0;
                    for (int v = 0; v < ballVertices; ++v) {
                        tree.FindNearestTriangle(m.GetVertex(v), out double d2);
                        sum += Math.Sqrt(d2) / ballVertices;
                    }
                    if (patches) on += sum; else off += sum;
                }
            }
            Assert.True(on < 1.15 * off, $"mean distance of the balls {on / 4}, on one core {off / 4}");
        }

        [Theory]
        [InlineData(60, 0.3)]
        [InlineData(100, 0.1)]
        [InlineData(300, 0.04)]
        public void HeldBordersDoNotForceExpensiveCollapsesElsewhere(int patch, double share)
        {
            // a dense body and a box of few triangles, whose collapses cost by far the most. When most vertices of the body are held on borders, the count can't be
            // reached there: the box must not pay for it
            DMesh3 m = Bumpy(30);
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(60, 0, 0), new Vector3d(20, 15, 10)) }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            MeshEditor.Append(m, box);
            DMesh3 c = Reduced(m, (int)(m.TriangleCount * share), r => { r.PatchTriangles = patch; r.CheckSelfIntersections = false; });
            foreach (int v in box.VertexIndices())
                Assert.Contains(c.VertexIndices(), x => c.GetVertex(x).Distance(box.GetVertex(v)) < 1e-6);
            Assert.InRange(c.TriangleCount, (int)(m.TriangleCount * share) - 1, (int)(m.TriangleCount * share));
        }

        [Fact]
        public void TheStatusIsThatOfTheLastReduction()
        {
            Reducer r = Make(Bumpy());
            r.ReduceToTriangleCount(4000);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            r.FastCollapsePass(0.5);
            Assert.Equal(ReducerPatchStatus.NotUsed, r.PatchStatus);
            r = Make(Bumpy());
            r.MaxDeviation = 1;
            r.ReduceToTriangleCount(4000);
            Assert.Equal("MaxDeviation", r.PatchesNotUsedBecause);
            r.FastCollapsePass(0.5);
            Assert.Equal("", r.PatchesNotUsedBecause);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void AMeshWithMostTrianglesInAFlatEndIsCut(int side)
        {
            // a long bar: more than half of the centers lie at one end of the longest axis
            DMesh3 m = new GridBox3Generator { EdgeVertices = 60, Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                bool end = p.z * side > 0.999;
                m.SetVertex(v, new Vector3d(p.x, p.y, side * (end ? 0 : 5 + 5 * (1 - p.z * side))));
            }
            foreach (int e in m.EdgeIndices().ToArray()) {       // (fewer triangles away from that end)
                if (!m.IsEdge(e)) continue;
                Index2i ev = m.GetEdgeV(e);
                if (m.GetVertex(ev.a).z != 0 && m.GetVertex(ev.b).z != 0) m.CollapseEdge(ev.a, ev.b, out DMesh3.EdgeCollapseInfo info);
            }
            Assert.True(m.TriangleIndices().Count(t => m.GetTriCentroid(t).z == 0) > 0.6 * m.TriangleCount);
            Reduced(m, m.TriangleCount / 2, r => { r.PatchTriangles = 1000; r.CheckSelfIntersections = false; });
        }

        /// <summary>
        /// The mesh refuses some collapses by triangles that another patch may have: in a tetrahedron, and between two vertices of open borders. A patch must refuse
        /// them too, else the collapse does not fit the whole mesh (a web model ended with an error)
        /// </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SmallPartsCutBetweenPatches(bool open)
        {
            DMesh3 m = Bumpy();
            var rand = new Random(31);
            for (int i = 0; i < 1500; ++i) {
                double size = open ? 0.02 : 0.1;
                Vector3d at = 14 * new Vector3d(rand.NextDouble() - 0.5, rand.NextDouble() - 0.5, rand.NextDouble() - 0.5), x = size * Direction(rand), y = size * x.Cross(Direction(rand)).Normalized, z = x.Cross(y) / size;
                int v = m.AppendVertex(at);
                if (open) {         // a closed fan around v, and one more triangle that has v as a corner of its open border
                    var rim = new int[6];
                    for (int k = 0; k < 6; ++k) rim[k] = m.AppendVertex(at - 0.3 * z + PortableMath.Cos(k * Math.PI / 3) * x + PortableMath.Sin(k * Math.PI / 3) * y);
                    for (int k = 0; k < 6; ++k) m.AppendTriangle(v, rim[k], rim[(k + 1) % 6]);
                    m.AppendTriangle(v, m.AppendVertex(at + 2 * z), m.AppendVertex(at + 2 * z + x));
                } else {
                    // (nearly flat, v in the middle: no collapse turns a triangle over)
                    int p = m.AppendVertex(at + x - 0.05 * z), q = m.AppendVertex(at + y - 0.05 * z), r = m.AppendVertex(at - x - y - 0.05 * z);
                    m.AppendTriangle(v, q, p); m.AppendTriangle(v, p, r); m.AppendTriangle(v, r, q); m.AppendTriangle(p, q, r);
                }
            }
            int count = m.TriangleCount - 14000;
            DMesh3 result = Reduced(m, count, r => { r.PatchTriangles = 300; r.PreventPartJumps = false; });
            Assert.True(result.TriangleCount <= m.TriangleCount - 5000 && result.CheckValidity(true, FailMode.ReturnOnly), $"{result.TriangleCount} of {m.TriangleCount}");
        }

        // a collapse that joins a border vertex to a new neighbour can meet the same edge made in another patch: a patch refuses it (else the reduction of this scene stops with an error)
        [Fact]
        public void APatchMakesNoNewEdgeAtItsBorder()
        {
            var rand = new Random(0);
            DMesh3 m = DMesh3.WithoutNormals();
            Vector3d point() { return new Vector3d(rand.NextDouble() - 0.5, rand.NextDouble() - 0.5, rand.NextDouble() - 0.5); }
            for (int i = 0; i < 300; ++i) {         // small closed double cones with 3 to 7 sides
                Vector3d at = 12 * point();
                int first = m.MaxVertexID, n = 3 + i % 5;
                for (int k = 0; k < n + 2; ++k) m.AppendVertex(at + point());
                for (int k = 0; k < n; ++k) {
                    m.AppendTriangle(first + n, first + k, first + (k + 1) % n);
                    m.AppendTriangle(first + n + 1, first + (k + 1) % n, first + k);
                }
            }
            var reducer = new Reducer(m) { PatchMode = ReducerPatchMode.On, PatchTriangles = 150, PreventFoldOver = false, KeepShape = false };
            reducer.ReduceToTriangleCount((int)(m.TriangleCount * 0.33));
            Assert.Equal(ReducerPatchStatus.Used, reducer.PatchStatus);
            // (a tetrahedron is left of each part: a third of the triangles would be fewer)
            Assert.True(m.TriangleCount == 4 * 300 && m.IsClosed() && m.CheckValidity(false, FailMode.ReturnOnly), $"{m.TriangleCount} triangles");
        }

        [Fact]
        public void IrregularMeshesInManySmallPatches()
        {
            // borders of patches with every kind of neighbourhood: a collapse that only fits its patch would throw when it is applied to the mesh
            var random = new Random(5);
            for (int k = 0; k < 6; ++k) {
                DMesh3 m = Bumpy(20);
                for (int i = 0; i < 2 * m.TriangleCount; ++i) {
                    int e = random.Next(m.MaxEdgeID);
                    Index2i ov = m.GetEdgeOpposingV(e);
                    if (m.GetVtxEdgeCount(m.GetEdgeV(e).a) > 4 && m.GetVtxEdgeCount(m.GetEdgeV(e).b) > 4 && m.GetVertex(ov.a).Distance(m.GetVertex(ov.b)) < 3)
                        m.FlipEdge(e, out DMesh3.EdgeFlipInfo info);
                }
                DMesh3 r = Reduced(m, m.TriangleCount / 3, x => { x.PatchTriangles = 60 + 40 * k; x.CheckSelfIntersections = false; });
                // (some of these meshes can't go down to a third, on one core neither)
                Assert.InRange(r.TriangleCount, m.TriangleCount / 3 - 1, Math.Max(m.TriangleCount / 3, OnOneCore(m, m.TriangleCount / 3, x => x.CheckSelfIntersections = false).TriangleCount));
                Assert.True(r.IsClosed());
                Assert.True(r.CheckValidity(eFailMode: FailMode.ReturnOnly));
            }
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(0.1)]
        public void TheVerticesKeepWhatTheyAbsorbed(double share)
        {
            // the reference normals of PreventFoldOver: their sums over all vertices never change
            DMesh3 m = Bumpy();
            Reducer.ComputeReferenceNormals(m, out Vector3d[] normals, out double[] lengths);
            var c = new DMesh3(m);
            Reducer r = Make(c);
            r.ReduceToTriangleCount((int)(m.TriangleCount * share));
            double sum = lengths.Sum(), left = c.VertexIndices().Sum(v => r.ReferenceLengths[v]);
            Assert.InRange(left / sum, 1 - 1e-9, 1 + 1e-9);
            Assert.True(c.VertexIndices().Aggregate(Vector3d.Zero, (s, v) => s + r.ReferenceNormals[v]).Length < 1e-9 * sum);
        }

        [Fact]
        public void FlatPartsStayAsTheyAre()
        {
            // a closed part without volume (MinComponentVolumeRelative) inside a large mesh
            DMesh3 m = Bumpy();
            var flat = new HashSet<int>();
            const int n = 14;
            int[] top = new int[(n + 1) * (n + 1)], bottom = new int[(n + 1) * (n + 1)];
            for (int i = 0; i < top.Length; ++i) {
                int x = i % (n + 1), y = i / (n + 1);
                top[i] = bottom[i] = m.AppendVertex(new Vector3d(0.3 * x - 2, 0.3 * y - 2, 0));
                if (x > 0 && y > 0 && x < n && y < n) bottom[i] = m.AppendVertex(m.GetVertex(top[i]));
            }
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    int a = y * (n + 1) + x, b = a + 1, c = a + n + 2, d = a + n + 1;
                    bool other = (x < n / 2) == (y < n / 2);        // (no triangle with three vertices on the rim)
                    foreach (int[] t in other ? new[] { new[] { a, b, c }, new[] { a, c, d } } : new[] { new[] { a, b, d }, new[] { b, c, d } }) {
                        flat.Add(m.AppendTriangle(top[t[0]], top[t[1]], top[t[2]]));
                        flat.Add(m.AppendTriangle(bottom[t[0]], bottom[t[2]], bottom[t[1]]));
                    }
                }
            Assert.DoesNotContain(DMesh3.NonManifoldID, flat);
            Assert.True(m.IsClosed());
            DMesh3 r = Reduced(m, m.TriangleCount / 4, x => x.CheckSelfIntersections = false);
            foreach (int t in flat) { Assert.True(r.IsTriangle(t)); Assert.Equal(m.GetTriangle(t), r.GetTriangle(t)); }
        }

        [Fact]
        public void TheAreaLimitIsThatOfTheWholeMesh()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 3;
            double area = MeshMeasurements.AreaT(m, m.TriangleIndices()) / count, diagonal = m.GetBounds().DiagonalLength;
            int small(DMesh3 x) => x.TriangleIndices().Count(t => x.GetTriArea(t) < 0.3 * area && m.GetTriangle(t) != x.GetTriangle(t));
            Action<Reducer> set = r => { r.MinCollapseTriangleAreaRelative = 0.3 * area / (diagonal * diagonal); r.CheckSelfIntersections = false; };
            Action<Reducer> all = r => r.PatchErrorShare = double.PositiveInfinity;     // (else the common queue does most of it)
            int without = small(Reduced(m, count, all)), with = small(Reduced(m, count, set + all)), one = small(OnOneCore(m, count, set));
            Assert.True(without > one + 10 && with <= one + 5, $"{without} without the limit, {with} with it, {one} on one core");
        }

        [Fact]
        public void EdgesNextToPinnedVerticesAreTriedAgain()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 4, after = 0;
            var constraints = new MeshConstraints();
            foreach (int v in m.VertexIndices())
                if (v % 5 == 0) constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            Reduced(m, count, x => { x.SetExternalConstraints(constraints); x.AfterPatches = c => after = c.TriangleCount; x.PatchErrorShare = double.PositiveInfinity; });     // (else the common queue takes the dear ones)
            Assert.InRange(after, count - 1, count + count / 100);
        }

        [Fact]
        public void AVertexWithVeryManyTrianglesNeedsOneCore()
        {
            const int n = 16001;
            DMesh3 m = DMesh3.WithoutNormals();
            int top = m.AppendVertex(new Vector3d(0, 0, 100)), bottom = m.AppendVertex(new Vector3d(0, 0, -100));
            for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(1000 * PortableMath.Cos(2 * Math.PI * i / n), 1000 * PortableMath.Sin(2 * Math.PI * i / n), 0));
            for (int i = 0; i < n; ++i) { int a = 2 + i, b = 2 + (i + 1) % n; m.AppendTriangle(a, b, top); m.AppendTriangle(b, a, bottom); }
            Reducer r = Make(m);
            r.CheckSelfIntersections = false;
            r.ReduceToTriangleCount(m.TriangleCount - 2);
            Assert.Equal(ReducerPatchStatus.NotSupported, r.PatchStatus);
            Assert.Equal("a vertex with more than 16,000 triangles", r.PatchesNotUsedBecause);
        }

        [Fact]
        public void PatchesThatCrossGiveTheirConstraintsBack()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 4;
            MeshConstraints make() {
                var c = new MeshConstraints();
                foreach (int e in m.EdgeIndices()) if (e % 9 == 0) c.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoCollapse));
                // (vertices of one set may be joined: the constraint of the one that goes is taken away)
                foreach (int v in m.VertexIndices()) if (Math.Abs(m.GetVertex(v).x) < 3) c.SetOrUpdateVertexConstraint(v, new VertexConstraint(true, 7));
                return c;
            }
            DMesh3 one = OnOneCore(m, count, r => { r.PreventSelfIntersections = true; r.SetExternalConstraints(make()); });
            DMesh3 again = Reduced(m, count, r => {
                r.PreventSelfIntersections = true;
                r.SetExternalConstraints(make());
                r.AfterPatches = x => { int v = x.VertexIndices().First(); x.SetVertex(v, -2 * x.GetVertex(v)); };
            }, ReducerPatchStatus.PatchesCrossed);
            AssertSame(one, again);
        }

        [Fact]
        public void PatchesThatCrossAreReducedAgainOnOneCore()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 4;
            DMesh3 one = OnOneCore(m, count, r => r.PreventSelfIntersections = true);
            // a vertex pushed through the other side, as if two patches had crossed
            DMesh3 r2 = Reduced(m, count, r => {
                r.PreventSelfIntersections = true;
                r.AfterPatches = x => { int v = x.VertexIndices().First(); x.SetVertex(v, -2 * x.GetVertex(v)); };
            }, ReducerPatchStatus.PatchesCrossed);
            AssertSame(one, r2);
        }

        [Fact]
        public void TheCheckAfterwardsRepeatsWithTheGuardAsOnOneCore()
        {
            DMesh3 m = Bumpy();
            var c = new DMesh3(m);
            Reducer r = Make(c);
            r.PatchErrorShare = double.PositiveInfinity;        // (else the common queue may take the pushed vertex away)
            bool pushed = false;
            r.AfterPatches = x => { if (pushed) return; pushed = true; int v = x.VertexIndices().First(); x.SetVertex(v, -2 * x.GetVertex(v)); };
            r.ReduceToTriangleCount(m.TriangleCount / 4);
            Assert.Equal(ReducerCheckStatus.Repeated, r.CheckStatus);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(c));
        }

        sealed class OwnReducer : Reducer { public OwnReducer(DMesh3 m) : base(m) { } }

        [Fact]
        public void WhatNeedsOneCoreRunsThereAndSaysWhy()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 2;
            void check(string why, Action<Reducer> set, Action<Reducer> run = null, Func<DMesh3, Reducer> make = null)
            {
                make = make ?? (x => new Reducer(x));
                run = run ?? (r => r.ReduceToTriangleCount(count));
                DMesh3 a = new DMesh3(m), b = new DMesh3(m);
                Reducer off = make(a), on = make(b);
                off.PatchMode = ReducerPatchMode.Off;
                on.PatchMode = ReducerPatchMode.On; on.PatchTriangles = Patch;
                set(off); set(on);
                run(off); run(on);
                Assert.Equal(ReducerPatchStatus.NotUsed, off.PatchStatus);
                Assert.Equal(ReducerPatchStatus.NotSupported, on.PatchStatus);
                Assert.Equal(why, on.PatchesNotUsedBecause);
                AssertSame(a, b);
            }
            check("subclass", r => { }, make: x => new OwnReducer(x));
            check("ReduceToVertexCount", r => { }, r => r.ReduceToVertexCount(m.VertexCount / 2));
            check("ReduceToEdgeLength", r => { }, r => r.ReduceToEdgeLength(1));
            check("MaxDeviation", r => r.MaxDeviation = 0.5);
            check("PairCoincidentVertices", r => r.PairCoincidentVertices = true);
            var far = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(far, new Vector3d(40, 0, 0));
            check("KeepClearOf", r => r.KeepClearOf = new DMeshAABBTree3(far, true));
            MeshEditor.Append(m, far);
            check("PreventSelfIntersections on several parts", r => r.PreventSelfIntersections = true);
        }

        // MaxDeviationTwoSided asks for something only together with MaxDeviation
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ATwoSidedLimitThatIsNotSetLeavesThePatchesOn(bool twoSided)
        {
            Reducer r = Make(Bumpy());
            r.MaxDeviationTwoSided = twoSided;
            r.ReduceToTriangleCount(4000);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
        }

        [Fact]
        public void AutomaticIsTheDefaultAndGoesByTheSizeOnly()
        {
            DMesh3 m = Bumpy();
            var c = new DMesh3(m);
            Assert.Equal(ReducerPatchMode.Automatic, new Reducer(c).PatchMode);
            var r = new Reducer(c) { PatchMode = ReducerPatchMode.Off };
            r.ReduceToTriangleCount(m.TriangleCount / 2);
            Assert.Equal(ReducerPatchStatus.NotUsed, r.PatchStatus);
            var d = new DMesh3(m);
            Reducer automatic = Make(d, ReducerPatchMode.Automatic);
            automatic.ReduceToTriangleCount(m.TriangleCount / 2);
            Assert.True(m.TriangleCount < Reducer.AutoPatchTriangles);
            Assert.Equal(ReducerPatchStatus.TooSmall, automatic.PatchStatus);
            AssertSame(c, d);
        }

        [Fact]
        public void AutomaticUsesPatchesFromItsSizeOn()
        {
            DMesh3 m = LargeSphere();
            var r = new Reducer(m) { CheckSelfIntersections = false };
            r.ReduceToTriangleCount(m.TriangleCount * 9 / 10);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
        }

        static DMesh3 LargeSphere()
        {
            int n = 1;
            while (12 * n * n < Reducer.AutoPatchTriangles) ++n;
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = n + 1 }.Generate().MakeDMesh();
            Assert.True(m.TriangleCount >= Reducer.AutoPatchTriangles);
            return m;
        }

        // a reduction inside another operation gives the same result as before patches were the default
        [Fact]
        public void PartitionedReducerReducesALargeMeshOnOneCore()
        {
            DMesh3 m = LargeSphere();
            DMesh3 off = new DMesh3(m), byDefault = new DMesh3(m);
            const double error = 1e-13;
            new Reducer(off) { PatchMode = ReducerPatchMode.Off, CheckSelfIntersections = false }.ReduceToMaxQuadricError(error);
            var r = new Reducer(byDefault) { CheckSelfIntersections = false };
            r.ReduceToMaxQuadricError(error);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Assert.True(off.TriangleCount < m.TriangleCount);
            var one = new gs.PartitionedReducer { MinTriangles = int.MaxValue }.Reduce(m, error);
            string positions(DMesh3 x) => x.TriangleCount + ":" + x.VertexIndices().Aggregate(17L, (h, v) => unchecked(h * 31 + x.GetVertex(v).GetHashCode()));
            Assert.Equal(positions(new DMesh3(off, true)), positions(one));
            Assert.NotEqual(positions(off), positions(byDefault));
        }

#if !NETFRAMEWORK
        // every Reducer that the library makes for a step of another operation says that it stays on one core, or has a setting that keeps it there. SolidOps.Simplify is the
        // caller's own reduction, and an empty mesh only reads settings
        [Fact]
        public void ReducersInsideOtherOperationsStayOnOneCore()
        {
            string root = ExactCodeAnalyzerTests.RepoRoot();
            var open = new List<string>();
            int seen = 0;
            foreach (string dir in new[] { "mesh", "mesh_ops" })
                foreach (string file in System.IO.Directory.GetFiles(System.IO.Path.Combine(root, dir), "*.cs", System.IO.SearchOption.AllDirectories)) {
                    string text = string.Join("\n", System.IO.File.ReadLines(file).Where(l => l.TrimStart().StartsWith("//") == false));
                    const string make = "new Reducer(";
                    for (int at = text.IndexOf(make, StringComparison.Ordinal); at >= 0; at = text.IndexOf(make, at + 1, StringComparison.Ordinal)) {
                        ++seen;
                        string made = text.Substring(at, text.IndexOf(';', at) - at);
                        if (made.Contains("PatchMode = ReducerPatchMode.Off") || made.Contains("MaxDeviation = ") || made.Contains("WithoutNormals()") || System.IO.Path.GetFileName(file) == "SolidOps.cs")
                            continue;
                        open.Add(System.IO.Path.GetFileName(file) + ": " + made);
                    }
                }
            Assert.True(seen >= 8, seen + " found");
            Assert.True(open.Count == 0, string.Join("\n", open));
        }
#endif

        // a target may keep a state, so only On has it asked from several threads
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void AutomaticAsksATargetOnOneCore(bool ofAConstraint)
        {
            DMesh3 m = LargeSphere();
            var target = new NoTarget();
            var r = new Reducer(m) { CheckSelfIntersections = false };
            if (ofAConstraint) {
                var constraints = new MeshConstraints();
                constraints.SetOrUpdateVertexConstraint(5, new VertexConstraint(target));
                r.SetExternalConstraints(constraints);
            } else {
                r.SetProjectionTarget(target);
                r.ProjectionMode = Reducer.TargetProjectionMode.Inline;
            }
            r.ReduceToTriangleCount(m.TriangleCount - 100);
            Assert.Equal(ReducerPatchStatus.NotSupported, r.PatchStatus);
            Assert.Equal("a projection target", r.PatchesNotUsedBecause);
        }

        class NoTarget : IProjectionTarget
        {
            public Vector3d Project(Vector3d p, int identifier = -1) => p;
        }

        // a relief with four walls' worth of flat rows and a flat bottom of needles that run from the front wall to the back wall: wherever the cut is, it parts them
        // from one of the walls, so their ends were held in every round and all of them were left
        static DMesh3 Relief(int nx, int ny)
        {
            DMesh3 m = DMesh3.WithoutNormals();
            var profile = new List<Vector2d>();
            for (int j = 0; j < 4; ++j) profile.Add(new Vector2d(0, 0.25 * j));
            for (int j = 0; j <= ny; ++j) profile.Add(new Vector2d((double)j, 1));
            for (int j = 3; j >= 0; --j) profile.Add(new Vector2d(ny, 0.25 * j));
            int rows = profile.Count;
            for (int j = 0; j < rows; ++j)
                for (int i = 0; i <= nx; ++i) {
                    double y = profile[j].x, z = profile[j].y;
                    if (j > 4 && j < rows - 5) z += 0.4 * Math.Sin(0.31 * i) * Math.Sin(0.23 * y) + 0.05 * Math.Sin(1.9 * i + 1.3 * y);
                    m.AppendVertex(new Vector3d(i, y, z));
                }
            for (int j = 0; j < rows; ++j)          // (the last row to the first: the bottom)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i, b = (j + 1) % rows * (nx + 1) + i;
                    m.AppendTriangle(a, a + 1, b + 1); m.AppendTriangle(a, b + 1, b);
                }
            return m;
        }

        [Fact]
        public void NeedlesAcrossTheWholeMeshAreReduced()
        {
            DMesh3 m = Relief(150, 300);
            int needles(DMesh3 c) => c.TriangleIndices().Count(t => {
                Vector3d n = c.GetTriNormal(t);
                return n.z < -0.99 && c.GetTriCentroid(t).z < 1e-9;
            });
            Assert.Equal(300, needles(m));
            DMesh3 one = new DMesh3(m), patches = new DMesh3(m);
            new Reducer(one).ReduceToTriangleCount(m.TriangleCount / 10);
            Reducer r = Make(patches);
            r.ReduceToTriangleCount(m.TriangleCount / 10);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Assert.True(patches.TriangleCount <= m.TriangleCount / 10);
            Assert.True(needles(one) < 60, $"one core: {needles(one)}");
            Assert.True(needles(patches) < 60, $"patches: {needles(patches)}, one core: {needles(one)}");
            Assert.True(r.TakenWithoutCut > 100);
        }

        // 3,000 tetrahedra that keep their 12,000 triangles, above a wavy ground of 28,800
        static DMesh3 GroundUnderSmallParts(double turn)
        {
            DMesh3 m = DMesh3.WithoutNormals();
            const int n = 120, tets = 55;
            double cos = PortableMath.Cos(turn), sin = PortableMath.Sin(turn);
            int Add(double x, double y, double z) { return m.AppendVertex(new Vector3d(x * cos - z * sin, y, x * sin + z * cos)); }
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = 20.0 * i / n - 10, z = 20.0 * j / n - 10;
                    Add(x, PortableMath.Sin(0.9 * x) * PortableMath.Cos(0.7 * z) + 0.3 * PortableMath.Sin(3 * x + z), z);
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    m.AppendTriangle(a, a + n + 1, a + n + 2);
                    m.AppendTriangle(a, a + n + 2, a + 1);
                }
            for (int i = 0; i < 3000; ++i) {
                double x = (i % tets) * 0.33 - 9, z = (i / tets) * 0.33 - 9;
                int a = Add(x, 3, z), b = Add(x + 0.13, 3, z), c = Add(x, 3.13, z), d = Add(x, 3, z + 0.13);
                m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); m.AppendTriangle(a, d, c);
            }
            return m;
        }

        // Few triangles are left for the large part, so it matters which: without the limit in the patches the ground was 1.5 (count missed) and 4 times (count reached) as far off as on one core
        [Theory]
        [InlineData(6000, false)]
        [InlineData(12600, true)]
        public void ALargePartAmongManySmallOnesKeepsItsShapeAsOnOneCore(int count, bool reached)
        {
            double one = 0, patches = 0, without = 0;
            for (int k = 0; k < 4; ++k) {
                DMesh3 m = GroundUnderSmallParts(0.13 * (k + 1));
                double Off(DMesh3 to) { return Mean(Fidelity(m, to)); }
                one += Off(OnOneCore(m, count, r => { r.CheckSelfIntersections = false; r.KeepShape = false; }));
                Reducer used = null;
                DMesh3 c = Reduced(m, count, r => { used = r; r.PatchTriangles = 1000; r.KeepShape = false; });
                Assert.Equal(reached, used.TargetReached);
                Assert.True(c.CheckValidity(eFailMode: FailMode.ReturnOnly));
                patches += Off(c);
                without += Off(Reduced(m, count, r => { r.PatchTriangles = 1000; r.PatchErrorShare = double.PositiveInfinity; r.KeepShape = false; }));
            }
            string what = $"one core {one}, patches {patches}, without the limit {without}";
            Assert.True(patches <= 1.2 * one, what);
            Assert.True(without > 1.35 * one, what);        // (else the case shows nothing)
        }

        [Fact]
        public void ACountThatIsMissedGivesTheSameWithAnyNumberOfThreadsAndAtEveryScale()
        {
            DMesh3 m = GroundUnderSmallParts(0.13);
            void Set(Reducer r) { r.PatchTriangles = 1000; }
            DMesh3 first = Reduced(m, 6000, Set);
            try {
                foreach (int threads in new[] { 1, 3 }) {
                    gParallel.MaxThreadsOnThisThread = threads;
                    AssertSame(first, Reduced(m, 6000, Set));
                }
            } finally { gParallel.MaxThreadsOnThisThread = 0; }
            foreach (double scale in new[] { 1024, 1.0 / 1024, 1.0 / (1L << 40) }) {
                var scaled = new DMesh3(m);
                MeshTransforms.Scale(scaled, scale);
                AssertSame(first, Reduced(scaled, 6000, Set), scale);
            }
        }

        // the needles of the bottom are free to go, but not more of them than were asked for
        [Fact]
        public void NeedlesDoNotGoBelowTheCount()
        {
            DMesh3 m = Relief(1200, 16);
            foreach (double share in new[] { 0.8, 0.7 }) {
                int count = (int)(m.TriangleCount * share);
                Reducer used = null;
                DMesh3 r = Reduced(m, count, x => used = x);
                Assert.True(used.TakenWithoutCut > 100);
                Assert.InRange(r.TriangleCount, count - 1, count);
            }
        }

        // a cancel function may keep a state (the documentation asks for one that works on several threads, but one core never needed it)
        [Fact]
        public void TheCancelFunctionIsAskedOnTheCallersThreadOnly()
        {
            DMesh3 m = Bumpy(60);
            var threads = new System.Collections.Concurrent.ConcurrentDictionary<int, int>();
            Reduced(m, m.TriangleCount / 10, r => {
                r.CheckSelfIntersections = false;
                r.Progress = new ProgressCancel(() => { threads.AddOrUpdate(Environment.CurrentManagedThreadId, 1, (k, n) => n + 1); return false; });
            });
            Assert.Equal(new[] { Environment.CurrentManagedThreadId }, threads.Keys);
            Assert.True(threads.Values.Single() > 10);
        }

        // Rough small balls over a gently curved ground, reduced to a count that is reached. A patch refuses the collapses on the balls (far from the planes, but of small
        // area, so one core does them first). If they counted as not done, the limit would rise until the ground pays for them
        [Fact]
        public void WhatAPatchRefusesIsNotTakenElsewhere()
        {
            const int n = 60;
            double one = 0, patches = 0;
            for (int seed = 0; seed < 3; ++seed) {
                var r = new Random(seed);
                var m = new DMesh3();
                for (int j = 0; j <= n; ++j)
                    for (int i = 0; i <= n; ++i) {
                        double x = 100.0 * i / n - 50, y = 100.0 * j / n - 50;
                        m.AppendVertex(new Vector3d(x + 0.1 * r.NextDouble(), 1.5 * PortableMath.Sin(0.09 * x + seed) * PortableMath.Cos(0.07 * y), y));
                    }
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i) {
                        int a = j * (n + 1) + i;
                        m.AppendTriangle(a, a + n + 1, a + n + 2); m.AppendTriangle(a, a + n + 2, a + 1);
                    }
                Vector3d[] ground = m.Vertices().ToArray();
                for (int b = 0; b < 40; ++b) {
                    DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 8, Radius = 0.8 }.Generate().MakeDMesh();
                    var at = new Vector3d(98 * r.NextDouble() - 49, 10, 98 * r.NextDouble() - 49);
                    foreach (int v in ball.VertexIndices()) ball.SetVertex(v, at + (1 + 0.15 * r.NextDouble()) * ball.GetVertex(v));
                    MeshEditor.Append(m, ball);
                }
                double distance(DMesh3 c)
                {
                    Assert.InRange(c.TriangleCount, m.TriangleCount / 2 - 2, m.TriangleCount / 2);
                    var tree = new DMeshAABBTree3(c, true);
                    return ground.Average(p => Math.Sqrt(MeshQueries.TriangleDistance(c, tree.FindNearestTriangle(p), p).GetSquared()));
                }
                Action<Reducer> set = x => { x.PatchTriangles = 1500; x.CheckSelfIntersections = false; };
                one += distance(OnOneCore(m, m.TriangleCount / 2, set));
                patches += distance(Reduced(m, m.TriangleCount / 2, set));
            }
            Assert.True(patches < 1.2 * one, $"the ground is {patches / one:F2} times as far off as on one core");
        }

        // Pairs of small open cones that touch in their tips. A cut can part the two; each patch then sees a closed fan at the tip and could pull a border vertex
        // of its cone into it. The whole mesh refuses the second one (an inner edge between two vertices of open borders)
        [Fact]
        public void PartsThatTouchInOnePointFitTogether()
        {
            const int Rim = 4;
            for (int seed = 0; seed < 4; ++seed) {
                var r = new Random(seed);
                Vector3d random() => new Vector3d(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1);
                DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 16, Radius = 1000 }.Generate().MakeDMesh();    // (makes the cones small: their collapses are cheap)
                for (int k = 0; k < 500; ++k) {
                    Vector3d tip = random(), x = random().Normalized, y = x.Cross(random()).Normalized, z = x.Cross(y);
                    int c = m.AppendVertex(tip);
                    foreach (int side in new[] { 1, -1 }) {
                        int first = m.MaxVertexID;
                        for (int i = 0; i < Rim; ++i)
                            m.AppendVertex(tip + 0.1 * (side * z + 0.3 * PortableMath.Cos(2 * Math.PI * i / Rim) * x + 0.3 * PortableMath.Sin(2 * Math.PI * i / Rim) * y));
                        for (int i = 0; i < Rim; ++i)
                            m.AppendTriangle(c, first + i, first + (i + 1) % Rim);
                    }
                }
                DMesh3 reduced = Reduced(m, (int)(0.6 * m.TriangleCount), q => { q.PatchTriangles = 300; q.CheckSelfIntersections = false; });
                Assert.True(reduced.TriangleCount <= 0.6 * m.TriangleCount);
                Assert.True(reduced.CheckValidity(true, FailMode.ReturnOnly));
            }
        }

        // a cancelled run leaves nothing behind in the object: the next one runs to its count, and one on another thread can be cancelled
        [Fact]
        public void AfterACancelTheSameObjectReducesAgain()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 6, asked = 0;
            Reducer r = Make(new DMesh3(m));
            r.Progress = new ProgressCancel(() => ++asked > 5);
            r.ReduceToTriangleCount(count);
            Assert.True(asked > 5 && r.Mesh.TriangleCount > 2 * count, $"{asked} {r.Mesh.TriangleCount}");

            r.Progress = null;
            r.ReduceToTriangleCount(count);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Assert.True(r.TargetReached);
            Assert.InRange(r.Mesh.TriangleCount, count - 2, count);
            Assert.True(r.Mesh.CheckValidity(false, FailMode.ReturnOnly));

            r.PatchMode = ReducerPatchMode.Off;
            r.Progress = new ProgressCancel(() => true);
            var other = new Thread(() => r.ReduceToTriangleCount(count / 4));
            other.Start();
            other.Join();
            Assert.True(r.Mesh.TriangleCount > count / 2, $"{r.Mesh.TriangleCount} of {count}");
        }

        // the outputs of the reduction on one core say the same with patches
        [Fact]
        public void EstimateAndTargetReachedAreSet()
        {
            DMesh3 m = Bumpy(), a = new DMesh3(m), b = new DMesh3(m);
            var one = new Reducer(a);
            one.ReduceToTriangleCount(m.TriangleCount / 6);
            Reducer patches = Make(b);
            patches.ReduceToTriangleCount(m.TriangleCount / 6);
            Assert.Equal(ReducerPatchStatus.Used, patches.PatchStatus);
            Assert.True(patches.TargetReached);
            Assert.True(patches.LargestErrorEstimate > one.LargestErrorEstimate / 3 && patches.LargestErrorEstimate < 3 * one.LargestErrorEstimate,
                $"{one.LargestErrorEstimate} {patches.LargestErrorEstimate}");
            foreach (double share in new[] { 0.8, 0.5, 0.1 }) {
                Reducer r = Make(new DMesh3(m));
                r.ErrorSamples = 0;         // (the errors to the planes alone)
                r.ReduceToTriangleCount((int)(share * m.TriangleCount));
                Assert.True(r.LargestErrorEstimate >= r.LargestVertexErrorForTests(), $"{r.LargestErrorEstimate} {r.LargestVertexErrorForTests()}");
            }
        }

        [Fact]
        public void InvariantUnderSimilarities()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 6;
            DMesh3 reference = Reduced(m, count);
            double mean = Mean(Fidelity(m, reference));
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m);
                foreach (int v in m.VertexIndices()) moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                DMesh3 r = Reduced(moved, count);
                Assert.Equal(reference.TriangleCount, r.TriangleCount);
                if (s.IsExact) {
                    AssertSame(reference, r, s.Scale);
                    continue;
                }
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
                foreach (int v in r.VertexIndices()) r.SetVertex(v, s.Inverse(r.GetVertex(v)));
                Assert.InRange(Mean(Fidelity(m, r)), 0.9 * mean, 1.1 * mean);
            }
        }

        [Fact]
        public void ASecondReductionWithTheSameObjectIsThatOfANewOne()
        {
            DMesh3 m = Bumpy();
            var a = new DMesh3(m);
            Reducer r = Make(a);
            r.ReduceToTriangleCount(m.TriangleCount / 2);
            var b = new DMesh3(a);
            r.ReduceToTriangleCount(m.TriangleCount / 5);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Reducer fresh = Make(b);
            fresh.ReduceToTriangleCount(m.TriangleCount / 5);
            AssertSame(b, a);
            // nothing left to do: the status of the last call
            r.ReduceToTriangleCount(m.TriangleCount);
            Assert.Equal(ReducerPatchStatus.NotUsed, r.PatchStatus);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ACancelLeavesAValidMesh(bool guard)
        {
            DMesh3 m = Bumpy();
            int asked = 0;
            Reducer all = Make(new DMesh3(m));
            all.PreventSelfIntersections = guard;
            all.Progress = new ProgressCancel(() => { Interlocked.Increment(ref asked); return false; });
            all.ReduceToTriangleCount(m.TriangleCount / 10);
            Assert.True(asked > 30);
            for (int k = 1; k < 8; ++k) {
                var c = new DMesh3(m);
                int left = asked * k / 8;
                Reducer r = Make(c);
                r.PreventSelfIntersections = guard;
                r.Progress = new ProgressCancel(() => Interlocked.Decrement(ref left) < 0);
                r.ReduceToTriangleCount(m.TriangleCount / 10);
                Assert.True(c.CheckValidity(eFailMode: FailMode.ReturnOnly));
                Assert.True(c.IsClosed());
                Assert.InRange(c.TriangleCount, m.TriangleCount / 10, m.TriangleCount);
                if (guard) Assert.False(MeshRepairMetrics.HasSelfIntersections(c));
                if (c.TriangleCount == m.TriangleCount) Assert.Equal(ReducerPatchStatus.NotUsed, r.PatchStatus);
            }
        }

        [Fact]
        public void EverySettingReachesThePatches()
        {
            // public settings that a patch does not need: what the whole mesh does (once), what runs on one core, debugging
            var whole = new HashSet<string> { "PatchMode", "KeepShape", "CheckSelfIntersections", "MaxDeviation", "MaxDeviationTwoSided", "MaxDeviationDepth", "FastCollapseEndpointFallback",
                "PairCoincidentVertices", "KeepClearOf", "MinComponentVolumeRelative", "PreserveBoundaryShape", "NonFiniteVertices", "DebugEdges", "ENABLE_DEBUG_CHECKS", "ENABLE_PROFILING" };
            var from = new Reducer(new DMesh3()); var to = new Reducer(new DMesh3());
            object other(object x) => x is bool b ? !b : x is double d ? d + 0.125 : x is int i ? i + 1 : x is Enum e ? Enum.GetValues(e.GetType()).Cast<object>().First(o => !o.Equals(e)) : null;
            // and the internal ones that change what a patch collapses, or where to
            var inside = new HashSet<string> { "CollapseQualityAgainstWorst", "BoundaryQuadricWeight", "FeatureQuadricWeight", "QuadricRegularization", "PreventPartJumps",
                "MinCollapseTriangleAreaRelative", "BoundaryTriangleMinNormalDot", "ReferenceNormalMinLength", "LimitOptimalPoint", "CostConstrainedPoint" };
            int seen = 0;
            foreach (MemberInfo f in typeof(Reducer).GetMembers(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance)) {
                var field = f as FieldInfo; var property = f as PropertyInfo;
                bool setting = inside.Contains(f.Name) || (field != null ? field.IsPublic : property?.GetSetMethod() != null);
                if (whole.Contains(f.Name) || !setting)
                    continue;
                object get(Reducer r) => field != null ? field.GetValue(r) : property.GetValue(r);
                object value = f.Name == "Progress" ? new ProgressCancel(() => false) : other(get(from));
                Assert.True(value != null, f.Name + ": is it a setting for the patches?");
                if (field != null) field.SetValue(from, value); else property.SetValue(from, value);
                value = get(from);
                Assert.False(Equals(value, get(to)), f.Name);
                from.CopySettingsTo(to);
                Assert.True(Equals(value, get(to)), f.Name + " does not reach the patches");
                ++seen;
            }
            Assert.True(seen >= 10 + inside.Count, seen + " settings seen");
        }
    }
}
