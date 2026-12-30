// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DualContouring on an instance that was used before (bug hunt R4, issue 3930, findings 1, 4 and 8): every run must give, bit for
    /// bit, what a new instance with the same settings gives. The new instance is the reference; its own result is checked against the
    /// volume of the shape.
    /// </summary>
    public class DualContouringReuseTests
    {
        const double Half = 1.5;

        sealed class Field : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public int Calls;
            public double Value(ref Vector3d p) { System.Threading.Interlocked.Increment(ref Calls); return F(p); }
        }

        // the distance to a ball that can change after the contour got it
        sealed class Ball
        {
            public double Radius = 1;
            public Vector3d Center;
            public double At(Vector3d p) { return p.Distance(Center) - Radius; }
            public double Volume { get { return 4.0 / 3.0 * Math.PI * Radius * Radius * Radius; } }
        }

        static double Volume(DMesh3 m) { return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x; }

        static void AssertVolume(double expected, DMesh3 m)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.InRange(Volume(m), 0.9 * expected, 1.05 * expected);
        }

        static void AssertSameRun(DualContouring fresh, DualContouring used, string context)
        {
            Assert.True((fresh.Mesh == null) == (used.Mesh == null), context + ": one mesh is null");
            if (fresh.Mesh != null) {
                Assert.True(fresh.Mesh.VertexCount == used.Mesh.VertexCount && fresh.Mesh.TriangleCount == used.Mesh.TriangleCount,
                    context + ": expected " + fresh.Mesh.TriangleCount + " triangles, got " + used.Mesh.TriangleCount);
                foreach (int v in fresh.Mesh.VertexIndices()) Assert.True(fresh.Mesh.GetVertex(v) == used.Mesh.GetVertex(v), context + ": vertex " + v);
                foreach (int t in fresh.Mesh.TriangleIndices()) Assert.True(fresh.Mesh.GetTriangle(t) == used.Mesh.GetTriangle(t), context + ": triangle " + t);
            }
            Assert.True(Report(fresh) == Report(used), context + ": expected " + Report(fresh) + ", got " + Report(used));
            Assert.Equal(fresh.NonManifoldCells, used.NonManifoldCells);
            Assert.Equal(fresh.ImposedCells, used.ImposedCells);
            Assert.Equal(fresh.HiddenEdges, used.HiddenEdges);
        }

        static string Report(DualContouring dc)
        {
            return "free " + dc.SelfIntersectionFree + ", certificate " + dc.CertificateRun.HasValue
                + ", left out " + dc.NonManifoldTriangles + ", transition errors " + dc.TransitionErrors
                + ", hidden " + dc.HiddenGapEdges + " + " + dc.HiddenWallEdges + ", imposed " + dc.ImposedEdges + " + " + dc.ImposedFaces
                + ", crossings found " + dc.SelfIntersectionsFound + ", left " + dc.SelfIntersectionsLeft
                + ", covered " + dc.CoveredTriangles + ", checked " + dc.CheckedTriangles
                + ", face vertices " + dc.FaceVertices + " (" + dc.ClampedFaceVertices + " clamped), edge vertices " + dc.EdgeVertices
                + ", forced " + dc.ForcedDiagonals + ", crossed edges " + dc.CrossingCount;
        }

        static AxisAlignedBox3d Box(double half) { return new AxisAlignedBox3d(Vector3d.Zero, half); }

        // the ways a run keeps its crossings: the uniform contour in its three kinds of Hermite data, and the default (which kept none)
        public enum Mode { Uniform, Interpolated, Projected, Default }

        static DualContouring Contour(ImplicitFunction3d f, Mode mode, double cell = 0.25)
        {
            var dc = new DualContouring() { Implicit = f, InsideIsLess = true, CellSize = cell, Bounds = Box(Half) };
            if (mode == Mode.Uniform) dc.Simplify = false;
            if (mode == Mode.Interpolated) dc.ExactHermite = false;
            if (mode == Mode.Projected)
                dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d point, out Vector3d normal) => { point = p; normal = p.Normalized; return true; };
            return dc;
        }

        [Theory]
        [InlineData(Mode.Uniform)]
        [InlineData(Mode.Interpolated)]
        [InlineData(Mode.Projected)]
        [InlineData(Mode.Default)]
        public void Generate_AfterAnySettingChanged_EqualsANewInstance(Mode mode)
        {
            var ball = new Ball();
            var other = new Ball() { Radius = 0.7, Center = new Vector3d(0.1, 0.2, 0.3) };
            var f = new Field() { F = ball.At };
            var g = new Field() { F = other.At };
            DualContouring used = Contour(f, mode);
            used.Generate();
            AssertVolume(ball.Volume, used.Mesh);
            var changes = new List<Tuple<string, Action<DualContouring>, double>>() {
                Tuple.Create("IsoValue", (Action<DualContouring>)(dc => dc.IsoValue = 0.25), 4.0 / 3.0 * Math.PI * 1.25 * 1.25 * 1.25),
                Tuple.Create("CellSize", (Action<DualContouring>)(dc => dc.CellSize = 0.125), 4.0 / 3.0 * Math.PI * 1.25 * 1.25 * 1.25),
                Tuple.Create("Bounds", (Action<DualContouring>)(dc => dc.Bounds = Box(1.7)), 4.0 / 3.0 * Math.PI * 1.25 * 1.25 * 1.25),
                Tuple.Create("Implicit", (Action<DualContouring>)(dc => { dc.Implicit = g; dc.IsoValue = 0; }), other.Volume),
            };
            var fresh = Contour(f, mode);
            foreach (var change in changes) {
                change.Item2(used);
                used.Generate();
                change.Item2(fresh);
                var reference = Contour(fresh.Implicit, mode, fresh.CellSize);
                reference.IsoValue = fresh.IsoValue; reference.Bounds = fresh.Bounds;
                reference.Generate();
                AssertVolume(change.Item3, reference.Mesh);
                AssertSameRun(reference, used, mode + ", " + change.Item1);
            }
        }

        // The same Implicit, other values: nothing of the contour's settings shows it
        [Theory]
        [InlineData(Mode.Uniform, false)]
        [InlineData(Mode.Uniform, true)]
        [InlineData(Mode.Interpolated, false)]
        [InlineData(Mode.Default, false)]
        [InlineData(Mode.Default, true)]
        public void Generate_AfterTheFieldItselfChanged_ContoursTheNewField(Mode mode, bool callerSearches)
        {
            var ball = new Ball();
            DualContouring used = Contour(new Field() { F = ball.At }, mode);
            if (callerSearches) used.FindCrossings();
            used.Generate();
            ball.Radius = 0.6;
            used.Generate();
            AssertVolume(ball.Volume, used.Mesh);
            DualContouring fresh = Contour(new Field() { F = ball.At }, mode);
            if (callerSearches) fresh.FindCrossings();
            fresh.Generate();
            AssertSameRun(fresh, used, mode.ToString());
        }

        // FindCrossings before Generate is the caller's way to read the hidden edges first: it is not done twice, and with it the contour is the uniform one
        [Fact]
        public void Generate_AfterFindCrossings_UsesThemOnce()
        {
            var ball = new Ball();
            var plain = new Field() { F = ball.At };
            DualContouring uniform = Contour(plain, Mode.Uniform);
            uniform.Generate();
            var f = new Field() { F = ball.At };
            DualContouring dc = Contour(f, Mode.Default);
            dc.FindCrossings();
            dc.Generate();
            Assert.Equal(plain.Calls, f.Calls);
            AssertSameRun(uniform, dc, "after FindCrossings");
            dc.Generate();
            Assert.Equal(2 * plain.Calls, f.Calls);
            AssertSameRun(uniform, dc, "again");
            dc.Generate();
            AssertSameRun(uniform, dc, "a third time");
            // crossings of other settings are not used: as on a new instance
            dc.IsoValue = 0.25;
            dc.Generate();
            DualContouring fresh = Contour(plain, Mode.Default);
            fresh.IsoValue = 0.25;
            fresh.Generate();
            Assert.True(fresh.Mesh.TriangleCount < fresh.CornerDimensions.x * fresh.CornerDimensions.y * 6);
            AssertSameRun(fresh, dc, "another iso value");
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Generate_AfterACancelledOrRefusedSearch_SearchesAgain(bool cancelled)
        {
            var ball = new Ball();
            DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
            dc.Generate();
            if (cancelled) {
                dc.CellSize = 0.125;
                dc.CancelF = () => true;
                dc.FindCrossings();
                dc.CancelF = () => false;
            } else {
                dc.CellSize = 1e-9;
                Assert.Throws<ArgumentException>(() => dc.FindCrossings());
                Assert.Equal(0, dc.CrossingCount);
                Assert.Throws<ArgumentException>(() => dc.Generate());
                Assert.Null(dc.Mesh);
                dc.CellSize = 0.125;
            }
            dc.Generate();
            AssertVolume(ball.Volume, dc.Mesh);
            DualContouring fresh = Contour(new Field() { F = ball.At }, Mode.Uniform, 0.125);
            fresh.Generate();
            AssertSameRun(fresh, dc, "after the search that ended early");
        }

        [Theory]
        [InlineData(Mode.Uniform)]
        [InlineData(Mode.Default)]
        public void Generate_Cancelled_KeepsNoResultOfTheRunBefore(Mode mode)
        {
            DualContouring dc = Contour(new Field() { F = new Ball().At }, mode);
            dc.Generate();
            Assert.True(dc.SelfIntersectionFree && dc.Mesh.TriangleCount > 0);
            dc.CancelF = () => true;
            dc.Generate();
            Assert.Null(dc.Mesh);
            Assert.False(dc.SelfIntersectionFree);
            Assert.Equal(0, dc.CoveredTriangles + dc.CheckedTriangles);
        }

        // The covered triangles are those of the uniform contour, the simplified mesh has far fewer: it is checked as a whole
        [Fact]
        public void Generate_Simplified_CountsTheTrianglesOfItsOwnMesh()
        {
            var dc = new DualContouring() {
                Implicit = new Field() { F = p => Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) - 1 }, InsideIsLess = true, CellSize = 0.13, Bounds = Box(Half)
            };
            dc.Generate();
            AssertVolume(8, dc.Mesh);
            Assert.True(dc.Mesh.TriangleCount < 200);
            Assert.Equal(0, dc.CoveredTriangles);
            Assert.Equal(dc.Mesh.TriangleCount, dc.CheckedTriangles);
        }


        // Sparse grids. All cells of the box are candidates.
        static List<Vector3i> AllCells(int n)
        {
            var cells = new List<Vector3i>();
            for (int k = 0; k < n; ++k) for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) cells.Add(new Vector3i(i, j, k));
            return cells;
        }
        static Func<Vector3i, double> Nodes(Func<Vector3d, double> f, AxisAlignedBox3d bounds, double h)
        {
            Vector3d min = bounds.Min;
            return n => f(min + h * new Vector3d(n.x, n.y, n.z));
        }

        static void SetSparse(DualContouring dc, Func<Vector3d, double> f, double cell)
        {
            dc.CellSize = cell;
            dc.CandidateCells = AllCells((int)Math.Round((dc.Bounds.Max.x - dc.Bounds.Min.x) / cell));
            dc.NodeValueF = Nodes(f, dc.Bounds, cell);
        }
        // the cells of the sparse grid that begin at x < below get cells of half the size
        static void Refine(DualContouring dc, Func<Vector3d, double> f, double cell, double below, Func<Vector3i, double> fineValue = null)
        {
            var region = new List<Vector3i>();
            var fine = new List<Vector3i>();
            foreach (Vector3i c in dc.CandidateCells) {
                if (dc.Bounds.Min.x + cell * c.x >= below) continue;
                region.Add(c);
                for (int q = 0; q < 8; ++q) fine.Add(new Vector3i(2 * c.x + (q & 1), 2 * c.y + ((q >> 1) & 1), 2 * c.z + (q >> 2)));
            }
            dc.SetRefinement(2, region, fine, fineValue ?? Nodes(f, dc.Bounds, 0.5 * cell));
        }

        // Finding 4: the results of HiddenGapF and HiddenWallF belong to one grid and one function
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void HiddenEdges_AreThoseOfThePresentGridAndFunction(bool parallel)
        {
            var ball = new Ball() { Radius = 1.01 };
            Func<double, Func<Vector3d, Vector3d, bool>> crosses = x => ((a, b) => (a.x < x) != (b.x < x));
            Func<DualContouring> create = () => new DualContouring() {
                Implicit = new Field() { F = ball.At }, InsideIsLess = true, Bounds = Box(Half), ParallelCompute = parallel, HiddenGapF = crosses(0.06), HiddenWallF = crosses(0.06)
            };
            var changes = new List<Action<DualContouring>>() {
                dc => SetSparse(dc, ball.At, 0.25),
                dc => SetSparse(dc, ball.At, 0.125),
                dc => { dc.Bounds = new AxisAlignedBox3d(new Vector3d(-1.55, -1.5, -1.5), new Vector3d(1.45, 1.5, 1.5)); SetSparse(dc, ball.At, 0.25); },
                dc => { dc.Bounds = new AxisAlignedBox3d(new Vector3d(-1.6, -1.5, -1.5), new Vector3d(1.4, 1.5, 1.5)); SetSparse(dc, ball.At, 0.25); },      // (the box alone)
                dc => dc.HiddenGapF = crosses(-0.4),
                dc => dc.HiddenWallF = crosses(0.4),
            };
            DualContouring used = create();
            for (int n = 0; n < changes.Count; ++n) {
                changes[n](used);
                used.FindCrossings();
                DualContouring fresh = create();
                for (int i = 0; i <= n; ++i) changes[i](fresh);
                fresh.FindCrossings();
                Assert.True(fresh.HiddenGapEdges > 0 && fresh.HiddenWallEdges > 0);
                foreach (DualContouring.HiddenEdge e in used.HiddenEdges) {
                    Func<Vector3d, Vector3d, bool> own = e.Wall ? used.HiddenWallF : used.HiddenGapF;
                    Assert.True(own(e.A, e.B), "step " + n + ": " + e.A + " - " + e.B + " is not hidden");
                }
                Assert.Equal(fresh.HiddenGapEdges, used.HiddenGapEdges);
                Assert.Equal(fresh.HiddenWallEdges, used.HiddenWallEdges);
                Assert.Equal(fresh.HiddenEdges, used.HiddenEdges);
            }
        }

        // ... and on the same grid they are kept, as HiddenGapF promises: at most one call per edge while the refinement grows
        [Fact]
        public void HiddenEdges_AreAskedOncePerEdgeWhileTheRefinementGrows()
        {
            var ball = new Ball() { Radius = 1.01 };
            var asked = new HashSet<Tuple<Vector3d, Vector3d>>();
            var dc = new DualContouring() { Implicit = new Field() { F = ball.At }, InsideIsLess = true, Bounds = Box(Half), ParallelCompute = false,
                HiddenGapF = (a, b) => { Assert.True(asked.Add(Tuple.Create(a, b)), "asked twice for " + a + " - " + b); return (a.x < 0.06) != (b.x < 0.06); } };
            SetSparse(dc, ball.At, 0.25);
            dc.FindCrossings();
            int first = asked.Count;
            Assert.True(first > 0);
            dc.FindCrossings();
            Assert.Equal(first, asked.Count);
            for (int step = 0; step < 2; ++step) {
                Refine(dc, ball.At, 0.25, step == 0 ? -0.8 : -0.3);
                dc.FindCrossings();
                dc.Generate();
                AssertVolume(ball.Volume, dc.Mesh);
            }
            Assert.True(asked.Count > first);
        }

        // Finding 8: the grid of a dense run has one cell size, whatever was refined before
        [Theory]
        [InlineData(Mode.Uniform, true)]
        [InlineData(Mode.Uniform, false)]
        [InlineData(Mode.Default, false)]
        public void DenseRun_AfterARefinedOne_EqualsANewInstance(Mode mode, bool search)
        {
            var ball = new Ball();
            DualContouring dc = Contour(new Field() { F = ball.At }, mode);
            SetSparse(dc, ball.At, 0.25);
            Refine(dc, ball.At, 0.25, 0);
            dc.Generate();
            AssertVolume(ball.Volume, dc.Mesh);
            dc.CandidateCells = null; dc.NodeValueF = null;
            if (search) dc.FindCrossings();
            dc.Generate();
            DualContouring fresh = Contour(new Field() { F = ball.At }, mode);
            fresh.Generate();
            AssertVolume(ball.Volume, fresh.Mesh);
            AssertSameRun(fresh, dc, "dense after refined");
            // the refinement is gone for a later sparse run too
            SetSparse(dc, ball.At, 0.25);
            dc.Generate();
            DualContouring sparse = Contour(new Field() { F = ball.At }, mode);
            SetSparse(sparse, ball.At, 0.25);
            sparse.Generate();
            AssertSameRun(sparse, dc, "sparse after dense");
        }

        // Nothing of a refined run with hidden edges and imposed signs is left in the report of a dense one
        [Theory]
        [InlineData(Mode.Uniform)]
        [InlineData(Mode.Default)]
        public void DenseRun_ReportsNoHiddenOrImposedEdgesOfTheRunBefore(Mode mode)
        {
            var ball = new Ball();
            DualContouring dc = Contour(new Field() { F = ball.At }, mode);
            dc.HiddenGapF = (a, b) => (a.x < 0.06) != (b.x < 0.06);
            dc.HiddenWallF = dc.HiddenGapF;
            SetSparse(dc, ball.At, 0.25);
            Refine(dc, ball.At, 0.25, 0, n => (n.x + n.y + n.z) % 2 == 0 ? 1 : -1);       // (a fine field that changes its sign at every node)
            dc.FindCrossings();
            Assert.True(dc.HiddenGapEdges > 0 && dc.HiddenWallEdges > 0 && dc.ImposedEdges > 0 && dc.ImposedFaces > 0 && dc.ImposedCells.Count > 0 && dc.HiddenEdges.Count > 0);
            dc.CandidateCells = null; dc.NodeValueF = null; dc.HiddenGapF = null; dc.HiddenWallF = null;
            dc.Generate();
            DualContouring fresh = Contour(new Field() { F = ball.At }, mode);
            fresh.Generate();
            AssertSameRun(fresh, dc, "dense after hidden and imposed edges");
        }

        // The same functions, other values, on a refined grid (which keeps the values of the nodes while the refinement grows)
        [Fact]
        public void RefinedRun_AfterTheFieldItselfChanged_ContoursTheNewField()
        {
            var ball = new Ball();
            DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
            SetSparse(dc, ball.At, 0.25);
            Refine(dc, ball.At, 0.25, 0);
            dc.Generate();
            ball.Radius = 0.6;
            dc.Generate();
            AssertVolume(ball.Volume, dc.Mesh);
            DualContouring fresh = Contour(new Field() { F = ball.At }, Mode.Uniform);
            SetSparse(fresh, ball.At, 0.25);
            Refine(fresh, ball.At, 0.25, 0);
            fresh.Generate();
            AssertSameRun(fresh, dc, "refined, the field changed");
        }

        // A run that is cancelled anywhere, also right after its search, leaves no value of the field for the next run
        [Fact]
        public void RefinedRun_CancelledAnywhere_ThenTheFieldChanged_ContoursTheNewField()
        {
            for (int check = 1; check < 10; ++check) {
                var ball = new Ball();
                DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
                SetSparse(dc, ball.At, 0.25);
                Refine(dc, ball.At, 0.25, 0);
                int asked = 0, last = check;
                dc.CancelF = () => System.Threading.Interlocked.Increment(ref asked) >= last;
                dc.Generate();
                dc.CancelF = () => false;
                ball.Radius = 0.6;
                dc.Generate();
                DualContouring fresh = Contour(new Field() { F = ball.At }, Mode.Uniform);
                SetSparse(fresh, ball.At, 0.25);
                Refine(fresh, ball.At, 0.25, 0);
                fresh.Generate();
                AssertVolume(ball.Volume, fresh.Mesh);
                AssertSameRun(fresh, dc, "cancelled at check " + check);
            }
        }

        // The size of the dense grid is not left over in a sparse run
        [Fact]
        public void SparseRun_AfterADenseOne_HasNoCornerDimensions()
        {
            var ball = new Ball();
            DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
            dc.Generate();
            Assert.Equal(new Vector3i(13, 13, 13), dc.CornerDimensions);
            SetSparse(dc, ball.At, 0.25);
            dc.Generate();
            Assert.Equal(Vector3i.Zero, dc.CornerDimensions);
        }

        // The crossings of a FindCrossings are used only while every setting they depend on is the same
        [Fact]
        public void Generate_AfterFindCrossings_AndOneSettingChanged_EqualsANewInstance()
        {
            var ball = new Ball() { Radius = 1.01 };
            var other = new Ball() { Radius = 0.7 };
            Func<double, Func<Vector3d, Vector3d, bool>> crosses = x => ((a, b) => (a.x < x) != (b.x < x));
            Func<DualContouring> create = () => {
                DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
                dc.HiddenGapF = crosses(0.06); dc.HiddenWallF = crosses(0.06);
                SetSparse(dc, ball.At, 0.25);
                return dc;
            };
            var changes = new List<Action<DualContouring>>() {
                dc => dc.IsoValue = 0.1,
                dc => dc.InsideIsLess = false,
                dc => dc.CellSize = 0.2,
                dc => dc.Bounds = new AxisAlignedBox3d(new Vector3d(-1.4, -1.5, -1.5), new Vector3d(1.6, 1.5, 1.5)),
                dc => dc.NodeValueF = Nodes(other.At, dc.Bounds, 0.25),
                dc => dc.CandidateCells = AllCells(6),
                dc => dc.HiddenGapF = crosses(-0.4),
                dc => dc.HiddenWallF = crosses(0.4),
                dc => dc.HiddenWallF = null,
            };
            for (int n = 0; n < changes.Count; ++n) {
                DualContouring used = create(), fresh = create();
                used.FindCrossings();
                changes[n](used); changes[n](fresh);
                used.Generate(); fresh.Generate();
                AssertSameRun(fresh, used, "change " + n);
            }
        }

        // A growing refinement still takes over what stays the same (the speed of WindingContouring), also with a Generate between
        [Fact]
        public void Refinement_ThatGrowsAfterGenerate_IsStillUpdated()
        {
            var ball = new Ball();
            DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
            SetSparse(dc, ball.At, 0.25);
            Func<Vector3i, double> fineValue = Nodes(ball.At, dc.Bounds, 0.125);
            foreach (double below in new[] { -0.6, 0.1 }) {
                Refine(dc, ball.At, 0.25, below, fineValue);        // (one function for both, as a caller that refines step by step has)
                dc.Generate();
                Assert.Equal(below > 0, dc.LastFindCrossingsIncremental);
            }
            DualContouring fresh = Contour(new Field() { F = ball.At }, Mode.Uniform);
            SetSparse(fresh, ball.At, 0.25);
            Refine(fresh, ball.At, 0.25, 0.1);
            fresh.Generate();
            AssertVolume(ball.Volume, fresh.Mesh);
            AssertSameRun(fresh, dc, "grown refinement");
        }

        // Random settings one after the other on one instance: dense, sparse, refined; simplified or not; other fields, levels, cells, boxes
        [Theory]
        [InlineData(1, true)]
        [InlineData(2, false)]
        [InlineData(3, true)]
        public void RandomRuns_OnOneInstance_EqualNewInstances(int seed, bool parallel)
        {
            var random = new Random(seed);
            var ball = new Ball();
            var f = new Field() { F = ball.At };
            var used = new DualContouring() { Implicit = f, InsideIsLess = true, ParallelCompute = parallel };
            for (int step = 0; step < 30; ++step) {
                ball.Radius = 0.5 + 0.5 * random.NextDouble();
                double cell = random.Next(2) == 0 ? 0.25 : 0.375, half = random.Next(2) == 0 ? 1.5 : 2.25, iso = 0.1 * random.Next(3);
                int kind = random.Next(3), split = random.Next(3) - 1;
                bool simplify = random.Next(2) == 0, exact = random.Next(3) > 0, search = random.Next(3) == 0, gaps = random.Next(3) == 0;
                Func<Vector3d, Vector3d, bool> hidden = (a, b) => (a.x < 0.06) != (b.x < 0.06);
                Action<DualContouring> run = dc => {
                    dc.Bounds = Box(half); dc.IsoValue = iso; dc.CellSize = cell; dc.Simplify = simplify; dc.ExactHermite = exact;
                    dc.HiddenGapF = gaps ? hidden : null;
                    if (kind == 0) { dc.CandidateCells = null; dc.NodeValueF = null; }
                    else SetSparse(dc, ball.At, cell);
                    if (kind == 1) dc.SetRefinement(2, new Vector3i[0], new Vector3i[0], n => 0);
                    if (kind == 2) Refine(dc, ball.At, cell, 0.3 * split);
                    if (search) dc.FindCrossings();
                    dc.Generate();
                };
                run(used);
                var fresh = new DualContouring() { Implicit = f, InsideIsLess = true, ParallelCompute = false };
                run(fresh);
                double r = ball.Radius + iso, expected = 4.0 / 3.0 * Math.PI * r * r * r;
                Assert.InRange(Volume(fresh.Mesh), 0.7 * expected, 1.1 * expected);
                AssertSameRun(fresh, used, "seed " + seed + ", step " + step + ", kind " + kind);
            }
        }

        // One instance through all similarities: the ball, its box and its cells move together; the 2^k scales give the same bits
        [Theory]
        [InlineData(Mode.Uniform)]
        [InlineData(Mode.Default)]
        public void OneInstanceThroughAllSimilarities_IsInvariant(Mode mode)
        {
            var ball = new Ball();
            var center = new Vector3d(0.03, 0.02, 0.01);
            DualContouring used = Contour(new Field() { F = ball.At }, mode);
            DMesh3 identity = null;
            foreach (Similarity s in Similarity.All()) {
                ball.Center = s.Apply(center); ball.Radius = s.Scale;
                Vector3d box = s.Apply(Vector3d.Zero);
                used.CellSize = 0.25 * s.Scale;
                used.Bounds = new AxisAlignedBox3d(box, Half * s.Scale);
                used.Generate();
                Assert.Equal("", MeshRobustRepair.NotCleanReason(used.Mesh, true));
                foreach (int v in used.Mesh.VertexIndices())
                    Assert.InRange(ball.At(used.Mesh.GetVertex(v)) / s.Scale, -0.0625, 0.0625);
                if (identity == null) { identity = new DMesh3(used.Mesh); continue; }
                if (!s.IsExact) continue;
                Assert.Equal(identity.TriangleCount, used.Mesh.TriangleCount);
                foreach (int v in identity.VertexIndices()) Assert.Equal(s.Scale * identity.GetVertex(v), used.Mesh.GetVertex(v));
                foreach (int t in identity.TriangleIndices()) Assert.Equal(identity.GetTriangle(t), used.Mesh.GetTriangle(t));
            }
        }

        // Sparse F=1 (including grids larger than the 2048-slot CornerCache): parallel equals serial bit for bit,
        // reuse matches a fresh instance, and hidden gap/wall edges are preserved.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Sparse_F1_ParallelEqualsSerial_WithAndWithoutHiddenEdges(bool withHidden)
        {
            var ball = new Ball() { Radius = 1.01 };
            Func<Vector3d, Vector3d, bool> hidden = (a, b) => (a.x < 0.06) != (b.x < 0.06);
            Func<bool, DualContouring> make = parallel => {
                DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
                dc.ParallelCompute = parallel;
                if (withHidden) { dc.HiddenGapF = hidden; dc.HiddenWallF = hidden; }
                SetSparse(dc, ball.At, 0.125); // 24^3 = 13,824 candidate cells > CornerCache.Size (2048)
                return dc;
            };
            DualContouring serial = make(false);
            serial.Generate();
            AssertVolume(ball.Volume, serial.Mesh);
            Assert.Equal(Vector3i.Zero, serial.CornerDimensions);
            Assert.True(serial.CrossingCount > 0);
            if (withHidden) Assert.True(serial.HiddenGapEdges > 0 && serial.HiddenWallEdges > 0);
            else Assert.Equal(0, serial.HiddenGapEdges + serial.HiddenWallEdges);

            DualContouring parallel = make(true);
            parallel.Generate();
            AssertSameRun(serial, parallel, "F=1 parallel vs serial");

            // Reuse on the same instance must remain bit-identical.
            parallel.Generate();
            AssertSameRun(serial, parallel, "F=1 parallel reuse");
        }

        // Sparse refined F>1 with incremental SetRefinement growth: parallel equals serial bit for bit,
        // with and without hidden edge callbacks.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Sparse_RefinedF2_AndIncrementalGrowth_ParallelEqualsSerial(bool withHidden)
        {
            var ball = new Ball() { Radius = 1.01 };
            Func<Vector3d, Vector3d, bool> hidden = (a, b) => (a.x < 0.06) != (b.x < 0.06);
            Func<bool, DualContouring> make = parallel => {
                DualContouring dc = Contour(new Field() { F = ball.At }, Mode.Uniform);
                dc.ParallelCompute = parallel;
                if (withHidden) { dc.HiddenGapF = hidden; dc.HiddenWallF = hidden; }
                SetSparse(dc, ball.At, 0.25);
                return dc;
            };
            DualContouring serial = make(false);
            DualContouring parallel = make(true);
            Func<Vector3i, double> fineVal = Nodes(ball.At, serial.Bounds, 0.125);

            foreach (double below in new[] { -0.6, 0.1 }) {
                Refine(serial, ball.At, 0.25, below, fineVal);
                serial.Generate();
                AssertVolume(ball.Volume, serial.Mesh);

                Refine(parallel, ball.At, 0.25, below, fineVal);
                parallel.Generate();

                Assert.Equal(below > 0, serial.LastFindCrossingsIncremental);
                Assert.Equal(below > 0, parallel.LastFindCrossingsIncremental);
                AssertSameRun(serial, parallel, "F=2 below=" + below);
            }
            if (withHidden) Assert.True(serial.HiddenGapEdges > 0 && serial.HiddenWallEdges > 0);
        }
    }
}

