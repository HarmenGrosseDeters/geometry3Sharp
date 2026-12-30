using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using static gs.MeshTetrahedralization;

namespace geometry3Sharp.Tests
{
    // tets without a wrap, within a tolerance of a closed surface (#2964)
    public class MeshEnvelopeTetrahedralizationTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
        static DMesh3 Less(DMesh3 a, DMesh3 b) { var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference); Assert.True(op.Compute()); return op.Result; }
        static DMesh3 And(params DMesh3[] parts) { var m = new DMesh3(); foreach (DMesh3 p in parts) MeshEditor.Append(m, p); return m; }
        static DMesh3 Turned(DMesh3 m) { var r = new DMesh3(m); r.ReverseOrientation(); return r; }
        static DMesh3 Ball(double r, int n = 12) => new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = n }.Generate().MakeDMesh();
        static DMesh3 Disc(double r, double y0, double y1, int sides)
        {
            DMesh3 d = new CappedCylinderGenerator { BaseRadius = (float)r, TopRadius = (float)r, Height = 1, Slices = sides }.Generate().MakeDMesh(); new MergeCoincidentEdges(d).Apply();
            foreach (int v in d.VertexIndices()) { Vector3d p = d.GetVertex(v); d.SetVertex(v, new Vector3d(p.x, p.y < 0.5 ? y0 : y1, p.z)); } return d;
        }
        // one side of the box with its two triangles turned the other way, still closed
        static DMesh3 OneSideTurned() { var m = new DMesh3(Box(0, 0, 0, 10, 10, 10)); foreach (int t in m.TriangleIndices().Where(t => m.GetTriBounds(t).Max.x == 0).ToArray()) { Index3i i = m.GetTriangle(t); m.RemoveTriangle(t, false); m.AppendTriangle(i.a, i.c, i.b); } return new DMesh3(m, true); }

        // area of the union of two squares of side 10 about one centre, one turned by the angle: the intersection is an octagon around the circle of radius 5
        static double TurnedSquares(double angle) { double a = angle * MathUtil.Deg2Rad; return 200 - 100 * (Math.Tan(a / 2) + Math.Tan((Math.PI / 2 - a) / 2)); }

        // the first n triangles turned the other way
        static DMesh3 FirstTurned(DMesh3 of, int n) { var m = new DMesh3(); foreach (int v in of.VertexIndices()) m.AppendVertex(of.GetVertex(v)); foreach (int t in of.TriangleIndices()) { Index3i i = of.GetTriangle(t); if (n-- > 0) m.AppendTriangle(i.a, i.c, i.b); else m.AppendTriangle(i.a, i.b, i.c); } return m; }

        // shape, its volume, parts, through holes of the solid
        static readonly Dictionary<string, (Func<DMesh3> mesh, double volume, int shells, int euler)> Shapes = new Dictionary<string, (Func<DMesh3>, double, int, int)> {
            ["cube"] = (() => Box(0, 0, 0, 10, 10, 10), 1000, 1, 2),
            ["plate"] = (() => Box(0, 0, 0, 40, 30, 0.6), 720, 1, 2),
            ["plate with a hole"] = (() => Less(Box(0, 0, 0, 20, 20, 4), Box(8, 8, -1, 11, 11, 5)), 1564, 1, 0),
            // (the hole and the rod are 1.5 and 1.8 tolerances wide: the border could close or break them without leaving the tolerance)
            ["plate with a narrow hole"] = (() => Less(Box(0, 0, 0, 10, 10, 2), Box(5, 5, -1, 5.022, 5.022, 3)), 200, 1, 0),
            ["two joined by a thin rod"] = (() => And(Box(0, 0, 0, 10, 10, 10), Box(9.9, 5, 5, 20.1, 5.06, 5.06), Box(20, 0, 0, 30, 10, 10)), 2000, 1, 2),
            ["hollow box"] = (() => And(Box(0, 0, 0, 10, 10, 10), Turned(Box(3, 3, 3, 7, 7, 7))), 936, 2, 4),
            ["two apart"] = (() => And(Box(0, 0, 0, 10, 10, 10), Box(11, 0, 0, 15, 10, 10)), 1400, 2, 4),
            ["two that cross"] = (() => And(Box(0, 0, 0, 10, 10, 10), Box(5, 3, 4, 16, 7, 8)), 1096, 1, 2),
            ["two that touch along a face"] = (() => And(Box(0, 0, 0, 10, 10, 10), Box(10, 2, 2, 18, 8, 8)), 1288, 1, 2),
            ["two that touch along an edge"] = (() => And(Box(0, 0, 0, 10, 10, 10), Box(10, 10, 0, 16, 16, 10)), 1360, 1, 2),
            ["one side turned"] = (OneSideTurned, 1000, 1, 2),
            // (the cuts of one box go through the tets at the walls of the other: cuts have to be moved so that no tet turns over)
            ["two turned against each other"] = (() => { DMesh3 b = Box(0, 0, 0, 10, 10, 10); MeshTransforms.Rotate(b, new Vector3d(5, 5, 5), Quaterniond.AxisAngleD(Vector3d.AxisZ, 30)); return And(Box(0, 0, 0, 10, 10, 10), b); }, TurnedSquares(30) * 10, 1, 2),
            // (the larger part of a shell decides, not its first triangle: a hollow stays a hollow)
            ["hollow with one side turned"] = (() => And(Box(0, 0, 0, 10, 10, 10), FirstTurned(Turned(Box(3, 3, 3, 7, 7, 7)), 2)), 936, 2, 4),
            ["inside out"] = (() => Turned(Box(0, 0, 0, 10, 10, 10)), 1000, 1, 2),
        };
        public static IEnumerable<object[]> ShapeNames() => Shapes.Keys.Select(k => new object[] { k });

        // (coarse edges, for the time of the tests)
        static MeshEnvelopeTetrahedralization Tets(DMesh3 m, Action<MeshEnvelopeTetrahedralization> set = null) { var t = new MeshEnvelopeTetrahedralization(m) { EdgeLength = 0.15 }; set?.Invoke(t); t.Compute(); return t; }
        static void AssertSame(TetMesh3 a, TetMesh3 b) { Assert.Equal(a.Vertices, b.Vertices); Assert.Equal(a.Tets, b.Tets); Assert.Equal(a.BoundaryTriangles, b.BoundaryTriangles); }
        static double Volume(TetMesh3 t) => t.Tets.Sum(i => (t.Vertices[i.b] - t.Vertices[i.a]).Cross(t.Vertices[i.c] - t.Vertices[i.a]).Dot(t.Vertices[i.d] - t.Vertices[i.a])) / 6;
        // the largest distance from points spread over one surface to the other
        static double Farthest(DMesh3 from, DMesh3 to, int n)
        {
            double most = 0; Vector3d a = Vector3d.Zero, b = a, c = a; var tree = new DMeshAABBTree3(to, true);
            foreach (int t in from.TriangleIndices()) {
                from.GetTriVertices(t, ref a, ref b, ref c);
                for (int i = 0; i <= n; ++i) for (int j = 0; i + j <= n; ++j) { Vector3d p = a + (i / (double)n) * (b - a) + (j / (double)n) * (c - a); most = Math.Max(most, MeshQueries.TriangleDistance(to, tree.FindNearestTriangle(p), p).DistanceSquared); }
            }
            return Math.Sqrt(most);
        }
        static void AssertGood(MeshEnvelopeTetrahedralization t, DMesh3 input)
        {
            Assert.True(t.Status == TetStatus.Success, t.Status + ": " + t.Error); Assert.Null(t.Error); Assert.Null(TetMeshQuality.NotValidReason(t.Result));
            DMesh3 border = t.Result.ToSurfaceMesh(); Assert.True(border.IsClosed()); double size = input.GetBounds().DiagonalLength;
            Assert.InRange(Farthest(border, input, 4) / size, 0, 1.0001 * t.UsedTolerance);
            TetQualityStatistics q = TetMeshQuality.Measure(t.Result); Assert.True(q.MinDihedral.Worst >= 1 && q.MinDihedral.Worst1Percent >= 5, q.MinDihedral.Worst + " " + q.MinDihedral.Worst1Percent);
        }

        [Theory, MemberData(nameof(ShapeNames))]
        public void TheTetsFillTheSolid_WithinTheTolerance(string name)
        {
            var (mesh, volume, shells, euler) = Shapes[name]; DMesh3 input = mesh(); MeshEnvelopeTetrahedralization t = Tets(input, x => { x.InsertedForTest = m => Assert.Null(m.Check(true)); x.ImprovedForTest = m => Assert.Null(m.Check(false)); x.ImproverForTest = i => Assert.Equal(-1, i.StaleStar()); });
            AssertGood(t, input); Assert.InRange(Volume(t.Result) / volume, 0.97, 1.03);
            DMesh3 border = t.Result.ToSurfaceMesh(); var parts = new MeshConnectedComponents(border); parts.FindConnectedT();
            Assert.Equal(shells, parts.Count); Assert.Equal(euler, border.VertexCount - border.EdgeCount + border.TriangleCount);
            Assert.Equal(name.Contains("side turned") ? 2 : 0, t.Counts.TryGetValue("triangles_turned", out long turned) ? turned : 0);
        }

        [Fact]
        public void ACurvedSurface_IsFollowedWithinTheTolerance()
        {
            DMesh3 ball = Ball(5, 10); MeshEnvelopeTetrahedralization t = Tets(ball), finer = Tets(ball, x => x.Tolerance = 0.0003);
            AssertGood(t, ball); AssertGood(finer, ball); Assert.True(finer.Fidelity.VolumeError < t.Fidelity.VolumeError); Assert.InRange(t.Fidelity.VolumeError, 1e-4, 0.02);
        }

        [Fact]
        public void WhatCannotBeMeshed_IsRefusedWithTheReason()
        {
            void refused(DMesh3 m, string why, Action<MeshEnvelopeTetrahedralization> set = null)
            {
                MeshEnvelopeTetrahedralization t = Tets(m, set); Assert.Equal(TetStatus.InputNotSupported, t.Status); Assert.Contains(why, t.Error); Assert.Null(t.Result); Assert.Null(t.Fidelity); Assert.Null(t.Quality); Assert.Equal(0, t.UsedTolerance);
            }
            refused(null, "no triangles"); refused(new DMesh3(), "no triangles");
            var open = new DMesh3(Box(0, 0, 0, 1, 1, 1)); open.RemoveTriangle(0); refused(open, "open (3 edges");
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity }) { var m = Box(0, 0, 0, 1, 1, 1); m.SetVertex(0, new Vector3d(bad, 0, 0)); refused(m, "not finite"); }
            var point = Box(0, 0, 0, 1, 1, 1); foreach (int v in point.VertexIndices()) point.SetVertex(v, Vector3d.One); refused(point, "no size");
            // closed, and nothing inside
            refused(Box(0, 0, 0, 4, 3, 0), "encloses no volume");
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            foreach (double x in new[] { 0, -1, double.NaN, 0.2 }) refused(box, "Tolerance", t => t.Tolerance = x);
            foreach (double x in new[] { 0, 0.0005, double.NaN, 2 }) refused(box, "EdgeLength", t => t.EdgeLength = x);
        }

        // edges stored twice are joined: a triangle soup is closed
        [Fact]
        public void ATriangleSoupOfAClosedSurface_GivesTets()
        {
            DMesh3 box = Box(0, 0, 0, 10, 10, 10); var soup = new DMesh3(); foreach (int t in box.TriangleIndices()) { Index3i i = box.GetTriangle(t); soup.AppendTriangle(soup.AppendVertex(box.GetVertex(i.a)), soup.AppendVertex(box.GetVertex(i.b)), soup.AppendVertex(box.GetVertex(i.c))); }
            Assert.False(soup.IsClosed()); int triangles = soup.TriangleCount, vertices = soup.VertexCount; MeshEnvelopeTetrahedralization r = Tets(soup); AssertGood(r, box); Assert.Equal(TetMeshFidelity.TopologyResult.Same, r.Fidelity.Topology);
            Assert.Equal((triangles, vertices), (soup.TriangleCount, soup.VertexCount));       // (the input is not changed)
        }

        [Fact]
        public void TheAnswerIsThatOfTheScaledAndTurnedInput()
        {
            DMesh3 input = Shapes["two that cross"].mesh(); TetMesh3 first = Tets(input).Result;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(input, s); MeshEnvelopeTetrahedralization t = Tets(moved); Assert.True(t.Status == TetStatus.Success, s.Name + " " + t.Error); Assert.Null(TetMeshQuality.NotValidReason(t.Result));
                Assert.InRange(Volume(t.Result) / (s.Scale * s.Scale * s.Scale) / 1096, 0.98, 1.02);
                if (s != Similarity.Pow2Small && s != Similarity.Pow2Large) continue;
                Assert.Equal(first.Tets, t.Result.Tets); Assert.Equal(first.Vertices.Select(p => s.Scale * p), t.Result.Vertices);
            }
        }

        [Fact]
        public void TheSameTets_OnEveryRun_OnOneInstance_AndWithAnyNumberOfThreads()
        {
            DMesh3 input = And(Ball(5, 5), Box(2, -2, -2, 12, 2, 2)); MeshEnvelopeTetrahedralization t = Tets(input, x => x.MaxThreads = 1); AssertGood(t, input); TetMesh3 one = t.Result; long work = t.Counts["work"];
            foreach (int threads in new[] { 1, 7, 0 }) { t.MaxThreads = threads; Assert.True(t.Compute()); Assert.NotSame(one, t.Result); AssertSame(one, t.Result); Assert.Equal(work, t.Counts["work"]); }
            // after a refusal, and with another input, nothing is left of the run before
            t.Mesh = null; Assert.False(t.Compute()); Assert.Null(t.Result); t.Mesh = Box(0, 0, 0, 1, 1, 1); Assert.True(t.Compute()); AssertSame(Tets(t.Mesh).Result, t.Result); t.Mesh = input; Assert.True(t.Compute()); AssertSame(one, t.Result);
        }

        [Fact]
        public void ACancelInAnyStage_LeavesNothing_AndTheNextRunIsWhole()
        {
            DMesh3 input = Shapes["two that cross"].mesh(); int calls = 0; bool marks = false; MeshEnvelopeTetrahedralization whole = Tets(input), t = Tets(input, x => { x.CancelF = () => { System.Threading.Interlocked.Increment(ref calls); return false; }; });
            AssertSame(whole.Result, t.Result); Assert.True(calls > 30, calls + " calls");
            // (the booleans ask by a timer too, so the number of calls differs from run to run)
            foreach (double part in new[] { 0, 0.02, 0.1, 0.2, 0.35, 0.5, 0.65, 0.8, 0.9 }) {
                int n = 0, at = (int)(part * calls); marks = false; t.CancelF = () => { if (System.Threading.Interlocked.Increment(ref n) <= at) return false; marks = true; return true; };
                Assert.False(t.Compute()); Assert.True(marks); Assert.Equal(TetStatus.Cancelled, t.Status); Assert.Equal("cancelled", t.Error); Assert.Null(t.Result); Assert.Null(t.Fidelity); Assert.Null(t.Quality);
            }
            // while the finished tets are judged
            bool judged = false; t.TamperForTest = r => { judged = true; return r; }; t.CancelF = () => judged; Assert.False(t.Compute()); Assert.Equal(TetStatus.Cancelled, t.Status); Assert.Null(t.Result);
            t.TamperForTest = null; t.CancelF = () => false; Assert.True(t.Compute()); AssertSame(whole.Result, t.Result);
        }

        [Fact]
        public void TheLimitsOnWorkAndTets_EndTheRun()
        {
            DMesh3 input = Ball(5, 8); MeshEnvelopeTetrahedralization free = Tets(input, x => { x.MaxWork = 0; }), t = Tets(input, x => { x.MaxWork = free.Counts["work"] / 2; x.MaxWorkPerTriangle = 0; });
            Assert.Equal(TetStatus.Success, free.Status); Assert.Equal(TetStatus.WorkLimitReached, t.Status); Assert.Contains("MaxWork", t.Error); Assert.Null(t.Result); Assert.InRange(t.Counts["work"], free.Counts["work"] / 2, free.Counts["work"] / 2 + 100000);
            t.MaxWork = 1; t.MaxWorkPerTriangle = free.Counts["work"] / input.TriangleCount + 1; Assert.True(t.Compute()); AssertSame(free.Result, t.Result);
            // (while the surface is cut in, and while the tets are improved)
            t = Tets(input, x => x.MaxTets = 1000); Assert.Equal(TetStatus.WorkLimitReached, t.Status); Assert.Contains("MaxTets allows while the surface was inserted", t.Error); Assert.Null(t.Result);
        }

        // the error of a curved shell is nearly proportional to the tolerance, so a limit between that of the first and of the second try is met by the second
        [Fact]
        public void AMissedVolume_IsTriedAgainWithHalfTheTolerance_IfThatCanHelp()
        {
            DMesh3 shell = And(Ball(5, 6), Turned(Ball(4, 6))); MeshEnvelopeTetrahedralization whole = Tets(shell, x => { x.MaxVolumeError = 0; x.Tolerance = 0.002; }), half = Tets(shell, x => { x.MaxVolumeError = 0; x.Tolerance = 0.001; });
            Assert.True(whole.Status == TetStatus.Success, whole.Error); double first = Error(whole, shell), second = Error(half, shell); Assert.True(second < 0.8 * first, first + " " + second);
            MeshEnvelopeTetrahedralization t = Tets(shell, x => { x.MaxVolumeError = 0.5 * (first + second); x.Tolerance = 0.002; }); AssertGood(t, shell); Assert.Equal(0.001, t.UsedTolerance); Assert.Equal(2, t.Counts["tries"]); AssertSame(half.Result, t.Result);
            t.RetryFiner = false; Assert.False(t.Compute()); Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains("MaxVolumeError", t.Error); Assert.Equal(1, t.Counts["tries"]); Assert.Equal(0.002, t.UsedTolerance); AssertSame(whole.Result, t.Result);
            // out of reach: not tried, and tried in vain: the first tets with their reason
            t.RetryFiner = true; t.MaxVolumeError = 0.4 * first; Assert.False(t.Compute()); Assert.Equal(1, t.Counts["tries"]); AssertSame(whole.Result, t.Result);
            t.MaxVolumeError = Math.Max(0.51 * first, 0.0) < second ? 0.51 * first : 0.99 * second; Assert.False(t.Compute()); if (t.MaxVolumeError > 0.5 * first) Assert.Equal(2, t.Counts["tries"]); AssertSame(whole.Result, t.Result); Assert.Equal(0.002, t.UsedTolerance);
        }
        static double Error(MeshEnvelopeTetrahedralization t, DMesh3 input) { var f = new TetMeshFidelity(); Assert.True(f.MeasureVolumesExactly(t.Result, input)); return f.VolumeError; }

        // wrong tets in place of the result: each limit sees its own fault and can be switched off
        [Fact]
        public void PlantedFaults_AreRefused_WithTheTetsAndTheReason()
        {
            TetMesh3 tets(DMesh3 m) { MeshEnvelopeTetrahedralization t = Tets(m); Assert.True(t.Status == TetStatus.Success, t.Error); return t.Result; }
            // only the limit under test is on, then none is
            void planted(DMesh3 input, TetMesh3 wrong, string why, Action<MeshEnvelopeTetrahedralization> on, bool again)
            {
                void off(MeshEnvelopeTetrahedralization x) { x.MaxVolumeError = x.MaxWholeDistance = 0; x.RequireSameTopology = x.RequireSameSolid = false; }
                MeshEnvelopeTetrahedralization t = Tets(input, x => { off(x); on(x); x.TamperForTest = _ => wrong; }); Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains(why, t.Error); Assert.DoesNotContain("; ", t.Error);
                Assert.Same(wrong, t.Result); Assert.NotNull(t.Fidelity); Assert.Equal(again ? 2 : 1, t.Counts["tries"]);
                off(t); Assert.True(t.Compute(), t.Error); Assert.Same(wrong, t.Result);
                Assert.Equal(TetStatus.InputNotFollowed, Tets(input, x => x.TamperForTest = _ => wrong).Status);       // (by the defaults too)
            }
            DMesh3 block = Box(0, 0, 0, 20, 20, 10);
            planted(Less(block, Box(9, 9, -1, 10, 10, 11)), tets(block), "(RequireSameTopology)", t => t.RequireSameTopology = true, true);
            DMesh3 bar = Box(18, 5, 3, 24, 9, 7); planted(And(Less(block, Box(9, 9, -1, 10, 10, 11)), bar), tets(And(block, bar)), "(RequireSameSolid)", t => t.RequireSameSolid = true, true);
            // a rib 4 % of the diagonal high is gone: too thin for the volume; half the tolerance would not bring it back
            planted(And(block, Box(4, 4, 9, 5, 16, 11.2)), tets(block), "(MaxWholeDistance", t => t.MaxWholeDistance = 0.02, false);
            // moved by 3 % of the length of a plate: the volume is the same, and 6 % of it lies elsewhere
            DMesh3 plate = Box(0, 0, 0, 10, 10, 10); TetMesh3 moved = tets(plate); for (int v = 0; v < moved.Vertices.Count; ++v) moved.Vertices[v] += new Vector3d(0.3, 0, 0);
            planted(plate, moved, "the volume is off by 6 %", t => t.MaxVolumeError = 0.05, true);
        }

        // the tolerance is checked on every face of the finished border, also on those that no step of the improvement made
        [Fact]
        public void ABorderOutsideTheTolerance_IsRefused()
        {
            DMesh3 input = Box(0, 0, 0, 10, 10, 10); double out_by = 0, eps = 0;
            MeshEnvelopeTetrahedralization t = Tets(input, x => { x.SimplifiedForTest = (a, b, e) => eps = e; x.ImprovedForTest = m => {
                int v = Enumerable.Range(0, m.NV).Where(i => m.VT[i].N > 0 && !m.Hull[i] && m.VT[i].A.Take(m.VT[i].N).Any(k => m.Label[k] == 1)).OrderByDescending(i => m.P[i].x + m.P[i].y + m.P[i].z).First();
                m.P[v] += out_by * eps * new Vector3d(1, 1, 1).Normalized; }; });
            Assert.Equal(TetStatus.Success, t.Status);
            out_by = 0.9; Assert.True(t.Compute(), t.Error); out_by = 1.3; Assert.False(t.Compute());
            Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains("not shown to be within the tolerance", t.Error); Assert.DoesNotContain("; ", t.Error); Assert.NotNull(t.Result); Assert.Equal(1, t.Counts["tries"]);
        }

        // the measures of the angles and of small parts multiply up to eight lengths: at 2^150 a wedge of 2 degrees had a smallest angle of 90
        [Theory, InlineData(150), InlineData(300), InlineData(-130), InlineData(-300), InlineData(-360)]
        public void VeryLargeAndVerySmallInputs_AreJudgedAsAtSizeOne(int exponent)
        {
            // (a body and a hollow space of less than 1 % of the diagonal: nothing asks for them, they are counted)
            DMesh3 input = And(Box(0, 0, 0, 10, 10, 10), Box(11, 5, 5, 11.09, 5.09, 5.09), Turned(Box(5, 5, 5, 5.09, 5.09, 5.09)), Turned(Box(2, 2, 2, 4, 4, 4))), scaled = new DMesh3(input);
            double s = ExactPoint3.ScaleB(1, exponent); foreach (int v in scaled.VertexIndices()) scaled.SetVertex(v, s * input.GetVertex(v));
            MeshEnvelopeTetrahedralization a = Tets(input), b = Tets(scaled); AssertGood(a, input); Assert.True(b.Status == TetStatus.Success, b.Status + ": " + b.Error);
            Assert.Equal(a.Result.Vertices.Select(p => s * p), b.Result.Vertices); Assert.Equal(a.Result.Tets, b.Result.Tets); Assert.Equal(a.Counts, b.Counts);
            foreach (string k in new[] { "small_parts_input", "small_parts", "small_hollows_input", "small_hollows" }) Assert.Equal(1, a.Counts[k]);
            Assert.True(a.SmallPartsKept); Assert.True(b.SmallPartsKept);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, b.Fidelity.SolidTopology); Assert.Equal(a.Fidelity.InputShape.ToString(), b.Fidelity.InputShape.ToString());
            Assert.Equal(a.Quality.MinDihedral.Worst, b.Quality.MinDihedral.Worst); Assert.Equal(a.Quality.MaxDihedral.Worst, b.Quality.MaxDihedral.Worst); Assert.Equal(a.Quality.RadiusEdge.Worst, b.Quality.RadiusEdge.Worst); Assert.Equal(0, b.Quality.Degenerate);
        }

        // a volume of 2^1024 and more is no double: an error of 5.4 % read 0 at 2^340
        [Theory, InlineData(341), InlineData(-355)]
        public void AMissedVolume_IsSeenAtEverySize(int exponent)
        {
            DMesh3 input = Ball(1), scaled = new DMesh3(input); double s = ExactPoint3.ScaleB(1, exponent); foreach (int v in scaled.VertexIndices()) scaled.SetVertex(v, s * input.GetVertex(v));
            Action<MeshEnvelopeTetrahedralization> coarse = x => { x.Tolerance = 2e-2; x.MaxVolumeError = 0.01; x.RetryFiner = false; }; MeshEnvelopeTetrahedralization a = Tets(input, coarse), b = Tets(scaled, coarse);
            Assert.Equal(TetStatus.InputNotFollowed, a.Status); Assert.Equal((a.Status, a.Error), (b.Status, b.Error)); Assert.InRange(a.Fidelity.VolumeError, 0.01, 0.2); Assert.Equal(a.Fidelity.VolumeError, b.Fidelity.VolumeError);
        }

        // (a hollow space of a sixth of the tolerance behind a wall as thick as the tolerance)
        [Fact]
        public void ALostSmallHollowSpace_IsNoFailure_AndIsCounted()
        {
            DMesh3 bubble(double x, double y, double z) => Turned(Box(x, y, z, x + 0.003, y + 0.003, z + 0.003)); long[] counts(MeshEnvelopeTetrahedralization t) => new[] { "small_parts_input", "small_parts", "small_hollows_input", "small_hollows" }.Select(k => t.Counts[k]).ToArray();
            DMesh3 box = Box(0, 0, 0, 10, 10, 10); MeshEnvelopeTetrahedralization one = Tets(And(box, bubble(9.98, 2.3, 5.3))), two = Tets(And(box, bubble(9.98, 2.3, 5.3), Turned(Box(5, 5, 5, 5.09, 5.09, 5.09)))), none = Tets(box);
            Assert.Equal((TetStatus.Success, null), (one.Status, one.Error)); Assert.Equal(new long[] { 0, 0, 1, 0 }, counts(one)); Assert.Equal((TetStatus.Success, null), (two.Status, two.Error)); Assert.Equal(new long[] { 0, 0, 2, 1 }, counts(two)); Assert.Equal(new long[4], counts(none));
            Assert.Equal((false, false, true), (one.SmallPartsKept, two.SmallPartsKept, none.SmallPartsKept));
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, two.Fidelity.Topology); Assert.Equal(TetMeshFidelity.TopologyResult.Same, two.Fidelity.SolidTopology);
            // without the comparison that knows the limit, the other one decides
            two.RequireSameSolid = false; two.RetryFiner = false; Assert.False(two.Compute()); Assert.Equal(TetStatus.InputNotFollowed, two.Status); Assert.Contains("RequireSameTopology", two.Error); Assert.DoesNotContain("small_parts", two.Counts.Keys);
            Assert.Null(two.SmallPartsKept); Assert.NotNull(two.Result);       // (not compared; and nothing stays of the run before)
        }

        // (a cube far smaller than the tolerance; one farther away than MaxWholeDistance is refused)
        [Fact]
        public void ALostSmallPart_IsReported_AndNothingStaysOfItInTheNextRun()
        {
            DMesh3 box = Box(0, 0, 0, 10, 10, 10); MeshEnvelopeTetrahedralization t = Tets(And(box, Box(10.1, 5, 5, 10.1001, 5.0001, 5.0001)));
            Assert.Equal((TetStatus.Success, null), (t.Status, t.Error)); Assert.Equal((1, 0), (t.Counts["small_parts_input"], t.Counts["small_parts"])); Assert.False(t.SmallPartsKept);
            t.Mesh = box; Assert.True(t.Compute()); Assert.True(t.SmallPartsKept);
            t.CancelF = () => true; Assert.False(t.Compute()); Assert.Null(t.SmallPartsKept);
        }

        // (nothing is lost there: the small part is one with the large one in the tets)
        [Fact]
        public void ASmallPartThatIsJoinedToTheOneItTouches_CountsAsNotKept()
        {
            MeshEnvelopeTetrahedralization t = Tets(And(Box(0, 0, 0, 10, 10, 10), Box(10, 10, 5, 10.1, 10.1, 5.1)));
            Assert.Equal((TetStatus.Success, null), (t.Status, t.Error)); Assert.Equal((1, 0), (t.Counts["small_parts_input"], t.Counts["small_parts"])); Assert.False(t.SmallPartsKept);
            var parts = new MeshConnectedComponents(t.Result.ToSurfaceMesh()); parts.FindConnectedT(); Assert.Equal(1, parts.Count); Assert.InRange(t.Result.ToSurfaceMesh().GetBounds().Max.x, 10.05, 10.15);
            t.Mesh = Box(0, 0, 0, 10, 10, 10); t.RequireSameSolid = false; Assert.True(t.Compute()); Assert.Null(t.SmallPartsKept);
        }

        // (a ball right at 1 % of the diagonal: the result's is a little smaller for some of the sizes, so it counts as small there only. Another mesher may need other sizes)
        [Theory, InlineData(false, 8, new[] { 0.0515, 0.0521, 0.0525 }), InlineData(true, 6, new[] { 0.0532, 0.054, 0.0548 })]
        public void AnAddedSmallPart_IsReported(bool hollow, int edge, double[] radii)
        {
            int added = 0;
            foreach (double r in radii) {
                DMesh3 ball = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = edge }.Generate().MakeDMesh(); MeshTransforms.Translate(ball, hollow ? new Vector3d(5, 5, 5) : new Vector3d(10.5, 5, 5));
                MeshEnvelopeTetrahedralization t = Tets(And(Box(0, 0, 0, 10, 10, 10), hollow ? Turned(ball) : ball)); Assert.Equal((TetStatus.Success, null), (t.Status, t.Error));
                long more = hollow ? t.Counts["small_hollows"] - t.Counts["small_hollows_input"] : t.Counts["small_parts"] - t.Counts["small_parts_input"]; Assert.Equal(more == 0, t.SmallPartsKept); if (more > 0) added++;
            }
            Assert.NotEqual(0, added);
        }

        // two boxes nearer than 0.01 % of the diagonal may become one part, so one part fewer is right there: that must not hide a plate above the limit that is gone
        [Fact]
        public void ALostPart_IsRefused_BesideTwoThatNearlyTouch()
        {
            double e = 0.015 * 17.32 / Math.Sqrt(2.01);       // (1.5 % of the diagonal, a tenth as thick, within a tolerance of 1 %)
            DMesh3 input = And(Box(0, 0, 0, 5, 10, 10), Box(5.00085, 0, 0, 10.00085, 10, 10), Box(1.026, 1.71, 10.1, 1.026 + e, 1.71 + e, 10.1 + 0.1 * e));
            MeshEnvelopeTetrahedralization t = Tets(input, x => { x.Tolerance = 1e-2; x.RetryFiner = false; });
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, t.Fidelity.SolidTopology); Assert.Equal("lost 1 part of the input", t.Fidelity.ShapeNote); Assert.Equal((3, 2), (t.Fidelity.InputShape.Value.Parts, t.Fidelity.ResultShape.Value.Parts));
            Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains("RequireSame", t.Error); Assert.Equal((0, 0), (t.Counts["small_parts_input"], t.Counts["small_parts"]));
            // half the tolerance keeps it
            t.RetryFiner = true; Assert.True(t.Compute(), t.Error); Assert.Equal(2, t.Counts["tries"]); Assert.Equal(3, t.Fidelity.ResultShape.Value.Parts);
        }

        // several threads ask about the steps of the improvement ahead of their turn; what is taken, and what is counted, is that of one thread. At thin places a step also moves points between faces
        [Theory, InlineData("ball"), InlineData("two joined by a thin rod"), InlineData("fin")]
        public void SeveralThreads_TakeTheStepsOfOne(string name)
        {
            DMesh3 input = name == "ball" ? Ball(5, 8) : name == "fin" ? And(Box(0, 0, 0, 10, 10, 10), Box(9, 3, 4.985, 14, 5, 5.015)) : Shapes[name].mesh();
            (MeshEnvelopeTetrahedralization t, string steps, long ahead, long again, int thin) run(int threads)
            {
                string steps = null; long ahead = 0, again = 0; int thin = 0;
                MeshEnvelopeTetrahedralization t = Tets(input, x => {
                    x.EdgeLength = 0.08; x.MaxThreads = threads;
                    x.ImproverForTest = i => { steps = string.Join(" ", i.Splits, i.Collapses, i.Swaps, i.FaceSwaps, i.Moves, i.EnvelopeAsked, i.EnvelopeRefused, i.Rounds); ahead = i.AskedAhead; again = i.AskedAgain; thin = i.Guard.Count; };
                });
                return (t, steps, ahead, again, thin);
            }
            // (the finer edges make the tets at the fin too flat: refused, with the tets)
            var one = run(1); Assert.Equal(name == "fin" ? TetStatus.TetsTooFlat : TetStatus.Success, one.t.Status); Assert.Equal(0, one.ahead); Assert.Equal(name != "ball", one.thin > 0);
            foreach (int threads in name == "ball" ? new[] { 2, 4 } : new[] { 4 }) {
                var some = run(threads); Assert.Equal(one.t.Status, some.t.Status); AssertSame(one.t.Result, some.t.Result); Assert.Equal(one.steps, some.steps); Assert.Equal(one.t.Counts, some.t.Counts);
                Assert.True(some.ahead > 1000 && some.again > 20, some.ahead + " " + some.again);
            }
        }

        // the work comes vertex by vertex on one thread and in larger pieces on several: a limit close to what is needed must stop both or none
        [Fact]
        public void TheLimitOnWork_DoesNotDependOnTheThreads()
        {
            DMesh3 input = Ball(5, 5); long need = Tets(input, x => x.RetryFiner = false).Counts["work"]; int stopped = 0;
            for (int i = -4; i <= 2; ++i) {
                long limit = need + 7000 * i; TetStatus status(int threads) => Tets(input, x => { x.RetryFiner = false; x.MaxWorkPerTriangle = 0; x.MaxWork = limit; x.MaxThreads = threads; }).Status;
                TetStatus one = status(1); Assert.Equal(one, status(4)); if (one == TetStatus.WorkLimitReached) stopped++;
            }
            Assert.InRange(stopped, 1, 6);
        }

        // MaxThreads = 1 had no effect: the loops of the final check ran on all cores
        [Fact]
        public void WithOneThread_NoLoopIsHandedToOthers()
        {
            bool? during = null; MeshEnvelopeTetrahedralization t = Tets(Box(0, 0, 0, 10, 10, 10), x => { x.InsertedForTest = _ => during = gParallel.SerialOnThisThread; x.MaxThreads = 1; });
            Assert.Equal(TetStatus.Success, t.Status); Assert.True(during); Assert.False(gParallel.SerialOnThisThread);
            t.MaxThreads = 0; Assert.True(t.Compute()); Assert.False(during);
            // also after a run that is refused or stopped, and a caller's own choice stays
            t.MaxThreads = 1; t.MaxWork = 1; t.MaxWorkPerTriangle = 0; Assert.False(t.Compute()); Assert.Equal(TetStatus.WorkLimitReached, t.Status); Assert.False(gParallel.SerialOnThisThread);
            try { gParallel.SerialOnThisThread = true; t.MaxThreads = 0; t.MaxWork = 0; Assert.True(t.Compute()); Assert.True(during); Assert.True(gParallel.SerialOnThisThread); }
            finally { gParallel.SerialOnThisThread = false; }
        }

        // the solids of the input, its thin places and the exact volumes are found beside the rest on several threads: the tets and everything that is said about them are those of one thread
        [Theory, InlineData("two that cross", 0.05), InlineData("two joined by a thin rod", 0.05), InlineData("hollow box", 0.05), InlineData("inside out", 0.05), InlineData("two that touch along a face", 0.05), InlineData("two that cross", 1e-6), InlineData("two apart", 0.0)]
        public void WhatIsSaidAboutTheTets_DoesNotDependOnTheThreads(string name, double maxVolumeError)
        {
            DMesh3 input = Shapes[name].mesh(); string said(int threads, bool cancel, out TetMesh3 tets)
            {
                MeshEnvelopeTetrahedralization t = Tets(input, x => { x.MaxThreads = threads; x.MaxVolumeError = maxVolumeError; if (cancel) x.CancelF = () => false; }); tets = t.Result; TetMeshFidelity f = t.Fidelity; string bits(double x) => BitConverter.DoubleToInt64Bits(x).ToString("X");
                return string.Join(" | ", t.Status, t.Error, bits(t.UsedTolerance), bits(f.VolumeError), bits(f.ExcessVolume), bits(f.MissingVolume), bits(f.VolumeDrift), bits(f.SurfaceDistance), bits(f.WholeSurfaceDistance), f.Topology, f.SolidTopology, f.InputShape, f.ResultShape, f.ShapeNote, string.Join(",", t.Counts.OrderBy(c => c.Key)));
            }
            string one = said(1, false, out TetMesh3 first); foreach (int threads in new[] { 2, 4, 0 }) { Assert.Equal(one, said(threads, threads == 4, out TetMesh3 tets)); AssertSame(first, tets); }
        }

        // a stop at any moment while the solids of the input and the volumes are found beside the rest: the call ends, nothing that it started goes on, and the next run is whole
        [Fact]
        public void CancelledBesideOtherWork_NothingGoesOn()
        {
            DMesh3 input = And(Ball(5, 12), Box(3, 3, 3, 9, 9, 9)); int calls = 0, at = int.MaxValue, cut = 0; var beside = new List<ISideWork>();
            var t = new MeshEnvelopeTetrahedralization(input) { EdgeLength = 0.15, MaxThreads = 4, BesideForTest = beside.Add, CancelF = () => System.Threading.Interlocked.Increment(ref calls) >= at };
            Assert.True(t.Compute(), t.Error); int all = calls; TetMesh3 whole = t.Result; Assert.True(Environment.ProcessorCount == 1 || beside.Count >= 3, beside.Count.ToString()); Assert.All(beside, w => Assert.True(w.Ended));
            foreach (int part in new[] { 1, 2, 3, 5, 9, all / 8, all / 3, all * 9 / 10 }) {
                calls = 0; at = part; beside.Clear(); Assert.False(t.Compute()); Assert.Equal(TetStatus.Cancelled, t.Status); Assert.Null(t.Result); Assert.All(beside, w => Assert.True(w.Ended)); cut += beside.Count;
            }
            Assert.True(Environment.ProcessorCount == 1 || cut > 3, cut.ToString()); at = int.MaxValue; Assert.True(t.Compute()); AssertSame(whole, t.Result);
        }

        [Fact]
        public void SideWork_GivesItsResult_ItsExceptionAndStops()
        {
            Assert.True(new SideWork<int>(_ => 7).Wait(null, out int seven)); Assert.Equal(7, seven); Assert.True(new SideWork<int>(_ => 7).Wait(() => false, out seven)); Assert.Equal(7, seven);
            var fails = new SideWork<int>(_ => throw new TimeoutException()); Assert.Throws<TimeoutException>(() => fails.Wait(null, out _)); fails.Stop();
            bool ended = false; var waits = new SideWork<int>(stopped => { for (int i = 0; i < 3000 && !stopped(); ++i) System.Threading.Thread.Sleep(1); System.Threading.Thread.Sleep(30); ended = true; return 1; });
            Assert.False(waits.Wait(() => true, out _)); waits.Stop(); Assert.True(ended); waits.Stop();
        }

        // the far places of the first stage: near points are asked a small question only, and the answer is that of the distances at all seven points
        [Theory, InlineData(0.3), InlineData(1.0), InlineData(3.0)]
        public void FarTriangles_AreThoseOfThePlainDistances(double eps)
        {
            DMesh3 a = Ball(5, 14), b = new DMesh3(a); var random = new Random(5); foreach (int v in b.VertexIndices()) if (random.Next(4) == 0) b.SetVertex(v, b.GetVertex(v) * (1 + 0.06 * random.NextDouble())); int found = 0;
            // (a dent in the middle of some triangles, that no corner and no edge sees)
            var dents = new DMesh3(a); foreach (int t in a.TriangleIndices()) if (t % 50 == 0) { Assert.Equal(MeshResult.Ok, dents.PokeTriangle(t, out DMesh3.PokeTriangleInfo poke)); dents.SetVertex(poke.new_vid, dents.GetVertex(poke.new_vid) * 0.8); }
            foreach ((DMesh3 from, DMesh3 to) in new[] { (a, b), (b, a), (a, dents) }) foreach (bool ofTo in new[] { false, true }) {
                var tree = new DMeshAABBTree3(to, true); var plain = new SortedSet<int>(); var far = new HashSet<int>();
                foreach (int t in from.TriangleIndices()) {
                    Vector3d p = Vector3d.Zero, q = p, r = p; from.GetTriVertices(t, ref p, ref q, ref r); double most = 0; int at = -1;
                    foreach (Vector3d x in new[] { p, q, r, (p + q) / 2, (q + r) / 2, (r + p) / 2, (p + q + r) / 3 }) { int n = tree.FindNearestTriangle(x, out double d2); if (d2 > most) { most = d2; at = n; } }
                    if (most > 0.04 * eps * eps) plain.Add(ofTo ? at : t);
                }
                foreach (int threads in new[] { 1, 4 }) { far.Clear(); MeshEnvelopeTetrahedralization.far_triangles(from, tree, eps, new System.Threading.Tasks.ParallelOptions { MaxDegreeOfParallelism = threads }, far, ofTo); Assert.Equal(plain, new SortedSet<int>(far)); }
                found += plain.Count;
            }
            Assert.Equal(eps < 3, found > 0);       // (at 3 nothing is far)
        }

        // the same amount of work in small and in large pieces stops at the same limits, and says the same amount
        [Fact]
        public void TheLimitOnWork_DoesNotDependOnThePieces()
        {
            const int total = 126000; var said = new List<string>();
            foreach (int piece in new[] { 1, 7, 360, 18000, 31500, 126000 }) {
                string s = ""; foreach (long limit in new long[] { 1, 19999, 20000, 20001, 20005, 20100, 39000, 39999, 40000, 47000, 100000, 119999, 120000, 120001, 125999, 200000 }) {
                    var work = new EnvelopeWork(null, limit); bool stopped = false; try { for (int done = 0; done < total; done += piece) work.Add(piece, "tested"); } catch (EnvelopeStop e) { stopped = !e.Cancelled; }
                    Assert.Equal(limit < 120000, stopped); s += work.Done + " ";
                }
                said.Add(s);
            }
            Assert.All(said, s => Assert.Equal(said[0], s));
        }

        // in a wall thinner than twice the tolerance every point is near the input, so its rim could move in and no limit would see it
        [Fact]
        public void TheRimOfAVeryThinFin_StaysWhereItIs()
        {
            DMesh3 input = And(Box(0, 0, 0, 10, 10, 10), Box(9, 3, 4.985, 14, 5, 5.015)); MeshEnvelopeTetrahedralization t = Tets(input); AssertGood(t, input); Assert.Equal(0, t.Counts["thin_places_lost"]);
            var tree = new DMeshAABBTree3(t.Result.ToSurfaceMesh(), true); double size = input.GetBounds().DiagonalLength;
            for (int i = 0; i <= 20; ++i) foreach (Vector3d p in new[] { new Vector3d(14, 3 + 0.1 * i, 5), new Vector3d(10 + 0.2 * i, 3, 5), new Vector3d(10 + 0.2 * i, 5, 5) }) { tree.FindNearestTriangle(p, out double d2); Assert.InRange(Math.Sqrt(d2) / size, 0, 0.0015); }
            // outside the fin a few vertices have very many tets; asking all of them for every short edge took 94 million steps in place of 13
            Assert.InRange(t.Counts["work"], 1, 30000000);
        }

        // no step of the improvement takes the rim of a thin wall or gap farther than one tolerance from its place in the input, or than it was before the first step
        [Theory, InlineData(5), InlineData(8), InlineData(0)]
        public void TheImprovement_KeepsTheRimsOfThinPlaces(int sides)
        {
            DMesh3 input = sides == 0 ? Shapes["two joined by a thin rod"].mesh() : Less(Box(-5, -5, -5, 5, 5, 5), Disc(3, 0, 0.025, sides));
            double before = 0, after = 0, eps = 0; int points = 0, lost = 0;
            MeshEnvelopeTetrahedralization t = Tets(input, x => { x.RepairedForTest = i => { eps = i.Eps; before = i.Guard.Farthest; }; x.ImproverForTest = i => { i.Guard.Attach(3 * eps); after = i.Guard.Farthest; points = i.Guard.Count; lost = i.Guard.Lost; }; });
            AssertGood(t, input); Assert.True(points > 20); Assert.Equal(0, lost); Assert.InRange(after, 0, 1.0001 * Math.Max(eps, before));
        }

        // where an input crosses itself, the simplified copy is only used if its solid has the same parts and holes: the ring and the disc in it are 0.6 tolerances apart, their coarser circles run into each other
        [Fact]
        public void TheSimplifiedSurface_KeepsThePartsOfACrossingInput()
        {
            DMesh3 input = And(Less(Box(-6, 0, -6, 6, 2, 6), Disc(4.018, -1, 3, 96)), Disc(4, 0, 2, 96), Box(20, 0, 0, 22, 2, 2), Box(21, 0.5, 0.5, 23, 1.5, 1.5)); Assert.True(input.IsClosed());
            DMesh3 a = null, b = null; bool stop = false; MeshEnvelopeTetrahedralization t = Tets(input, x => { x.SimplifiedForTest = (m, s, eps) => { a = new DMesh3(m); b = new DMesh3(s); stop = true; }; x.CancelF = () => stop; });
            Assert.Equal(TetStatus.Cancelled, t.Status); Assert.True(b.TriangleCount < a.TriangleCount);
            int parts(DMesh3 m) { Assert.True(TetMeshFidelity.SolidOf(m, null, out DMesh3 solid, out _)); return TetMeshFidelity.count_shells(solid, solid.GetBounds().DiagonalLength).Parts; }
            Assert.Equal(3, parts(a)); Assert.Equal(3, parts(b));
        }

        // no face beside the surface keeps its mark as surface: between two equal balls turned against each other such faces closed thin gaps
        [Fact]
        public void TheFacesOnTheSurface_AreOnIt()
        {
            DMesh3 b = Ball(5, 9), surface = null; MeshTransforms.Rotate(b, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 20)); double tube = 0, most = 0; int faces = 0; bool stop = false;
            MeshEnvelopeTetrahedralization t = Tets(And(Ball(5, 9), b), x => {
                x.SimplifiedForTest = (m, s, eps) => { surface = new DMesh3(s); tube = eps; }; x.CancelF = () => stop;
                x.InsertedForTest = m => {
                    var tree = new DMeshAABBTree3(surface, true); stop = true;
                    for (int i = 0; i < 4 * m.NT; ++i) if (m.Alive(i / 4) && m.Tag[i] != 0) { Vector3d p = Vector3d.Zero; for (int k = 0; k < 3; ++k) p += m.P[m.V[4 * (i / 4) + EnvelopeTetComplex.F[3 * (i % 4) + k]]] / 3; tree.FindNearestTriangle(p, out double d2); most = Math.Max(most, Math.Sqrt(d2)); ++faces; }
                };
            });
            Assert.Equal(TetStatus.Cancelled, t.Status); Assert.True(faces > 1000); Assert.InRange(most / tube, 0, 0.00201);
        }

        // the tets of the fin's rim are given to the outside
        [Fact]
        public void ALostRim_IsReported()
        {
            DMesh3 input = And(Box(0, 0, 0, 10, 10, 10), Box(9, 3, 4.985, 12, 4, 5.015)); double scale = 0;
            MeshEnvelopeTetrahedralization t = Tets(input, x => { x.MaxWholeDistance = 0; x.SimplifiedForTest = (m, _, __) => scale = m.GetBounds().DiagonalLength / input.GetBounds().DiagonalLength;
                x.ImprovedForTest = m => { for (int k = 0; k < m.NT; ++k) if (m.Alive(k) && m.Label[k] == 1 && m.Centroid(k).x > 11.8 * scale) m.Label[k] = 0; }; });
            Assert.Equal(TetStatus.InputNotFollowed, t.Status); Assert.Contains("the rim of a thin wall or gap is lost", t.Error); Assert.True(t.Counts["thin_places_lost"] > 0);
        }

        static DMesh3 Wedge(double length, double width, double height, int n, int k)
        {
            var m = new DMesh3(); int[,] top = new int[n + 1, k + 1], bottom = new int[n + 1, k + 1];
            for (int i = 0; i <= n; ++i) for (int j = 0; j <= k; ++j) { double z = height / 2 * (1 - i / (double)n); top[i, j] = m.AppendVertex(new Vector3d(length * i / n, width * j / k, z)); bottom[i, j] = i == n ? top[i, j] : m.AppendVertex(new Vector3d(length * i / n, width * j / k, -z)); }
            void quad(int a, int b, int c, int d) { if (a != b && b != c) m.AppendTriangle(a, b, c); if (c != d && d != a) m.AppendTriangle(a, c, d); }
            void other(int a, int b, int c, int d) { if (c != d && d != a) m.AppendTriangle(a, c, d); if (a != b && b != c) m.AppendTriangle(a, b, c); }       // (TheBorderRepair_MakesNoSpike depends on the order)
            for (int i = 0; i < n; ++i) for (int j = 0; j < k; ++j) { quad(top[i, j], top[i + 1, j], top[i + 1, j + 1], top[i, j + 1]); other(bottom[i, j], bottom[i, j + 1], bottom[i + 1, j + 1], bottom[i + 1, j]); }
            for (int j = 0; j < k; ++j) quad(top[0, j], top[0, j + 1], bottom[0, j + 1], bottom[0, j]);
            for (int i = 0; i < n; ++i) { quad(top[i, 0], bottom[i, 0], bottom[i + 1, 0], top[i + 1, 0]); other(top[i, k], top[i + 1, k], bottom[i + 1, k], bottom[i, k]); }
            Assert.True(m.IsClosed()); return m;
        }
        // at the sharp edge an edge 590 tubes long could not be cut where the tube of the border repair ends, and the flat tet at it became a spike of 10 % of the diagonal
        [Fact]
        public void TheBorderRepair_MakesNoSpike()
        {
            int left = -1; bool stop = false; MeshEnvelopeTetrahedralization t = Tets(Wedge(12, 10, 0.4, 24, 24), x => { x.RepairedForTest = i => { left = i.NotCertified(); stop = true; }; x.CancelF = () => stop; });
            Assert.Equal(TetStatus.Cancelled, t.Status); Assert.Equal(0, left);
        }

        // both stages of the simplification, the first one (above 20,000 triangles) also with a fault in it: a vertex 5 tolerances off its place, as quadrics gave at the rim of a thin wall (331745)
        [Theory, InlineData(24, false), InlineData(74, false), InlineData(74, true)]
        public void TheSimplifiedSurface_IsWithinTheTolerance_BothWays(int n, bool fault)
        {
            DMesh3 input = Wedge(12, 10, 0.4, n, n + 2); double most = double.MaxValue; int left = 0, runs = 0; var kept = new List<int>(); bool stop = false; Assert.Equal(n > 50, input.TriangleCount > 20000);
            MeshEnvelopeTetrahedralization t = Tets(input, x => {
                x.QuadricsForTest = (m, eps) => { if (fault && runs == 0) { int v = m.VertexIndices().OrderByDescending(i => m.GetVertex(i).x).First(); m.SetVertex(v, m.GetVertex(v) + new Vector3d(5 * eps, 0, 0)); } ++runs; kept.Add(m.VertexCount); };
                x.SimplifiedForTest = (a, b, eps) => { most = Math.Max(Farthest(a, b, 2), Farthest(b, a, 6)) / eps; left = b.TriangleCount; stop = true; }; x.CancelF = () => stop; });
            Assert.Equal(TetStatus.Cancelled, t.Status); Assert.InRange(most, 0, 0.85); Assert.InRange(left, 8, 1500); Assert.Equal(n < 50 ? 0 : fault ? 2 : 1, runs);
            if (fault) Assert.True(kept[1] > kept[0], kept[1] + " " + kept[0]);       // (the vertices around the fault are fixed)
        }

        // above 20,000 triangles the surface is simplified in two stages
        [Fact]
        public void ALargeInput_IsSimplifiedInTwoStages_AndStaysWithinTheTolerance()
        {
            DMesh3 fine = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(0, 0, 0, 10, 10, 10)), EdgeVertices = 43 }.Generate().MakeDMesh(); new MergeCoincidentEdges(fine).Apply(); DMesh3 ball = Ball(3, 6); MeshTransforms.Translate(ball, new Vector3d(9, 5, 5)); DMesh3 input = And(fine, ball); Assert.True(input.TriangleCount > 20000); MeshEnvelopeTetrahedralization t = Tets(input); AssertGood(t, input);
            Assert.InRange(t.Counts["surface_triangles"], 100, 6000); Assert.InRange(t.Result.Tets.Count, 500, 30000); Assert.Equal(TetMeshFidelity.TopologyResult.Same, t.Fidelity.SolidTopology);
        }

        [Fact]
        public void FlatTets_HaveTheirOwnStatus()
        {
            // a vertex of the inside is moved close to a face of its tets
            DMesh3 input = Box(0, 0, 0, 10, 10, 10); MeshEnvelopeTetrahedralization t = Tets(input, x => x.TamperForTest = r => {
                var border = new HashSet<int>(r.BoundaryTriangles.SelectMany(b => new[] { b.a, b.b, b.c })); int v = Enumerable.Range(0, r.Vertices.Count).First(i => !border.Contains(i)); int tet = r.Tets.FindIndex(i => i.a == v || i.b == v || i.c == v || i.d == v);
                Index4i c = r.Tets[tet]; Vector3d middle = Vector3d.Zero; for (int k = 0; k < 4; ++k) if (c[k] != v) middle += r.Vertices[c[k]] / 3; r.Vertices[v] = Vector3d.Lerp(middle, r.Vertices[v], 0.003); return r; });
            Assert.Equal(TetStatus.TetsTooFlat, t.Status); Assert.Contains("smallest dihedral angle 0.", t.Error); Assert.NotNull(t.Result); Assert.True(t.Quality.MinDihedral.Worst < 1); Assert.Equal(1, t.Counts["tries"]);
            t.TamperForTest = r => new TetMesh3 { Vertices = r.Vertices, Tets = r.Tets.Select(i => new Index4i(i.b, i.a, i.c, i.d)).ToList(), BoundaryTriangles = r.BoundaryTriangles }; Assert.False(t.Compute()); Assert.Equal(TetStatus.SurfaceNotKept, t.Status); Assert.Contains("not valid", t.Error); Assert.Null(t.Result);
        }

        [Fact]
        public void TheQueue_GivesTheSmallestKeyThenTheSmallestOrder_HoweverItWasFilled()
        {
            var random = new Random(5); var q = new EnvelopeQueue(); var left = new List<(double key, int order, int item)>();
            for (int i = 0; i < 4000; ++i) {
                if (left.Count == 0 || random.Next(5) > 1) { var e = ((double)random.Next(60), i, random.Next()); left.Add(e); q.Enqueue(e.Item3, e.Item1, e.Item2); }
                else { var least = left.OrderBy(e => e.key).ThenBy(e => e.order).First(); left.Remove(least); Assert.True(q.TryDequeue(out int item, out double key)); Assert.Equal((least.item, least.key), (item, key)); }
            }
            foreach (var e in left.OrderBy(e => e.key).ThenBy(e => e.order)) { Assert.True(q.TryDequeue(out int item, out _)); Assert.Equal(e.item, item); }
            Assert.False(q.TryDequeue(out _, out _));
        }

        [Fact]
        public void TheCubeRootAndTheEnergy_AreRight()
        {
            var random = new Random(7); for (int i = 0; i < 2000; ++i) { double x = Math.Pow(10, 600 * random.NextDouble() - 299); Assert.InRange(EnvelopeTetImprover.Cbrt(x) / Math.Pow(x, 1.0 / 3), 1 - 1e-13, 1 + 1e-13); }
            Vector3d a = new Vector3d(1, 1, 1), b = new Vector3d(1, -1, -1), c = new Vector3d(-1, 1, -1), d = new Vector3d(-1, -1, 1); if (EnvelopeTetComplex.Vol6(a, b, c, d) < 0) (a, b) = (b, a);
            Assert.Equal(3, EnvelopeTetImprover.Energy(a, b, c, d), 12); Assert.True(EnvelopeTetImprover.Energy(2 * a, b, c, d) > 3.1); Assert.Equal(1e100, EnvelopeTetImprover.Energy(b, a, c, d));
        }

        static DMesh3 Scaled(DMesh3 src, double factor)
        {
            var m = new DMesh3(src, true);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) * factor);
            return m;
        }

        // Closed Klein bottle (non-orientable, 0 boundary edges, before > 0 and after > 0)
        static DMesh3 KleinBottle(int n = 8)
        {
            var m = new DMesh3();
            var vid = new int[n, n];
            for (int i = 0; i < n; ++i) {
                double u = 2.0 * Math.PI * i / n;
                double cu = Math.Cos(u), su = Math.Sin(u), cu2 = Math.Cos(u / 2.0), su2 = Math.Sin(u / 2.0);
                for (int j = 0; j < n; ++j) {
                    double v = 2.0 * Math.PI * j / n;
                    double r = 2.0 + cu2 * Math.Sin(v) - su2 * Math.Sin(2.0 * v);
                    vid[i, j] = m.AppendVertex(new Vector3d(r * cu, r * su, su2 * Math.Sin(v) + cu2 * Math.Sin(2.0 * v)));
                }
            }
            for (int i = 0; i < n; ++i) {
                int i1 = (i + 1) % n;
                for (int j = 0; j < n; ++j) {
                    int j1 = (j + 1) % n;
                    // Twist at u seam: v -> (n - v) % n
                    int a = vid[i, j];
                    int b = vid[i, j1];
                    int c = (i == n - 1) ? vid[i1, (n - j1) % n] : vid[i1, j1];
                    int d = (i == n - 1) ? vid[i1, (n - j) % n] : vid[i1, j];
                    m.AppendTriangle(a, d, c);
                    m.AppendTriangle(a, c, b);
                }
            }
            return m;
        }

        static DMesh3 ZeroVolumeClosedBox(double x0, double y0, double x1, double y1, double z)
        {
            DMesh3 b = Box(x0, y0, z - 1.0, x1, y1, z + 1.0);
            foreach (int v in b.VertexIndices()) {
                Vector3d p = b.GetVertex(v);
                b.SetVertex(v, new Vector3d(p.x, p.y, z));
            }
            return b;
        }

        static int ShellCount(TetMesh3 tets)
        {
            var cc = new MeshConnectedComponents(tets.ToSurfaceMesh());
            cc.FindConnectedT();
            return cc.Count;
        }

        // #4695: outer 7/12 turned with outward inner box is identical triangle-for-triangle to a hollow box stored inside out
        // with 5/12 turned, so every route (envelope, Automatic, AlphaWrap, SurfaceTolerance) and fidelity judge must refuse it.
        [Fact]
        public void TwoBoxes_AmbiguousOuterMajorityReversed_IsRefusedOnAllRoutesAndJudges()
        {
            DMesh3 input = And(FirstTurned(Box(0, 0, 0, 2, 2, 2), 7), Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5));

            MeshEnvelopeTetrahedralization env = Tets(input);
            Assert.Equal(TetStatus.InputNotSupported, env.Status);
            Assert.Null(env.Result);
            Assert.Contains("contains", env.Error);
            Assert.Contains("MeshRepairOrientation", env.Error);
            Assert.Contains("then check the direction: a solid faces outward, the wall of a hollow space inward", env.Error);

            var auto = new MeshTetrahedralization(input) { MaxThreads = 2 };
            Assert.False(auto.Compute());
            Assert.Equal(TetStatus.InputNotSupported, auto.Status);
            Assert.Null(auto.Result);
            Assert.False(auto.Counts.ContainsKey("envelope_fallback"));
            Assert.Contains("contains", auto.Error);
            Assert.Contains("MeshRepairOrientation", auto.Error);

            var wrap = new MeshTetrahedralization(input) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, MaxThreads = 2 };
            Assert.False(wrap.Compute());
            Assert.Equal(TetStatus.InputNotSupported, wrap.Status);
            Assert.Null(wrap.Result);
            Assert.Contains("contains", wrap.Error);
            Assert.Contains("MeshRepairOrientation", wrap.Error);
            Assert.DoesNotContain("apart", wrap.Error);
            Assert.DoesNotContain("InputNotFollowed", wrap.Error);

            var tol = new MeshTetrahedralization(input) { SurfaceTolerance = 0.001, MaxThreads = 2 };
            Assert.False(tol.Compute());
            Assert.Equal(TetStatus.InputNotSupported, tol.Status);
            Assert.Null(tol.Result);
            Assert.False(tol.Counts.ContainsKey("surface_tolerance_fallback"));
            Assert.Contains("contains", tol.Error);
            Assert.Contains("MeshRepairOrientation", tol.Error);
            Assert.DoesNotContain("apart", tol.Error);

            // Turned and translated stays refused
            DMesh3 moved = new DMesh3(input, true);
            MeshTransforms.Rotate(moved, new Vector3d(1, 1, 1), Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));
            MeshTransforms.Translate(moved, new Vector3d(12.5, -7.25, 3.75));
            MeshEnvelopeTetrahedralization envMoved = Tets(moved);
            Assert.Equal(TetStatus.InputNotSupported, envMoved.Status);
            Assert.Null(envMoved.Result);

            // Extreme scales (2^-330 and 2^330) stay refused
            foreach (double factor in new[] { ExactPoint3.ScaleB(1.0, -330), ExactPoint3.ScaleB(1.0, 330) }) {
                DMesh3 sc = Scaled(input, factor);
                DMesh3 o = MeshEnvelopeTetrahedralization.OrientClosedShells(sc, out _, out string refused);
                Assert.Null(o);
                Assert.NotNull(refused);
                Assert.Contains("contains", refused);
            }

            // Judges share the same refusal rule (SolidOf, SidesOf, MeasureVolumesExactly)
            Assert.True(TetMeshFidelity.SolidOf(input, null, out DMesh3 solid, out string why));
            Assert.Null(solid);
            Assert.NotNull(why);
            Assert.Contains("MeshRepairOrientation", why);

            DMesh3[] sides = TetMeshFidelity.SidesOf(input, null);
            Assert.NotNull(sides);
            Assert.Null(sides[0]);
            Assert.Null(sides[1]);

            DMesh3 cleanHollow = And(Box(0, 0, 0, 2, 2, 2), Turned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)));
            TetMesh3 hollowTets = Tets(cleanHollow).Result;
            var exact = new TetMeshFidelity();
            Assert.True(exact.MeasureVolumesExactly(hollowTets, input, null));
            Assert.True(double.IsNaN(exact.VolumeError));
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        public void HollowBoxStoredInsideOut_WithFewTurned_KeepsKnownVolume7(int flipped)
        {
            DMesh3 input = Turned(And(FirstTurned(Box(0, 0, 0, 2, 2, 2), flipped), Turned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5))));
            MeshEnvelopeTetrahedralization t = Tets(input);
            AssertGood(t, input);
            Assert.InRange(Volume(t.Result), 6.99, 7.01);
            Assert.Equal(2, ShellCount(t.Result));
            Assert.Equal(flipped, t.Counts["triangles_turned"]);
        }

        [Fact]
        public void CleanHollowBoxInsideOut_BesideDamagedSeparateBox_KeepsKnownVolume8()
        {
            DMesh3 hollowIn = Turned(And(Box(0, 0, 0, 2, 2, 2), Turned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5))));
            DMesh3 damaged = FirstTurned(Box(4, 0, 0, 5, 1, 1), 2);
            DMesh3 input = And(hollowIn, damaged);
            MeshEnvelopeTetrahedralization t = Tets(input);
            AssertGood(t, input);
            Assert.InRange(Volume(t.Result), 7.99, 8.01); // 7 + 1 = 8 (must NOT fill to 9)
            Assert.Equal(3, ShellCount(t.Result));
            Assert.Equal(2, t.Counts["triangles_turned"]);
        }

        [Fact]
        public void FourNestedShellsInsideOut_BesideDamagedSeparateBox_KeepsKnownVolume353()
        {
            DMesh3 nested = Turned(And(
                Box(0, 0, 0, 8, 8, 8),
                Turned(Box(1, 1, 1, 7, 7, 7)),
                Box(2, 2, 2, 6, 6, 6),
                Turned(Box(3, 3, 3, 5, 5, 5))));
            DMesh3 damaged = FirstTurned(Box(10, 0, 0, 11, 1, 1), 2);
            DMesh3 input = And(nested, damaged);
            MeshEnvelopeTetrahedralization t = Tets(input);
            AssertGood(t, input);
            Assert.InRange(Volume(t.Result), 351.0, 355.0); // 512 - 216 + 64 - 8 + 1 = 353 (must NOT be 513)
            Assert.Equal(5, ShellCount(t.Result));
        }

        [Fact]
        public void CavityPokingThroughWall_BesideDamagedSeparateBox_KeepsKnownVolume8()
        {
            DMesh3 outer = Box(0, 0, 0, 2, 2, 2);
            DMesh3 poking = Turned(Box(0.5, 0.5, 0.5, 2.5, 1.5, 1.5));
            DMesh3 damaged = FirstTurned(Box(4, 0, 0, 5, 1, 1), 2);
            DMesh3 input = And(outer, poking, damaged);
            MeshEnvelopeTetrahedralization t = Tets(input);
            AssertGood(t, input);
            Assert.InRange(Volume(t.Result), 7.95, 8.05); // (8 - 1.5) + 0.5 + 1 = 8.0 (must NOT be 9.5)
        }

        [Fact]
        public void InnerBall_WithOneTriangleTurned_SucceedsAsSolidAndAsCavity()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 8 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sphere, new Vector3d(2, 2, 2));
            DMesh3 outer = Box(0, 0, 0, 4, 4, 4);

            // As inner solid with 1 triangle turned
            DMesh3 asSolid = And(outer, FirstTurned(sphere, 1));
            MeshEnvelopeTetrahedralization envSolid = Tets(asSolid);
            AssertGood(envSolid, asSolid);
            Assert.InRange(Volume(envSolid.Result), 63.5, 64.5);

            var wrapSolid = new MeshTetrahedralization(asSolid) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, MaxThreads = 2 };
            Assert.True(wrapSolid.Compute(), wrapSolid.Error);
            Assert.InRange(Volume(wrapSolid.Result), 63.5, 67.0);

            var tolSolid = new MeshTetrahedralization(asSolid) { SurfaceTolerance = 0.001, MaxThreads = 2 };
            Assert.True(tolSolid.Compute(), tolSolid.Error);
            Assert.InRange(Volume(tolSolid.Result), 63.5, 67.0);

            // As inner cavity with 1 triangle turned
            DMesh3 asCavity = And(outer, FirstTurned(Turned(sphere), 1));
            MeshEnvelopeTetrahedralization envCavity = Tets(asCavity);
            AssertGood(envCavity, asCavity);
            Assert.InRange(Volume(envCavity.Result), 59.3, 60.3); // 64 - 4/3 * pi ~= 59.81
            Assert.Equal(2, ShellCount(envCavity.Result));
        }

        [Fact]
        public void InnerCavityStoredBeforeOuterShell_TestsAbsWindingBothDirections()
        {
            // Inner cavity stored BEFORE outer shell with 7/12 turned -> refused (kills missing Math.Abs on trees[i])
            DMesh3 cavFirstAmbig = And(Turned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)), FirstTurned(Box(0, 0, 0, 2, 2, 2), 7));
            MeshEnvelopeTetrahedralization tAmbig = Tets(cavFirstAmbig);
            Assert.Equal(TetStatus.InputNotSupported, tAmbig.Status);
            Assert.Contains("contains", tAmbig.Error);
            Assert.Null(tAmbig.Result);

            // Inner cavity stored BEFORE outer shell with 2/12 turned -> succeeds with volume 7
            DMesh3 cavFirstClear = And(Turned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)), FirstTurned(Box(0, 0, 0, 2, 2, 2), 2));
            MeshEnvelopeTetrahedralization tClear = Tets(cavFirstClear);
            AssertGood(tClear, cavFirstClear);
            Assert.InRange(Volume(tClear.Result), 6.99, 7.01);
            Assert.Equal(2, ShellCount(tClear.Result));

            // Ambiguous inner shell (5/12) inside clean outer shell stored inside out -> refused (kills missing Math.Abs on trees[j])
            DMesh3 innerAmbigInTurnedOuter = And(Turned(Box(0, 0, 0, 2, 2, 2)), FirstTurned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5), 5));
            MeshEnvelopeTetrahedralization tInner = Tets(innerAmbigInTurnedOuter);
            Assert.Equal(TetStatus.InputNotSupported, tInner.Status);
            Assert.Contains("lies inside", tInner.Error);
            Assert.Null(tInner.Result);
        }

        [Fact]
        public void CrossingAmbiguousShell_IsRefused()
        {
            DMesh3 crossing = And(FirstTurned(Box(0, 0, 0, 2, 2, 2), 5), Box(1, 0.2, 0.2, 3, 1.8, 1.8));
            MeshEnvelopeTetrahedralization t = Tets(crossing);
            Assert.Equal(TetStatus.InputNotSupported, t.Status);
            Assert.Contains("crosses", t.Error);
            Assert.Null(t.Result);
        }

        [Fact]
        public void OneThirdThreshold_AllowsExactlyOneThirdAndRefusesAbove()
        {
            // 4 of 12 equal-area triangles = exactly 1/3 -> allowed (takes majority = outward, volume 8)
            DMesh3 atOneThird = And(FirstTurned(Box(0, 0, 0, 2, 2, 2), 4), Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5));
            MeshEnvelopeTetrahedralization tAllow = Tets(atOneThird);
            AssertGood(tAllow, atOneThird);
            Assert.InRange(Volume(tAllow.Result), 7.99, 8.01);

            // 5 of 12 equal-area triangles = 5/12 > 1/3 -> refused
            DMesh3 aboveOneThird = And(FirstTurned(Box(0, 0, 0, 2, 2, 2), 5), Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5));
            MeshEnvelopeTetrahedralization tRefuse = Tets(aboveOneThird);
            Assert.Equal(TetStatus.InputNotSupported, tRefuse.Status);
            Assert.Contains("contains", tRefuse.Error);
        }

        [Fact]
        public void ZeroVolumeShellAndNonOrientableSurface_AreNotRefusedOrModified()
        {
            // Zero-volume shell inside ambiguous outer box: signs[j] == 0 skip
            DMesh3 zeroInside = And(FirstTurned(Box(0, 0, 0, 2, 2, 2), 5), ZeroVolumeClosedBox(0.5, 0.5, 1.5, 1.5, 1.0));
            DMesh3 o1 = MeshEnvelopeTetrahedralization.OrientClosedShells(zeroInside, out _, out string r1);
            Assert.NotNull(o1);
            Assert.Null(r1);

            // Ambiguous zero-volume shell inside clean outer box: turn 2 of its 4 nonzero-area triangles (50 % share) so it reaches signs[i] == 0 skip
            DMesh3 zeroShell = ZeroVolumeClosedBox(0.5, 0.5, 1.5, 1.5, 1.0);
            var nonzeroArea = zeroShell.TriangleIndices().Where(t => zeroShell.GetTriArea(t) > 0).ToList();
            Assert.Equal(4, nonzeroArea.Count);
            zeroShell.ReverseTriOrientation(nonzeroArea[0]);
            zeroShell.ReverseTriOrientation(nonzeroArea[1]);
            DMesh3 zeroAmbig = And(Box(0, 0, 0, 2, 2, 2), zeroShell);
            DMesh3 o2 = MeshEnvelopeTetrahedralization.OrientClosedShells(zeroAmbig, out _, out string r2);
            Assert.NotNull(o2);
            Assert.Null(r2);

            // Non-orientable closed Klein bottle: after > 0 returns given untouched
            DMesh3 klein = KleinBottle(8);
            Assert.True(klein.IsClosed());
            Assert.True(MeshRepairMetrics.InconsistentlyOrientedEdges(klein) > 0);
            DMesh3 ok = MeshEnvelopeTetrahedralization.OrientClosedShells(klein, out long turned, out string r3);
            Assert.Same(klein, ok);
            Assert.Equal(0, turned);
            Assert.Null(r3);
        }

        static DMesh3 GridBox(double x0, double y0, double z0, double x1, double y1, double z1, int cellsPerEdge)
        {
            DMesh3 m = new GridBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)),
                EdgeVertices = cellsPerEdge + 1
            }.Generate().MakeDMesh();
            Assert.True(m.IsClosed());
            return m;
        }

        [Fact]
        public void MajorityAreaOverridesLargestPatch_KeepsSolidAndHollowVolumes()
        {
            // 2x2x2 grid box with 16 cells per edge: turning cell rows/columns 3 and 10 forms one connected net (720/3072 = 23.4 % area),
            // splitting the unturned 76.6 % into smaller patches so OrientComponents seeds on the turned net and majority-area must flip back.
            DMesh3 netBox = GridBox(0, 0, 0, 2, 2, 2, 16);
            int netCount = 0;
            foreach (int tid in netBox.TriangleIndices()) {
                Vector3d c = netBox.GetTriCentroid(tid);
                int ix = (int)Math.Floor(c.x * 8.0);
                int iy = (int)Math.Floor(c.y * 8.0);
                int iz = (int)Math.Floor(c.z * 8.0);
                if (ix == 3 || ix == 10 || iy == 3 || iy == 10 || iz == 3 || iz == 10) {
                    netBox.ReverseTriOrientation(tid);
                    netCount++;
                }
            }
            Assert.Equal(720, netCount);

            // Inner solid box: volume 8 (mutant without majority flip gives 7)
            DMesh3 withSolid = And(netBox, Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5));
            MeshEnvelopeTetrahedralization tSolid = Tets(withSolid);
            AssertGood(tSolid, withSolid);
            Assert.InRange(Volume(tSolid.Result), 7.99, 8.01);
            Assert.Equal(1, ShellCount(tSolid.Result));
            Assert.Equal(720, tSolid.Counts["triangles_turned"]);

            // Inner hollow box: volume 7 (mutant without majority flip gives 8)
            DMesh3 withHollow = And(netBox, Turned(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)));
            MeshEnvelopeTetrahedralization tHollow = Tets(withHollow);
            AssertGood(tHollow, withHollow);
            Assert.InRange(Volume(tHollow.Result), 6.99, 7.01);
            Assert.Equal(2, ShellCount(tHollow.Result));
            Assert.Equal(720, tHollow.Counts["triangles_turned"]);
        }

        [Fact]
        public void OneThirdThreshold_RefusesThirtySixPercentShare()
        {
            // 10 cells per edge = 1200 equal-area triangles; 432 turned = 36 % (> 1/3, kills changing 3.0 to 2.6)
            DMesh3 outer = FirstTurned(GridBox(0, 0, 0, 2, 2, 2, 10), 432);
            DMesh3 input = And(outer, Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5));
            MeshEnvelopeTetrahedralization t = Tets(input);
            Assert.Equal(TetStatus.InputNotSupported, t.Status);
            Assert.Null(t.Result);
            Assert.Contains("contains", t.Error);
            Assert.Contains("36 %", t.Error);
        }

        [Fact]
        public void ConsistentInputs_AreUntouched_AndDisjointAmbiguousShellUsesMajority()
        {
            // Fast path returns exact reference untouched (bit-identical) and omits triangles_turned in Counts
            foreach (string name in new[] { "hollow box", "inside out", "two that cross" }) {
                DMesh3 m = Shapes[name].mesh();
                DMesh3 o = MeshEnvelopeTetrahedralization.OrientClosedShells(m, out long turned, out string refused);
                Assert.Same(m, o);
                Assert.Equal(0, turned);
                Assert.Null(refused);
            }
            MeshEnvelopeTetrahedralization cleanRun = Tets(Shapes["hollow box"].mesh());
            Assert.False(cleanRun.Counts.ContainsKey("triangles_turned"));

            // Disjoint ambiguous box (7/12 turned) beside clean inside-out box -> allowed, clean box kept, volume = 8 + 1 = 9
            DMesh3 disjoint = And(FirstTurned(Box(0, 0, 0, 2, 2, 2), 7), Turned(Box(4, 0, 0, 5, 1, 1)));
            MeshEnvelopeTetrahedralization t = Tets(disjoint);
            AssertGood(t, disjoint);
            Assert.InRange(Volume(t.Result), 8.99, 9.01);
            Assert.Equal(2, ShellCount(t.Result));
        }
    }
}
