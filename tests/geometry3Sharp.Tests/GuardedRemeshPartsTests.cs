using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3329: a closed part smaller than the target edge length collapses (a small ball next to a box, at the edge length that suits the box);
    /// GuardedRemesh with redoCollapsedParts gives that part a finer target.
    /// </summary>
    public class GuardedRemeshPartsTests
    {
        const double BallRadius = 0.2, Edge = 0.6;

        static DMesh3 Ball(double radius, int n)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            if (MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x < 0) m.ReverseOrientation();
            return m;
        }

        static DMesh3 BoxAndBall()
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            DMesh3 ball = Ball(BallRadius, 6);
            MeshTransforms.Translate(ball, new Vector3d(3, 0, 0));
            new MeshEditor(box).AppendMesh(ball);
            return box;
        }

        static Func<DMesh3, Remesher> Make(DMesh3 input, double edge) => m => {
            var r = new Remesher(m) { SmoothSpeedT = 0.5, KeepNarrowGaps = false };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(edge);
            return r;
        };

        static readonly Action<Remesher> Passes = r => { for (int i = 0; i < 8; i++) r.BasicRemeshPass(); };

        // the volume of the part of the result near the ball's centre (x > 2)
        static double BallVolume(DMesh3 m)
        {
            var c = new MeshConnectedComponents(m);
            c.FindConnectedT();
            double v = 0;
            foreach (var k in c.Components)
                if (m.GetTriCentroid(k.Indices[0]).x > 2)
                    v += MeshMeasurements.VolumeArea(m, k.Indices, m.GetVertex).x;
            return v;
        }

        static double InputBallVolume => BallVolume(BoxAndBall());

        static DMesh3 Remesh(DMesh3 input, double edge, bool redo, out GuardedRemeshReport report)
        {
            var m = new DMesh3(input);
            GuardedRemesh.Run(m, Make(input, edge), Passes, 0, GuardedRemesh.DefaultMaxRerunWork, redo, out long _, out report);
            return m;
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Fact]
        public void SmallBall_CollapsesWithoutTheOption_AndIsKeptWithIt()
        {
            DMesh3 input = BoxAndBall();
            DMesh3 off = Remesh(input, Edge, false, out GuardedRemeshReport offReport);
            Assert.True(BallVolume(off) < 0.5 * InputBallVolume, "the fixture must collapse the ball (known gain)");
            Assert.Equal(0, offReport.CollapsedParts);
            DMesh3 on = Remesh(input, Edge, true, out GuardedRemeshReport report);
            Assert.True(BallVolume(on) >= 0.5 * InputBallVolume);
            Assert.Equal(0, report.CollapsedParts);
            Assert.True(report.PartRedoRounds >= 1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on, true));
        }

        [Fact]
        public void WithoutACollapsedPart_TheResultIsTheSameAsWithoutTheOption()
        {
            DMesh3 input = BoxAndBall();
            Assert.Equal("", Invariance.Difference(Remesh(input, 0.1, false, out _), Remesh(input, 0.1, true, out GuardedRemeshReport report)));
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
        }

        // only closed parts are checked: the same ball with a hole has no volume to keep
        [Fact]
        public void OpenPart_IsNotChecked()
        {
            DMesh3 input = BoxAndBall();
            foreach (int t in input.TriangleIndices())
                if (input.GetTriCentroid(t).x > 2) { input.RemoveTriangle(t); break; }
            DMesh3 m = Remesh(input, Edge, true, out GuardedRemeshReport report);
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
            Assert.Equal("", Invariance.Difference(Remesh(input, Edge, false, out _), m));
        }

        // a finer run that cannot keep the part (the passes ignore its edge length) replaces nothing, and the report says what is lost
        [Fact]
        public void PartThatStaysCollapsed_IsReported_AndTheFirstResultStays()
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            Action<Remesher> run = r => { r.PartEdgeLength = null; Passes(r); };
            GuardedRemesh.Run(m, Make(input, Edge), run, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(1, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
            Assert.Equal("", Invariance.Difference(Remesh(input, Edge, false, out _), m));
        }

        // a finer run that keeps the part but breaks something else is not taken
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FinerRunThatIsWorse_IsNotTaken(bool crossing)
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            Func<DMesh3, Remesher> make = Make(input, Edge);
            Action<Remesher> run = r => {
                bool finer = r.PartEdgeLength != null;
                Passes(r);
                if (!finer) return;
                if (crossing) {
                    DMesh3 extra = Ball(BallRadius, 4);
                    MeshTransforms.Translate(extra, new Vector3d(3.1, 0, 0));
                    new MeshEditor(r.Mesh).AppendMesh(extra);
                } else
                    r.Mesh.ReverseTriOrientation(0);
            };
            GuardedRemesh.Run(m, make, run, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(1, report.CollapsedParts);
            Assert.Equal("", Invariance.Difference(Remesh(input, Edge, false, out _), m));
        }

        [Fact]
        public void TheFieldOfMakeIsKept()
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            Func<DMesh3, Remesher> make = x => { var r = Make(input, Edge)(x); r.TargetEdgeLengthF = p => p.x < 2 ? 0.2 : double.NaN; return r; };
            GuardedRemesh.Run(m, make, Passes, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(0, report.CollapsedParts);
            // the box (x < 2) keeps its own finer edge length: more triangles than at Edge alone
            Assert.True(m.TriangleCount > Remesh(input, Edge, true, out _).TriangleCount + 100);
        }

        // Run with the option, with a hook that sees each finer run (1, 2, 3) after its passes
        static DMesh3 RunWithHook(DMesh3 input, Action<Remesher, int> after, out GuardedRemeshReport report, Action<Remesher> first = null)
        {
            var m = new DMesh3(input);
            int finer = 0;
            GuardedRemesh.Run(m, Make(input, Edge), r => {
                Passes(r);
                if (r.PartEdgeLength != null) after(r, ++finer);
                else first?.Invoke(r);
            }, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out report);
            return m;
        }

        [Theory]
        [InlineData(3)]        // in the first run
        [InlineData(11)]       // in the first finer run
        public void Cancelled_KeepsTheResultOfTheFirstRun(int atPass)
        {
            DMesh3 input = BoxAndBall();
            int made = 0;
            DMesh3 remesh(bool redo, out GuardedRemeshReport report) {
                int passes = 0;
                made = 0;
                var progress = new ProgressCancel(() => passes >= atPass);
                var m = new DMesh3(input);
                GuardedRemesh.Run(m, x => { made++; Remesher r = Make(input, Edge)(x); r.Progress = progress; return r; },
                    r => { for (int i = 0; i < 8; i++) { r.BasicRemeshPass(); passes++; } }, 0, GuardedRemesh.DefaultMaxRerunWork, redo, out long _, out report);
                return m;
            }
            DMesh3 off = remesh(false, out _);
            int madeOff = made;
            DMesh3 on = remesh(true, out GuardedRemeshReport report2);
            if (atPass <= 8) Assert.Equal(madeOff, made);       // (cancelled during the first run: no further one is started)
            Assert.NotEqual("", Invariance.Difference(input, on));
            Assert.Equal("", Invariance.Difference(off, on));
            Assert.Equal(0, report2.PartRedoRounds);
        }

        // two shells at a distance far below the edge length: the nearest input triangle is often one of the other shell, but each keeps its volume
        [Theory]
        [InlineData(0.002, 0.2)]
        [InlineData(0.01, 0.4)]
        public void ThinShells_KeepTheirVolumes_AndAreNotRedone(double wall, double edge)
        {
            DMesh3 input = Ball(1, 12), inner = Ball(1 - wall, 12);
            inner.ReverseOrientation();
            new MeshEditor(input).AppendMesh(inner);
            DMesh3 on = Remesh(input, edge, true, out GuardedRemeshReport report);
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
            Assert.Equal("", Invariance.Difference(Remesh(input, edge, false, out _), on));
        }

        // 3 volume / area of a flat plate is about its thickness: as edge length that gave 114038 triangles for 300, and a hundred times more at a tenth of the thickness
        [Theory]
        [InlineData(0.01)]
        [InlineData(0.001)]
        public void FlatPlate_GetsNoMoreTrianglesThanTheLimit(double half)
        {
            DMesh3 input = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, half)), EdgeVertices = 4 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            var m = new DMesh3(input);
            Func<DMesh3, Remesher> make = x => {
                var r = new Remesher(x) { SmoothSpeedT = 0.5, KeepNarrowGaps = false };
                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                r.SetTargetEdgeLength(Edge);
                return r;
            };
            int most = 0;
            GuardedRemesh.Run(m, make, r => { Passes(r); if (r.PartEdgeLength != null) most = Math.Max(most, r.Mesh.TriangleCount); }, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.True(most > 0, "the plate must collapse first");
            Assert.InRange(most, 100, 3 * 4 * input.TriangleCount);
            // the first round is at the limit already: no further one with the same edge length
            int rounds = 0;
            GuardedRemesh.Run(new DMesh3(input), make, r => {
                if (r.PartEdgeLength != null && r.PreventSelfIntersections == false) rounds++;
                r.PartEdgeLength = null;
                Passes(r);
            }, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out report);
            Assert.Equal(1, report.CollapsedParts);
            Assert.Equal(1, rounds);
        }

        // a ball that hangs on a corner of the box by one shared vertex: the vertex is of no part, so the finer target of the ball does not spread into the box
        [Fact]
        public void PartsThatShareAVertex_KeepTheirOwnTargets()
        {
            DMesh3 input = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            DMesh3 ball = Ball(BallRadius, 6);
            MeshTransforms.Translate(ball, Vector3d.One * (1 + BallRadius / Math.Sqrt(3)));
            int shared = -1;
            var map = new int[ball.MaxVertexID];
            foreach (int v in ball.VertexIndices()) {
                int near = input.VertexIndices().Where(w => input.GetVertex(w).Distance(ball.GetVertex(v)) < 1e-9).DefaultIfEmpty(-1).First();
                if (near >= 0) shared = near;
                map[v] = near >= 0 ? near : input.AppendVertex(ball.GetVertex(v));
            }
            foreach (int t in ball.TriangleIndices()) {
                Index3i v = ball.GetTriangle(t);
                Assert.True(input.AppendTriangle(map[v.a], map[v.b], map[v.c]) >= 0);
            }
            Assert.True(shared >= 0 && input.IsBowtieVertex(shared));
            int boxTriangles(DMesh3 m) => m.TriangleIndices().Count(t => m.GetTriCentroid(t).x + m.GetTriCentroid(t).y + m.GetTriCentroid(t).z < 3);
            DMesh3 off = Remesh(input, Edge, false, out _), on = Remesh(input, Edge, true, out GuardedRemeshReport report);
            Assert.True(report.PartRedoRounds > 0);
            Assert.Equal(0, report.CollapsedParts);
            Assert.InRange(boxTriangles(on), boxTriangles(off) - 10, boxTriangles(off) + 10);
        }

        // a split beside a shared vertex: the new vertex is of the part of the other end
        [Fact]
        public void SplitOfAnEdgeAtASharedVertex_GivesThePartOfTheOtherEnd()
        {
            var m = new DMesh3();
            int shared = m.AppendVertex(Vector3d.Zero);
            for (int side = -1; side <= 1; side += 2) {
                int a = m.AppendVertex(new Vector3d(side, 0, 0)), b = m.AppendVertex(new Vector3d(side, 1, 0)), c = m.AppendVertex(new Vector3d(side, 0, 1));
                m.AppendTriangle(shared, a, b); m.AppendTriangle(shared, b, c); m.AppendTriangle(shared, c, a); m.AppendTriangle(a, c, b);
            }
            var r = new Remesher(m) { EnableCollapses = false, EnableFlips = false, EnableSmoothing = false, PartEdgeLength = new[] { 0.3, 0.3 }, KeepNarrowGaps = false };
            r.PartOfVertex = new[] { -1, 0, 0, 0, 1, 1, 1 };
            r.SetTargetEdgeLength(0.3);
            for (int k = 0; k < 3; ++k) r.BasicRemeshPass();
            Assert.True(m.VertexCount > 30);
            foreach (int v in m.VertexIndices())
                Assert.Equal(v == shared ? -1 : m.GetVertex(v).x < 0 ? 0 : 1, r.PartOfVertex[v]);
        }

        // every vertex of the tetrahedron in the middle is shared with the one on that corner: nothing of the result can be told to be it, so it is not checked
        [Fact]
        public void PartWithoutAVertexOfItsOwn_IsNotReported()
        {
            var m = new DMesh3();
            Vector3d[] p = { new Vector3d(1, 1, 1), new Vector3d(-1, -1, 1), new Vector3d(-1, 1, -1), new Vector3d(1, -1, -1) };
            foreach (Vector3d q in p) m.AppendVertex(q);
            void tet(int a, int b, int c, int d) { m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); m.AppendTriangle(c, a, d); }
            tet(0, 1, 2, 3);
            for (int k = 0; k < 4; ++k) {
                var n = Enumerable.Range(0, 4).Select(j => j == k ? k : m.AppendVertex(2 * p[k] - p[j])).ToArray();
                tet(n[1], n[0], n[2], n[3]);
            }
            Assert.True(m.IsClosed());
            Remesh(m, 0.8, true, out GuardedRemeshReport report);
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
        }

        // a sheet with two sides is closed and has no volume: what is computed is rounding noise, whose sign and size depend on the rotation. It is no part that
        // can lose half its volume
        [Theory]
        [InlineData(0, 0)]
        [InlineData(17, 0)]
        [InlineData(33, 0)]
        [InlineData(71, 0)]
        [InlineData(33, 1e10)]         // (measured from the origin, the noise is above the threshold there)
        public void SheetWithTwoSides_IsNoPart_InAnyRotation(double degrees, double offset)
        {
            DMesh3 input = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(input).Apply();
            DMesh3 sheet = Ball(1, 12);
            var turn = new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees);
            foreach (int v in sheet.VertexIndices()) {
                Vector3d q = sheet.GetVertex(v);
                sheet.SetVertex(v, turn * new Vector3d(q.x, q.y, 0) + new Vector3d(5, 1, 2));
            }
            new MeshEditor(input).AppendMesh(sheet);
            MeshTransforms.Translate(input, new Vector3d(offset, -offset, offset));
            DMesh3 off = Remesh(input, 0.4, false, out _), on = Remesh(input, 0.4, true, out GuardedRemeshReport report);
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
            Assert.Equal("", Invariance.Difference(off, on));
        }

        // the first finer run separates two parts that crossed and is taken; the next one, in which they cross again, is not (compared with the result that is
        // kept, not with the first one)
        [Fact]
        public void CrossingThatAFinerRunRemoved_DoesNotComeBack()
        {
            DMesh3 input = BoxAndBall(), second = Ball(BallRadius, 6);
            MeshTransforms.Translate(second, new Vector3d(-3, 0, 0));
            new MeshEditor(input).AppendMesh(second);
            foreach (double x in new[] { 0, 1.4 }) {
                DMesh3 b = Ball(1, 6);
                MeshTransforms.Translate(b, new Vector3d(x, 0, 9));
                new MeshEditor(input).AppendMesh(b);
            }
            Assert.True(MeshRepairMetrics.SelfIntersections(input) > 0);
            int runs = 0;
            DMesh3 on = RunWithHook(input, (r, k) => {
                runs = k;
                if (k > 1) return;
                foreach (int v in r.Mesh.VertexIndices()) {
                    Vector3d q = r.Mesh.GetVertex(v);
                    if (q.z > 5 && r.PartOfVertex[v] == 4) r.Mesh.SetVertex(v, q + new Vector3d(0.6, 0, 0));
                    if (q.x < -2) r.Mesh.SetVertex(v, new Vector3d(-3, 0, 0) + 0.5 * (q - new Vector3d(-3, 0, 0)));     // (still collapsed, so there is a next round)
                }
            }, out GuardedRemeshReport report);
            Assert.True(runs > 1);
            Assert.Equal(1, report.PartRedoRounds);
            Assert.Equal(1, report.CollapsedParts);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(on));
        }

        // two small balls collapse, a large one does not; the finer run keeps both but shrinks the large one below half its volume,
        // by less than the distance that alone would make it a worse result
        [Fact]
        public void FinerRunThatLosesAnotherPart_IsNotTaken()
        {
            DMesh3 input = BoxAndBall(), second = Ball(BallRadius, 6), large = Ball(1, 8);
            MeshTransforms.Translate(second, new Vector3d(-3, 0, 0));
            MeshTransforms.Translate(large, new Vector3d(0, 0, 9));
            new MeshEditor(input).AppendMesh(second);
            new MeshEditor(input).AppendMesh(large);
            DMesh3 off = Remesh(input, Edge, false, out _);
            DMesh3 on = RunWithHook(input, (r, k) => {
                var center = new Vector3d(0, 0, 9);
                foreach (int v in r.Mesh.VertexIndices())
                    if (r.Mesh.GetVertex(v).z > 5) r.Mesh.SetVertex(v, center + 0.75 * (r.Mesh.GetVertex(v) - center));
            }, out GuardedRemeshReport report);
            Assert.Equal(2, report.CollapsedParts);
            Assert.Equal(0, report.PartRedoRounds);
            Assert.Equal("", Invariance.Difference(off, on));
        }

        // the first finer run is worse and refused: the part is still open, and the next round (finer again) is taken
        [Fact]
        public void RefusedFinerRun_IsFollowedByTheNextRound_WithHalfTheEdgeLength()
        {
            DMesh3 input = BoxAndBall();
            double radius = 3 * InputBallVolume / BallArea(input);
            var limits = new List<double>();
            DMesh3 on = RunWithHook(input, (r, k) => { limits.Add(r.PartEdgeLength.Min()); if (k == 1) r.Mesh.ReverseTriOrientation(0); }, out GuardedRemeshReport report);
            Assert.Equal(2, limits.Count);
            Assert.Equal(1, report.PartRedoRounds);
            Assert.Equal(0, report.CollapsedParts);
            Assert.Equal(Math.Min(Edge / 2, radius), limits[0], 12);
            Assert.Equal(limits[0] / 2, limits[1], 12);
            Assert.True(BallVolume(on) >= 0.5 * InputBallVolume);
            // three rounds at most
            limits.Clear();
            RunWithHook(input, (r, k) => { limits.Add(r.PartEdgeLength.Min()); r.Mesh.ReverseTriOrientation(0); }, out report);
            Assert.Equal(3, limits.Count);
            Assert.Equal(1, report.CollapsedParts);
        }

        static double BallArea(DMesh3 m) => m.TriangleIndices().Where(t => m.GetTriCentroid(t).x > 2).Sum(t => m.GetTriArea(t));

        // where the first result has crossings already, a finer one with crossings elsewhere is refused, one with crossings of the same parts is taken
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CrossingsOfTheFirstResult_MayStay_ButNoneElsewhere(bool more)
        {
            DMesh3 input = BoxAndBall();
            void cross(DMesh3 m, int n) {
                for (int i = 0; i < n; ++i)
                    foreach (double x in new[] { 0, 0.3 }) {
                        DMesh3 b = Ball(1, 4);
                        MeshTransforms.Translate(b, new Vector3d(x, 0, 9 + 5 * i));
                        new MeshEditor(m).AppendMesh(b);
                    }
            }
            cross(input, 1);
            RunWithHook(input, (r, k) => { if (more) cross(r.Mesh, 3); }, out GuardedRemeshReport report);
            Assert.Equal(more ? 1 : 0, report.CollapsedParts);
            Assert.Equal(more ? 0 : 1, report.PartRedoRounds);
        }

        // half the volume is the limit: the first run scales the ball to 0.45 or 0.55 of its volume
        [Theory]
        [InlineData(0.45, 1)]
        [InlineData(0.55, 0)]
        public void PartBelowHalfItsVolume_CountsAsCollapsed(double share, int collapsed)
        {
            DMesh3 input = BoxAndBall(), m = new DMesh3(input);
            GuardedRemesh.Run(m, Make(input, Edge), r => {
                foreach (int v in r.Mesh.VertexIndices())
                    if (r.Mesh.GetVertex(v).x > 2) r.Mesh.SetVertex(v, new Vector3d(3, 0, 0) + Math.Pow(share, 1 / 3.0) * (r.Mesh.GetVertex(v) - new Vector3d(3, 0, 0)));
            }, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(collapsed, report.CollapsedParts);
        }

        // status, work and counters are those of the finer run that is kept: here one that needs the guard
        [Fact]
        public void StatusAndWork_AreThoseOfTheKeptRun()
        {
            DMesh3 input = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3), ball = Ball(BallRadius, 6);
            MeshTransforms.Translate(ball, new Vector3d(4, 0, 0));
            new MeshEditor(input).AppendMesh(ball);
            var m = new DMesh3(input);
            var made = new List<Remesher>();
            GuardedRemeshStatus status = GuardedRemesh.Run(m, x => { Remesher r = Make(input, 0.8)(x); made.Add(r); return r; }, r => { for (int i = 0; i < 20; i++) r.BasicRemeshPass(); },
                0, GuardedRemesh.DefaultMaxRerunWork, true, out long work, out GuardedRemeshReport report);
            Assert.True(report.PartRedoRounds > 0);
            Remesher last = made.Last();
            Assert.NotNull(last.PartEdgeLength);
            Assert.True(last.PreventSelfIntersections && made.First(r => r.PreventSelfIntersections).GuardWork != last.GuardWork);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, status);
            Assert.Equal(last.GuardWork, work);
            Assert.Equal(last.SelfIntersectionsRejected, report.SelfIntersectionsRejected);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
        }

        // the first run is clean, the finer one crosses at first and needs its guarded rerun
        [Fact]
        public void Status_IsThatOfTheKeptRun()
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            GuardedRemeshStatus status = GuardedRemesh.Run(m, Make(input, Edge), r => {
                Passes(r);
                if (r.PartEdgeLength != null && r.PreventSelfIntersections == false) {
                    DMesh3 extra = Ball(BallRadius, 4);
                    MeshTransforms.Translate(extra, new Vector3d(3.1, 0, 0));
                    new MeshEditor(r.Mesh).AppendMesh(extra);
                }
            }, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(1, report.PartRedoRounds);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, status);
        }

        // the guarded reruns of all finer runs (each refused here) share one budget
        [Fact]
        public void FinerRuns_ShareOneBudget()
        {
            DMesh3 input = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3), ball = Ball(BallRadius, 6);
            MeshTransforms.Translate(ball, new Vector3d(4, 0, 0));
            new MeshEditor(input).AppendMesh(ball);
            long[] works(long budget) {
                var made = new List<Remesher>();
                GuardedRemesh.Run(new DMesh3(input), x => { Remesher r = Make(input, 0.8)(x); made.Add(r); return r; }, r => {
                    for (int i = 0; i < 20; i++) r.BasicRemeshPass();
                    if (r.PartEdgeLength != null) r.Mesh.ReverseTriOrientation(r.Mesh.TriangleIndices().First());
                }, 0, budget, true, out long _, out GuardedRemeshReport _);
                return made.Where(r => r.PartEdgeLength != null && r.PreventSelfIntersections && r.GuardBoxes == null).Select(r => r.GuardWork).ToArray();
            }
            long[] free = works(GuardedRemesh.DefaultMaxRerunWork);
            Assert.Equal(3, free.Length);
            long budget2 = free[0] + free[1] / 2;
            long[] shared = works(budget2);
            Assert.Equal(2, shared.Length);         // (the second one used up the rest: no third)
            Assert.Equal(free[0], shared[0]);
            Assert.InRange(shared.Sum(), budget2, budget2 + free[1] / 4);
        }

        // a pass that is undone (the ball turned inside out, or crossings in a checked pass) gives the vertices their parts back: its splits had
        // put ids of the dense ball, freed by its collapses, on the coarse box
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void UndonePass_GivesThePartsBack(bool crossing)
        {
            DMesh3 m = Ball(1, 16), box = new GridBox3Generator { Box = new Box3d(new Vector3d(9, 0, 0), new Vector3d(3, 3, 3)), EdgeVertices = 3 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            new MeshEditor(m).AppendMesh(box);
            int[] parts() => m.VertexIndices().Select(v => m.GetVertex(v).x < 4 ? 0 : 1).ToArray();
            var r = new Remesher(m) { MinTriangleQuality = 0, PreventNormalFlips = false, SmoothSpeedT = 1, PreventSelfIntersections = crossing, CheckedPasses = crossing, KeepNarrowGaps = false };
            r.SetTargetEdgeLength(0.4);
            r.PartOfVertex = parts();
            var start = new DMesh3(m);
            int undone = 0;
            r.CustomSmoothF = (mesh, v, t) => {
                Vector3d p = mesh.GetVertex(v);
                if (p.x > 4) return p;
                undone++;
                return crossing ? p + new Vector3d(6, 0, 0) : new Vector3d(p.x, p.y, -p.z);
            };
            r.BasicRemeshPass();
            Assert.True(undone > 0);
            if (crossing) Assert.True(r.PassesRepeated > 0);
            else {      // (only the ball is given back, the box is remeshed)
                Assert.Equal(0, r.InvertingPassesRejected);
                Assert.Equal(1, r.InvertingPartsHeld);
                Assert.All(start.VertexIndices(), v => { if (start.GetVertex(v).x < 4) Assert.Equal(start.GetVertex(v), m.GetVertex(v)); });
                Assert.NotEqual("", Invariance.Difference(start, m));
            }
            foreach (int v in m.VertexIndices())
                Assert.Equal(m.GetVertex(v).x < 4 ? 0 : 1, r.PartOfVertex[v]);
        }

        // vertices that run adds are of no part: a large ball that it puts beside the mesh does not stand in for a small one that collapsed
        [Fact]
        public void PartAddedByRun_CountsForNoPart()
        {
            DMesh3 input = Ball(BallRadius, 6), box = new GridBox3Generator { Box = new Box3d(new Vector3d(-3, 0, 0), new Vector3d(1, 1, 1)), EdgeVertices = 6 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            new MeshEditor(input).AppendMesh(box);
            var m = new DMesh3(input);
            GuardedRemesh.Run(m, Make(input, Edge), r => {
                r.PartEdgeLength = null;
                Passes(r);
                DMesh3 extra = Ball(1, 12);
                MeshTransforms.Translate(extra, new Vector3d(0, 0, 9));
                new MeshEditor(r.Mesh).AppendMesh(extra);
            }, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.Equal(1, report.CollapsedParts);
        }

        [Fact]
        public void RemesherPro_KeepsTheSmallBallToo()
        {
            DMesh3 input = BoxAndBall();
            var m = new DMesh3(input);
            GuardedRemesh.Run(m, x => {
                var r = new RemesherPro(x) { SmoothSpeedT = 0.5, KeepNarrowGaps = false };
                r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
                r.SetTargetEdgeLength(Edge);
                return r;
            }, r => { for (int i = 0; i < 8; i++) ((RemesherPro)r).RemeshIteration(); }, 0, GuardedRemesh.DefaultMaxRerunWork, true, out long _, out GuardedRemeshReport report);
            Assert.True(report.PartRedoRounds > 0);
            Assert.Equal(0, report.CollapsedParts);
            Assert.True(BallVolume(m) >= 0.5 * InputBallVolume);
        }

        [Fact]
        public void RepeatedRunsAreBitIdentical_AndScaleInvariant()
        {
            DMesh3 input = BoxAndBall();
            DMesh3 a = Remesh(input, Edge, true, out _);
            Assert.Equal("", Invariance.Difference(a, Remesh(input, Edge, true, out _)));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 t = Invariance.Transformed(input, s);
                DMesh3 r = Remesh(t, s.ApplyLength(Edge), true, out GuardedRemeshReport report);
                Assert.Equal(0, report.CollapsedParts);
                DMesh3 back = Invariance.MappedBack(r, s);
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(a, back));
                Assert.True(BallVolume(back) >= 0.5 * InputBallVolume, s.Name);
            }
        }
    }
}
