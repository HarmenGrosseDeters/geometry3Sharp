using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Remesher.RejectInvertingPasses with several parts: a small thin part that turns inside out in every pass was the end of the remeshing of the whole
    /// mesh. Now only that part stays as it is (InvertingPartsHeld)
    /// </summary>
    public class RemesherHeldPartsTests
    {
        static DMesh3 Box(Vector3d center, double half, int n = 4)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, new Vector3d(half, half, half)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            Assert.True(m.IsClosed());
            return m;
        }

        // a ball at x = 20 (radius 1) and further parts at x < 15; the smoothing below turns the ball inside out in every pass
        static DMesh3 BallAnd(params DMesh3[] others)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, new Vector3d(20, 0, 0));
            foreach (DMesh3 o in others) new MeshEditor(m).AppendMesh(o);
            return m;
        }

        static Func<DMesh3, int, double, Vector3d> TurnsTheBall(double scale = 1) => (mesh, v, t) => {
            Vector3d p = mesh.GetVertex(v);
            return p.x > 15 * scale ? new Vector3d(p.x, p.y, -p.z) : MeshUtil.UniformSmooth(mesh, v, t);
        };

        static Remesher Make(DMesh3 m, bool pro, double edge = 0.5, bool parallel = false)
        {
            Remesher r = pro ? new RemesherPro(m) : new Remesher(m);
            r.SmoothSpeedT = 0.5;
            r.MinTriangleQuality = 0;
            r.PreventNormalFlips = false;
            r.EnableParallelSmooth = r.EnableParallelProjection = parallel;
            r.CustomSmoothF = TurnsTheBall();
            r.SetTargetEdgeLength(edge);
            return r;
        }

        static void Pass(Remesher r) { if (r is RemesherPro p) p.RemeshIteration(); else r.BasicRemeshPass(); }

        // vertices and triangles with x > 15 (they keep their ids while the part is held)
        static string Ball(DMesh3 m) => string.Join(" ", m.VertexIndices().Where(v => m.GetVertex(v).x > 15).Select(v => $"{v}:{m.GetVertex(v)}"))
            + string.Join(" ", m.TriangleIndices().Where(t => m.GetTriCentroid(t).x > 15).Select(t => m.GetTriangle(t)));

        static int Others(DMesh3 m) => m.TriangleIndices().Count(t => m.GetTriCentroid(t).x < 15);

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PartThatTurnsInsideOut_StaysAsItIs_TheOthersAreRemeshed(bool pro)
        {
            DMesh3 input = BallAnd(Box(Vector3d.Zero, 2)), m = new DMesh3(input), alone = Box(Vector3d.Zero, 2);
            Remesher r = Make(m, pro), a = Make(alone, pro);
            for (int k = 0; k < 6; ++k) {
                Pass(r); Pass(a);
                Assert.Equal(1, r.InvertingPartsHeld);
                Assert.Equal(0, r.InvertingPassesRejected);
                Assert.Equal(Ball(input), Ball(m));
            }
            Assert.True(Others(m) > 3 * Others(input));
            Assert.InRange(Others(m), 0.8 * alone.TriangleCount, 1.25 * alone.TriangleCount);     // (as the box alone; the edges are visited in another order)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(new Index2i(2, 0), Remesher.ClosedComponentSigns(m));
        }

        // nothing else to remesh: the pass is undone, as before
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void OnlyPart_PassIsUndone(bool pro)
        {
            DMesh3 input = BallAnd(), m = new DMesh3(input);
            Remesher r = Make(m, pro);
            for (int k = 1; k <= 3; ++k) {
                Pass(r);
                Assert.Equal(k, r.InvertingPassesRejected);
                Assert.Equal(0, r.InvertingPartsHeld);
                Assert.Equal("", Invariance.Difference(input, m));
            }
        }

        // an open part is a part too, and a part that turns later (or with another one) is held in addition
        [Fact]
        public void SecondPartLater_OpenRest()
        {
            DMesh3 open = Box(Vector3d.Zero, 2), second = Box(new Vector3d(8, 0, 0), 1);
            open.RemoveTriangle(0);
            DMesh3 m = BallAnd(second, open);
            Remesher r = Make(m, false);
            bool both = false;
            var turnsBall = TurnsTheBall();
            r.CustomSmoothF = (mesh, v, t) => {
                Vector3d p = mesh.GetVertex(v);
                return both && p.x > 5 && p.x < 15 ? new Vector3d(p.x, p.y, -p.z) : turnsBall(mesh, v, t);
            };
            Pass(r);
            Assert.Equal(1, r.InvertingPartsHeld);
            both = true;
            string ball = Ball(m);
            int triangles = m.TriangleIndices().Count(t => m.GetTriCentroid(t).x < 5);
            Pass(r); Pass(r);
            Assert.Equal(2, r.InvertingPartsHeld);
            Assert.Equal(0, r.InvertingPassesRejected);
            Assert.Equal(ball, Ball(m));
            Assert.NotEqual(triangles, m.TriangleIndices().Count(t => m.GetTriCentroid(t).x < 5));
            Assert.Equal(new Index2i(2, 0), Remesher.ClosedComponentSigns(m));
        }

        // the part is tried again after a change of the mesh or of the edge lengths
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void HeldPart_IsReleasedAfterAChange(int change)
        {
            DMesh3 m = BallAnd(Box(Vector3d.Zero, 2));
            Remesher r = Make(m, false);
            Pass(r);
            Assert.Equal(1, r.InvertingPartsHeld);
            string ball = Ball(m);
            r.CustomSmoothF = null;
            Pass(r);
            Assert.Equal(1, r.InvertingPartsHeld);
            Assert.Equal(ball, Ball(m));
            if (change == 0) m.SetVertex(m.VertexIndices().First(), m.GetVertex(m.VertexIndices().First()));
            else r.SetTargetEdgeLength(0.3);
            Pass(r);
            Assert.Equal(0, r.InvertingPartsHeld);
            Assert.NotEqual(ball, Ball(m));
        }

        // the projection and the constraints of the others go on; the constraints of the caller are not changed by the held part
        [Fact]
        public void ProjectionAndConstraints()
        {
            DMesh3 input = BallAnd(Box(Vector3d.Zero, 2)), m = new DMesh3(input);
            Remesher r = Make(m, false);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            // (the ball has no edge that is held, but the projection would move its vertices)
            for (int k = 0; k < 5; ++k) Pass(r);
            Assert.Equal(1, r.InvertingPartsHeld);
            Assert.Equal(Ball(input), Ball(m));
            foreach (int v in m.VertexIndices()) {
                if (m.GetVertex(v).x > 15) Assert.True(r.Constraints.GetVertexConstraint(v).Equals(VertexConstraint.Unconstrained));
                else Assert.Equal(2, new[] { m.GetVertex(v).x, m.GetVertex(v).y, m.GetVertex(v).z }.Max(Math.Abs), 10);
            }
        }

        // the lignite reproducer in small: a warped piece of 14 triangles beside a box, found by a sweep
        static DMesh3 WarpedPieceBesideABox(int seed)
        {
            var rng = new Random(seed);
            int n = 6 + seed % 5;
            double h = 0.02 + 0.2 * rng.NextDouble(), warp = 0.1 * rng.NextDouble();
            var piece = new DMesh3();
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * (i + 0.8 * rng.NextDouble()) / n, r = 0.4 + 0.6 * rng.NextDouble();
                piece.AppendVertex(new Vector3d(20 + 0.8 * r * Math.Cos(a), 0.65 * r * Math.Sin(a), warp * (rng.NextDouble() - 0.5)));
            }
            int top = piece.AppendVertex(new Vector3d(20 + 0.6 * (rng.NextDouble() - 0.5), 0.4 * (rng.NextDouble() - 0.5), h));
            int low = piece.AppendVertex(new Vector3d(20 + 0.6 * (rng.NextDouble() - 0.5), 0.4 * (rng.NextDouble() - 0.5), h * (rng.NextDouble() - 0.6)));
            for (int i = 0; i < n; ++i) { piece.AppendTriangle(i, (i + 1) % n, top); piece.AppendTriangle((i + 1) % n, i, low); }
            if (MeshRobustRepair.NotCleanReason(piece) != "") return null;
            DMesh3 m = Box(Vector3d.Zero, 2, 2);
            new MeshEditor(m).AppendMesh(piece);
            return m;
        }

        [Fact]
        public void WarpedPieces_NeverStopTheRest()
        {
            int held = 0, runs = 0;
            for (int seed = 401; seed < 481; ++seed) {
                DMesh3 input = WarpedPieceBesideABox(seed);
                if (input == null) continue;
                foreach (bool features in new[] { false, true }) {
                    var m = new DMesh3(input);
                    GuardedRemesh.Run(m, q => {
                        var r = new Remesher(q) { SmoothSpeedT = 0.5, KeepNarrowGaps = false };
                        r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                        if (features) MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
                        r.SetTargetEdgeLength(1);
                        return r;
                    }, r => Passes(r, 7), 0, GuardedRemesh.DefaultMaxRerunWork, out long _, out GuardedRemeshReport report);
                    runs++;
                    if (report.InvertingPartsHeld > 0) held++;
                    Assert.Equal(0, report.InvertingPassesRejected);
                    Assert.False(report.Unchanged);
                    Assert.True(Others(m) > 60, $"{seed}: {Others(m)}");
                }
            }
            Assert.True(held > 10, $"{held} of {runs}");
        }

        static void Passes(Remesher r, int n) { for (int k = 0; k < n; ++k) r.BasicRemeshPass(); }

        // the report of GuardedRemesh: kept back, undone as a whole, nothing to do
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Report_SaysWhatHappened(bool redoCollapsedParts)
        {
            GuardedRemeshReport run(DMesh3 input, bool turns) {
                GuardedRemesh.Run(new DMesh3(input), q => { Remesher r = Make(q, false); if (turns == false) r.CustomSmoothF = (mesh, v, t) => mesh.GetVertex(v); return r; },
                    r => { if (turns) Passes(r, 3); }, 0, GuardedRemesh.DefaultMaxRerunWork, redoCollapsedParts, out long _, out GuardedRemeshReport report);
                return report;
            }
            GuardedRemeshReport two = run(BallAnd(Box(Vector3d.Zero, 2)), true), one = run(BallAnd(), true), none = run(BallAnd(), false);
            Assert.True(two.InvertingPartsHeld == 1 && two.InvertingPassesRejected == 0 && two.Unchanged == false);
            Assert.True(one.InvertingPartsHeld == 0 && one.InvertingPassesRejected == 3 && one.Unchanged);
            Assert.True(none.InvertingPartsHeld == 0 && none.InvertingPassesRejected == 0 && none.Unchanged);
        }

        // CheckedPasses: first the guard everywhere, which may keep the part; the part is held only if it turns with it too
        [Fact]
        public void CheckedPasses_HoldThePartToo()
        {
            DMesh3 input = BallAnd(Box(Vector3d.Zero, 2)), m = new DMesh3(input);
            Remesher r = Make(m, false);
            r.PreventSelfIntersections = r.CheckedPasses = true;
            Pass(r);
            Assert.True(r.InvertingPartsHeld == 1 && r.InvertingPassesRejected == 0 && r.PassesFullyGuarded == 1);
            Passes(r, 4);
            Assert.True(r.InvertingPartsHeld == 1 && r.InvertingPassesRejected == 0);
            Assert.Equal(1, r.PassesFullyGuarded);      // (held from then on: no further attempt needs the guard everywhere)
            Assert.Equal(Ball(input), Ball(m));
            Assert.True(Others(m) > 3 * Others(input));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        // a pass that is repeated for a crossing elsewhere does not let go of the part that is held since an earlier pass
        [Fact]
        public void CheckedPasses_RepeatForACrossing_KeepsThePartHeld()
        {
            DMesh3 m = BallAnd(Box(Vector3d.Zero, 2), Box(new Vector3d(8, 0, 0), 1));
            Remesher r = Make(m, false);
            r.PreventSelfIntersections = r.CheckedPasses = true;
            Pass(r);
            Assert.True(r.InvertingPartsHeld == 1 && r.PassesFullyGuarded == 1);
            string ball = Ball(m);
            int repeated = r.PassesRepeated;
            var turnsBall = TurnsTheBall();
            r.CustomSmoothF = (mesh, v, t) => { Vector3d p = mesh.GetVertex(v); return p.x > 5 && p.x < 15 ? p - new Vector3d(6, 0, 0) : turnsBall(mesh, v, t); };
            Pass(r);
            Assert.True(r.PassesRepeated > repeated);
            Assert.Equal(1, r.InvertingPartsHeld);
            Assert.True(r.PassesFullyGuarded <= 2);     // (one for the turned part; the pushed box may need the second)
            Assert.Equal(ball, Ball(m));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        // thin boxes that hang at corners of a large one. The corner belongs to both parts, so it says nothing about which of them turned; and a thin part has often
        // only two vertices left, or falls into pieces, so one vertex of its own is enough. Seeds from a sweep over 6,000: with the vote of all vertices the passes
        // of 105 to 5790 are undone, with the shared corner in the vote those of 56 to 370, with a majority of its own vertices those of 4253 and 3549
        [Theory]
        [InlineData(1, new[] { 105, 1022, 1100, 2270, 2469, 4239, 5790 })]
        [InlineData(1, new[] { 56, 171, 358, 370 })]
        [InlineData(1, new[] { 4253 })]
        [InlineData(2, new[] { 3549, 5396 })]
        [InlineData(2, new[] { 1809, 6209 }, true)]              // (a collapse to the shared corner: a vertex of its own belongs to two parts after the pass)
        [InlineData(2, new[] { 4455 }, true)]                    // (that happened to all of them, so they have to count)
        [InlineData(2, new[] { 3212, 5596 }, true)]              // (the part that turned has no vertex of its own left)
        [InlineData(3, new[] { 3445, 6768, 6801 }, true)]
        public void PartsThatShareAVertex_TheThinOneIsFound(int thinBoxes, int[] seeds, bool sameCorner = false)
        {
            foreach (int seed in seeds) {
                var rng = new Random(seed);
                DMesh3 m = Box(Vector3d.Zero, 2, 2);
                for (int k = 0; k < thinBoxes; ++k) {
                    var dir = new Vector3d(k == 0 || sameCorner ? 1 : -1, 1, 1);
                    DMesh3 thin = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.2 + 0.4 * rng.NextDouble(), 0.1 + 0.4 * rng.NextDouble(), 0.005 + 0.07 * rng.NextDouble())), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();
                    MeshTransforms.Rotate(thin, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized, 360 * rng.NextDouble()));
                    int corner = m.VertexIndices().OrderByDescending(v => m.GetVertex(v).Dot(dir)).First(), low = thin.VertexIndices().OrderBy(v => thin.GetVertex(v).Dot(dir)).First();
                    Vector3d shift = m.GetVertex(corner) - thin.GetVertex(low);
                    int[] map = thin.VertexIndices().Select(v => v == low ? corner : m.AppendVertex(thin.GetVertex(v) + shift)).ToArray();
                    foreach (Index3i t in thin.Triangles()) m.AppendTriangle(map[t.a], map[t.b], map[t.c]);
                }
                Remesher r = Warped(m, 0.6 + 0.6 * rng.NextDouble(), false);
                Assert.True(r.InvertingPassesRejected == 0 && r.InvertingPartsHeld >= 1, $"{seed}: {r.InvertingPassesRejected} passes undone, {r.InvertingPartsHeld} parts held");
                Assert.True(m.TriangleCount > 150, $"{seed}: {m.TriangleCount} triangles");
                Assert.Equal(new Index2i(1 + thinBoxes, 0), Remesher.ClosedComponentSigns(m));
                Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            }
        }

        // a hollow that touches the outside of its body in one corner: the body did not turn, but the vertices that a collapse moved to the corner said so
        [Fact]
        public void HollowThatTouchesTheOutsideInACorner_BodyIsRemeshed()
        {
            foreach (int seed in new[] { 212, 566, 3062, 5138, 5588 }) {
                var rng = new Random(seed);
                DMesh3 m = Box(Vector3d.Zero, 2, 2 + seed % 3);
                DMesh3 hollow = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.3 + 0.6 * rng.NextDouble(), 0.3 + 0.6 * rng.NextDouble(), 0.03 + 0.6 * rng.NextDouble())), EdgeVertices = 2 + seed / 3 % 2, NoSharedVertices = false }.Generate().MakeDMesh();
                int corner = m.VertexIndices().OrderByDescending(v => m.GetVertex(v).Dot(Vector3d.One)).First(), top = hollow.VertexIndices().OrderByDescending(v => hollow.GetVertex(v).Dot(Vector3d.One)).First();
                Vector3d shift = m.GetVertex(corner) - hollow.GetVertex(top);
                double shrink = 0.05 + 0.1 * rng.NextDouble();
                int[] map = hollow.VertexIndices().Select(v => {
                    if (v == top) return corner;
                    Vector3d p = hollow.GetVertex(v) + shift;
                    for (int k = 0; k < 3; ++k) if (p[k] > 2 - shrink) p[k] = 2 - shrink * (1 + rng.NextDouble());
                    return m.AppendVertex(p);
                }).ToArray();
                foreach (Index3i t in hollow.Triangles()) m.AppendTriangle(map[t.a], map[t.c], map[t.b]);
                Remesher r = Warped(m, 0.6 + 0.6 * rng.NextDouble(), false);
                Assert.True(r.InvertingPassesRejected == 0 && r.InvertingPartsHeld == 1, $"{seed}: {r.InvertingPassesRejected} passes undone, {r.InvertingPartsHeld} parts held");
                Assert.True(m.TriangleCount > 140, $"{seed}: {m.TriangleCount} triangles");
                Assert.Equal(new Index2i(1, 1), Remesher.ClosedComponentSigns(m));
                Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            }
        }

        // box k turns only once k parts are held, so one pass is repeated for each of them; after five repeats it is undone as a whole and the next pass goes on
        [Theory]
        [InlineData(3)]
        [InlineData(7)]
        public void PartsThatTurnOneAfterTheOther(int count)
        {
            DMesh3 m = Box(Vector3d.Zero, 2);
            for (int k = 0; k < count; ++k) new MeshEditor(m).AppendMesh(Box(new Vector3d(10 * (k + 1), 0, 0), 1));
            Remesher r = Make(m, false);
            r.CustomSmoothF = (mesh, v, t) => {
                Vector3d p = mesh.GetVertex(v);
                return p.x > 5 && (int)Math.Round(p.x / 10) - 1 <= r.InvertingPartsHeld ? new Vector3d(p.x, p.y, -p.z) : MeshUtil.UniformSmooth(mesh, v, t);
            };
            int before = m.TriangleCount;
            Pass(r);
            if (count > 5) {
                Assert.True(r.InvertingPassesRejected == 1 && r.InvertingPartsHeld == 5 && m.TriangleCount == before);
                Pass(r);
            }
            Assert.Equal(count, r.InvertingPartsHeld);
            Assert.Equal(count > 5 ? 1 : 0, r.InvertingPassesRejected);
            Assert.True(m.TriangleCount > before);
            Assert.Equal(new Index2i(count + 1, 0), Remesher.ClosedComponentSigns(m));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = WarpedPieceBesideABox(Seed), a = new DMesh3(input), b = Invariance.Transformed(input, s);
            Remesher r = Warped(a, 1, false), q = Warped(b, s.ApplyLength(1), false);
            Assert.Equal(1, r.InvertingPartsHeld);
            Assert.Equal(0, r.InvertingPassesRejected + q.InvertingPassesRejected);
            Assert.True(q.Mesh.TriangleCount > 60);
            if (s.IsExact) {
                Assert.Equal(1, q.InvertingPartsHeld);
                Assert.Equal("", Invariance.Difference(a, Invariance.MappedBack(b, s)));
            }
        }

        // (the first of them that is held)
        static readonly int Seed = Enumerable.Range(401, 80).First(k => WarpedPieceBesideABox(k) is DMesh3 m && Warped(m, 1, false).InvertingPartsHeld == 1);

        static Remesher Warped(DMesh3 m, double edge, bool parallel)
        {
            var r = new Remesher(m) { SmoothSpeedT = 0.5, KeepNarrowGaps = false, EnableParallelSmooth = parallel, EnableParallelProjection = parallel };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
            r.SetTargetEdgeLength(edge);
            Passes(r, 7);
            return r;
        }

        [Fact]
        public void ParallelEqualsSerial_RepeatedRuns()
        {
            DMesh3 input = WarpedPieceBesideABox(Seed), serial = new DMesh3(input);
            Assert.Equal(1, Warped(serial, 1, false).InvertingPartsHeld);
            for (int k = 0; k < 3; ++k) {
                var m = new DMesh3(input);
                Assert.Equal(1, Warped(m, 1, true).InvertingPartsHeld);
                Assert.Equal("", Invariance.Difference(serial, m));
            }
        }
    }
}
