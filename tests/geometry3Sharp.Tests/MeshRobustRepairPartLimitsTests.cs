using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Lengths by which the repair may move or remove surface are fractions of the largest part of a scene, not of the scene with the empty space between
    /// its parts (#3248): with a part 600 away a thin plate lost up to 70 % of its volume, with Apply() true and no reason.
    /// </summary>
    public class MeshRobustRepairPartLimitsTests
    {
        readonly ITestOutputHelper o;
        public MeshRobustRepairPartLimitsTests(ITestOutputHelper output) { o = output; }

        static DMesh3 Box(Vector3d c, Vector3d half, int n = 2)
        {
            return new GridBox3Generator() { Box = new Box3d(c, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3 Ball(Vector3d c, double radius, int n)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, c);
            return m;
        }

        static DMesh3 Soup(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                foreach (int t in p.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = a, c = a;
                    p.GetTriVertices(t, ref a, ref b, ref c);
                    m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                }
            return m;
        }

        // a box, a ball through its side, a plate of half thickness half beside it, and a box far away
        static DMesh3 Scene(double half, double distance, bool withFar, double angle, int plateVertices = 2)
        {
            var parts = new List<DMesh3>() { Box(Vector3d.Zero, new Vector3d(1, 1, 1), 3), Ball(new Vector3d(1, 0.3, 0.2), 0.45, 6),
                Box(new Vector3d(0.5, 0, 1.3), new Vector3d(half, 0.8, 0.4), plateVertices) };
            if (withFar)
                parts.Add(Box(new Vector3d(distance, 20, 0), new Vector3d(1, 1, 1), 3));
            DMesh3 m = Soup(parts.ToArray());
            var q = new Quaterniond(new Vector3d(0.3, 1, 0.2).Normalized, angle);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, q * m.GetVertex(v));
            return m;
        }

        // Scene with a small ball of small triangles at the bottom of the box: their area is below 1e-12 of the scene's squared diagonal, so they are not
        // clean by NotCleanReason and must be edited, by more than the largest part allows
        static DMesh3 SceneWithSmallBall(double half, double angle, double distance = 600, int n = 6)
        {
            DMesh3 ball = Ball(new Vector3d(0.3, 0.1, -1.005), 0.01, n);
            var q = new Quaterniond(new Vector3d(0.3, 1, 0.2).Normalized, angle);
            foreach (int v in ball.VertexIndices())
                ball.SetVertex(v, q * ball.GetVertex(v));
            return Soup(Scene(half, distance, true, angle), ball);
        }

        // loose triangles of a box, a ball, a thin plate and a box far away, a few of them missing or there twice: a repair that an earlier version of
        // the limits made fail with self-intersections (scene 55031 of the random check in #3248)
        static DMesh3 DamagedScene()
        {
            DMesh3 plate = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0, 1.1274243077926451), new Vector3d(0.002567866975593958, 0.2831651284281002, 0.1415825642140501)),
                NoSharedVertices = false }.Generate().MakeDMesh();
            var parts = new DMesh3[] { Box(Vector3d.Zero, new Vector3d(1, 1, 1), 3), Ball(new Vector3d(1, 0.3, 0.2), 0.49637652803043675, 6), plate, Box(new Vector3d(600, 20, 0), new Vector3d(1, 1, 1), 3) };
            var missing = new int[][] { new int[] { 14, 44, 37, 33, 28, 20 }, new int[] { 265, 263 }, new int[] { 11 }, new int[] { 12 } };
            var m = new DMesh3();
            for (int i = 0; i < parts.Length; ++i) {
                if (Invariance.Volume(parts[i]) < 0)
                    parts[i].ReverseOrientation();
                foreach (int t in parts[i].TriangleIndices().Except(missing[i]))
                    for (int k = parts[i] == plate && (t == 4 || t == 9) ? 2 : 1; k > 0; --k) {
                        Index3i tv = parts[i].GetTriangle(t);
                        m.AppendTriangle(m.AppendVertex(parts[i].GetVertex(tv.a)), m.AppendVertex(parts[i].GetVertex(tv.b)), m.AppendVertex(parts[i].GetVertex(tv.c)));
                    }
            }
            var q = new Quaterniond(0.0018630269038697668, 0.6764356323286488, 0.5567145026888581, -0.4821828770734126);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, q * m.GetVertex(v));
            return m;
        }

        MeshRobustRepair Run(DMesh3 mesh, bool noRepairStage = false)
        {
            var r = new MeshRobustRepair(new DMesh3(mesh)) { SolidifyResolution = 32 };
            if (noRepairStage)
                r.RepairF = m => new DMesh3(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
            return r;
        }

        [Theory]
        [InlineData(0.0004, 0)]
        [InlineData(0.0004, 33)]
        [InlineData(0.0006, 0)]
        [InlineData(0.0006, 33)]
        public void ThinPlate_KeepsItsVolume_BesideAPartFarAway(double half, double angle)
        {
            Assert.Equal(1.0, PlateShare(Run(Scene(half, 600, false, angle)).Mesh, half, angle));
            Assert.Equal(1.0, PlateShare(Run(Scene(half, 600, true, angle)).Mesh, half, angle));      // (before: 0.49 and 0.63)
        }

        [Fact]
        public void ShortEdges_AreShortForThePart()
        {
            // 1e-6 of the scene is 0.002, twice the plate's thickness; 1e-6 of the part is far below it
            foreach (double angle in new double[] { 0, 33 })
                foreach (int n in new int[] { 2, 3, 5 })
                    Assert.Equal(1.0, PlateShare(Run(Scene(0.0005, 2000, true, angle, n)).Mesh, 0.0005, angle));
        }

        [Theory]
        [InlineData(0, false)]
        [InlineData(11, false)]
        [InlineData(55, false)]
        [InlineData(0, true)]
        [InlineData(55, true)]
        public void ThinPlate_KeepsItsVolume_WhereSmallTrianglesMustGo(double angle, bool noRepairStage)
        {
            var r = Run(SceneWithSmallBall(0.0005, angle), noRepairStage);
            Assert.Equal(1.0, PlateShare(r.Mesh, 0.0005, angle));      // (before: 0.27 to 0.63)
            // the ball is coarser, but there: a point in its half outside the box
            var q = new Quaterniond(new Vector3d(0.3, 1, 0.2).Normalized, angle);
            Assert.True(new DMeshAABBTree3(r.Mesh, true).WindingNumber(q * new Vector3d(0.3, 0.1, -1.008)) > 0.5);
            Assert.True(BallShare(r.Mesh, q) >= 0.95);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(55)]
        public void SmallBall_IsKept_WhereThePartsLimitIsEnough(double angle)
        {
            // the ball's edges are 0.001 to 0.002: the cleanup needs no more than the part's limit, 1e-4 of the scene (0.2) would remove the ball
            var r = Run(SceneWithSmallBall(0.0005, angle, 2000, 14), true);
            double ball = BallShare(r.Mesh, new Quaterniond(new Vector3d(0.3, 1, 0.2).Normalized, angle));
            o.WriteLine($"ZB {angle} {ball} plate {PlateShare(r.Mesh, 0.0005, angle)}");
            Assert.True(ball >= 0.95, "of the ball " + ball);
            Assert.Equal(1.0, PlateShare(r.Mesh, 0.0005, angle));
        }

        // the share of points in the small ball's outer half that are solid in m
        static double BallShare(DMesh3 m, Quaterniond q)
        {
            var tree = new DMeshAABBTree3(m, true);
            var rnd = new Random(1);
            int inside = 0;
            for (int i = 0; i < 400; ++i) {
                Vector3d d = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, -0.5 * rnd.NextDouble()).Normalized;
                Vector3d p = new Vector3d(0.3, 0.1, -1.005) + 0.009 * rnd.NextDouble() * d;
                inside += tree.WindingNumber(q * p) > 0.5 ? 1 : 0;
            }
            return inside / 400.0;
        }

        [Fact]
        public void Reuse_GivesTheSameBits_AlsoAfterARaisedLimit()
        {
            DMesh3 plain = Scene(0.0005, 600, true, 11);
            var r = Run(SceneWithSmallBall(0.0005, 11));
            Assert.InRange(r.PartShare, 0.001, 0.02);       // the raised limit was for one attempt only
            r.Mesh.Copy(plain);
            Assert.True(r.Apply());
            Assert.Equal("", Invariance.Difference(Run(plain).Mesh, r.Mesh));
        }

        [Fact]
        public void DamagedParts_AreStillRepaired()
        {
            Run(DamagedScene());        // (clean and from the exact step)
        }

        // loose triangles whose corners differ by up to 2e-7 or 2e-6: more than 1e-8 of the part, less than 1e-8 of the scene, whose merge distance closes them
        [Theory]
        [InlineData(1e-7)]
        [InlineData(1e-6)]
        public void ACrackedPart_IsClosedAsBefore_BesideAPartFarAway(double crack)
        {
            for (int seed = 0; seed < 6; ++seed) {
                var rnd = new Random(seed);
                Func<double> r = () => crack * (2 * rnd.NextDouble() - 1);
                DMesh3 box = Box(Vector3d.Zero, new Vector3d(1, 0.03, 0.03), 4);
                MeshTransforms.Rotate(box, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 20 + 50 * seed));
                DMesh3 mesh = Soup(box);
                foreach (int v in mesh.VertexIndices())
                    mesh.SetVertex(v, mesh.GetVertex(v) + new Vector3d(r(), r(), r()));
                foreach (double x in new double[] { 3, 900 })
                    MeshEditor.Append(mesh, Box(new Vector3d(x, 0, 0), Vector3d.One));

                var repair = new MeshRobustRepair(mesh);
                Assert.True(repair.Apply(), "seed " + seed + ": " + repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                double volume = 16 + 8 * 0.03 * 0.03;
                Assert.InRange(Math.Abs(Invariance.Volume(repair.Mesh)), volume - 1e-4, volume + 1e-4);
            }
        }

        // the part as loose triangles in random order, the first gone of them missing, the next twice of them doubled, every corner moved by up to crack
        static DMesh3 Damaged(DMesh3 part, Random rnd, double crack, int gone, int twice)
        {
            DMesh3 m = Soup(part);
            int[] ids = m.TriangleIndices().OrderBy(_ => rnd.Next()).ToArray();
            for (int i = gone; i < gone + twice; ++i) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                m.GetTriVertices(ids[i], ref a, ref b, ref c);
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            }
            for (int i = 0; i < gone; ++i)
                m.RemoveTriangle(ids[i]);
            m = new DMesh3(m, true);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) + crack * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1));
            return m;
        }

        // with the lengths relative to the largest part no exact result comes out here: without the last attempt, with the lengths of the scene, the first
        // case ends with "scale disparity" and the second one with the approximate result of the solidify
        [Theory]
        [InlineData(1e-7)]
        [InlineData(0)]
        public void WhereThePartsLimitsGiveNoExactResult_TheLimitsOfTheSceneAreTried(double farCrack)
        {
            var rnd = new Random(17);
            DMesh3 mesh = Damaged(Box(new Vector3d(0.2, 0.1, 0), new Vector3d(0.3, 0.3, 0.3)), rnd, 1e-6, 1, 1);
            MeshEditor.Append(mesh, Damaged(Box(new Vector3d(600, 20, 0), Vector3d.One, 3), rnd, farCrack, 4, 0));

            var repair = new MeshRobustRepair(new DMesh3(mesh));
            for (int run = 0; run < 2; ++run) {
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, repair.ResultPath);
                Assert.False(repair.UsedAlphaWrap || repair.UsedSolidify);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.InRange(Math.Abs(Invariance.Volume(repair.Mesh)), 8 + 0.216 - 1e-5, 8 + 0.216 + 1e-5);
                Assert.Contains("partlimits_repair", repair.PhaseMilliseconds.Keys);
                // (the next run starts with the limits of the part again)
                repair.Mesh = Scene(0.0033, 600, true, 0);
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.InRange(repair.PartShare, 0.001, 0.02);
                repair.Mesh = new DMesh3(mesh);
            }
        }

        [Theory]
        [MemberData(nameof(Names))]
        public void Invariance_WithTheLimitsOfTheScene(string name)
        {
            Similarity s = Similarity.ByName(name);
            var rnd = new Random(17);
            DMesh3 input = Damaged(Box(new Vector3d(0.2, 0.1, 0), new Vector3d(0.3, 0.3, 0.3)), rnd, 1e-6, 1, 1);
            MeshEditor.Append(input, Damaged(Box(new Vector3d(600, 20, 0), Vector3d.One, 3), rnd, 0, 4, 0));

            // (moved with rounding, this damaged part needs the solidify in some frames, with the limits of the scene as before them)
            MeshRobustRepair first = Run(input), moved = new MeshRobustRepair(Invariance.Transformed(input, s)) { SolidifyResolution = 32 };
            Assert.Contains("partlimits_repair", first.PhaseMilliseconds.Keys);
            Assert.True(moved.Apply(), moved.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(moved.Mesh));
            DMesh3 b = first.Mesh, m = moved.Mesh;
            if (s.IsExact) {
                Assert.Equal(b.TriangleCount, m.TriangleCount);
                foreach (int v in b.VertexIndices())
                    Assert.Equal(b.GetVertex(v) * s.Scale, m.GetVertex(v));
            } else {
                double scale = s.Scale * s.Scale * s.Scale;
                Assert.InRange(Math.Abs(Invariance.Volume(m)) / scale, 8.216 - 1e-3, 8.216 + 1e-3);
            }
        }

        // the same without the exact step: an unclean repair is run again before the approximate stages
        [Fact]
        public void WithoutTheExactStep_TheLimitsOfTheSceneAreTriedToo()
        {
            var rnd = new Random(17);
            DMesh3 mesh = Damaged(Box(new Vector3d(0.2, 0.1, 0), new Vector3d(0.3, 0.3, 0.3)), rnd, 1e-6, 1, 1);
            MeshEditor.Append(mesh, Damaged(Box(new Vector3d(600, 20, 0), Vector3d.One, 3), rnd, 0, 4, 0));

            var repair = new MeshRobustRepair(mesh) { ExactResolve = false };
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.InRange(Math.Abs(Invariance.Volume(repair.Mesh)), 8 + 0.216 - 1e-3, 8 + 0.216 + 1e-3);
            Assert.Contains("partlimits_repair", repair.PhaseMilliseconds.Keys);
        }

        [Theory]
        [InlineData(15000, true)]
        [InlineData(60000, false)]
        public void ASmallShareOfTheScene_KeepsTheLimitsOfTheScene(double distance, bool perPart)
        {
            // (the largest part has a diagonal of about 4: more or less than MinPartShare = 1e-4 of the scene)
            var r = new MeshRobustRepair(Scene(0.01, distance, true, 11)) { SolidifyResolution = 32 };
            r.Apply();
            Assert.Equal(perPart, r.PartShare < 1);
        }

        [Fact]
        public void LargestPartDiagonal_StopsWhereTooManyBoxesMeet()
        {
            // 15,000 loose triangles in one place are 1.1e8 pairs, above MaxPartPairs: the diagonal of the scene; 5,000 are not
            foreach (int n in new int[] { 5000, 15000 }) {
                var rnd = new Random(1);
                Func<Vector3d> p = () => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                var m = new DMesh3();
                for (int i = 0; i < n; ++i) {
                    double x = 0.001 * i / n;
                    m.AppendTriangle(m.AppendVertex(new Vector3d(-x, 0, 0)), m.AppendVertex(new Vector3d(1, 1, 1) + 0.001 * p()), m.AppendVertex(p()));
                }
                MeshEditor.Append(m, Box(new Vector3d(600, 0, 0), Vector3d.One));
                double scene = MeshRepairMetrics.TriangleBounds(m).DiagonalLength, part = MeshRepairMetrics.LargestPartDiagonal(m);
                if (n == 5000)
                    Assert.InRange(part, 1.7, 3.5);
                else
                    Assert.Equal(scene, part);
            }
        }

        public static IEnumerable<object[]> Names() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(Names))]
        public void Invariance_ThePlateIsKept(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Scene(0.0005, 600, true, 11);
            DMesh3 b = Run(input).Mesh, m = Run(Invariance.Transformed(input, s)).Mesh;
            if (s.IsExact) {
                Assert.Equal(b.TriangleCount, m.TriangleCount);
                foreach (int v in b.VertexIndices())
                    Assert.Equal(b.GetVertex(v) * s.Scale, m.GetVertex(v));
            } else {
                // the plate's own volume: that of the whole scene hides it
                double scale = s.Scale * s.Scale * s.Scale, plate = 0.001 * 1.6 * 0.7;
                Assert.InRange(Math.Abs(Invariance.Volume(m)) / scale - Math.Abs(Invariance.Volume(b)), -0.05 * plate, 0.05 * plate);
            }
        }

        [Fact]
        public void LargestPartDiagonal_GroupsWhatMeets()
        {
            DMesh3 body = Scene(0.001, 600, false, 0), scene = Scene(0.001, 600, true, 0);
            // loose triangles are one part: exactly the diagonal of all triangles
            Assert.Equal(MeshRepairMetrics.TriangleBounds(body).DiagonalLength, MeshRepairMetrics.LargestPartDiagonal(body));
            // with the far box: still the body, the larger of the two
            Assert.Equal(MeshRepairMetrics.TriangleBounds(body).DiagonalLength, MeshRepairMetrics.LargestPartDiagonal(scene));
            Assert.True(MeshRepairMetrics.TriangleBounds(scene).DiagonalLength > 600);
            Assert.Equal(new Vector3d(2, 2, 2).Length, MeshRepairMetrics.LargestPartDiagonal(Box(Vector3d.Zero, new Vector3d(1, 1, 1))));
        }

        // the parts of many loose triangles without the quadratic sweep are those of the sweep, or it asks for the sweep
        [Fact]
        public void LargestPartDiagonal_JoinedPieces_AreTheSameParts()
        {
            var rnd = new Random(5);
            int joined = 0, swept = 0;
            for (int i = 0; i < 60; ++i) {
                var parts = new List<DMesh3>();
                for (int k = 0; k < 1 + i % 5; ++k)
                    parts.Add(Ball(new Vector3d(6 * rnd.NextDouble(), 6 * rnd.NextDouble(), 6 * rnd.NextDouble()), 0.2 + rnd.NextDouble(), 5));
                DMesh3 m = Soup(parts.ToArray());
                int[] componentOf;
                List<AxisAlignedBox3d> boxes = MeshRepairMetrics.ComponentBoxes(m, out componentOf);
                Assert.True(boxes.Count > MeshRepairMetrics.MinPiecesToJoin);
                int count, expected;
                int[] sweep = MeshRobustRepairSolidifyGuard.group(boxes, MeshRobustRepairLostParts.BoxPadding, out expected);
                int[] fast = MeshRepairMetrics.parts_of_joined_pieces(m, boxes, componentOf, out count);
                if (fast == null) {
                    swept++;
                    continue;
                }
                joined++;
                Assert.Equal(expected, count);
                Assert.Equal(sweep, fast);
            }
            o.WriteLine($"{joined} joined, {swept} swept");
            Assert.True(joined > 20 && swept > 5);
        }

        [Fact]
        public void Cleanup_MovesByTheDisplacementDiagonal()
        {
            // the plate alone: its narrow sides are needles by their ratio (1600), 0.001 across
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(0.0005, 0.8, 0.4));
            double full = Math.Abs(Invariance.Volume(plate));
            foreach (double unit in new double[] { 1, Math.Pow(2, 120) }) {
                foreach (double displacement in new double[] { double.NaN, 3 }) {
                    var m = new DMesh3(plate);
                    MeshTransforms.Scale(m, unit);
                    new MeshPostRepairCleanup(m) { ReferenceDiagonal = 600 * unit, DisplacementDiagonal = displacement * unit }.Apply();
                    double kept = Math.Abs(Invariance.Volume(m)) / (full * unit * unit * unit);
                    o.WriteLine($"{unit} {displacement} {kept}");
                    if (displacement == 3)
                        Assert.Equal(1.0, kept, 9);
                    else
                        Assert.True(kept < 0.9);
                }
            }
            // never above the reference diagonal
            new MeshPostRepairCleanup(plate) { ReferenceDiagonal = 3, DisplacementDiagonal = 600 }.Apply();
            Assert.Equal(1.0, Math.Abs(Invariance.Volume(plate)) / full, 9);
        }

        [Fact]
        public void CollapseSlivers_CollapsesAndRemovesByTheMoveDiagonal()
        {
            // a box 0.0005 across: its triangles are below 1e-12 * 600^2, its edges above 1e-4 * 3, its area above 1e-8 * 3^2
            foreach (double unit in new double[] { 1, Math.Pow(2, 120) }) {
                DMesh3 small = Box(Vector3d.Zero, new Vector3d(0.00025, 0.00025, 0.00025));
                MeshTransforms.Scale(small, unit);
                var kept = new DMesh3(small);
                MeshRobustRepair.collapse_slivers(kept, 1e-4, 5, 600 * unit, 3 * unit);
                Assert.Equal(8, kept.VertexCount);
                Assert.Equal(12, kept.TriangleCount);
                // (a limit above the edges, below the area: collapsed. NaN: that of all triangles, removed)
                var collapsed = new DMesh3(small);
                MeshRobustRepair.collapse_slivers(collapsed, 1e-4, 1, 600 * unit, 6 * unit);
                Assert.True(collapsed.VertexCount < 8);
                var removed = new DMesh3(small);
                MeshRobustRepair.collapse_slivers(removed, 1e-4, 5, 600 * unit, double.NaN);
                Assert.Equal(0, removed.TriangleCount);
            }
        }

        [Theory]
        [InlineData(4, 600)]
        [InlineData(4, 4000)]
        [InlineData(5, 1000)]
        public void AWholeThinPin_IsNotDamagedWithSuccess_BesideAPartFarAway(int edgeVertices, double distance)
        {
            // both parts are undamaged; the far one is loose triangles, so that the repair runs. Before the limits per part this was refused with the pin whole, or the pin kept 96 %;
            // with them the second exact run took small triangles of the pin away and passed
            const double half = 3e-4;
            DMesh3 mesh = Box(Vector3d.Zero, new Vector3d(1, half, half), edgeVertices);
            MeshEditor.Append(mesh, Soup(Box(new Vector3d(0.6, 0.64, 0.48) * distance, new Vector3d(1, 0.5, 0.03), 2)));

            var repair = new MeshRobustRepair(mesh);
            bool ok = repair.Apply();
            var tree = new DMeshAABBTree3(repair.Mesh, true);
            int solid = Enumerable.Range(0, 100).Count(i => tree.WindingNumber(new Vector3d(-0.97 + 1.94 * i / 99, 0.3 * half, 0.2 * half)) > 0.5);
            Assert.True(ok == false || solid >= 95, $"success with {solid} % of the pin");
            if (ok == false)
                Assert.NotEqual("", repair.ResultReason);
        }

        // a whole pin 2 long (EdgeVertices per edge) and loose triangles of a box far away, so that the repair runs
        static DMesh3 PinScene(int edgeVertices, double half, double distance, double angle)
        {
            DMesh3 mesh = Box(Vector3d.Zero, new Vector3d(1, half, half), edgeVertices);
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, PinTurn(angle) * mesh.GetVertex(v));
            MeshEditor.Append(mesh, Soup(Box(new Vector3d(0.6, 0.64, 0.48) * distance, new Vector3d(1, 0.5, 0.03), 2)));
            return mesh;
        }

        static Quaterniond PinTurn(double angle) { return new Quaterniond(new Vector3d(0.3, 1, 0.2).Normalized, angle); }

        // of 100 points along the pin, those that are solid
        static int PinSolid(DMesh3 m, double half, double angle, double scale = 1)
        {
            var tree = new DMeshAABBTree3(m, true);
            return Enumerable.Range(0, 100).Count(i => tree.WindingNumber(scale * (PinTurn(angle) * new Vector3d(-0.97 + 1.94 * i / 99, 0.3 * half, 0.2 * half))) > 0.5);
        }

        // where the limits of the part give a clean result that lost some of a part, those of the scene run too, and the better of both is taken
        [Theory]
        [InlineData(3, 1e-4, 600, 33, 65)]      // after the repair stage: 14 with the limits of the part, 69 with those of the scene
        [InlineData(4, 1e-4, 100, 33, 20)]      // after the exact step: 0 and 23
        public void AThinPin_KeepsWhatTheLimitsOfTheSceneKeep(int edgeVertices, double half, double distance, double angle, int atLeast)
        {
            var repair = new MeshRobustRepair(PinScene(edgeVertices, half, distance, angle));
            for (int run = 0; run < 2; ++run) {
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.InRange(PinSolid(repair.Mesh, half, angle), atLeast, 100);
                Assert.Contains("partlimits_part_solid", repair.PhaseMilliseconds.Keys);
                // (a second Apply() starts with the limits of the part again)
                repair.Mesh = PinScene(edgeVertices, half, distance, angle);
            }
        }

        // the limits of the part give a clean result with two thirds of the pin, those of the scene a refusal with the whole pin in the returned mesh
        [Fact]
        public void AThinPin_IsRefusedWhole_RatherThanAcceptedDamaged()
        {
            var repair = new MeshRobustRepair(PinScene(3, 2e-4, 600, 0));
            Assert.False(repair.Apply());
            Assert.Equal(MeshRobustRepair.ScaleDisparity, repair.ResultReason);
            Assert.Equal(100, PinSolid(repair.Mesh, 2e-4, 0));
        }

        // The second exact run removes small triangles by the limit of the scene. Its result does not stand where that limit ends in a refusal, also if the pin is whole here
        [Fact]
        public void WhatTheLimitsOfTheSceneRefuse_TheSecondExactRunDoesNotAccept()
        {
            var repair = new MeshRobustRepair(PinScene(4, 5e-4, 600, 0));
            Assert.False(repair.Apply());
            Assert.Equal(MeshRobustRepair.ScaleDisparity, repair.ResultReason);
            Assert.Equal(100, PinSolid(repair.Mesh, 5e-4, 0));
        }

        // where the limits of the scene are no better, the result of the limits of the part stands, and the other pass counts in the phases and the work
        [Fact]
        public void WhereTheLimitsOfTheSceneAreNoBetter_TheFirstResultStands()
        {
            var repair = new MeshRobustRepair(PinScene(2, 1e-4, 600, 33));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.InRange(PinSolid(repair.Mesh, 1e-4, 33), 70, 100);
            Assert.Contains("part_solid", repair.PhaseMilliseconds.Keys);
            Assert.Contains("scenelimits_repair", repair.PhaseMilliseconds.Keys);
            Assert.DoesNotContain("partlimits_repair", repair.PhaseMilliseconds.Keys);
            Assert.True(repair.RetryCountedWork > 0);

            // (nothing lost: no other pass)
            var whole = new MeshRobustRepair(Scene(0.0033, 600, true, 0));
            Assert.True(whole.Apply(), whole.ResultReason);
            Assert.Contains("part_solid", whole.PhaseMilliseconds.Keys);
            Assert.DoesNotContain(whole.PhaseMilliseconds.Keys, k => k.StartsWith("scenelimits_") || k.StartsWith("partlimits_"));
            Assert.Equal(0, whole.RetryCountedWork);
        }

        // a box with cracks, a ball in it, and a small box with cracks far away
        static DMesh3 SceneWithTinyFarBox(int seed, int n, double crack, double far, int farN, double farHalf, double farCrack, bool split = false)
        {
            var rnd = new Random(seed);
            DMesh3 box = Box(Vector3d.Zero, new Vector3d(1, 0.6, 0.4), n);
            if (split) {
                DMesh3.EdgeSplitInfo info;
                Assert.Equal(MeshResult.Ok, box.SplitEdge(6, out info, 0.001));
            }
            DMesh3 mesh = Damaged(box, rnd, crack, 0, 0);
            MeshEditor.Append(mesh, Ball(new Vector3d(0.1, 0.1, 0.02), 0.12, 4));
            MeshEditor.Append(mesh, Damaged(Box(new Vector3d(far, 0, 0), farHalf * new Vector3d(1, 0.6, 0.4), farN), rnd, farCrack, 0, 0));
            return mesh;
        }

        // the limits of the part lose the small box altogether: the points of its solid do not show it (it has cracks), the checks of the end of Apply() do, and those of the
        // scene give a clean result with it
        [Fact]
        public void WhereAPartIsMissing_TheLimitsOfTheSceneDecide()
        {
            var repair = new MeshRobustRepair(SceneWithTinyFarBox(17, 4, 1e-7, 2500, 3, 0.005, 1e-5));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.True(new DMeshAABBTree3(repair.Mesh, true).WindingNumber(new Vector3d(2500, 0, 0)) > 0.5);
            Assert.Contains("partlimits_part_solid", repair.PhaseMilliseconds.Keys);
        }

        // the limits of the scene give a clean mesh without the small box, which the end of Apply() refuses: a result of the other limits does not stand against that
        [Fact]
        public void WhereTheLimitsOfTheSceneMissAPart_TheirRefusalStands()
        {
            var repair = new MeshRobustRepair(SceneWithTinyFarBox(12, 2, 1e-6, 100, 2, 0.05, 2e-6, split: true)) { NoFlatPartsReplaced = true };
            Assert.False(repair.Apply());
            Assert.Contains("part of the input is lost", repair.ResultReason);

            // (the small box is repaired by itself: MeshRobustRepairFlatPartsTests)
            repair = new MeshRobustRepair(SceneWithTinyFarBox(12, 2, 1e-6, 100, 2, 0.05, 2e-6, split: true));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.Equal(1, repair.LostPartsPutBack);
            Assert.InRange(new DMeshAABBTree3(repair.Mesh, true).WindingNumber(new Vector3d(100, 0, 0)), 0.99, 1.01);
        }

        // loose triangles that fit, no cracks: the repair's welded reading lost some of the plate, so the comparison is with the input as it is given
        [Fact]
        public void AThinPlate_IsComparedWithTheInput_NotWithItsReading()
        {
            const double half = 2e-5;
            var rnd = new Random(10);
            DMesh3 mesh = Damaged(Box(Vector3d.Zero, new Vector3d(1, 0.6, half), 3), rnd, 0, 0, 0);
            MeshEditor.Append(mesh, Damaged(Box(new Vector3d(0, 0, 1.5), new Vector3d(1, 1, 0.5), 3), rnd, 0, 0, 0));
            MeshEditor.Append(mesh, Soup(Box(new Vector3d(60, 64, 48), new Vector3d(1, 0.5, 0.03))));
            var repair = new MeshRobustRepair(mesh);
            Assert.True(repair.Apply(), repair.ResultReason);
            var tree = new DMeshAABBTree3(repair.Mesh, true);
            int solid = Enumerable.Range(0, 400).Count(i => tree.WindingNumber(new Vector3d(-0.97 + 1.94 * (i % 20) / 19, 0.57 * (-1 + 2 * (i / 20) / 19.0), 0.2 * half)) > 0.5);
            Assert.InRange(solid, 180, 400);        // (219 of 400; 133 by the reading alone)
        }

        [Theory]
        [MemberData(nameof(Names))]
        public void Invariance_WhereBothLimitsRun(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsExact == false)
                return;     // (what is left of a pin of 1e-4 depends on the rounding of a moved input; the exact frames must give the same bits)
            foreach (int n in new int[] { 2, 3 }) {
                DMesh3 input = PinScene(n, 1e-4, 600, 33);
                var first = new MeshRobustRepair(new DMesh3(input));
                var moved = new MeshRobustRepair(Invariance.Transformed(input, s));
                Assert.True(first.Apply() && moved.Apply());
                Assert.Equal(first.Mesh.TriangleCount, moved.Mesh.TriangleCount);
                foreach (int v in first.Mesh.VertexIndices())
                    Assert.Equal(first.Mesh.GetVertex(v) * s.Scale, moved.Mesh.GetVertex(v));
            }
        }

        // the share of points inside the plate, beyond the box, that are solid in m
        static double PlateShare(DMesh3 m, double half, double angle)
        {
            var q = new Quaterniond(new Vector3d(0.3, 1, 0.2).Normalized, angle);
            var tree = new DMeshAABBTree3(m, true);
            var rnd = new Random(1);
            int n = 0;
            for (int i = 0; i < 400; ++i) {
                var p = new Vector3d(0.5 + 0.9 * half * (2 * rnd.NextDouble() - 1), 0.68 * (2 * rnd.NextDouble() - 1), 1.02 + 0.6 * rnd.NextDouble());
                n += tree.WindingNumber(q * p) > 0.5 ? 1 : 0;
            }
            return n / 400.0;
        }
    }
}
