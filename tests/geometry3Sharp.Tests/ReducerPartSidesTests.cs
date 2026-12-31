using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Issue 3698: how Reducer keeps every part of a mesh on its side (Reducer.PartSides.cs); the faults themselves are in ReducerPartJumpTests </summary>
    public class ReducerPartSidesTests
    {
        static DMesh3 Scene(int parts) => ReducerPartJumpTests.Numbered(ReducerPartJumpTests.BallWithParts(8, parts));

        static string Key(DMesh3 m, double scale = 1) =>
            string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t).ToString()))
            + "|" + string.Join(";", m.VertexIndices().Select(v => { Vector3d p = m.GetVertex(v) / scale; return BitConverter.DoubleToInt64Bits(p.x) + "," + BitConverter.DoubleToInt64Bits(p.y) + "," + BitConverter.DoubleToInt64Bits(p.z); }));

        static Reducer Reduce(DMesh3 m, double fraction, bool check = true, Action<Reducer> set = null)
        {
            var r = new Reducer(m) { PreventSelfIntersections = true, PreventPartJumps = check, StepBackError = 0, KeepShape = false };      // (as the derived class Watched)
            set?.Invoke(r);
            r.ReduceToTriangleCount((int)(fraction * m.TriangleCount));
            return r;
        }

        // random scenes: every part stays on its side, and where no collapse was refused the result is that of before, bit for bit
        [Fact]
        public void RandomScenes_NoPartChangesSides_AndNothingElseChanges()
        {
            int wrongBefore = 0, refused = 0, untouched = 0;
            for (int seed = 0; seed < 60; ++seed) {
                var random = new Random(seed);
                double flat = 0.2 + 0.8 * random.NextDouble(), wave = 0.15 * random.NextDouble();
                DMesh3 body = ReducerPartJumpTests.Sphere(random.Next(6, 13), p => (1 + wave * Math.Sin(5 * p.x + 1) * Math.Cos(4 * p.y)) * new Vector3d(p.x, p.y, flat * p.z)), m = new DMesh3(body);
                int parts = random.Next(1, 6);
                for (int i = 0; i < parts; ++i) {
                    int t = random.Next(body.MaxTriangleID);
                    double size = 0.004 * Math.Pow(15, random.NextDouble());
                    bool hollow = random.Next(2) == 0;
                    Vector3d c = body.GetTriCentroid(t) + (hollow ? -1 : 1) * size * (1.1 + 3 * random.NextDouble()) * body.GetTriNormal(t);
                    ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(c, size, hollow));
                }
                if (MeshRobustRepair.NotCleanReason(m) != "")
                    continue;
                string before = ReducerPartJumpTests.Sides(ReducerPartJumpTests.Numbered(m));
                foreach (double fraction in new[] { 0.3, 0.1 }) {
                    DMesh3 without = new DMesh3(m), with = new DMesh3(m);
                    Reduce(without, fraction, false);
                    Reducer r = Reduce(with, fraction);
                    if (ReducerPartJumpTests.Sides(without) != before)
                        wrongBefore++;
                    Assert.Equal((before, ""), (ReducerPartJumpTests.Sides(with), MeshRobustRepair.NotCleanReason(with)));
                    if (r.PartJumpsRefused == 0) {
                        untouched++;
                        Assert.Equal(Key(without), Key(with));
                    } else {        // (never without a reason: without the check a part was on the wrong side, at the end or on the way)
                        refused++;
                        var watched = new Watched(new DMesh3(m)) { PreventSelfIntersections = true, PreventPartJumps = false, Sides = before };
                        watched.ReduceToTriangleCount((int)(fraction * m.TriangleCount));
                        Assert.Equal(Key(without), Key(watched.Mesh));
                        Assert.True(watched.WrongSteps > 0, "seed " + seed + ": a collapse was refused that changes nothing");
                    }
                }
            }
            Assert.True(wrongBefore >= 10 && refused >= wrongBefore && untouched >= 30, wrongBefore + " wrong without the check, " + refused + " with a refused jump, " + untouched + " without");
        }

        sealed class Watched : Reducer
        {
            public string Sides, ProbeDifference = "";
            public int WrongSteps, Collapses;
            public Watched(DMesh3 m) : base(m) { }
            protected override void OnEdgeCollapse(int edgeID, int va, int vb, DMesh3.EdgeCollapseInfo collapseInfo)
            {
                Collapses++;
                if (Sides != null && ReducerPartJumpTests.Sides(mesh) != Sides)
                    WrongSteps++;
                if (Sides == null && ProbeDifference == "")
                    ProbeDifference = PartProbeDifference();
            }
        }

        // the probe of every part follows its part through all collapses, with few parts and with the grid of many, also for collapses in pairs
        [Theory]
        [InlineData(5, false)]
        [InlineData(40, false)]
        [InlineData(5, true)]
        [InlineData(40, true)]
        public void ProbesFollowTheirParts(int parts, bool pairs)
        {
            DMesh3 m = pairs ? ReducerPartJumpTests.Joined(ReducerPartJumpTests.Sphere(12), RingAroundEquator(24)) : ReducerPartJumpTests.Sphere(8);
            for (int i = 0; i < parts; ++i) {
                int at = i;
                ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Sphere(5, p => 0.4 * p + new Vector3d(3 + at % 7, at / 7, 0)));
            }
            var r = new Watched(m) { PreventSelfIntersections = true, PairCoincidentVertices = pairs };
            r.ReduceToTriangleCount(m.TriangleCount / 5);
            Assert.True(r.Collapses > 20 * parts);
            Assert.True(pairs == false || r.PairedCollapses > 5);
            Assert.Equal("", r.ProbeDifference);
            Assert.Equal("no parts", new Reducer(m).PartProbeDifference());
        }

        // an open band one triangle wide: every collapse is at the border, where nothing is enclosed, so none is judged
        [Fact]
        public void CollapsesAtTheBorderAreNotJudged()
        {
            const int k = 24;
            var m = new DMesh3();
            for (int j = 0; j < 2 * k; ++j)
                m.AppendVertex(new Vector3d(Math.Cos(Math.PI * j / k), Math.Sin(Math.PI * j / k), j % 2 == 0 ? -0.5 : 0.5));
            for (int j = 0; j < 2 * k; ++j) {
                int a = j, b = (j + 1) % (2 * k), c = (j + 2) % (2 * k);
                m.AppendTriangle(j % 2 == 0 ? new Index3i(a, c, b) : new Index3i(a, b, c));
            }
            for (int i = 0; i < 12; ++i)
                ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(new Vector3d(0.98 * Math.Cos(0.5 * i + 0.1), 0.98 * Math.Sin(0.5 * i + 0.1), 0.05 * (i % 5 - 2)), 0.004, false));
            DMesh3 without = new DMesh3(m);
            Reduce(without, 0.4, false);
            Reducer r = Reduce(m, 0.4);
            Assert.Equal(0, r.PartJumpsRefused);
            Assert.True(m.TriangleCount < 48 + 12 * 8 - 20);
            Assert.Equal(Key(without), Key(m));
        }

        // a part that crosses the surface already has no side: it seldom stands in the way of a collapse (only if all corners of its probe say so;
        // 9 of these 100 results change, 42 if one corner decides)
        [Fact]
        public void APartThatCrossesTheSurface_SeldomChangesTheResult()
        {
            int changed = 0;
            for (int i = 0; i < 100; ++i) {
                DMesh3 m = ReducerPartJumpTests.Sphere(8);
                Vector3d d = new Vector3d(Math.Cos(i), Math.Sin(i), Math.Cos(2.2 * i)).Normalized;
                ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(d * (0.975 + 0.0001 * i), 0.05, false));
                DMesh3 without = new DMesh3(m);
                Reduce(without, 0.1, false);
                Reduce(m, 0.1);
                changed += Key(without) == Key(m) ? 0 : 1;
            }
            Assert.True(changed <= 20, changed + " changed");
        }

        // a part that touches an edge of the surface with one corner: that corner says nothing about its side, the others do
        [Fact]
        public void PartsThatTouchTheSurface()
        {
            int wrongBefore = 0;
            for (int k = 0; k < 150; ++k) {
                DMesh3 m = ReducerPartJumpTests.Sphere(8, Coarse);       // (so the middle of an edge is exactly on it)
                int edge = 7 * k % m.MaxEdgeID;
                Vector3d middle = m.GetEdgePoint(edge, 0.5);
                Index2i ends = m.GetEdgeV(edge);
                Assert.Equal(Vector3d.Zero, (middle - m.GetVertex(ends.a)).Cross(middle - m.GetVertex(ends.b)));
                int first = AddTouching(m, edge, 0.992);
                ReducerPartJumpTests.Numbered(m);
                DMesh3 without = new DMesh3(m);
                Assert.Equal(1, Side(m, first));
                Reduce(without, 0.08, false);
                if (Side(without, first) != 1)
                    wrongBefore++;
                Reduce(m, 0.08);
                Assert.Equal(1, Side(m, first));
            }
            Assert.True(wrongBefore > 10, wrongBefore + " wrong without the check");
        }

        // the similarity harness; the scales by a power of two give the same bits
        [Theory]
        [InlineData(6)]
        [InlineData(40)]
        public void Similarities(int parts)
        {
            DMesh3 m = Scene(parts);
            string before = ReducerPartJumpTests.Sides(m), key = null;
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                Reducer r = Reduce(moved, 0.12);
                Assert.True(r.PartJumpsRefused > 0, s.Name);
                Assert.True(before == ReducerPartJumpTests.Sides(moved), s.Name);
                if (s.Name == "identity")
                    key = Key(moved);
                else if (s.Rotation.EpsilonEqual(Matrix3d.Identity, 0) && s.Translation == Vector3d.Zero && Math.Log(s.Scale, 2) % 1 == 0)
                    Assert.True(key == Key(moved, s.Scale), s.Name);
            }
        }

        [Fact]
        public void TwoReductionsWithOneInstance_AreThoseOfTwoInstances()
        {
            DMesh3 one = Scene(40), two = Scene(40);
            var r = new Reducer(one) { PreventSelfIntersections = true };
            r.ReduceToTriangleCount(400);
            r.ReduceToTriangleCount(220);
            foreach (int n in new[] { 400, 220 })
                new Reducer(two) { PreventSelfIntersections = true }.ReduceToTriangleCount(n);
            Assert.True(r.PartJumpsRefused > 0);
            Assert.Equal(Key(two), Key(one));
        }

        // parts at a corner: a ray in +x from the probe of one part goes exactly through vertices and edges of the ball
        [Fact]
        public void PartsOnTheAxesOfTheBall()
        {
            for (int axis = 0; axis < 3; ++axis)
                for (int side = -1; side <= 1; side += 2)
                    foreach (bool hollow in new[] { true, false }) {
                        Vector3d d = Vector3d.Zero;
                        d[axis] = side * (hollow ? 0.93 : 1.03);
                        DMesh3 m = ReducerPartJumpTests.Numbered(ReducerPartJumpTests.Joined(ReducerPartJumpTests.Sphere(8), ReducerPartJumpTests.Octahedron(d, 0.015, hollow)));
                        string before = ReducerPartJumpTests.Sides(m);
                        Reduce(m, 0.09);
                        Assert.Equal(before, ReducerPartJumpTests.Sides(m));
                    }
        }

        // a ball in a ring that touches it along its equator: the edges of the contact collapse in pairs, one in the ball and one in the ring, and either of the
        // two can jump over a hollow space in the ball
        [Fact]
        public void PairedContacts_KeepTheHollowSpaceInTheBall()
        {
            int wrongBefore = 0, refused = 0;
            foreach (int n in new[] { 8, 12 })
                foreach (double z in new[] { -0.03, 0, 0.03 })
                    foreach (double angle in new[] { 0.1, 1.2, 2.3 }) {
                        DMesh3 m = ReducerPartJumpTests.Joined(ReducerPartJumpTests.Sphere(n), RingAroundEquator(2 * n));
                        ReducerPartJumpTests.Numbered(ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(new Vector3d(0.95 * Math.Cos(angle), 0.95 * Math.Sin(angle), z), 0.01, true)));
                        Assert.Equal((1, 0), SidesOfThirdPart(m));
                        DMesh3 without = new DMesh3(m);
                        Reduce(without, 0.04, false, r => r.PairCoincidentVertices = true);
                        if (SidesOfThirdPart(without) != (1, 0))
                            wrongBefore++;
                        Reducer with = Reduce(m, 0.04, true, r => r.PairCoincidentVertices = true);
                        Assert.True(with.PairedCollapses > 0);
                        if (with.PartJumpsRefused > 0)
                            refused++;
                        Assert.Equal((1, 0), SidesOfThirdPart(m));
                    }
            Assert.True(wrongBefore >= 5 && refused >= wrongBefore, wrongBefore + " wrong without the check, " + refused + " with a refused jump");
        }

        // a ring with a triangle as its section, whose inner corner lies on the k vertices of the equator of ReducerPartJumpTests.Sphere(k / 2)
        static DMesh3 RingAroundEquator(int k)
        {
            var m = new DMesh3();
            DMesh3 ball = ReducerPartJumpTests.Sphere(k / 2);
            for (int j = 0; j < k; ++j) {
                double v = 2 * Math.PI * j / k;
                m.AppendVertex(ball.GetVertex(1 + (k / 4 - 1) * k + j));
                m.AppendVertex(new Vector3d(1.4 * Math.Cos(v), 1.4 * Math.Sin(v), 0.3));
                m.AppendVertex(new Vector3d(1.4 * Math.Cos(v), 1.4 * Math.Sin(v), -0.3));
            }
            int V(int i, int j) => 3 * (j % k) + i % 3;
            for (int j = 0; j < k; ++j)
                for (int i = 0; i < 3; ++i) {
                    m.AppendTriangle(V(i, j), V(i + 1, j + 1), V(i, j + 1));
                    m.AppendTriangle(V(i, j), V(i + 1, j), V(i + 1, j + 1));
                }
            return m;
        }

        // the winding numbers of the first and the second part around the third
        static (int, int) SidesOfThirdPart(DMesh3 m)
        {
            Vector3d p = m.GetVertex(m.GetTriangle(m.TriangleIndices().First(t => m.GetTriangleGroup(t) == 3)).a);
            var w = new double[4];
            foreach (int t in m.TriangleIndices())
                w[m.GetTriangleGroup(t)] += m.GetTriSolidAngle(t, ref p);
            return ((int)Math.Round(w[1] / (4 * Math.PI)), (int)Math.Round(w[2] / (4 * Math.PI)));
        }

        // a part that shares a vertex with the surface: that vertex says nothing about its side, the others do
        [Fact]
        public void PartsThatShareAVertexWithTheSurface()
        {
            int wrongBefore = 0;
            for (int first = 0; first < 3; ++first)
                for (int k = 20; k < 60; k += 3) {
                    DMesh3 m = ReducerPartJumpTests.Sphere(8);
                    Vector3d p = m.GetVertex(k), side = p.UnitCross(new Vector3d(0.3, 0.2, 0.9)), other = p.Cross(side), c = 0.95 * (p + 0.25 * side).Normalized;
                    int a = m.AppendVertex(c + 0.02 * side), b = m.AppendVertex(c - 0.01 * side + 0.02 * other), d = m.AppendVertex(c - 0.01 * side - 0.02 * other);
                    var corners = new[] { k, a, b, d };
                    foreach (var t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 1), new Index3i(1, 3, 2) })     // (the triangle with the lowest id is the probe)
                        m.AppendTriangle(corners[t[first]], corners[t[(first + 1) % 3]], corners[t[(first + 2) % 3]]);
                    ReducerPartJumpTests.Numbered(m);
                    DMesh3 without = new DMesh3(m);
                    Reduce(without, 0.05, false);
                    wrongBefore += Side(without, k) == Side(m, k) ? 0 : 1;
                    int side0 = Side(m, k);
                    Reduce(m, 0.05);
                    Assert.Equal(side0, Side(m, k));
                }
            Assert.True(wrongBefore > 0, "no scene that goes wrong without the check");
        }

        // the winding number of the ball around the corners of the small part that are not the shared vertex k
        static int Side(DMesh3 m, int k)
        {
            int w = 0, n = 0;
            foreach (int v in m.TriangleIndices().Where(t => m.GetTriangleGroup(t) == 2).SelectMany(t => m.GetTriangle(t).array).Distinct().Where(v => v != k)) {
                Vector3d p = m.GetVertex(v);
                double sum = 0;
                foreach (int t in m.TriangleIndices())
                    if (m.GetTriangleGroup(t) == 1)
                        sum += m.GetTriSolidAngle(t, ref p);
                w += (int)Math.Round(sum / (4 * Math.PI));
                ++n;
            }
            return w == 0 ? 0 : w == n ? 1 : -99;
        }

        // passes that look for crossings only at the end: the first pass, the repeats near the crossings it left, and the pass with every collapse checked after
        // them. The first two do not refuse single collapses, the result is compared with the input instead
        [Theory]
        [InlineData(false)]
        [InlineData(true)]      // (an obstacle far away: then the first pass has PreventSelfIntersections on)
        public void LocalizedReplay_KeepsTheParts(bool obstacle)
        {
            int wrongBefore = 0, repeats = 0;
            var far = obstacle ? new DMeshAABBTree3(ReducerPartJumpTests.Octahedron(new Vector3d(9, 0, 0), 0.1, false), true) : null;
            for (int i = 0; i < 40; ++i) {
                DMesh3 m = ReducerPartJumpTests.Sphere(12);
                for (int k = 0; k < 1 + i % 4; ++k)
                    ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron((0.95 - 0.02 * k) * new Vector3d(Math.Cos(i + k), Math.Sin(i + 2 * k), Math.Cos(2.2 * i + k)).Normalized, 0.01, true));
                ReducerPartJumpTests.Numbered(m);
                foreach (bool check in new[] { false, true }) {
                    DMesh3 reduced = new DMesh3(m);
                    var stats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(reduced, 0.3, r => { r.AreaWeightedQuadrics = false; r.KeepClearOf = far; r.PreventPartJumps = check; }, MeshRepairMetrics.SelfIntersectionPairs);
                    Assert.Equal(0, stats.FinalSelfIntersections);
                    Assert.True(stats.UsedFullFallback || stats.FinalReducer.PartJumpsRefused == 0);
                    if (check && stats.Rounds > 0 && stats.UsedFullFallback == false)
                        repeats++;
                    bool right = ReducerPartJumpTests.Sides(reduced) == ReducerPartJumpTests.Sides(m);
                    if (check)
                        Assert.True(right, "scene " + i);
                    else if (right == false && stats.InitialSelfIntersections == 0)
                        wrongBefore++;
                }
            }
            Assert.True(wrongBefore > 0 && repeats > 0, wrongBefore + " wrong without the check, " + repeats + " right after repeats");
        }

        // the guard against crossings on a part of the mesh only: its check leaves the box of the triangles around a collapse for the check of the parts, which
        // must not use the box of an earlier collapse (without the union query there is no such box)
        [Fact]
        public void GuardOnHalfOfTheMesh_SameResultWithAndWithoutTheSharedBox()
        {
            long refused = 0;
            for (int i = 0; i < 12; ++i) {
                DMesh3 m = Scene(6 + 5 * i), fresh = new DMesh3(m);
                Vector3d d = new Vector3d(Math.Cos(i), Math.Sin(i), Math.Cos(2.2 * i));
                var half = new bool[m.MaxVertexID];
                foreach (int v in m.VertexIndices())
                    half[v] = m.GetVertex(v).Dot(d) > 0;
                Reducer r = Reduce(m, 0.1, true, x => x.LocalizedSelfIntersectionVertices = half);
                Reduce(fresh, 0.1, true, x => { x.LocalizedSelfIntersectionVertices = half; x.SelfIntersectionUnionQuery = false; });
                refused += r.PartJumpsRefused;
                Assert.True(Key(fresh) == Key(m), "scene " + i);
            }
            Assert.True(refused > 12);
        }

        // the same with slabs, whose copies hold only a piece of the surface: the whole result is compared at the end, and the reduction is done again with
        // every collapse checked if a part is on another side. The retry of single slabs is given up then
        [Fact]
        public void SlabsWithLocalizedReplay_KeepTheParts()
        {
            int redone = 0, givenUp = 0, kept = 0;
            Action<Reducer> set = r => { r.PreventSelfIntersections = true; r.AreaWeightedQuadrics = false; r.PreserveBoundaryShape = false; };
            for (int i = 0; i < 30; ++i) {
                DMesh3 m = ReducerPartJumpTests.Sphere(12 + i % 5);
                for (int k = 0; k < 4; ++k) {
                    Vector3d d = new Vector3d(Math.Cos(i + 1.3 * k), Math.Sin(i + 1.7 * k), Math.Cos(2.2 * i + k)).Normalized;
                    ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron((k % 2 == 0 ? 0.97 : 1.015) * d, 0.006, k % 2 == 0));
                }
                if (MeshRobustRepair.NotCleanReason(m) != "")
                    continue;
                ShellNesting before = ShellNesting.Of(m);
                double error = 0.05 * (1 + i % 6);
                var slabs = new PartitionedReduction { Slabs = 4, MaxThreads = 1, Configure = set, UseLocalizedReplay = true };
                DMesh3 reduced = slabs.Reduce(m, error);
                Assert.True(slabs.UseLocalizedReplay);
                Assert.True(before.SameCountsAs(ShellNesting.Of(reduced)), "scene " + i);
                redone += slabs.PartRedos;
                // (repeated runs and threads give the same)
                Assert.Equal(Key(reduced), Key(new PartitionedReduction { Slabs = 4, MaxThreads = 4, Configure = set, UseLocalizedReplay = true }.Reduce(m, error)));

                var first = new PartitionedReduction { Slabs = 4, MaxThreads = 1, Configure = set, CaptureRound0 = true };
                first.Reduce(m, error);
                var retry = new PartitionedReduction { Slabs = 4, MaxThreads = 1, UseLocalizedReplay = true };
                DMesh3 again = retry.RetrySlabs(first.Round0, first.Round1, new[] { true, false, false, true }, AxisAlignedBox3d.Empty, 4 * first.Round0.Gap, set, set);
                givenUp += retry.PartRedos;
                Assert.Equal(retry.PartRedos > 0, again == null);
                if (again != null) {
                    kept++;
                    Assert.True(before.SameCountsAs(ShellNesting.Of(again)), "scene " + i + ", retry");
                }
            }
            Assert.True(redone > 0 && givenUp > 0 && kept > 10, redone + " done again, " + givenUp + " retries given up, " + kept + " kept");
        }

        // small whole numbers, so that many points are exactly on an edge, a corner or the plane; flat and doubled corners included
        [Fact]
        public void PointOnTriangle_AgainstWholeNumbers()
        {
            var random = new Random(5);
            int on = 0, inPlaneOff = 0, flat = 0;
            for (int i = 0; i < 60000; ++i) {
                Vector3d a = Whole(random), b = Whole(random), c = Whole(random), p = Whole(random);
                bool found = ShellNesting.IsOnTriangle(ref a, ref b, ref c, ref p);
                // p = a + u (b - a) + v (c - a), solved in whole numbers
                Vector3d e = b - a, f = c - a, q = p - a, n = e.Cross(f);
                bool expected;
                if (n == Vector3d.Zero) {
                    flat++;
                    expected = OnSegment(a, b, p) || OnSegment(b, c, p) || OnSegment(c, a, p);
                } else {
                    double nn = n.Dot(n), u = q.Cross(f).Dot(n), v = e.Cross(q).Dot(n);
                    expected = q.Dot(n) == 0 && u >= 0 && v >= 0 && u + v <= nn;
                    inPlaneOff += q.Dot(n) == 0 && expected == false ? 1 : 0;
                }
                Assert.True(expected == found, a + " " + b + " " + c + " " + p);
                on += expected ? 1 : 0;
            }
            Assert.True(on > 1000 && inPlaneOff > 1000 && flat > 1000, on + " " + inPlaneOff + " " + flat);
        }

        static Vector3d Whole(Random random) => new Vector3d(random.Next(4), random.Next(4), random.Next(3));

        static bool OnSegment(Vector3d a, Vector3d b, Vector3d p) => (b - a).Cross(p - a) == Vector3d.Zero && (p - a).Dot(p - b) <= 0;

        // a part that touches the inside of another one with a corner is inside, wherever on the surface that is
        [Fact]
        public void ShellNesting_PartsThatTouchByPosition()
        {
            DMesh3 ball = ReducerPartJumpTests.Sphere(8, Coarse);
            for (int edge = 0; edge < ball.MaxEdgeID; ++edge)
                foreach (bool within in new[] { true, false }) {
                    var m = new DMesh3(ball);
                    AddTouching(m, edge, within ? 0.992 : 1.03);
                    Assert.Equal(within ? 1 : 0, ShellNesting.Of(m).PairCount);
                }
        }

        // (so the middle of an edge has no rounding and is exactly on it)
        static Vector3d Coarse(Vector3d p) => new Vector3d(Math.Round(p.x * 65536) / 65536, Math.Round(p.y * 65536) / 65536, Math.Round(p.z * 65536) / 65536);

        // a small tetrahedron with one corner in the middle of an edge and the others at c = depth * middle; the id of that corner
        static int AddTouching(DMesh3 m, int edge, double depth)
        {
            Vector3d middle = m.GetEdgePoint(edge, 0.5), d = middle.Normalized, side = d.UnitCross(new Vector3d(0.3, 0.2, 0.9)), other = d.Cross(side), c = depth * middle;
            int first = m.AppendVertex(middle);
            m.AppendVertex(c + 0.003 * side); m.AppendVertex(c - 0.002 * side + 0.003 * other); m.AppendVertex(c - 0.002 * side - 0.003 * other);
            foreach (var t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 1), new Index3i(1, 3, 2) })
                m.AppendTriangle(first + t.a, first + t.b, first + t.c);
            return first;
        }

        [Fact]
        public void ShellNesting_SameCounts()
        {
            DMesh3 Balls(params (double x, double r)[] balls) {
                var m = new DMesh3();
                foreach (var (x, r) in balls)
                    ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(new Vector3d(x, 0.001, 0.002), r, false));
                return m;
            }
            ShellNesting three = ShellNesting.Of(Balls((0, 1), (0, 0.5), (0, 0.1)));
            Assert.True(three.SameCountsAs(ShellNesting.Of(Balls((7, 0.1), (7, 1), (7, 0.5)))));
            Assert.False(three.SameCountsAs(ShellNesting.Of(Balls((0, 1), (0, 0.5), (3, 0.1)))));
            Assert.False(three.SameCountsAs(ShellNesting.Of(Balls((0, 1), (0, 0.5)))));
            // (two pairs each: a chain has one part inside the other one's pair, two rows of two do not)
            Assert.False(ShellNesting.Of(Balls((0, 1), (-0.4, 0.1), (0.4, 0.1), (5, 1))).SameCountsAs(ShellNesting.Of(Balls((0, 1), (0, 0.1), (5, 1), (5, 0.1)))));
        }

        // open surfaces: a part keeps its side of the sheet away from the border (collapses at the border enclose nothing and are not judged)
        [Fact]
        public void OpenSurface_KeepsAPartOnItsSide()
        {
            int wrongBefore = 0;
            foreach (double at in new[] { 0.94, 0.96, 0.975 }) {
                DMesh3 m = ReducerPartJumpTests.Sphere(12);
                foreach (int t in m.TriangleIndices().ToArray())
                    if (m.GetTriCentroid(t).z < -0.3)
                        m.RemoveTriangle(t);
                Vector3d place = at * new Vector3d(0.5, 0.4, 0.8).Normalized;
                ReducerPartJumpTests.Numbered(ReducerPartJumpTests.Joined(m, ReducerPartJumpTests.Octahedron(place, 0.01, false)));
                foreach (double fraction in new[] { 0.2, 0.15, 0.1 }) {
                    DMesh3 without = new DMesh3(m), with = new DMesh3(m);
                    Reduce(without, fraction, false);
                    Reduce(with, fraction);
                    Assert.True(ShareAround(m) > 0.5 && ShareAround(with) > 0.5, at + ", " + fraction + ": " + ShareAround(m) + " before, " + ShareAround(without) + " without the check, " + ShareAround(with) + " with it");
                    if (ShareAround(without) < 0.5)
                        wrongBefore++;
                }
            }
            Assert.True(wrongBefore > 0, "no scene that goes wrong without the check");
        }

        // how much of the full solid angle around the second part the first one covers (more than half: the part lies on its inner side)
        static double ShareAround(DMesh3 m)
        {
            Vector3d p = m.GetVertex(m.GetTriangle(m.TriangleIndices().First(t => m.GetTriangleGroup(t) == 2)).a);
            return m.TriangleIndices().Where(t => m.GetTriangleGroup(t) == 1).Sum(t => m.GetTriSolidAngle(t, ref p)) / (4 * Math.PI);
        }
    }
}
