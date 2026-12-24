using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2230: the self-intersection join of MeshRepairMetrics with hubs (vertices of at least HubDegree triangles): the triangles of a
    /// star are never joined by their boxes (they all overlap) but by MeshStarIntersections's candidates and the same exact pair
    /// test. The result must be the join's result without hubs, on every input: the oracle is the all-pairs loop over the same exact
    /// test, on random soups (shared and unwelded coincident vertices, degenerate and duplicated triangles), defective stars, bowties.
    /// The tests set HubDegree (a setting of the calling thread, so other test classes are not slowed down).
    /// </summary>
    [Collection("MeshStarHub")]
    public class MeshRepairMetricsStarTests
    {
        // the all-pairs reference: the pairs of non-degenerate triangles that intersect by the exact test of the join
        internal static List<Index2i> Brute(DMesh3 mesh)
        {
            var t = new List<int>();
            foreach (int id in mesh.TriangleIndices()) {
                Triangle3d T = Tri(mesh, id);
                if (!ExactTriangleIntersection.IsDegenerate(ref T)) t.Add(id);
            }
            var res = new List<Index2i>();
            for (int i = 0; i < t.Count; ++i) {
                Triangle3d A = Tri(mesh, t[i]);
                for (int j = i + 1; j < t.Count; ++j) {
                    Triangle3d B = Tri(mesh, t[j]);
                    if (Remesher.pair_intersects(mesh.GetTriangle(t[i]), ref A, mesh.GetTriangle(t[j]), ref B))
                        res.Add(new Index2i(t[i], t[j]));
                }
            }
            res.Sort((x, y) => x.a != y.a ? x.a.CompareTo(y.a) : x.b.CompareTo(y.b));
            return res;
        }

        static Triangle3d Tri(DMesh3 m, int id) { var I = m.GetTriangle(id); return new Triangle3d(m.GetVertex(I.a), m.GetVertex(I.b), m.GetVertex(I.c)); }

        static string Show(List<Index2i> l) => string.Join(" ", l.Take(12).Select(p => p.a + "-" + p.b)) + (l.Count > 12 ? " ..." : "") + " (" + l.Count + ")";

        // runs f with HubDegree = d
        static T With<T>(int d, Func<T> f)
        {
            int old = MeshRepairMetrics.HubDegree;
            MeshRepairMetrics.HubDegree = d;
            try { return f(); } finally { MeshRepairMetrics.HubDegree = old; }
        }

        // a soup on a grid of 1/8 (dyadic: exact in every 2^k frame): triangles of random vertices of a small pool; where DMesh3 refuses a
        // triangle (a third triangle on an edge, a duplicate) it is appended with fresh vertices at the same positions (unwelded)
        internal static DMesh3 Soup(int seed, int vertices, int triangles, Similarity frame = null)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            var pos = new Vector3d[vertices];
            var id = new int[vertices];
            for (int i = 0; i < vertices; ++i) {
                pos[i] = new Vector3d(rnd.Next(0, 9) / 8.0, rnd.Next(0, 9) / 8.0, rnd.Next(0, 9) / 8.0);
                if (frame != null) pos[i] = frame.Apply(pos[i]);
                id[i] = m.AppendVertex(pos[i]);
            }
            for (int k = 0; k < triangles; ++k) {
                int a = rnd.Next(vertices), b = rnd.Next(vertices), c = rnd.Next(vertices);
                if (a == b || b == c || a == c) continue;
                if (m.AppendTriangle(id[a], id[b], id[c]) < 0)
                    m.AppendTriangle(m.AppendVertex(pos[a]), m.AppendVertex(pos[b]), m.AppendVertex(pos[c]));
            }
            return m;
        }

        // a fan of d triangles around a hub (a planar disk of radius 50, or a cone of height 20), rotated; swapped: rim points exchanged so
        // that triangles overlap beyond the hub
        internal static DMesh3 Fan(int d, double apexHeight, Matrix3d r, bool swapped)
        {
            var m = new DMesh3();
            int hub = m.AppendVertex(r * new Vector3d(0, 0, apexHeight));
            var rim = new int[d];
            for (int i = 0; i < d; ++i) {
                double a = 2 * Math.PI * i / d;
                rim[i] = m.AppendVertex(r * new Vector3d(50 * Math.Cos(a), 50 * Math.Sin(a), 0));
            }
            if (swapped) {
                int k = d / 3;
                foreach (var (x, y) in new[] { (k, k + 5), (k + 40, k + 43) }) {
                    Vector3d t = m.GetVertex(rim[x]);
                    m.SetVertex(rim[x], m.GetVertex(rim[y]));
                    m.SetVertex(rim[y], t);
                }
            }
            for (int i = 0; i < d; ++i)
                m.AppendTriangle(hub, rim[i], rim[(i + 1) % d]);
            return m;
        }

        // two fans that have the hub in common and nothing else: bowtie vertex. tilted: the second fan lies in a plane through the hub
        // that cuts the first (they intersect beyond the hub); otherwise it lies above the first (a double cone: no hit)
        internal static DMesh3 Bowtie(int d, bool tilted)
        {
            var m = new DMesh3();
            int hub = m.AppendVertex(Vector3d.Zero);
            for (int layer = 0; layer < 2; ++layer) {
                var rim = new int[d];
                for (int i = 0; i < d; ++i) {
                    double a = 2 * Math.PI * i / d;
                    Vector3d p = new Vector3d(10 * Math.Cos(a), 10 * Math.Sin(a), layer == 0 ? 3 : (tilted ? 10 * Math.Sin(a + 0.5) : 5));
                    rim[i] = m.AppendVertex(p);
                }
                for (int i = 0; i < d; ++i)
                    m.AppendTriangle(hub, rim[i], rim[(i + 1) % d]);
            }
            return m;
        }

        static void AssertSame(DMesh3 mesh, string what)
        {
            List<Index2i> expected = Brute(mesh);
            foreach (int hd in new[] { 2, 3, 4, 6, 64, int.MaxValue }) {
                List<Index2i> got = With(hd, () => MeshRepairMetrics.SelfIntersectionPairs(mesh));
                Assert.True(expected.SequenceEqual(got), $"{what}, HubDegree {hd}: expected {Show(expected)}, got {Show(got)}");
                Assert.Equal(expected.Count > 0, With(hd, () => MeshRepairMetrics.HasSelfIntersections(mesh)));
                Assert.Equal(expected.Count, With(hd, () => MeshRepairMetrics.SelfIntersections(mesh)));
            }
        }

        // a flat grid of n x n cells (two triangles per cell, interior vertices of degree 6) with three triangles that pierce it
        static DMesh3 PiercedGrid(int n)
        {
            var m = new DMesh3();
            var id = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) id[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]);
                    m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                }
            foreach (var (x, y) in new[] { (2.25, 3.5), (n - 3.25, n - 4.5), (n / 2 + 0.5, 1.25) }) {
                int a = m.AppendVertex(new Vector3d(x, y, -1)), b = m.AppendVertex(new Vector3d(x + 0.5, y, 1)), c = m.AppendVertex(new Vector3d(x, y + 0.5, 1));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        // many hubs (#2245 review): with HubDegree 6 every interior vertex of the grid is a hub, and the groups of neighbouring hubs touch
        [Fact]
        public void GridWhereEveryVertexIsAHub_GivesTheAllPairsResult()
        {
            DMesh3 mesh = PiercedGrid(14);
            List<Index2i> expected = Brute(mesh);
            Assert.NotEmpty(expected);
            List<Index2i> got = With(6, () => MeshRepairMetrics.SelfIntersectionPairs(mesh));
            Assert.True(expected.SequenceEqual(got), $"expected {Show(expected)}, got {Show(got)}");
            Assert.True(MeshRepairMetrics.LastJoinHubs >= 13 * 13 - 10, "hubs " + MeshRepairMetrics.LastJoinHubs);
            // the same in the exact frames and with HubDegree 2 (every vertex of a triangle pair a hub)
            AssertSame(mesh, "pierced grid");
        }

        // HubDegree is a setting of the calling thread: a test that lowers it cannot slow down the tests that run in parallel on other threads
        [Fact]
        public void HubDegree_IsPerThread()
        {
            Assert.Equal(MeshRepairMetrics.DefaultHubDegree, MeshRepairMetrics.HubDegree);
            int other = -1;
            With(2, () => {
                Assert.Equal(2, MeshRepairMetrics.HubDegree);
                var th = new System.Threading.Thread(() => other = MeshRepairMetrics.HubDegree);
                th.Start(); th.Join();
                return 0;
            });
            Assert.Equal(MeshRepairMetrics.DefaultHubDegree, other);
            Assert.Equal(MeshRepairMetrics.DefaultHubDegree, MeshRepairMetrics.HubDegree);
        }

        // random soups in every frame: shared vertices, unwelded coincident vertices, duplicated and degenerate triangles
        [Theory]
        [MemberData(nameof(Frames))]
        public void RandomSoups_GiveTheAllPairsResult(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            int withPairs = 0;
            for (int seed = 0; seed < 12; ++seed) {
                DMesh3 soup = Soup(seed, 14 + seed % 5, 70 + 5 * seed, s);
                if (Brute(soup).Count > 0) withPairs++;
                AssertSame(soup, $"soup {seed}, frame {frame}");
            }
            Assert.True(withPairs > 3, "the soups hit nothing: the test does not reach the join");
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [InlineData(0.0, false)]
        [InlineData(0.0, true)]
        [InlineData(20.0, false)]
        [InlineData(20.0, true)]
        public void Fans_GiveTheAllPairsResult(double apexHeight, bool swapped)
        {
            Matrix3d r = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            DMesh3 fan = Fan(300, apexHeight, r, swapped);
            Assert.Equal(swapped, Brute(fan).Count > 0);
            AssertSame(fan, $"fan height {apexHeight} swapped {swapped}");
            // not rotated, and in a UTM-like frame (|hub| much larger than the link distances)
            DMesh3 utm = Fan(300, apexHeight, Matrix3d.Identity, swapped);
            foreach (int v in utm.VertexIndices().ToList())
                utm.SetVertex(v, utm.GetVertex(v) + new Vector3d(412043.5, 5712043.25, 113.75));
            AssertSame(utm, $"utm fan height {apexHeight} swapped {swapped}");
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Bowties_GiveTheAllPairsResult(bool tilted)
        {
            DMesh3 bow = Bowtie(60, tilted);
            Assert.Equal(tilted, Brute(bow).Count > 0);
            AssertSame(bow, "bowtie tilted " + tilted);
        }

        // a hub whose triangle has another corner at the hub's position but with another id: the two meet at a vertex of two ids, which is
        // a contact for the join (IntersectsBeyondShared compares ids), so no star may skip it
        [Fact]
        public void UnweldedCopyOfTheHub_StaysACandidate()
        {
            Matrix3d r = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            DMesh3 fan = Fan(200, 0, r, false);
            int copy = fan.AppendVertex(fan.GetVertex(0));      // the hub's position, another id
            int u1 = fan.AppendVertex(r * new Vector3d(30, 0, 5)), u2 = fan.AppendVertex(r * new Vector3d(0, 30, 5));
            Assert.True(fan.AppendTriangle(copy, u1, u2) >= 0);
            Assert.True(Brute(fan).Count > 0);        // (the copy touches the hub's triangles at one position)
            AssertSame(fan, "fan with an unwelded copy of the hub");
        }

        // two fans in one plane whose disks touch in one point, each rim vertex of its own id: the boxes of the two groups touch (they do not
        // overlap), and the contact is a self-intersection of the join, so the cross pairs of two groups must run for touching boxes
        [Fact]
        public void TwoFansThatTouchAtAPoint_AreJoined()
        {
            var m = new DMesh3();
            foreach (double cx in new[] { -1.0, 1.0 }) {
                int hub = m.AppendVertex(new Vector3d(cx, 0, 0));
                var rim = new int[8];
                for (int i = 0; i < 8; ++i) {
                    double a = 2 * Math.PI * i / 8;
                    // (the circle of radius 1: the rim vertex of i = 0 for cx = -1 is (0, 0, 0), and the one of i = 4 for cx = 1 too)
                    rim[i] = m.AppendVertex(new Vector3d(cx + Math.Round(Math.Cos(a), 6), Math.Round(Math.Sin(a), 6), 0));
                }
                for (int i = 0; i < 8; ++i)
                    m.AppendTriangle(hub, rim[i], rim[(i + 1) % 8]);
            }
            Assert.NotEmpty(Brute(m));
            AssertSame(m, "two fans that touch");
            Assert.Equal(2, With(4, () => { MeshRepairMetrics.SelfIntersectionPairs(m); return MeshRepairMetrics.LastJoinHubs; }));
        }

        // HasNewSelfIntersections (the snap check of InputGrid) goes through the same join with its own pair test: the same answer for every
        // HubDegree, on soups and their snapped copies
        [Fact]
        public void HasNewSelfIntersections_IsTheSame_WithAndWithoutHubs()
        {
            int trues = 0, falses = 0;
            for (int seed = 0; seed < 40; ++seed) {
                DMesh3 before = Soup(200 + seed, 40, 6 + seed % 14);
                DMesh3 after = SolidBooleanPipeline.Snapped(before, 1.0 / 16 + 0.0625 * (seed % 3), out _);
                bool expected = With(int.MaxValue, () => MeshRepairMetrics.HasNewSelfIntersections(before, after));
                foreach (int hd in new[] { 2, 3, 5, 64 })
                    Assert.Equal(expected, With(hd, () => MeshRepairMetrics.HasNewSelfIntersections(before, after)));
                if (expected) trues++; else falses++;
            }
            Assert.True(trues > 3 && falses > 3, $"the test needs both answers: {trues} true, {falses} false");
        }

        // the order the work items give the pairs (before the final sort) is fixed: parallel equals serial and repeats
        [Fact]
        public void Join_IsDeterministic_InPairsAndOrder()
        {
            Matrix3d r = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            DMesh3 fan = Fan(400, 20, r, true);
            DMesh3 soup = Soup(3, 18, 130);
            foreach (DMesh3 mesh in new[] { fan, soup }) {
                Func<List<Index2i>> unsorted = () => With(4, () => {
                    MeshRepairMetrics.RecordUnsorted = true;
                    try { MeshRepairMetrics.SelfIntersectionPairs(mesh); return MeshRepairMetrics.LastJoinUnsorted; }
                    finally { MeshRepairMetrics.RecordUnsorted = false; }
                });
                List<Index2i> first = unsorted(), again = unsorted();
                List<Index2i> serial = ScenarioParts.Serial(unsorted);
                Assert.True(first.Count > 0);
                Assert.True(first.SequenceEqual(again), "a repeated run gives the pairs in another order");
                Assert.True(first.SequenceEqual(serial), "serial gives the pairs in another order than parallel");
            }
        }

        // invariance: the counts are the same, bit for bit, in the frames that are exact (a soup on the dyadic grid)
        [Theory]
        [MemberData(nameof(Frames))]
        public void Counts_AreInvariant_InTheExactFrames(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            if (!s.IsExact) return;
            for (int seed = 0; seed < 6; ++seed) {
                DMesh3 plain = Soup(100 + seed, 16, 100), framed = Soup(100 + seed, 16, 100, s);
                Assert.Equal(With(3, () => MeshRepairMetrics.SelfIntersections(plain)), With(3, () => MeshRepairMetrics.SelfIntersections(framed)));
            }
        }

        // the work on a fan (a disk around one hub) grows by about 2 per doubling of its degree: the join without hubs does d (d - 1) / 2
        [Fact]
        public void WorkOnAFan_GrowsLinearly_NotQuadratically()
        {
            Matrix3d r = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            var work = new List<long>();
            foreach (int d in new[] { 1000, 2000, 4000, 8000 }) {
                DMesh3 fan = Fan(d, 0, r, false);
                Assert.False(MeshRepairMetrics.HasSelfIntersections(fan));
                Assert.Equal(1, MeshRepairMetrics.LastJoinHubs);
                Assert.Equal(0, MeshRepairMetrics.LastJoinStarsAllPairs);
                work.Add(MeshRepairMetrics.LastJoinWork);
            }
            for (int i = 1; i < work.Count; ++i)
                Assert.True(work[i] <= 2.5 * work[i - 1], $"the work of the join grew from {work[i - 1]} to {work[i]} for twice the triangles: {string.Join(", ", work)}");
            // the same fan without hubs: the box pairs of all the pairs of the star
            Assert.False(With(int.MaxValue, () => MeshRepairMetrics.HasSelfIntersections(Fan(2000, 0, r, false))));
            Assert.True(MeshRepairMetrics.LastJoinWork > 100 * work[1], "the join without hubs does not do much more work than the join with them: " + MeshRepairMetrics.LastJoinWork + " against " + work[1]);
        }

        // a cylinder with fan caps: the pairs of the stars (80 % of the box pairs) are not enumerated any more; what is left are the box
        // pairs of the caps with the wall (a second, held step: long thin triangles), so the work is much below that of the join without hubs
        [Fact]
        public void WorkOnAFanCylinder_IsBelowTheJoinWithoutHubs()
        {
            Matrix3d r = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
            DMesh3 cyl = ScenarioParts.Cylinder(0, 0, 0, 10, 50, 2000);
            foreach (int v in cyl.VertexIndices().ToList()) cyl.SetVertex(v, r * cyl.GetVertex(v));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(cyl));
            Assert.Equal(2, MeshRepairMetrics.LastJoinHubs);          // the two centres of the caps
            long with = MeshRepairMetrics.LastJoinWork;
            Assert.False(With(int.MaxValue, () => MeshRepairMetrics.HasSelfIntersections(cyl)));
            long without = MeshRepairMetrics.LastJoinWork;
            Assert.True(with * 3 < without, $"the join with hubs did {with} against {without}");
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshRepairMetricsStarTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshRepairMetricsStarTests
            {
                // a fan of 20000 triangles around one hub (200 million pairs; the all-pairs loop takes about 4 s) is checked in a fraction of a
                // second (the mesh itself takes longer to build: DMesh3 appends to a hub in time proportional to its degree)
                [Fact]
                public void FanOf20kTriangles_IsCheckedInAFractionOfASecond()
                {
                    Matrix3d r = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37);
                    DMesh3 fan = Fan(20000, 0, r, false);
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    Assert.False(MeshRepairMetrics.HasSelfIntersections(fan));
                    Assert.True(sw.ElapsedMilliseconds < 3000, "the check took " + sw.ElapsedMilliseconds + " ms");
                }
            }
        }

        // a star that the prefilter gives up on: 100 nested cones with the same apex and the same azimuths (every triangle has the
        // azimuths of three triangles of every other cone: about 300 candidates a triangle, far above the budget of 64), and no hit. The join then
        // tests all the pairs of that star, as before, with the same result
        [Fact]
        public void AStarWithManyCandidates_IsTestedAsAllPairs()
        {
            const int d = 40, layers = 100;
            var m = new DMesh3();
            int hub = m.AppendVertex(Vector3d.Zero);
            for (int l = 1; l <= layers; ++l) {
                var rim = new int[d];
                for (int i = 0; i < d; ++i) {
                    double a = 2 * Math.PI * i / d;
                    rim[i] = m.AppendVertex(new Vector3d(Math.Round(5 * Math.Cos(a) * 1024) / 1024, Math.Round(5 * Math.Sin(a) * 1024) / 1024, 5 * l));     // (dyadic: the exact coplanarity of the fold below)
                }
                for (int i = 0; i < d; ++i)
                    m.AppendTriangle(hub, rim[i], rim[(i + 1) % d]);
            }
            Assert.Empty(Brute(m));
            Assert.Empty(With(64, () => MeshRepairMetrics.SelfIntersectionPairs(m)));
            Assert.Equal(1, MeshRepairMetrics.LastJoinHubs);
            Assert.Equal(1, MeshRepairMetrics.LastJoinStarsAllPairs);
            // with hits (a rim point of the first cone moved up through the second): the same pairs as the all-pairs loop
            m.SetVertex(1 + 1, new Vector3d(Math.Round(5 * Math.Cos(2 * Math.PI / d) * 1024) / 1024, Math.Round(5 * Math.Sin(2 * Math.PI / d) * 1024) / 1024, 12));
            // and a fold between neighbours of the first cone (a rim point moved onto the chord of the two before it: its triangle lies
            // inside the one before, on their shared edge)
            m.SetVertex(1 + 5, (m.GetVertex(1 + 3) + m.GetVertex(1 + 4)) * 0.5);
            List<Index2i> expected = Brute(m);
            Assert.Contains(expected, pr => pr.b == pr.a + 1);       // a hit between consecutive triangles of the star
            Assert.True(expected.SequenceEqual(With(64, () => MeshRepairMetrics.SelfIntersectionPairs(m))), "the star of many candidates gave other pairs than the all-pairs loop");
            Assert.Equal(1, MeshRepairMetrics.LastJoinStarsAllPairs);
        }

        // ---- the prefilter itself (MeshStarIntersections.Candidates) ----

        static Vector3d Z = new Vector3d(0, 0, 1);

        // the candidate keys of the star of the triangles (a_i, b_i) at the origin, the axis of the azimuths given
        static long[] Cand(Vector3d[] a, Vector3d[] b, Vector3d? axis = null) => MeshStarIntersections.Candidates(Vector3d.Zero, a, b, a.Length, axis);

        // the documented bound of the azimuth of a link vertex (the class comment of MeshStarIntersections), computed here from its
        // definition with the basis of the axis Z: e1 = (0, -1, 0)... for the axis (0, 0, 1) the basis is e1 = n x helper (helper: the
        // axis with the smallest component, X here) = (0, 1, 0) and e2 = n x e1 = (-1, 0, 0)
        static double ExpectedBound(Vector3d q)
        {
            Vector3d e1 = new Vector3d(0, 1, 0), e2 = new Vector3d(-1, 0, 0);
            double u = Math.Pow(2, -53), g4 = 4 * u / (1 - 4 * u);
            double x = q.Dot(e1), y = q.Dot(e2);
            double sx = Math.Abs(q.x * e1.x) + Math.Abs(q.y * e1.y) + Math.Abs(q.z * e1.z);
            double sy = Math.Abs(q.x * e2.x) + Math.Abs(q.y * e2.y) + Math.Abs(q.z * e2.z);
            double e = 1.001 * g4 * (sx + sy);
            return 1.5 * e / Math.Sqrt(x * x + y * y) + 4e-15;
        }

        // the bound is the one of the derivation: not a factor smaller (a smaller one would miss rounding), not much larger (the cost)
        [Theory]
        [InlineData(1.0, 0.0, 0.0)]
        [InlineData(1.0, 1.0, 0.0)]
        [InlineData(0.3, -2.0, 5.0)]
        [InlineData(1e6, 3e5, -1e-3)]
        [InlineData(1e-20, 1e-20, 1e-20)]
        public void Bound_FollowsTheDerivation(double x, double y, double z)
        {
            Vector3d q = new Vector3d(x, y, z);
            double got = MeshStarIntersections.BoundOf(Vector3d.Zero, q, Z);
            double expected = ExpectedBound(q);
            Assert.True(Math.Abs(got - expected) <= 1e-12 * expected, $"bound {got:R}, derivation {expected:R}");
            Assert.True(got >= MeshStarIntersections.AtanError && got < 1e-13);
        }

        // the margin: two wedges whose azimuth ranges are apart by g are candidates iff g is within the sum of the bounds
        // (just inside: a candidate, which the exact test then refuses; just outside: none). The bounds are the derivation's
        [Theory]
        [InlineData(0.75, true)]
        [InlineData(0.9, true)]
        [InlineData(1.2, false)]
        [InlineData(2.0, false)]
        public void Margin_DecidesNearTangentArcs(double gapInBounds, bool candidate)
        {
            Vector3d a1 = new Vector3d(1, 0, 0), b1 = new Vector3d(1, 1, 0);
            double dT1 = Math.Max(ExpectedBound(a1), ExpectedBound(b1));
            // second wedge: from azimuth -pi/4 up to -g (the points (1, -1) and (1, -g)); its bound depends on g only in the 16th digit
            double dT2 = Math.Max(ExpectedBound(new Vector3d(1, -1, 0)), ExpectedBound(new Vector3d(1, -1e-14, 0)));
            double g = gapInBounds * (dT1 + dT2);
            Assert.True(g > 0 && g < 1e-13, "the gap is of the size of the bounds: " + g);
            long[] keys = Cand(new[] { a1, new Vector3d(1, -1, 0) }, new[] { b1, new Vector3d(1, -g, 0) }, Z);
            Assert.NotNull(keys);
            Assert.Equal(candidate, keys.Contains((0L << 32) | 1u));
        }

        // the point of azimuth phi (at radius 1) for the axis Z: the basis of Candidates is e1 = (0, 1, 0), e2 = (-1, 0, 0), so the cut at
        // +-pi is the direction (0, -1, 0)
        static Vector3d At(double phi) => new Vector3d(-Math.Sin(phi), Math.Cos(phi), 0);

        // the same margin across the cut at +-pi: the first wedge starts just above the cut (azimuth -pi + 1e-16, so that its interval
        // starts below -pi and only its copy shifted by 2 pi can meet the second wedge), the second ends below +pi (no copy of its own)
        [Theory]
        [InlineData(0.6, true)]
        [InlineData(1.5, false)]
        public void Margin_AcrossTheCut(double gapInBounds, bool candidate)
        {
            double s1 = 1e-16;
            Vector3d a1 = new Vector3d(s1, -1, 0), b1 = At(-Math.PI + 0.5);
            double d1 = Math.Max(ExpectedBound(a1), ExpectedBound(b1));
            double d2 = Math.Max(ExpectedBound(new Vector3d(-1e-14, -1, 0)), ExpectedBound(At(Math.PI - 0.5)));
            double g = gapInBounds * (d1 + d2) - s1;
            // the second wedge ends at azimuth pi - g: the point (-g, -1, 0), its other end at pi - 0.5
            Vector3d a2 = new Vector3d(-g, -1, 0), b2 = At(Math.PI - 0.5);
            long[] keys = Cand(new[] { a1, a2 }, new[] { b1, b2 }, Z);
            Assert.NotNull(keys);
            Assert.Equal(candidate, keys.Contains((0L << 32) | 1u));
        }

        // wedges that meet exactly along a ray (collinear link vertices at other distances: a contact beyond the hub for the exact test)
        // are candidates, whatever the rounding of the two azimuths of the same direction does. Integer directions: the collinearity is exact
        [Theory]
        [InlineData(0, 1.0)]
        [InlineData(1, 131072.0)]
        [InlineData(2, 1.0 / 8388608)]
        public void WedgesThatMeetAlongARay_AreCandidates(int seed, double scale)
        {
            var rnd = new Random(seed);
            int hits = 0;
            for (int c = 0; c < 400; ++c) {
                Func<Vector3d> ints = () => new Vector3d(rnd.Next(-4, 5), rnd.Next(-4, 5), rnd.Next(-4, 5));
                Vector3d hub = (c % 2 == 0 ? Vector3d.Zero : new Vector3d(412043, 5712043, 113)) * scale;
                Vector3d u = ints(), side = ints();
                if (u.LengthSquared == 0 || u.Cross(side).LengthSquared == 0) continue;
                Vector3d p1 = hub + u * scale, p2 = hub + u * (3 * scale);
                Vector3d b1 = hub + (u + side) * scale, b2 = hub + (u - side) * scale;
                var mesh = new DMesh3();
                int h = mesh.AppendVertex(hub);
                mesh.AppendTriangle(h, mesh.AppendVertex(p1), mesh.AppendVertex(b1));
                mesh.AppendTriangle(h, mesh.AppendVertex(b2), mesh.AppendVertex(p2));
                Triangle3d A = Tri(mesh, 0), B = Tri(mesh, 1);
                Assert.True(Remesher.pair_intersects(mesh.GetTriangle(0), ref A, mesh.GetTriangle(1), ref B), "the two wedges share the ray");
                hits++;
                foreach (Vector3d? axis in new Vector3d?[] { null, Z, u, new Vector3d(1, 2, 3) }) {
                    long[] keys = MeshStarIntersections.Candidates(hub, new[] { p1, b2 }, new[] { b1, p2 }, 2, axis);
                    if (keys != null)
                        Assert.True(keys.Contains((0L << 32) | 1u), $"case {c}, axis {axis}: the wedges that share the ray {u} are no candidates");
                }
            }
            Assert.True(hits > 300);
        }

        // the interval across the cut at +-pi: wedges on both sides of the cut are candidates of the wedge that spans it
        [Fact]
        public void IntervalsAcrossTheCut_AreFound()
        {
            Vector3d[] a = { At(Math.PI - 0.05), At(Math.PI - 0.02), At(-Math.PI + 0.01), At(-0.5) };
            Vector3d[] b = { At(-Math.PI + 0.05), At(Math.PI - 0.01), At(-Math.PI + 0.02), At(-0.4) };
            long[] keys = Cand(a, b, Z);
            Assert.NotNull(keys);
            Assert.Contains((0L << 32) | 1u, keys);     // the wedge across the cut and the one before it
            Assert.Contains((0L << 32) | 2u, keys);     // and the one after it
            Assert.DoesNotContain((1L << 32) | 2u, keys);   // those two are apart by 0.03 on each side
            Assert.DoesNotContain((0L << 32) | 3u, keys);
        }

        // a triangle whose wedge contains the axis is paired with all: two wedges that cross along the axis
        [Fact]
        public void WideTriangles_AreCandidatesOfAll()
        {
            Vector3d[] a = { new Vector3d(1, 0, 1), new Vector3d(0, 1, 1), new Vector3d(0, 0, 1), new Vector3d(5, 5, -1) };
            Vector3d[] b = { new Vector3d(-1, 0, 1), new Vector3d(0, -1, 1), new Vector3d(2, 0, 1), new Vector3d(6, 5, -1) };
            long[] keys = Cand(a, b, Z);
            Assert.NotNull(keys);
            Assert.Contains((0L << 32) | 1u, keys);     // the two wedges that contain the axis (and meet there)
            Assert.Contains((0L << 32) | 3u, keys);     // a wide triangle goes with every other one
            Assert.Contains((2L << 32) | 3u, keys);     // (a link vertex on the axis: the azimuth is undefined)
        }

        // the edge of the guard against a wedge whose link vertices are (nearly) antiparallel in the projection, with hand-picked values:
        // the exact antiparallel case, just inside the angle (pi - 2 delta - 1e-12) and just outside it
        [Fact]
        public void NearlyAntiparallelGuard_Edge()
        {
            double delta = 4e-15, edge = Math.PI - 2 * delta - 1e-12;
            Assert.True(MeshStarIntersections.NearlyAntiparallel(Math.PI, delta));                     // exactly antiparallel
            Assert.True(MeshStarIntersections.NearlyAntiparallel(edge + 1e-15, delta));                // just inside the angle
            Assert.False(MeshStarIntersections.NearlyAntiparallel(edge - 1e-15, delta));               // just outside
            Assert.False(MeshStarIntersections.NearlyAntiparallel(Math.PI / 2, delta));
            Assert.False(MeshStarIntersections.NearlyAntiparallel(0, delta));
            // the edge moves with the bound: a larger delta makes the guard fire earlier
            Assert.True(MeshStarIntersections.NearlyAntiparallel(edge - 1e-15, 2e-13));
        }

        // a wedge whose link vertices are nearly antiparallel (azimuths 0 and pi - 1e-13: inside the guard) is wide, so it is a candidate of
        // a wedge that lies on the other side, outside its computed half circle
        [Fact]
        public void NearlyAntiparallelWedge_IsPairedWithAll()
        {
            Vector3d[] a = { At(0), At(Math.PI + 0.5) };
            Vector3d[] b = { At(Math.PI - 1e-13), At(Math.PI + 0.6) };
            long[] keys = Cand(a, b, Z);
            Assert.NotNull(keys);
            Assert.Contains((0L << 32) | 1u, keys);
            // and the same wedge with a clearly shorter arc (azimuths 0 and 3.0) is not: the other wedge is outside it
            Vector3d[] b2 = { At(3.0), At(Math.PI + 0.6) };
            long[] keys2 = Cand(a, b2, Z);
            Assert.NotNull(keys2);
            Assert.DoesNotContain((0L << 32) | 1u, keys2);
        }

        // the soundness property: for random stars (all scales of the link, near the axis, near antiparallel, hubs far from the origin)
        // every pair that the exact test finds is a candidate (or the prefilter gives up: null)
        [Theory]
        [InlineData(0, 1.0)]
        [InlineData(1, 1e-6)]
        [InlineData(2, 1e6)]
        [InlineData(3, 1e-30)]
        public void Candidates_ContainEveryExactHit(int seed, double scale)
        {
            var rnd = new Random(seed);
            int hits = 0, stars = 0;
            for (int s = 0; s < 120; ++s) {
                int d = 8 + rnd.Next(20);
                Vector3d hub = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * (s % 3 == 0 ? 1e6 * scale : scale);
                var mesh = new DMesh3();
                int h = mesh.AppendVertex(hub);
                var a = new Vector3d[d]; var b = new Vector3d[d];
                Func<Vector3d> link = () => {
                    // (mostly generic, sometimes almost on the axis or almost antiparallel to the previous link vertex)
                    Vector3d dir = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                    int kind = rnd.Next(6);
                    if (kind == 0) dir = new Vector3d(1e-9 * (rnd.NextDouble() - 0.5), 1e-9 * (rnd.NextDouble() - 0.5), 1);
                    else if (kind == 1) dir = new Vector3d(rnd.Next(-2, 3), rnd.Next(-2, 3), rnd.Next(-2, 3));
                    if (dir.LengthSquared == 0) dir = new Vector3d(1, 0, 0);
                    return hub + dir * (scale * (0.5 + rnd.NextDouble()));
                };
                for (int i = 0; i < d; ++i) { a[i] = link(); b[i] = link(); }
                for (int i = 0; i < d; ++i)
                    mesh.AppendTriangle(h, mesh.AppendVertex(a[i]), mesh.AppendVertex(b[i]));
                // (the exact hits among the pairs of this star)
                var exact = new List<long>();
                var tids = mesh.TriangleIndices().ToList();
                for (int i = 0; i < d; ++i)
                    for (int j = i + 1; j < d; ++j) {
                        Triangle3d A = Tri(mesh, tids[i]), B = Tri(mesh, tids[j]);
                        if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B)) continue;
                        if (Remesher.pair_intersects(mesh.GetTriangle(tids[i]), ref A, mesh.GetTriangle(tids[j]), ref B))
                            exact.Add(((long)i << 32) | (uint)j);
                    }
                stars++; hits += exact.Count;
                foreach (Vector3d? axis in new Vector3d?[] { null, Z, new Vector3d(1, 2, 3), (a[0] - hub) })
                    foreach (var tri in new[] { 0 }) {
                        long[] keys = MeshStarIntersections.Candidates(hub, a, b, d, axis);
                        if (keys == null) continue;
                        foreach (long k in exact)
                            Assert.True(Array.BinarySearch(keys, k) >= 0, $"seed {seed} scale {scale} star {s} axis {axis}: the hit {k >> 32}-{(int)k} is no candidate");
                    }
            }
            Assert.True(stars > 100);
            Assert.True(hits > 0, "no random star has a hit: the property is not tested");
        }
    }
}
