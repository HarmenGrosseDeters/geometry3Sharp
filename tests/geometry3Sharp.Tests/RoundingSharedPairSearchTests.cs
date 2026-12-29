using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4018: without ExactVertexF the rounding repair finds its crossing pairs with the search of MeshRepairMetrics. In check mode Apply compares
    // the pairs with those of the plain search (every pair of boxes that meet) and throws where they differ
    public class RoundingSharedPairSearchTests : IDisposable
    {
        public void Dispose()
        {
            MeshRoundingRepair.CheckOnThisThread = MeshRoundingRepair.NoSeparatingAxesOnThisThread = false;
            MeshRoundingRepair.DisableHubJoinOnThisThread = false;
            MeshRoundingRepair.HubDegreeOverrideOnThisThread = 0;
            CloseLayerPairs.ForceOnThisThread = OutlierBoxPartition.ForceOnThisThread = false;
            gParallel.SerialOnThisThread = false;
            MeshRepairMetrics.LastJoinWork = 0;
        }

        // open tubes of long thin triangles
        static void AddTube(DMesh3 m, int n, double length, Quaterniond q)
        {
            int first = m.MaxVertexID;
            for (int i = 0; i < n; ++i)
                for (int k = 0; k < 2; ++k) {
                    double t = 2 * Math.PI * i / n;
                    m.AppendVertex(q * new Vector3d(Math.Cos(t), Math.Sin(t), (k - 0.5) * length));
                }
            for (int i = 0; i < n; ++i) {
                int a = first + 2 * i, b = first + 2 * ((i + 1) % n);
                m.AppendTriangle(a, b, b + 1);
                m.AppendTriangle(a, b + 1, a + 1);
            }
        }

        // a closed flat ring of thin triangles: every two triangles of a face have boxes that meet or nearly do, all in one plane
        static DMesh3 Washer(int n)
        {
            var m = new DMesh3();
            for (int k = 0; k < 4; ++k)
                for (int i = 0; i < n; ++i) {
                    double t = 2 * Math.PI * i / n, r = k == 0 || k == 3 ? 1 : 0.5;
                    m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), k < 2 ? 0 : 0.1));
                }
            for (int k = 0; k < 4; ++k)
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n, l = (k + 1) % 4;
                    m.AppendTriangle(k * n + i, l * n + j, k * n + j);
                    m.AppendTriangle(k * n + i, l * n + i, l * n + j);
                }
            return m;
        }

        // crossing shapes (0: two tubes, 1: balls inside each other with one turned, 2: random triangles of all sizes with common corners, 3: fans that
        // cross), each with corners at the place of a corner that another triangle has
        internal static DMesh3 Shape(int kind)
        {
            var m = new DMesh3();
            var random = new Random(4018 + kind);
            Func<Vector3d> at = () => new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            if (kind == 0) {
                AddTube(m, 60, 8, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 33));
                AddTube(m, 60, 8, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 70));
            } else if (kind == 1) {
                for (int i = 0; i < 8; ++i) {
                    DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 6, Radius = 1 - 1e-3 * i, NoSharedVertices = false }.Generate().MakeDMesh();
                    if (i == 3) MeshTransforms.Rotate(ball, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 7));
                    MeshEditor.Append(m, ball);
                }
            } else {
                for (int i = 0; i < 400; ++i) m.AppendVertex(at());
                for (int i = 0; i < 700; ++i) {
                    int a = kind == 3 && i % 4 != 0 ? i % 3 : random.Next(400), b = random.Next(400);
                    int c = i % 2 == 0 ? random.Next(400) : m.AppendVertex(m.GetVertex(b) + 0.05 * at());
                    if (a != b && b != c && a != c) m.AppendTriangle(a, b, c);
                }
            }
            for (int i = 0; i < 40; ++i) {
                Vector3d p = m.GetVertex(m.GetTriangle(random.Next(m.MaxTriangleID)).b);
                m.AppendTriangle(m.AppendVertex(p), m.AppendVertex(p + 0.2 * at()), m.AppendVertex(p + 0.2 * at()));
            }
            return m;
        }

        static MeshRoundingRepair Search(DMesh3 m, bool touch)
        {
            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = touch };
            r.Apply();
            return r;
        }

        public static IEnumerable<object[]> Cases() => from kind in Enumerable.Range(0, 4) from touch in new[] { false, true } select new object[] { kind, touch };

        [Theory]
        [MemberData(nameof(Cases))]
        public void SamePairsAsThePlainSearch_InEveryFrame(int kind, bool touch)
        {
            DMesh3 shape = Shape(kind);
            MeshRoundingRepair.NoSeparatingAxesOnThisThread = true;
            int expected = Search(shape, touch).InitialIntersections;
            MeshRoundingRepair.NoSeparatingAxesOnThisThread = false;
            Assert.True(expected > 100, $"{expected} pairs");
            MeshRoundingRepair.CheckOnThisThread = true;
            foreach (Similarity frame in Similarity.All()) {
                var m = new DMesh3(shape);
                foreach (int v in m.VertexIndices()) m.SetVertex(v, frame.Apply(m.GetVertex(v)));
                MeshRepairMetrics.LastJoinWork = -1;
                int found = Search(m, touch).InitialIntersections;
                Assert.True(MeshRepairMetrics.LastJoinWork > 0, "the shared search did not run");
                if (frame.IsExact) Assert.Equal(expected, found);
            }
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void SamePairsOnEveryPath_ParallelAndSerial(int kind, bool touch)
        {
            DMesh3 m = Shape(kind);
            int expected = Search(m, touch).InitialIntersections;
            string result = null;
            MeshRoundingRepair.CheckOnThisThread = true;
            foreach (bool serial in new[] { false, true, false })
                for (int path = 0; path < 5; ++path) {
                    gParallel.SerialOnThisThread = serial;
                    CloseLayerPairs.ForceOnThisThread = path == 1 || path == 4;
                    OutlierBoxPartition.ForceOnThisThread = path == 2 || path == 4;
                    MeshRoundingRepair.HubDegreeOverrideOnThisThread = path >= 3 ? 3 : 0;
                    MeshRoundingRepair r = Search(m, touch);
                    Assert.Equal(expected, r.InitialIntersections);
                    if (path >= 3) Assert.True(r.LastFullSearchHubs > 0, "no hub");
                    // (the whole repair too: the pairs decide which edits it tries)
                    if (path != 0) continue;
                    var whole = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 1, SharedPositionsTouch = touch, MaxPairTests = 20000 };
                    whole.Apply();
                    string text = whole.RemainingIntersections + " " + string.Join(" ", whole.Mesh.TriangleIndices().Select(t => whole.Mesh.GetTriangle(t).ToString()));
                    Assert.Equal(result ?? (result = text), text);
                }
        }

        // flat rings ask their triangles about so many others that these get separating axes; the pairs stay those of the plain search
        [Theory]
        [InlineData(0)]
        [InlineData(33)]
        public void FlatRings_WithAxes_SamePairs(double degrees)
        {
            DMesh3 one = Washer(300), two = Washer(300);
            MeshTransforms.Rotate(two, Vector3d.Zero, new Quaterniond(Vector3d.AxisX, 40));
            MeshEditor.Append(two, one);
            MeshTransforms.Translate(one, new Vector3d(0.01, 0.02, 0));     // (a face in the plane of the other's)
            MeshEditor.Append(two, one);
            MeshTransforms.Rotate(two, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, degrees));
            MeshRoundingRepair.NoSeparatingAxesOnThisThread = true;
            int expected = Search(two, true).InitialIntersections;
            MeshRoundingRepair.NoSeparatingAxesOnThisThread = false;
            Assert.True(expected > 1000, $"{expected} pairs");
            foreach (bool check in new[] { false, true }) {
                MeshRoundingRepair.CheckOnThisThread = check;
                MeshRoundingRepair r = Search(two, true);
                Assert.Equal(expected, r.InitialIntersections);
                Assert.True(r.LastSharedSearchAxes > 1000, $"{r.LastSharedSearchAxes} triangles with axes");
            }
            MeshRoundingRepair.CheckOnThisThread = false;
            // a second Apply with another mesh of the same triangle ids: no axes of the first one are left
            var again = new MeshRoundingRepair(new DMesh3(two)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true };
            again.Apply();
            DMesh3 mirrored = new DMesh3(two);
            foreach (int v in mirrored.VertexIndices()) {
                Vector3d p = mirrored.GetVertex(v);
                mirrored.SetVertex(v, new Vector3d(p.y, p.z, p.x));
            }
            again.Mesh = mirrored;
            again.Apply();
            Assert.Equal(expected, again.InitialIntersections);
            Assert.True(again.LastSharedSearchAxes > 1000);
            DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 20 }.Generate().MakeDMesh();
            Assert.Equal(0, Search(ball, true).LastSharedSearchAxes);
        }

        // the search with exact triangles, which stays its own: a star is searched as soon as one of its triangles is not exact, whichever corner has the hub
        [Fact]
        public void MostTrianglesExact_HubsFindThePairsOfThePlainSearch()
        {
            int some = 0;
            foreach (int kind in new[] { 2, 3 })
                for (int rest = 0; rest < 20; ++rest) {
                    DMesh3 m = Shape(kind);
                    Func<int, MeshRoundingRepair> search = (degree) => {
                        try {
                            MeshRoundingRepair.DisableHubJoinOnThisThread = degree == 0;
                            MeshRoundingRepair.HubDegreeOverrideOnThisThread = degree;
                            var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPasses = 0, RemoveTinyComponents = false, SharedPositionsTouch = true, ExactVertexF = v => v % 20 != rest };
                            r.Apply();
                            return r;
                        } finally {
                            MeshRoundingRepair.DisableHubJoinOnThisThread = false;
                            MeshRoundingRepair.HubDegreeOverrideOnThisThread = 0;
                        }
                    };
                    int expected = search(0).InitialIntersections;
                    MeshRoundingRepair hubs = search(4);
                    Assert.True(hubs.LastFullSearchHubs > 0 && hubs.SkippedExactQueries > 0);
                    Assert.Equal(expected, hubs.InitialIntersections);
                    some += expected;
                }
            Assert.True(some > 1000, $"{some} pairs");
        }

        // two triangles that share two hubs belong to one star only, whichever of the two is asked first
        [Fact]
        public void TheCommonHub_IsTheSmallestInBothOrders()
        {
            var random = new Random(4018);
            int two = 0;
            for (int run = 0; run < 5000; ++run) {
                int[] hubIndex = Enumerable.Range(0, 8).Select(v => random.Next(3) == 0 ? -1 : v).OrderBy(_ => random.Next()).ToArray();
                int[] p = Enumerable.Range(0, 8).OrderBy(_ => random.Next()).ToArray(), q = Enumerable.Range(0, 8).OrderBy(_ => random.Next()).ToArray();
                int[] common = p.Take(3).Intersect(q.Take(3)).Select(v => hubIndex[v]).Where(h => h >= 0).ToArray();
                Index3i x = new Index3i(p[0], p[1], p[2]), y = new Index3i(q[0], q[1], q[2]);
                int expected = common.Length == 0 ? -1 : common.Min();
                Assert.Equal(expected, MeshRepairMetrics.shared_hub(x, y, hubIndex));
                Assert.Equal(expected, MeshRepairMetrics.shared_hub(y, x, hubIndex));
                if (common.Length > 1) two++;
            }
            Assert.True(two > 500, $"{two}");
        }

        // the switch for the reference without hubs, and the smallest hub that the caller asks for
        [Fact]
        public void TheHubDegreeOfTheCallerIsUsed()
        {
            DMesh3 m = Shape(3);
            int most = m.VertexIndices().Max(v => m.GetVtxTriangleCount(v));
            Assert.InRange(most, 65, 400);
            Func<int> hubs = () => Search(m, true).LastFullSearchHubs;
            Assert.Equal(3, hubs());
            MeshRoundingRepair.HubDegreeOverrideOnThisThread = most;
            Assert.InRange(hubs(), 1, 2);
            MeshRoundingRepair.HubDegreeOverrideOnThisThread = most + 1;
            Assert.Equal(0, hubs());
            MeshRoundingRepair.HubDegreeOverrideOnThisThread = 4;
            Assert.True(hubs() > 3);
            MeshRoundingRepair.DisableHubJoinOnThisThread = true;
            Assert.Equal(0, hubs());
        }
    }
}
