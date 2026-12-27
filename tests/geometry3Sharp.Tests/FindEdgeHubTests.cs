using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // FindEdge at a vertex of high degree searches the shorter of the two edge lists (#2230: building or copying a mesh with a fan
    // of n triangles was quadratic)
    public class FindEdgeHubTests
    {
        // the hub's id is the smallest (its list is the one searched before), the largest, or in the middle
        static DMesh3 Fan(int n, int hubAt)
        {
            var m = new DMesh3();
            int hub = -1;
            var rim = new List<int>();
            for (int i = 0; i <= n; ++i) {
                if (i == hubAt) hub = m.AppendVertex(Vector3d.Zero);
                else { double a = 2 * Math.PI * i / (n + 1); rim.Add(m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0))); }
            }
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(hub, rim[i], rim[(i + 1) % n]);
            return m;
        }

        static void CheckAllPairs(DMesh3 m)
        {
            var edges = new Dictionary<Index2i, int>();
            foreach (int e in m.EdgeIndices()) {
                Index2i v = m.GetEdgeV(e);
                edges.Add(v, e);
            }
            for (int a = 0; a < m.MaxVertexID; ++a)
                for (int b = a + 1; b < m.MaxVertexID; ++b) {
                    if (m.IsVertex(a) == false || m.IsVertex(b) == false) continue;
                    int expected = edges.TryGetValue(new Index2i(a, b), out int e) ? e : DMesh3.InvalidID;
                    Assert.Equal(expected, m.FindEdge(a, b));
                    Assert.Equal(expected, m.FindEdge(b, a));
                }
        }

        [Theory]
        [InlineData(100, 0)]
        [InlineData(100, 50)]
        [InlineData(100, 100)]
        [InlineData(15, 0)]
        [InlineData(16, 0)]
        [InlineData(17, 0)]
        public void FindEdge_IsTheEdgeOfEveryPair(int n, int hubAt)
        {
            DMesh3 m = Fan(n, hubAt);
            Assert.True(m.CheckValidity());
            CheckAllPairs(m);
            // an id past the end has no edge, also far past the lists of the other vertices
            foreach (int past in new[] { m.MaxVertexID, 2048, 1000000 })
                for (int v = 0; v < m.MaxVertexID; ++v)
                    Assert.Equal(DMesh3.InvalidID, m.FindEdge(v, past));
            // (after operators, which free and reuse edge ids)
            var random = new Random(n + hubAt);
            for (int k = 0; k < 60; ++k) {
                int e = random.Next(m.MaxEdgeID);
                if (m.IsEdge(e) == false) continue;
                Index2i v = m.GetEdgeV(e);
                if (k % 3 == 0) m.SplitEdge(e, out DMesh3.EdgeSplitInfo _);
                else if (k % 3 == 1) m.FlipEdge(e, out DMesh3.EdgeFlipInfo _);
                else m.CollapseEdge(v.a, v.b, out DMesh3.EdgeCollapseInfo _);
            }
            Assert.True(m.CheckValidity());
            CheckAllPairs(m);
        }

        [Fact]
        public void TwoHubs_ThatShareAnEdge()
        {
            // two vertices of high degree joined by an edge: both lists are long
            var m = new DMesh3();
            int a = m.AppendVertex(Vector3d.Zero), b = m.AppendVertex(new Vector3d(1, 0, 0));
            for (int h = 0; h < 2; ++h) {
                int prev = h == 0 ? b : a;
                for (int i = 0; i < 40 + 10 * h; ++i) {
                    int v = m.AppendVertex(new Vector3d(i, h + 1, i * i));
                    m.AppendTriangle(h == 0 ? a : b, prev, v);
                    prev = v;
                }
            }
            CheckAllPairs(m);
        }

        // NTMesh3 (#3982): a fan with two sheets, so that every inner edge has four triangles
        static NTMesh3 NonManifoldFan(int n, int hubAt)
        {
            var m = new NTMesh3();
            for (int i = 0; i <= n; ++i)
                m.AppendVertex(i == hubAt ? Vector3d.Zero : new Vector3d(1, i, (double)i * i));
            int[] rim = m.VertexIndices().Where(v => v != hubAt).ToArray();
            for (int i = 0; i < 2 * n; ++i)
                m.AppendTriangle(hubAt, rim[i % n], rim[(i + 1) % n]);
            return m;
        }

        [Theory]
        [InlineData(0)]
        [InlineData(20)]
        [InlineData(60)]
        public void NTMesh3_FindEdge_IsRightForAllPairs(int hubAt)
        {
            NTMesh3 m = NonManifoldFan(60, hubAt);
            Assert.Equal(120, m.EdgeCount);
            var edges = new Dictionary<Index2i, int>();
            foreach (int e in m.EdgeIndices()) {
                Assert.Equal(m.GetEdgeV(e).a == hubAt || m.GetEdgeV(e).b == hubAt ? 4 : 2, m.EdgeTrianglesItr(e).Count());
                edges.Add(m.GetEdgeV(e), e);
            }
            for (int a = 0; a <= 60; ++a)
                for (int b = 0; b <= 60; ++b)
                    Assert.Equal(edges.TryGetValue(new Index2i(Math.Min(a, b), Math.Max(a, b)), out int e) ? e : NTMesh3.InvalidID, m.FindEdge(a, b));
            // (a new vertex has no edge yet)
            int isolated = m.AppendVertex(new Vector3d(5, 5, 5));
            Assert.Equal(NTMesh3.InvalidID, m.FindEdge(hubAt, isolated));
            Assert.Equal(NTMesh3.InvalidID, m.FindEdge(isolated, hubAt));
#if !DEBUG
            // (an ID past the end; a debug build asserts)
            Assert.Equal(NTMesh3.InvalidID, m.FindEdge(hubAt, isolated + 1));
            Assert.Equal(NTMesh3.InvalidID, m.FindEdge(hubAt, 100000));
#endif
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+FindEdgeHubTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class FindEdgeHubTests
            {
                [Fact]
                public void HubWithSmallestId_BuildAndCopyAreNotQuadratic()
                {
                    double build = double.MaxValue, copy = double.MaxValue;
                    for (int k = 0; k < 3; ++k) {
                        var sw = Stopwatch.StartNew();
                        DMesh3 m = Fan(30000, 0);
                        build = Math.Min(build, sw.Elapsed.TotalMilliseconds);
                        m.RemoveTriangle(0, false);     // (a mesh without gaps is copied without searching edges)
                        var c = new DMesh3();
                        sw.Restart();
                        c.CompactCopy(m);
                        copy = Math.Min(copy, sw.Elapsed.TotalMilliseconds);
                        Assert.Equal(m.EdgeCount, c.EdgeCount);
                    }
                    // (about 2000 ms each before, 10 ms after, 4 cores)
                    Assert.True(build < 400 && copy < 400, $"fan of 30000 triangles: built in {build:F0} ms, copied in {copy:F0} ms");
                }

                [Fact]
                public void NTMesh3_HubWithSmallestId_BuildIsNotQuadratic()
                {
                    double build = double.MaxValue;
                    for (int k = 0; k < 3; ++k) {
                        var sw = Stopwatch.StartNew();
                        Assert.Equal(30000, NonManifoldFan(15000, 0).EdgeCount);
                        build = Math.Min(build, sw.Elapsed.TotalMilliseconds);
                    }
                    // (about 2000 ms before, 35 ms after)
                    Assert.True(build < 400, $"fan of 30000 triangles: built in {build:F0} ms");
                }
            }
        }
    }
}
