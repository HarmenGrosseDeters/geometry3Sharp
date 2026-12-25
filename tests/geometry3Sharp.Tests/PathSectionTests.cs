using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class PathSectionTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2); // bottom
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7); // top
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4); // front
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6); // back
            m.AppendTriangle(v0, v4, v7); m.AppendTriangle(v0, v7, v3); // left
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5); // right
            return m;
        }

        static DMesh3 MakeTerrainGrid(int nx, int ny, double ox, double oy, double dx, Func<double, double, double> zFn, Func<int, int, bool> holeFn = null)
        {
            var m = new DMesh3();
            var vid = new int[nx, ny];
            for (int j = 0; j < ny; ++j) {
                for (int i = 0; i < nx; ++i) {
                    double x = ox + i * dx;
                    double y = oy + j * dx;
                    vid[i, j] = m.AppendVertex(new Vector3d(x, y, zFn(x, y)));
                }
            }
            for (int j = 0; j < ny - 1; ++j) {
                for (int i = 0; i < nx - 1; ++i) {
                    if (holeFn != null && holeFn(i, j)) continue;
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            }
            return m;
        }

        static void AssertValidSegmentsAndOrder(MeshPathSectionResult res, DMesh3 mesh, double totalLength)
        {
            int prevSeg = -1;
            double prevStart = double.NegativeInfinity;
            foreach (PathSectionSegment s in res.Segments) {
                Assert.True(mesh.IsTriangle(s.TriangleId), $"Invalid TriangleId {s.TriangleId}");
                Assert.True(IsFinite(s.StartStation) && IsFinite(s.EndStation));
                Assert.True(IsFinite(s.StartHeight) && IsFinite(s.EndHeight));
                Assert.True(s.StartStation >= 0.0 && s.EndStation <= totalLength + 1e-12 * Math.Max(1.0, totalLength));
                Assert.True(s.EndStation >= s.StartStation);
                if (s.Kind == PathSectionSegmentKind.VerticalCrossing) {
                    Assert.Equal(s.StartStation, s.EndStation);
                    Assert.True(s.EndHeight >= s.StartHeight);
                }
                if (s.IsPointContact) {
                    Assert.Equal(s.StartStation, s.EndStation);
                    Assert.Equal(s.StartHeight, s.EndHeight);
                }
                Assert.True(s.PathSegmentIndex >= prevSeg);
                if (s.PathSegmentIndex == prevSeg)
                    Assert.True(s.StartStation >= prevStart, $"Out of order: {s.StartStation} < {prevStart}");
                prevSeg = s.PathSegmentIndex;
                prevStart = s.StartStation;
            }

            double prevGapEnd = double.NegativeInfinity;
            foreach (PathSectionGap g in res.Gaps) {
                Assert.True(IsFinite(g.StartStation) && IsFinite(g.EndStation));
                Assert.True(g.EndStation >= g.StartStation);
                Assert.True(g.StartStation >= prevGapEnd);
                prevGapEnd = g.EndStation;
            }
        }

        static bool IsFinite(double x) => !double.IsNaN(x) && !double.IsInfinity(x);

        static void AssertSegmentsBitIdentical(IReadOnlyList<PathSectionSegment> a, IReadOnlyList<PathSectionSegment> b, double scale = 1.0)
        {
            Assert.Equal(a.Count, b.Count);
            for (int i = 0; i < a.Count; ++i) {
                Assert.Equal(a[i].PathSegmentIndex, b[i].PathSegmentIndex);
                Assert.Equal(a[i].TriangleId, b[i].TriangleId);
                Assert.Equal(a[i].Kind, b[i].Kind);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].StartStation * scale), BitConverter.DoubleToInt64Bits(b[i].StartStation));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].StartHeight * scale), BitConverter.DoubleToInt64Bits(b[i].StartHeight));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].EndStation * scale), BitConverter.DoubleToInt64Bits(b[i].EndStation));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].EndHeight * scale), BitConverter.DoubleToInt64Bits(b[i].EndHeight));
            }
        }

        static void AssertGapsBitIdentical(IReadOnlyList<PathSectionGap> a, IReadOnlyList<PathSectionGap> b, double scale = 1.0)
        {
            Assert.Equal(a.Count, b.Count);
            for (int i = 0; i < a.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].StartStation * scale), BitConverter.DoubleToInt64Bits(b[i].StartStation));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a[i].EndStation * scale), BitConverter.DoubleToInt64Bits(b[i].EndStation));
            }
        }

        // Every end point of the outline of a closed body must be an end point an even number of times, by equal bits.
        static void AssertOutlineCloses(MeshPathSectionResult res, string label)
        {
            var ends = new Dictionary<(long, long), int>();
            foreach (PathSectionSegment s in res.Segments) {
                if (s.IsPointContact) continue;
                foreach (var key in new[] {
                    (BitConverter.DoubleToInt64Bits(s.StartStation), BitConverter.DoubleToInt64Bits(s.StartHeight)),
                    (BitConverter.DoubleToInt64Bits(s.EndStation), BitConverter.DoubleToInt64Bits(s.EndHeight)) }) {
                    ends.TryGetValue(key, out int count);
                    ends[key] = count + 1;
                }
            }
            foreach (var pair in ends)
                Assert.True(pair.Value % 2 == 0, $"{label}: open end at ({BitConverter.Int64BitsToDouble(pair.Key.Item1):R}, {BitConverter.Int64BitsToDouble(pair.Key.Item2):R})");
        }

        static DMesh3 TurnedBox(double degrees, double offset, bool sloped)
        {
            DMesh3 box = MakeBox(-1.5, -1.0, 0.0, 1.5, 1.0, 1.0);
            double a = degrees * Math.PI / 180.0, c = Math.Cos(a), s = Math.Sin(a);
            foreach (int vid in box.VertexIndices()) {
                Vector3d p = box.GetVertex(vid);
                double z = sloped ? p.z + 0.3 * p.x + 0.17 * p.y : p.z;
                box.SetVertex(vid, new Vector3d(
                    offset + Math.Round(c * p.x - s * p.y, 3),
                    offset + Math.Round(s * p.x + c * p.y, 3),
                    Math.Round(z, 3)));
            }
            return box;
        }

        [Theory]
        [InlineData(0.0, false)]
        [InlineData(350000.0, false)]
        [InlineData(0.0, true)]
        [InlineData(350000.0, true)]
        public void ClosedBodies_OutlineEndPointsAgreeBitForBit_StraightAndBentPaths(double offset, bool sloped)
        {
            var paths = new[] {
                new[] { (-3.0, -0.4), (3.0, 0.28) },
                new[] { (-3.0, 0.1), (3.0, 0.1) },
                new[] { (-2.9, -1.3), (2.7, 1.45) },
                new[] { (-3.0, -0.4), (0.1, 0.23), (3.0, -0.31) },
                new[] { (-3.0, 0.71), (-0.33, -0.12), (0.41, 0.37), (3.0, 0.05) },
            };
            for (int deg = 0; deg < 90; deg += 3) {
                DMesh3 box = TurnedBox(deg, offset, sloped);
                for (int pi = 0; pi < paths.Length; ++pi) {
                    Vector2d[] path = paths[pi].Select(p => new Vector2d(offset + p.Item1, offset + p.Item2)).ToArray();
                    var sec = new PathSection(new[] { box }, path);
                    Assert.True(sec.Compute(), sec.Message);
                    AssertOutlineCloses(sec.Results[0], $"deg {deg} path {pi}");
                    AssertValidSegmentsAndOrder(sec.Results[0], box, sec.TotalLength);
                }
            }
        }

        // Small inputs that found planted faults. The expected numbers agree with tools/PathSectionJudge (exact
        // fractions) and are compared bit for bit. Segments: path segment, triangle, kind, station, height, station,
        // height. Gaps: start, end.
        static void AssertExactRecords(double[] vertices, int[] triangles, double[] path, double[] segments, double[] gaps)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < vertices.Length; i += 3)
                mesh.AppendVertex(new Vector3d(vertices[i], vertices[i + 1], vertices[i + 2]));
            for (int i = 0; i < triangles.Length; i += 3)
                mesh.AppendTriangle(triangles[i], triangles[i + 1], triangles[i + 2]);
            var points = new Vector2d[path.Length / 2];
            for (int i = 0; i < points.Length; ++i)
                points[i] = new Vector2d(path[2 * i], path[2 * i + 1]);

            var section = new PathSection(new[] { mesh }, points);
            Assert.True(section.Compute(), section.Message);

            var got = section.Results[0].Segments.SelectMany(s => new[] {
                s.PathSegmentIndex, s.TriangleId, (double)(int)s.Kind,
                s.StartStation, s.StartHeight, s.EndStation, s.EndHeight });
            Assert.Equal(segments.Select(BitConverter.DoubleToInt64Bits), got.Select(BitConverter.DoubleToInt64Bits));
            var gotGaps = section.Results[0].Gaps.SelectMany(g => new[] { g.StartStation, g.EndStation });
            Assert.Equal(gaps.Select(BitConverter.DoubleToInt64Bits), gotGaps.Select(BitConverter.DoubleToInt64Bits));
        }

        [Fact]
        public void CrossingExactlyAtTheEndOfAPathSegment() => AssertExactRecords(
            new double[] { 2.1, 2.1, -0.0, 0.1, 2.1, 1, 2.1, 0.1, 0 },
            new int[] { 0, 1, 2 },
            new double[] { 1.6, 1.1, 2.1, 0.6 },
            new double[] { 0, 0, 0, 0, 0.25, 0.7071067811865476, 0 },
            new double[] {  });

        [Fact]
        public void CrossingExactlyAtTheStartOfAPathSegment() => AssertExactRecords(
            new double[] { 2.1, 2.1, -0.0, 0.1, 2.1, 1, 2.1, 0.1, 0 },
            new int[] { 0, 1, 2 },
            new double[] { 2.1, 0.6, 1.6, 1.1 },
            new double[] { 0, 0, 0, 0, 0, 0.7071067811865476, 0.25 },
            new double[] {  });

        [Fact]
        public void HeightOfAnEdgeAtThePanelEnd_IsExactlyRounded() => AssertExactRecords(
            new double[] { 1.1, 0.1, 1.7, 1.0999999999999996, 2.100000000000001, 1.7, 1.1, 0.1, 1, 1.1, 0.1, 1.6999999999999995, 1.1, 2.1, 1.7, 2.1, 2.1, 1 },
            new int[] { 0, 1, 2, 3, 4, 5 },
            new double[] { 1.6, 1.6, 1.1, 1.6 },
            new double[] { 0, 1, 0, 0, 1.3499999999999999, 0.5, 1.7 },
            new double[] {  });

        [Fact]
        public void NearlyTouchingStations_KeepTheExactOrder() => AssertExactRecords(
            new double[] { 0.7, 0, 0.1, 0.1, 1, 0, 0, -5E-324, 1 },
            new int[] { 0, 1, 2 },
            new double[] { 0, 0, 0.3, 2.5 },
            new double[] { 0, 0, 0, 2.5E-323, 1, 0.9791972020455467, 0.002777777777777777 },
            new double[] { 0, 2.5E-323, 0.9791972020455467, 2.5179356624028344 });

        [Fact]
        public void NearlyEqualHeights_KeepTheExactOrder() => AssertExactRecords(
            new double[] { 2, 1, 0.3, 0, 0.1, 0.1, 2, 0.3, 0, 0, 0.1, 0.10000000000000002 },
            new int[] { 0, 1, 2, 0, 3, 2 },
            new double[] { 1.5, 2.5, 2, 0.5 },
            new double[] { 0, 0, 0, 1.5982825177956101, 0.28876404494382024, 2.0615528128088303, 0.08571428571428572, 0, 1, 0, 1.5982825177956101, 0.28876404494382024, 2.0615528128088303, 0.08571428571428572 },
            new double[] { 0, 1.5982825177956101 });

        [Fact]
        public void NearlyEqualStationsOfTwoTriangles_AreExactlyRounded() => AssertExactRecords(
            new double[] { 1, 1, 0, 0.1, 0.09999999999999998, 1.5E-323, 0, 0.1, 0, 1.2999999999999998, 1.0000000000000004, 0.1, 0.3, 1.3, -0.0, 0.1, 1, -0.0 },
            new int[] { 0, 1, 2, 3, 4, 5 },
            new double[] { 0.5, 0.5, 0.1, -0.5 },
            new double[] { 0, 0, 0, 0, 1E-323, 2.76793238901936E-17, 1E-323 },
            new double[] { 2.76793238901936E-17, 1.077032961426901 });

        [Fact]
        public void NearlyEqualVerticalCrossings_AreExactlyRounded() => AssertExactRecords(
            new double[] { 2.1000000000000005, 1.1000000000000008, 0, 0.4, 0.10000000000000003, 1.7, 0.4, 0.1, -0.0, 2.100000000000001, 1.1000000000000005, 0, 0.4, 0.1, 1.7 },
            new int[] { 0, 1, 2, 3, 4, 2 },
            new double[] { 0.1, -0.4, 2.1, 1.1 },
            new double[] { 0, 1, 1, 2.4999999999999996, 0, 2.4999999999999996, 1.3726393759001925E-15 },
            new double[] { 0, 2.4999999999999996, 2.4999999999999996, 2.5 });

        [Fact]
        public void HeightNextToAnExactlyRoundedOne_IsRoundedToo() => AssertExactRecords(
            new double[] { 1.1, 1.1, -0.0, 1.1, 0.1, 1.7, 0.1, 2.1, 0, 1.1, 0.09999999999999999, 1.7 },
            new int[] { 0, 1, 2, 0, 3, 2 },
            new double[] { 0.1, 2.1, 2.1, -0.4 },
            new double[] { 0, 1, 0, 0, 0, 1.6007810593582121, 0.42500000000000016, 0, 0, 0, 0, 0, 1.6007810593582121, 0.42500000000000016 },
            new double[] { 1.6007810593582121, 3.2015621187164243 });

        [Fact]
        public void SameStationFromTwoDescriptions_GetsOneNumber() => AssertExactRecords(
            new double[] { 0, 0, 0, 1, 1, -0.0, 1, 0, 0.1, 1.0000000000000004, 1.0000000000000004, -0.0 },
            new int[] { 0, 1, 2, 0, 3, 2 },
            new double[] { -0.5, 2, 1, 0.1 },
            new double[] { 0, 0, 0, 1.7799585936632656, 0, 2.420743687382041, 0.09000000000000001, 0, 1, 0, 1.7799585936632656, 0, 2.420743687382041, 0.09000000000000001 },
            new double[] { 0, 1.7799585936632656 });

        [Fact]
        public void SameHeightFromTwoDescriptions_GetsOneNumber() => AssertExactRecords(
            new double[] { 350000.3, 350001.3, 0.09999999999999999, 350001.2999999998, 350000.70000000007, 0.1, 350001, 350000.1, 1.7, 350000.3, 350001.3, 0.1, 350001.3000000001, 350000.69999999984, 0.1, 350000.9999999999, 350000.10000000015, 1.7, 350000.7, 350000, 0.1, 350001.3, 350000.7, 0.1 },
            new int[] { 0, 1, 2, 3, 4, 5, 6, 7, 2 },
            new double[] { 350001.5, 350000.5, 350000.1, 350000.1 },
            new double[] { 0, 2, 0, 0.3640054944712218, 0.9, 0.5115752895330038, 0.1, 0, 1, 0, 0.3640054944712218, 0.9, 0.6537241533448082, 1.4061224491586028, 0, 0, 0, 0.3640054945948179, 0.9000000001681554, 0.6537241533342186, 1.406122448964658 },
            new double[] { 0, 0.3640054944712218, 0.6537241533448082, 1.4560219778848873 });

        [Fact]
        public void ClippedEndsOutOfStartOrder_AreStillGrouped() => AssertExactRecords(
            new double[] { 0.1, 2.1, 1.7, 2.1, 2.1, -0.0, 1.1, 2.1, 1.7, 1.1000000000000005, 0.09999999999999999, 1.7, 2.1, 2.1, -1E-323, 0.1, 0.1, 1.7, 2.1, 0.1, 0 },
            new int[] { 0, 1, 2, 3, 4, 2, 1, 5, 6 },
            new double[] { 0.4, 0.1, 2.1, 1.6 },
            new double[] { 0, 2, 0, 0, 1.445, 2.2671568097509267, 0, 0, 1, 0, 0.9335351569562644, 1.7, 1.670536596658578, 0.7605263157894734 },
            new double[] {  });

        [Fact]
        public void EqualToRoundingStationGroups_AreBothExactlyRounded() => AssertExactRecords(
            new double[] { 0.9658112471476495, 0.1272608929177429, 0, 0.9346322303433986, 1.410277586479755, 0, 6.806848165786407, 2.141815800934698, 0,
                0.9672093984696373, 0.2741461443796833, 1, 0.9381689541674821, 1.094689966820445, 1, -4.904135056429489, -0.6976726838872774, 1,
                0.9978413103316418, -0.006667203159628543, 2, 0.9147212086418832, 1.296401708900813, 2, 6.806848165786407, 2.141815800934698, 2 },
            new int[] { 0, 1, 2, 3, 4, 5, 6, 7, 8 },
            new double[] { 0.08504829699408649, 0.5120232410319258, 2.036878834030069, 0.9852713218355883 },
            new double[] { 0, 1, 0, 0, 1, 0.8914091613918174, 1, 0, 0, 0, 0.8914091613918174, 0, 2.0083839750631656, 0, 0, 2, 0, 0.8914091613918174, 2, 2.0083839750631656, 2 },
            new double[] {  });

        [Fact]
        public void VerticesThatShareXOnly_KeepTheirOwnStations() => AssertExactRecords(
            new double[] { 3, 1, 2, 2, 2, 0, 1, 1, 2, 1, 0, 2, 1, 3, 2, 2, 1, 2 },
            new int[] { 0, 1, 2, 3, 4, 5 },
            new double[] { 2, 3, 2, 0 },
            new double[] { 0, 0, 0, 1, 0, 2, 2, 0, 1, 4, 2, 2, 2, 2 },
            new double[] { 0, 1, 2, 3 });

        [Fact]
        public void EdgesThatShareAFirstEndOnly_KeepTheirOwnHeights() => AssertExactRecords(
            new double[] { 2, 1, 0, 3, 2, 0, 0, 0, 1, 0, 0, 0, 3, 0, 2, 3, 2, 2, 3, 2, 1, 2, 2, 0, 0, 0, 0 },
            new int[] { 0, 1, 2, 3, 4, 5, 6, 7, 8 },
            new double[] { 1, 1, 3, 1 },
            new double[] { 0, 2, 0, 0, 0, 0.5, 0.5, 0, 0, 0, 0.5, 0.5, 1, 0, 0, 1, 0, 0.5, 1, 2, 2 },
            new double[] {  });

        [Fact]
        public void NegativeZeroHeight_IsZero() => AssertExactRecords(
            new double[] { 1.3, 0, -1E-323, 0.1, 0, -0.0, 1, 0, -0.0 },
            new int[] { 0, 1, 2 },
            new double[] { 0.3, 0, 0, 1.5 },
            new double[] { 0, 0, 1, 0, 0, 0, 0 },
            new double[] { 0, 1.5297058540778354 });

        [Fact]
        public void Terrain_SlopedPlaneWithHoleAndVerticalCliff_MatchesExactGeometryAndTerrainProfile()
        {
            // Sloped terrain over [0, 8] x [0, 4], hole over [3, 5] x [1, 3], z = 2*x + 0.5*y.
            DMesh3 tin = MakeTerrainGrid(9, 5, 0.0, 0.0, 1.0, (x, y) => 2.0 * x + 0.5 * y,
                (i, j) => i >= 3 && i <= 4 && j >= 1 && j <= 2);

            // Add a vertical cliff mesh at x = 4, y in [0, 4], z in [1, 7] as a second mesh.
            var cliff = new DMesh3();
            int c0 = cliff.AppendVertex(new Vector3d(4.0, 0.0, 1.0));
            int c1 = cliff.AppendVertex(new Vector3d(4.0, 4.0, 1.0));
            int c2 = cliff.AppendVertex(new Vector3d(4.0, 4.0, 7.0));
            int c3 = cliff.AppendVertex(new Vector3d(4.0, 0.0, 7.0));
            cliff.AppendTriangle(c0, c1, c2);
            cliff.AppendTriangle(c0, c2, c3);

            var path = new[] { new Vector2d(-1.0, 2.0), new Vector2d(9.0, 2.0) };
            var sec = new PathSection(new[] { tin, cliff }, path);
            Assert.True(sec.Compute());
            Assert.Equal(PathSectionStatus.Ok, sec.Status);
            Assert.Equal(10.0, sec.TotalLength, 12);

            // Mesh 0 (terrain): covered on [1, 4] and [6, 9] (stations since path starts at x=-1) -> gaps [0, 1], [4, 6], [9, 10].
            MeshPathSectionResult r0 = sec.Results[0];
            Assert.Equal(MeshPathSectionStatus.Ok, r0.Status);
            AssertValidSegmentsAndOrder(r0, tin, sec.TotalLength);
            Assert.Equal(3, r0.Gaps.Count);
            Assert.Equal(0.0, r0.Gaps[0].StartStation, 12);
            Assert.Equal(1.0, r0.Gaps[0].EndStation, 12);
            Assert.Equal(4.0, r0.Gaps[1].StartStation, 12);
            Assert.Equal(6.0, r0.Gaps[1].EndStation, 12);
            Assert.Equal(9.0, r0.Gaps[2].StartStation, 12);
            Assert.Equal(10.0, r0.Gaps[2].EndStation, 12);

            foreach (PathSectionSegment s in r0.Segments) {
                double x0 = -1.0 + s.StartStation;
                double x1 = -1.0 + s.EndStation;
                Assert.Equal(2.0 * x0 + 1.0, s.StartHeight, 12);
                Assert.Equal(2.0 * x1 + 1.0, s.EndHeight, 12);
            }

            // Cross-check gaps against PR 3861 TerrainProfile on the same terrain and path.
            var tp = new TerrainProfile(tin) { Path = path };
            Assert.True(tp.Compute());
            Assert.Equal(tp.Gaps.Count, r0.Gaps.Count);
            for (int i = 0; i < tp.Gaps.Count; ++i) {
                Assert.Equal(tp.Gaps[i].StartStation, r0.Gaps[i].StartStation, 12);
                Assert.Equal(tp.Gaps[i].EndStation, r0.Gaps[i].EndStation, 12);
            }

            // Mesh 1 (vertical cliff at x = 4 -> station 5): 2 VerticalCrossing segments splitting [1, 7] at h = 4, gaps [0, 5] & [5, 10].
            MeshPathSectionResult r1 = sec.Results[1];
            Assert.Equal(MeshPathSectionStatus.Ok, r1.Status);
            AssertValidSegmentsAndOrder(r1, cliff, sec.TotalLength);
            Assert.Equal(2, r1.Segments.Count);
            Assert.All(r1.Segments, s => Assert.Equal(PathSectionSegmentKind.VerticalCrossing, s.Kind));
            Assert.Equal(5.0, r1.Segments[0].StartStation, 12);
            Assert.Equal(1.0, r1.Segments[0].StartHeight, 12);
            Assert.Equal(4.0, r1.Segments[0].EndHeight, 12);
            Assert.Equal(5.0, r1.Segments[1].StartStation, 12);
            Assert.Equal(4.0, r1.Segments[1].StartHeight, 12);
            Assert.Equal(7.0, r1.Segments[1].EndHeight, 12);
            Assert.Equal(2, r1.Gaps.Count);
            Assert.Equal(0.0, r1.Gaps[0].StartStation, 12);
            Assert.Equal(5.0, r1.Gaps[0].EndStation, 12);
            Assert.Equal(5.0, r1.Gaps[1].StartStation, 12);
            Assert.Equal(10.0, r1.Gaps[1].EndStation, 12);
        }

        [Fact]
        public void ClosedSolids_AxisAlignedTilted37DegAndNestedShells_AllPointsLieOnSourceTriangles()
        {
            DMesh3 outerBox = MakeBox(1.0, -2.0, 0.0, 5.0, 2.0, 6.0);
            DMesh3 innerBox = MakeBox(2.0, -1.0, 1.0, 4.0, 1.0, 5.0);

            // Interior cut through nested boxes -> top, bottom, and walls of both shells.
            var sec = new PathSection(
                new[] { outerBox, innerBox },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(6.0, 0.0) });
            Assert.True(sec.Compute());

            Assert.Equal(8, sec.Results[0].Segments.Count); // 4 Crossing (top+bottom) + 4 VerticalCrossing (left+right)
            Assert.Equal(4, sec.Results[0].Segments.Count(s => s.Kind == PathSectionSegmentKind.Crossing));
            Assert.Equal(4, sec.Results[0].Segments.Count(s => s.Kind == PathSectionSegmentKind.VerticalCrossing));
            Assert.Equal(2, sec.Results[0].Gaps.Count);
            Assert.Equal(1.0, sec.Results[0].Gaps[0].EndStation, 12);
            Assert.Equal(5.0, sec.Results[0].Gaps[1].StartStation, 12);

            Assert.Equal(8, sec.Results[1].Segments.Count);
            Assert.Equal(2.0, sec.Results[1].Gaps[0].EndStation, 12);
            Assert.Equal(4.0, sec.Results[1].Gaps[1].StartStation, 12);

            // Coplanar cut right along the front face y = -2 of outerBox:
            // 2 front-face tris -> 6 TriangleInCurtain; 4 rim edges -> EdgeInCurtain; 4 corner tris -> VertexInCurtain.
            var secSide = new PathSection(
                new[] { outerBox },
                new[] { new Vector2d(0.0, -2.0), new Vector2d(6.0, -2.0) });
            Assert.True(secSide.Compute());
            MeshPathSectionResult rSide = secSide.Results[0];
            Assert.Equal(6, rSide.Segments.Count(s => s.Kind == PathSectionSegmentKind.TriangleInCurtain));
            Assert.Equal(4, rSide.Segments.Count(s => s.Kind == PathSectionSegmentKind.EdgeInCurtain));
            Assert.Equal(4, rSide.Segments.Count(s => s.Kind == PathSectionSegmentKind.VertexInCurtain));

            // 37/23/31-degree tilted solid (hard non-axis-aligned pose): every emitted endpoint must lie on its source triangle.
            DMesh3 tilted = MakeBox(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0);
            Matrix3d rot = Matrix3d.AxisAngleD(Vector3d.AxisZ, 31)
                * Matrix3d.AxisAngleD(Vector3d.AxisY, 23)
                * Matrix3d.AxisAngleD(Vector3d.AxisX, 37);
            foreach (int vid in tilted.VertexIndices())
                tilted.SetVertex(vid, rot * tilted.GetVertex(vid));

            var tiltedPath = new[] { new Vector2d(-2.0, -0.3), new Vector2d(0.2, 0.1), new Vector2d(2.0, -0.4) };
            var secTilted = new PathSection(new[] { tilted }, tiltedPath);
            Assert.True(secTilted.Compute());
            MeshPathSectionResult rT = secTilted.Results[0];
            Assert.Equal(MeshPathSectionStatus.Ok, rT.Status);
            AssertValidSegmentsAndOrder(rT, tilted, secTilted.TotalLength);
            Assert.True(rT.Segments.Count >= 6);

            double[] segStarts = { 0.0, (tiltedPath[1] - tiltedPath[0]).Length };
            double[] segLens = { (tiltedPath[1] - tiltedPath[0]).Length, (tiltedPath[2] - tiltedPath[1]).Length };
            foreach (PathSectionSegment s in rT.Segments) {
                Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
                tilted.GetTriVertices(s.TriangleId, ref va, ref vb, ref vc);
                Vector3d n = (vb - va).Cross(vc - va);
                double nLen = n.Length;
                Vector3d nUnit = n / nLen;
                Vector2d A = tiltedPath[s.PathSegmentIndex];
                Vector2d B = tiltedPath[s.PathSegmentIndex + 1];
                foreach (var pair in new[] { (s.StartStation, s.StartHeight), (s.EndStation, s.EndHeight) }) {
                    double t = (pair.Item1 - segStarts[s.PathSegmentIndex]) / segLens[s.PathSegmentIndex];
                    Vector3d p3 = new Vector3d(A.x + t * (B.x - A.x), A.y + t * (B.y - A.y), pair.Item2);
                    double planeDist = Math.Abs((p3 - va).Dot(nUnit));
                    Assert.True(planeDist < 1e-12, $"Point {p3} off plane of triangle {s.TriangleId} by {planeDist}");
                    double w0 = (vc - vb).Cross(p3 - vb).Dot(n) / (nLen * nLen);
                    double w1 = (va - vc).Cross(p3 - vc).Dot(n) / (nLen * nLen);
                    double w2 = (vb - va).Cross(p3 - va).Dot(n) / (nLen * nLen);
                    Assert.True(w0 >= -1e-12 && w1 >= -1e-12 && w2 >= -1e-12, $"Point {p3} outside triangle {s.TriangleId}: w=({w0},{w1},{w2})");
                    Assert.Equal(1.0, w0 + w1 + w2, 12);
                }
            }
        }

        [Fact]
        public void OpenSheets_FoldedSheetAndNonManifoldThreeWayFan_NoSilentOmission()
        {
            // 3 open sheet triangles meeting along the exact same geometric edge (0,0,1)-(2,0,3) on the curtain y = 0.
            // DMesh3 enforces 2-manifold edge incidence on shared vertex IDs, so the 3rd leaf uses twin vertices at identical coordinates.
            var fan = new DMesh3();
            int v0 = fan.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int v1 = fan.AppendVertex(new Vector3d(2.0, 0.0, 3.0));
            int v2 = fan.AppendVertex(new Vector3d(1.0, 1.0, 5.0));
            int v3 = fan.AppendVertex(new Vector3d(1.0, -1.0, 5.0));
            int v0b = fan.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int v1b = fan.AppendVertex(new Vector3d(2.0, 0.0, 3.0));
            int v4 = fan.AppendVertex(new Vector3d(1.0, 1.0, -2.0));
            int t0 = fan.AppendTriangle(v0, v1, v2);
            int t1 = fan.AppendTriangle(v0, v1, v3);
            int t2 = fan.AppendTriangle(v0b, v1b, v4);
            Assert.Equal(3, fan.TriangleCount);

            // Folded open sheet (Z-overhang: upper and lower leaves over x in [0.5, 1.5]).
            var folded = new DMesh3();
            int f0 = folded.AppendVertex(new Vector3d(0.5, -1.0, 0.0));
            int f1 = folded.AppendVertex(new Vector3d(1.5, -1.0, 0.0));
            int f2 = folded.AppendVertex(new Vector3d(1.5, 1.0, 0.0));
            int f3 = folded.AppendVertex(new Vector3d(0.5, 1.0, 0.0));
            int f4 = folded.AppendVertex(new Vector3d(0.5, -1.0, 4.0));
            int f5 = folded.AppendVertex(new Vector3d(1.5, -1.0, 4.0));
            int f6 = folded.AppendVertex(new Vector3d(1.5, 1.0, 4.0));
            int f7 = folded.AppendVertex(new Vector3d(0.5, 1.0, 4.0));
            folded.AppendTriangle(f0, f1, f2); folded.AppendTriangle(f0, f2, f3);
            folded.AppendTriangle(f4, f5, f6); folded.AppendTriangle(f4, f6, f7);

            var sec = new PathSection(
                new[] { fan, folded },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.0) });
            Assert.True(sec.Compute());

            // Non-manifold fan: ALL 3 triangles emit EdgeInCurtain with distinct TriangleIds in ascending order.
            MeshPathSectionResult rFan = sec.Results[0];
            Assert.Equal(3, rFan.Segments.Count);
            Assert.Empty(rFan.Gaps);
            Assert.Equal(new[] { t0, t1, t2 }, rFan.Segments.Select(s => s.TriangleId).ToArray());
            Assert.All(rFan.Segments, s => {
                Assert.Equal(PathSectionSegmentKind.EdgeInCurtain, s.Kind);
                Assert.Equal(0.0, s.StartStation, 12);
                Assert.Equal(2.0, s.EndStation, 12);
                Assert.Equal(1.0, s.StartHeight, 12);
                Assert.Equal(3.0, s.EndHeight, 12);
            });

            // Folded sheet: both lower (z=0) and upper (z=4) leaves emitted over [0.5, 1.5], gaps [0, 0.5] and [1.5, 2].
            MeshPathSectionResult rFold = sec.Results[1];
            Assert.Equal(4, rFold.Segments.Count);
            Assert.Contains(rFold.Segments, s => s.StartHeight == 0.0 && s.EndHeight == 0.0);
            Assert.Contains(rFold.Segments, s => s.StartHeight == 4.0 && s.EndHeight == 4.0);
            Assert.Equal(2, rFold.Gaps.Count);
            Assert.Equal(0.5, rFold.Gaps[0].EndStation, 12);
            Assert.Equal(1.5, rFold.Gaps[1].StartStation, 12);
        }

        [Fact]
        public void Degeneracies_VertexEdgeAndWholeTriangleInCurtain_IncludingPentagonAndCollinearClips()
        {
            // Path along y = 0, x in [0, 1] (so station == t == x).
            var m = new DMesh3();
            int AddTri(Vector3d a, Vector3d b, Vector3d c)
            {
                int i0 = m.AppendVertex(a);
                int i1 = m.AppendVertex(b);
                int i2 = m.AppendVertex(c);
                return m.AppendTriangle(i0, i1, i2);
            }

            // 1. Coplanar 3-gon fully inside [0.2, 0.8]
            int tid3Gon = AddTri(new Vector3d(0.2, 0, 0), new Vector3d(0.8, 0, 0), new Vector3d(0.5, 0, 1));
            // 2. Coplanar 4-gon clipped on left (t = 0)
            int tid4Gon = AddTri(new Vector3d(-1, 0, 0), new Vector3d(0.5, 0, 0), new Vector3d(0.5, 0, 3));
            // 3. Coplanar 5-gon (pentagon!) clipped on both t = 0 and t = 1 -> heights 4/3 at t=0 and t=1
            int tid5Gon = AddTri(new Vector3d(-1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0.5, 0, 2));
            // 4. Coplanar triangle touching panel ONLY along edge on t = 0 -> 1 TriangleInCurtain segment
            int tidCoplEdge = AddTri(new Vector3d(-1, 0, 0), new Vector3d(0, 0, 0), new Vector3d(0, 0, 3));
            // 5. Coplanar triangle touching panel ONLY at single corner (1, 0, 2) -> 1 PointTouch
            int tidCoplCorner = AddTri(new Vector3d(1, 0, 2), new Vector3d(2, 0, 0), new Vector3d(2, 0, 4));
            // 6. Degenerate collinear coplanar triangle -> 1 TriangleInCurtain segment (0,1)->(1,2)
            int tidCollinear = AddTri(new Vector3d(-1, 0, 0), new Vector3d(0.5, 0, 1.5), new Vector3d(2, 0, 3));
            // 7. Coplanar triangle completely outside [0, 1] -> 0 segments
            int tidOutside = AddTri(new Vector3d(2, 0, 0), new Vector3d(3, 0, 0), new Vector3d(2.5, 0, 1));
            // 8. Isolated VertexInCurtain on +y side at (0.4, 0, 7)
            int tidVertexPos = AddTri(new Vector3d(0.4, 0, 7), new Vector3d(0.2, 1, 7), new Vector3d(0.6, 1, 7));
            // 9. Isolated VertexInCurtain outside panel at (1.5, 0, 7) -> 0 segments
            int tidVertexOut = AddTri(new Vector3d(1.5, 0, 7), new Vector3d(1.2, -1, 7), new Vector3d(1.8, -1, 7));
            // 10. Transverse crossing through vertex (0, +1, -1) -> Crossing, NOT VertexInCurtain
            int tidCrossVert = AddTri(new Vector3d(0.25, 0, 1), new Vector3d(0.75, 1, 3), new Vector3d(0.75, -1, 3));
            // 11. EdgeInCurtain partially clipped at t = 0 and t = 1 -> (0, 2)->(1, 4)
            int tidClippedEdge = AddTri(new Vector3d(-1, 0, 0), new Vector3d(2, 0, 6), new Vector3d(0.5, 1, 9));
            // 12. EdgeInCurtain touching only at t = 0 -> PointTouch
            int tidEdgeTouch0 = AddTri(new Vector3d(-2, 0, 5), new Vector3d(0, 0, 9), new Vector3d(-1, 1, 7));
            // 13. Vertical EdgeInCurtain at x = 0.6, z in [1, 4]
            int tidVertEdge = AddTri(new Vector3d(0.6, 0, 1), new Vector3d(0.6, 0, 4), new Vector3d(0.6, 1, 2));

            var sec = new PathSection(new[] { m }, new[] { new Vector2d(0.0, 0.0), new Vector2d(1.0, 0.0) });
            Assert.True(sec.Compute());
            MeshPathSectionResult r = sec.Results[0];
            AssertValidSegmentsAndOrder(r, m, sec.TotalLength);
            Assert.Empty(r.Gaps);

            var byTid = r.Segments.GroupBy(s => s.TriangleId).ToDictionary(g => g.Key, g => g.ToList());
            Assert.Equal(3, byTid[tid3Gon].Count);
            Assert.All(byTid[tid3Gon], s => Assert.Equal(PathSectionSegmentKind.TriangleInCurtain, s.Kind));
            Assert.Equal(4, byTid[tid4Gon].Count);
            Assert.All(byTid[tid4Gon], s => Assert.Equal(PathSectionSegmentKind.TriangleInCurtain, s.Kind));
            Assert.Equal(5, byTid[tid5Gon].Count); // Pentagon!
            Assert.All(byTid[tid5Gon], s => Assert.Equal(PathSectionSegmentKind.TriangleInCurtain, s.Kind));
            Assert.Contains(byTid[tid5Gon], s => s.StartStation == 0.0 && s.EndStation == 0.0 && Math.Abs(s.EndHeight - 4.0 / 3.0) < 1e-14);
            Assert.Contains(byTid[tid5Gon], s => s.StartStation == 1.0 && s.EndStation == 1.0 && Math.Abs(s.EndHeight - 4.0 / 3.0) < 1e-14);

            Assert.Single(byTid[tidCoplEdge]);
            Assert.Equal(PathSectionSegmentKind.TriangleInCurtain, byTid[tidCoplEdge][0].Kind);
            Assert.Equal(0.0, byTid[tidCoplEdge][0].StartStation);
            Assert.Equal(3.0, byTid[tidCoplEdge][0].EndHeight);

            Assert.Single(byTid[tidCoplCorner]);
            Assert.Equal(PathSectionSegmentKind.PointTouch, byTid[tidCoplCorner][0].Kind);
            Assert.Equal(1.0, byTid[tidCoplCorner][0].StartStation);
            Assert.Equal(2.0, byTid[tidCoplCorner][0].StartHeight);

            Assert.Single(byTid[tidCollinear]);
            Assert.Equal(PathSectionSegmentKind.TriangleInCurtain, byTid[tidCollinear][0].Kind);
            Assert.Equal(1.0, byTid[tidCollinear][0].StartHeight, 12);
            Assert.Equal(2.0, byTid[tidCollinear][0].EndHeight, 12);

            Assert.False(byTid.ContainsKey(tidOutside));
            Assert.False(byTid.ContainsKey(tidVertexOut));

            Assert.Single(byTid[tidVertexPos]);
            Assert.Equal(PathSectionSegmentKind.VertexInCurtain, byTid[tidVertexPos][0].Kind);
            Assert.Equal(0.4, byTid[tidVertexPos][0].StartStation, 14);
            Assert.Equal(7.0, byTid[tidVertexPos][0].StartHeight);

            Assert.Single(byTid[tidCrossVert]);
            Assert.Equal(PathSectionSegmentKind.Crossing, byTid[tidCrossVert][0].Kind);
            Assert.Equal(0.25, byTid[tidCrossVert][0].StartStation, 14);
            Assert.Equal(0.75, byTid[tidCrossVert][0].EndStation, 14);

            Assert.Single(byTid[tidClippedEdge]);
            Assert.Equal(PathSectionSegmentKind.EdgeInCurtain, byTid[tidClippedEdge][0].Kind);
            Assert.Equal(2.0, byTid[tidClippedEdge][0].StartHeight, 14);
            Assert.Equal(4.0, byTid[tidClippedEdge][0].EndHeight, 14);

            Assert.Single(byTid[tidEdgeTouch0]);
            Assert.Equal(PathSectionSegmentKind.PointTouch, byTid[tidEdgeTouch0][0].Kind);
            Assert.Equal(0.0, byTid[tidEdgeTouch0][0].StartStation);
            Assert.Equal(9.0, byTid[tidEdgeTouch0][0].StartHeight);

            Assert.Single(byTid[tidVertEdge]);
            Assert.Equal(PathSectionSegmentKind.EdgeInCurtain, byTid[tidVertEdge][0].Kind);
            Assert.Equal(0.6, byTid[tidVertEdge][0].StartStation, 14);
            Assert.Equal(0.6, byTid[tidVertEdge][0].EndStation, 14);
            Assert.Equal(1.0, byTid[tidVertEdge][0].StartHeight);
            Assert.Equal(4.0, byTid[tidVertEdge][0].EndHeight);
        }

        [Fact]
        public void MapCoordinates_RoundedToMillimetres_TerrainSolidAndSheet_ZeroUtmCancellationDrift()
        {
            // UTM zone 32U-scale map coordinates, every coordinate rounded to exact millimetres (0.001 m).
            // Subtract exact integer origin (ux, uy, uz) after rounding to build a geometrically identical local reference.
            double ux = 632117.0, uy = 5712043.0, uz = 113.0;
            double Rmm(double v) => Math.Round(v, 3, MidpointRounding.AwayFromZero);

            DMesh3 utmTerrain = new DMesh3();
            var vid = new int[7, 5];
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 7; ++i) {
                    double lx = Rmm(i * 1.137);
                    double ly = Rmm((j - 2) * 0.973);
                    double lz = Rmm(0.415 * lx - 0.227 * ly + 1.321);
                    vid[i, j] = utmTerrain.AppendVertex(new Vector3d(Rmm(ux + lx), Rmm(uy + ly), Rmm(uz + lz)));
                }
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 6; ++i) {
                    utmTerrain.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    utmTerrain.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }

            DMesh3 utmSolid = MakeBox(
                Rmm(ux + 1.234), Rmm(uy - 0.678), Rmm(uz - 0.501),
                Rmm(ux + 4.567), Rmm(uy + 0.891), Rmm(uz + 3.456));

            var utmPath = new[] {
                new Vector2d(Rmm(ux + 0.111), Rmm(uy - 0.222)),
                new Vector2d(Rmm(ux + 3.333), Rmm(uy + 0.444)),
                new Vector2d(Rmm(ux + 6.222), Rmm(uy - 0.333))
            };

            // Exact integer-origin shift removes (ux, uy, uz) with zero additional rounding (Sterbenz's lemma).
            DMesh3 ShiftToLocal(DMesh3 src)
            {
                var copy = new DMesh3(src);
                foreach (int v in copy.VertexIndices())
                    copy.SetVertex(v, copy.GetVertex(v) - new Vector3d(ux, uy, uz));
                return copy;
            }
            var localPath = utmPath.Select(p => new Vector2d(p.x - ux, p.y - uy)).ToArray();

            var secLocal = new PathSection(new[] { ShiftToLocal(utmTerrain), ShiftToLocal(utmSolid) }, localPath);
            var secUtm = new PathSection(new[] { utmTerrain, utmSolid }, utmPath);
            Assert.True(secLocal.Compute());
            Assert.True(secUtm.Compute());

            // Exact match to < 1e-12 m proves zero UTM cancellation inside PathSection!
            Assert.Equal(secLocal.TotalLength, secUtm.TotalLength, 12);
            for (int mi = 0; mi < 2; ++mi) {
                MeshPathSectionResult rl = secLocal.Results[mi];
                MeshPathSectionResult ru = secUtm.Results[mi];
                Assert.Equal(rl.Status, ru.Status);
                Assert.Equal(rl.Segments.Count, ru.Segments.Count);
                Assert.Equal(rl.Gaps.Count, ru.Gaps.Count);
                for (int i = 0; i < rl.Segments.Count; ++i) {
                    Assert.Equal(rl.Segments[i].PathSegmentIndex, ru.Segments[i].PathSegmentIndex);
                    Assert.Equal(rl.Segments[i].TriangleId, ru.Segments[i].TriangleId);
                    Assert.Equal(rl.Segments[i].Kind, ru.Segments[i].Kind);
                    Assert.True(Math.Abs(rl.Segments[i].StartStation - ru.Segments[i].StartStation) < 1e-12);
                    Assert.True(Math.Abs(rl.Segments[i].EndStation - ru.Segments[i].EndStation) < 1e-12);
                    Assert.True(Math.Abs((rl.Segments[i].StartHeight + uz) - ru.Segments[i].StartHeight) < 1e-12);
                    Assert.True(Math.Abs((rl.Segments[i].EndHeight + uz) - ru.Segments[i].EndHeight) < 1e-12);
                }
                for (int i = 0; i < rl.Gaps.Count; ++i) {
                    Assert.True(Math.Abs(rl.Gaps[i].StartStation - ru.Gaps[i].StartStation) < 1e-12);
                    Assert.True(Math.Abs(rl.Gaps[i].EndStation - ru.Gaps[i].EndStation) < 1e-12);
                }
            }
        }

        [Fact]
        public void Terrain_VerticesAndHeightsExactlyOnPath_AxisAlignedAndDiagonalWithBendOnVertex()
        {
            // Terrain grid with vertices at exact integer & millimetre positions and exact heights directly on the path.
            double[,] heights = {
                { 10.000, 11.125, 12.250, 13.375, 14.500 },
                { 10.500, 12.000, 13.750, 15.000, 14.000 },
                { 11.000, 13.000, 16.250, 14.125, 12.875 },
                { 12.000, 14.250, 15.500, 13.000, 11.500 },
                { 13.000, 15.000, 14.000, 12.000, 10.000 },
            };
            var tin = new DMesh3();
            var vid = new int[5, 5];
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i)
                    vid[i, j] = tin.AppendVertex(new Vector3d(i, j, heights[i, j]));
            for (int j = 0; j < 4; ++j)
                for (int i = 0; i < 4; ++i) {
                    tin.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    tin.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }

            // Path runs along grid edges (0,2)->(2,2) (hitting vertices (0,2),(1,2),(2,2) and shared edges),
            // bends right on mesh vertex (2,2), then runs diagonally along diagonal edges (2,2)->(4,4)!
            var path = new[] { new Vector2d(0.0, 2.0), new Vector2d(2.0, 2.0), new Vector2d(4.0, 4.0) };
            var sec = new PathSection(new[] { tin }, path);
            Assert.True(sec.Compute());
            MeshPathSectionResult r = sec.Results[0];
            Assert.Equal(MeshPathSectionStatus.Ok, r.Status);
            AssertValidSegmentsAndOrder(r, tin, sec.TotalLength);
            Assert.Empty(r.Gaps);

            // Panel 0: each unit edge on y=2 is shared by 2 triangles -> 4 EdgeInCurtain segments; plus grazing VertexInCurtain contacts.
            var p0Edges = r.Segments.Where(s => s.PathSegmentIndex == 0 && s.Kind == PathSectionSegmentKind.EdgeInCurtain).ToList();
            Assert.Equal(4, p0Edges.Count);
            // At vertex (1, 2) -> station 1.0, exact height 13.750; at bend (2, 2) -> station 2.0, exact height 16.250.
            Assert.All(p0Edges.Where(s => s.EndStation == 1.0), s => Assert.Equal(13.750, s.EndHeight));
            Assert.All(p0Edges.Where(s => s.EndStation == 2.0), s => Assert.Equal(16.250, s.EndHeight));

            // Panel 1: diagonal (2,2)->(3,3)->(4,4) runs directly along the triangle diagonals -> 4 EdgeInCurtain segments.
            var p1Edges = r.Segments.Where(s => s.PathSegmentIndex == 1 && s.Kind == PathSectionSegmentKind.EdgeInCurtain).ToList();
            Assert.Equal(4, p1Edges.Count);
            Assert.All(p1Edges.Where(s => s.StartStation == 2.0), s => Assert.Equal(16.250, s.StartHeight));
            Assert.All(p1Edges.Where(s => Math.Abs(s.EndStation - (2.0 + 2.0 * Math.Sqrt(2.0))) < 1e-12),
                s => Assert.Equal(10.000, s.EndHeight));
        }

        [Fact]
        public void TJunctions_AlongCurtainThroughHangingVertexAndAtPathEndpoint_ZeroFalseGaps()
        {
            // Non-conforming mesh with a T-junction along edge (0,0,1)-(4,0,5):
            //   T0 on y <= 0 uses the undivided long edge (0,0,1)-(4,0,5).
            //   T1 and T2 on y >= 0 split that edge at hanging vertex Vm = (1.5, 0, 2.5) (exact on the line & plane!).
            var m = new DMesh3();
            int va = m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            int vb = m.AppendVertex(new Vector3d(4.0, 0.0, 5.0));
            int vm = m.AppendVertex(new Vector3d(1.5, 0.0, 2.5));
            int vBot = m.AppendVertex(new Vector3d(2.0, -2.0, 3.0));
            int vTopL = m.AppendVertex(new Vector3d(0.0, 2.0, 1.0));
            int vTopR = m.AppendVertex(new Vector3d(4.0, 2.0, 5.0));

            int t0 = m.AppendTriangle(va, vBot, vb);
            int t1 = m.AppendTriangle(va, vm, vTopL);
            int t2 = m.AppendTriangle(vm, vb, vTopR);
            int t3 = m.AppendTriangle(vm, vTopR, vTopL);

            // Case A: Curtain runs right along the T-junction edge y = 0 from x = 0 to x = 4.
            var secAlong = new PathSection(new[] { m }, new[] { new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0) });
            Assert.True(secAlong.Compute());
            MeshPathSectionResult rA = secAlong.Results[0];
            AssertValidSegmentsAndOrder(rA, m, secAlong.TotalLength);
            Assert.Empty(rA.Gaps);
            // T0: EdgeInCurtain [0, 4]; T1: EdgeInCurtain [0, 1.5]; T2: EdgeInCurtain [1.5, 4]; T3: VertexInCurtain at 1.5!
            Assert.Equal(4, rA.Segments.Count);
            Assert.Contains(rA.Segments, s => s.TriangleId == t0 && s.Kind == PathSectionSegmentKind.EdgeInCurtain && s.StartStation == 0.0 && s.EndStation == 4.0);
            Assert.Contains(rA.Segments, s => s.TriangleId == t1 && s.Kind == PathSectionSegmentKind.EdgeInCurtain && s.StartStation == 0.0 && s.EndStation == 1.5 && s.EndHeight == 2.5);
            Assert.Contains(rA.Segments, s => s.TriangleId == t2 && s.Kind == PathSectionSegmentKind.EdgeInCurtain && s.StartStation == 1.5 && s.EndStation == 4.0 && s.StartHeight == 2.5);
            Assert.Contains(rA.Segments, s => s.TriangleId == t3 && s.Kind == PathSectionSegmentKind.VertexInCurtain && s.StartStation == 1.5 && s.StartHeight == 2.5);

            // Case B: Curtain crosses transversely RIGHT THROUGH hanging vertex Vm = (1.5, 0) along x = 1.5, y in [-1, 1].
            var secCross = new PathSection(new[] { m }, new[] { new Vector2d(1.5, -1.0), new Vector2d(1.5, 1.0) });
            Assert.True(secCross.Compute());
            MeshPathSectionResult rB = secCross.Results[0];
            AssertValidSegmentsAndOrder(rB, m, secCross.TotalLength);
            Assert.Empty(rB.Gaps); // Zero microscopic false gap at the T-junction y = 0 (station 1.0)!
            PathSectionSegment sT0 = rB.Segments.Single(s => s.TriangleId == t0);
            PathSectionSegment sT3 = rB.Segments.Single(s => s.TriangleId == t3);
            Assert.Equal(1.0, sT0.EndStation, 14);
            Assert.Equal(1.0, sT3.StartStation, 14);
            Assert.Equal(2.5, sT0.EndHeight, 14);
            Assert.Equal(2.5, sT3.StartHeight, 14);

            // Case C: Path starts directly on T-junction hanging vertex Vm = (1.5, 0) and heads into y < 0 (T0) -> exact height 2.5!
            var secEnd = new PathSection(new[] { m }, new[] { new Vector2d(1.5, 0.0), new Vector2d(1.5, -1.0) });
            Assert.True(secEnd.Compute());
            MeshPathSectionResult rC = secEnd.Results[0];
            AssertValidSegmentsAndOrder(rC, m, secEnd.TotalLength);
            Assert.Empty(rC.Gaps);
            PathSectionSegment sT0c = rC.Segments.Single(s => s.TriangleId == t0);
            Assert.Equal(0.0, sT0c.StartStation);
            Assert.Equal(2.5, sT0c.StartHeight, 14);
        }

        [Fact]
        public void BendsSelfCrossingsFoldbacks_GapMergeVsSplitAndSparseTriangleIds()
        {
            // Single triangle whose vertex grazes (4, 0) (the bend of path (0,0)->(4,0)->(4,4))
            var bendTri = new DMesh3();
            int b0 = bendTri.AppendVertex(new Vector3d(4.0, 0.0, 5.0));
            int b1 = bendTri.AppendVertex(new Vector3d(5.0, -1.0, 5.0));
            int b2 = bendTri.AppendVertex(new Vector3d(5.0, -2.0, 5.0));
            // Append a dummy triangle at ID 0 and the real triangle at ID 1, then remove ID 0 so sparseTid == 1 > 0.
            int d0 = bendTri.AppendVertex(new Vector3d(100.0, 100.0, 0.0));
            int d1 = bendTri.AppendVertex(new Vector3d(101.0, 100.0, 0.0));
            int d2 = bendTri.AppendVertex(new Vector3d(100.0, 101.0, 0.0));
            int dummy = bendTri.AppendTriangle(d0, d1, d2);
            int sparseTid = bendTri.AppendTriangle(b0, b1, b2);
            bendTri.RemoveTriangle(dummy, bRemoveIsolatedVertices: false);
            Assert.True(sparseTid > 0);

            // Another triangle grazing mid-segment at (2, 0), leaving the bend (4, 0) uncovered.
            var midTri = new DMesh3();
            int m0 = midTri.AppendVertex(new Vector3d(2.0, 0.0, 5.0));
            int m1 = midTri.AppendVertex(new Vector3d(1.5, 1.0, 5.0));
            int m2 = midTri.AppendVertex(new Vector3d(2.5, 1.0, 5.0));
            midTri.AppendTriangle(m0, m1, m2);

            var sec = new PathSection(
                new[] { bendTri, midTri },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0), new Vector2d(4.0, 4.0) });
            Assert.True(sec.Compute());

            // bendTri touches bend (station 4): gaps MUST NOT merge across station 4 -> [0, 4] and [4, 8].
            Assert.Equal(2, sec.Results[0].Segments.Count);
            Assert.All(sec.Results[0].Segments, s => Assert.Equal(sparseTid, s.TriangleId));
            Assert.Equal(2, sec.Results[0].Gaps.Count);
            Assert.Equal(4.0, sec.Results[0].Gaps[0].EndStation, 12);
            Assert.Equal(4.0, sec.Results[0].Gaps[1].StartStation, 12);

            // midTri touches station 2, bend at station 4 is uncovered -> gap merges across bend into [2, 8]!
            Assert.Equal(2, sec.Results[1].Gaps.Count);
            Assert.Equal(0.0, sec.Results[1].Gaps[0].StartStation, 12);
            Assert.Equal(2.0, sec.Results[1].Gaps[0].EndStation, 12);
            Assert.Equal(2.0, sec.Results[1].Gaps[1].StartStation, 12);
            Assert.Equal(8.0, sec.Results[1].Gaps[1].EndStation, 12);

            // Foldback path [A, B, A] cuts box on both segment 0 and segment 1.
            DMesh3 box = MakeBox(1.0, -1.0, 0.0, 3.0, 1.0, 2.0);
            var secFold = new PathSection(
                new[] { box },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0), new Vector2d(0.0, 0.0) });
            Assert.True(secFold.Compute());
            Assert.Equal(8.0, secFold.TotalLength, 12);
            Assert.Equal(16, secFold.Results[0].Segments.Count); // 8 on panel 0 + 8 on panel 1
            Assert.Equal(3, secFold.Results[0].Gaps.Count); // [0,1], [3,5] (merged across foldback at 4!), [7,8]
            Assert.Equal(3.0, secFold.Results[0].Gaps[1].StartStation, 12);
            Assert.Equal(5.0, secFold.Results[0].Gaps[1].EndStation, 12);
        }

        [Fact]
        public void ExactOrient2d_NearGrazingSubUlpOffset_ResolvesWithoutTolerance()
        {
            double eps = Math.Pow(2.0, -53);
            var missMesh = new DMesh3();
            int a = missMesh.AppendVertex(new Vector3d(0.5, eps, 1.0));
            int b = missMesh.AppendVertex(new Vector3d(0.0, 1.0, 1.0));
            int c = missMesh.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            missMesh.AppendTriangle(a, b, c);

            var hitMesh = new DMesh3();
            int d = hitMesh.AppendVertex(new Vector3d(0.5, 0.0, 1.0));
            int e = hitMesh.AppendVertex(new Vector3d(0.0, 1.0, 1.0));
            int f = hitMesh.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            hitMesh.AppendTriangle(d, e, f);

            var sec = new PathSection(
                new[] { missMesh, hitMesh },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(1.0, 0.0) });
            Assert.True(sec.Compute());
            Assert.Equal(MeshPathSectionStatus.NoIntersection, sec.Results[0].Status);
            Assert.Empty(sec.Results[0].Segments);
            Assert.Equal(MeshPathSectionStatus.Ok, sec.Results[1].Status);
            Assert.Single(sec.Results[1].Segments);
            Assert.Equal(PathSectionSegmentKind.VertexInCurtain, sec.Results[1].Segments[0].Kind);
        }

        [Fact]
        public void Invariance_SimilarityAll2D_AndPowerOfTwoScaleSweep_BitIdentical()
        {
            // Mixed scene: sloped terrain + closed solid box + open sheet with coplanar wall & vertex touch.
            DMesh3 terrain = MakeTerrainGrid(5, 5, -2.0, -2.0, 1.0, (x, y) => 0.5 * x - 0.25 * y + 1.0);
            DMesh3 solid = MakeBox(-0.5, -0.5, -1.0, 1.5, 0.5, 3.0);
            var basePath = new[] { new Vector2d(-2.5, -0.5), new Vector2d(0.5, 0.25), new Vector2d(2.5, -0.25) };

            var refSec = new PathSection(new[] { terrain, solid }, basePath);
            Assert.True(refSec.Compute());

            // 1. Exact bit-for-bit invariance across power-of-two scales 2^-20 .. 2^20.
            foreach (int exp in new[] { -20, -10, -1, 1, 10, 20 }) {
                double s = Math.Pow(2.0, exp);
                DMesh3 tScaled = new DMesh3(terrain);
                DMesh3 sScaled = new DMesh3(solid);
                foreach (int vid in tScaled.VertexIndices()) tScaled.SetVertex(vid, tScaled.GetVertex(vid) * s);
                foreach (int vid in sScaled.VertexIndices()) sScaled.SetVertex(vid, sScaled.GetVertex(vid) * s);
                Vector2d[] pScaled = basePath.Select(p => p * s).ToArray();

                var scaledSec = new PathSection(new[] { tScaled, sScaled }, pScaled);
                Assert.True(scaledSec.Compute());
                Assert.Equal(BitConverter.DoubleToInt64Bits(refSec.TotalLength * s), BitConverter.DoubleToInt64Bits(scaledSec.TotalLength));
                for (int mi = 0; mi < 2; ++mi) {
                    Assert.Equal(refSec.Results[mi].Status, scaledSec.Results[mi].Status);
                    AssertSegmentsBitIdentical(refSec.Results[mi].Segments, scaledSec.Results[mi].Segments, s);
                    AssertGapsBitIdentical(refSec.Results[mi].Gaps, scaledSec.Results[mi].Gaps, s);
                }
            }

            // 2. Similarity.All2D() (scale, UTM translation, rotation about Z).
            foreach (Similarity sim in Similarity.All2D()) {
                DMesh3 tSim = new DMesh3(terrain);
                DMesh3 sSim = new DMesh3(solid);
                foreach (int vid in tSim.VertexIndices()) tSim.SetVertex(vid, sim.Apply(tSim.GetVertex(vid)));
                foreach (int vid in sSim.VertexIndices()) sSim.SetVertex(vid, sim.Apply(sSim.GetVertex(vid)));
                Vector2d[] pSim = basePath.Select(p => sim.Apply2d(p)).ToArray();

                var simSec = new PathSection(new[] { tSim, sSim }, pSim);
                Assert.True(simSec.Compute());
                double tol = 10.0 * sim.Resolution(10.0) * sim.Scale + 1e-11 * sim.Scale * Math.Max(1.0, refSec.TotalLength);
                Assert.True(Math.Abs(simSec.TotalLength - refSec.TotalLength * sim.Scale) <= tol, sim.Name);

                if (sim.IsExact) {
                    for (int mi = 0; mi < 2; ++mi) {
                        AssertSegmentsBitIdentical(refSec.Results[mi].Segments, simSec.Results[mi].Segments, sim.Scale);
                        AssertGapsBitIdentical(refSec.Results[mi].Gaps, simSec.Results[mi].Gaps, sim.Scale);
                    }
                } else {
                    for (int mi = 0; mi < 2; ++mi) {
                        Assert.Equal(refSec.Results[mi].Status, simSec.Results[mi].Status);
                        AssertValidSegmentsAndOrder(simSec.Results[mi], mi == 0 ? tSim : sSim, simSec.TotalLength);
                        Assert.Equal(refSec.Results[mi].Gaps.Count, simSec.Results[mi].Gaps.Count);
                        for (int gi = 0; gi < refSec.Results[mi].Gaps.Count; ++gi) {
                            Assert.True(Math.Abs(simSec.Results[mi].Gaps[gi].StartStation - refSec.Results[mi].Gaps[gi].StartStation * sim.Scale) <= tol, sim.Name);
                            Assert.True(Math.Abs(simSec.Results[mi].Gaps[gi].EndStation - refSec.Results[mi].Gaps[gi].EndStation * sim.Scale) <= tol, sim.Name);
                        }
                    }
                }
            }
        }

        [Fact]
        public void Invariance_ShuffledMeshOrder_AndUpAxisXYZEquivalence()
        {
            DMesh3 zBox = MakeBox(0.5, -1.0, -2.0, 3.5, 1.0, 4.0);
            var path = new[] { new Vector2d(0.0, 0.0), new Vector2d(2.0, 0.5), new Vector2d(4.0, -0.5) };
            var refSec = new PathSection(new[] { zBox }, path) { UpAxis = TerrainUpAxis.Z };
            Assert.True(refSec.Compute());

            // Shuffle vertex IDs, triangle insertion order, and cyclic triangle corner order.
            var rng = new Random(20261225);
            int[] vPerm = Enumerable.Range(0, zBox.VertexCount).OrderBy(_ => rng.Next()).ToArray();
            var invV = new int[zBox.VertexCount];
            var shuffled = new DMesh3();
            for (int i = 0; i < vPerm.Length; ++i)
                invV[vPerm[i]] = shuffled.AppendVertex(zBox.GetVertex(vPerm[i]));
            foreach (int tid in zBox.TriangleIndices().OrderBy(_ => rng.Next())) {
                Index3i t = zBox.GetTriangle(tid);
                shuffled.AppendTriangle(invV[t.b], invV[t.c], invV[t.a]);
            }
            var shufSec = new PathSection(new[] { shuffled }, path) { UpAxis = TerrainUpAxis.Z };
            Assert.True(shufSec.Compute());

            // Geometric multiset of segments (ignoring TriangleId which changed on shuffle) and gaps must be bit-identical!
            Assert.Equal(refSec.Results[0].Segments.Count, shufSec.Results[0].Segments.Count);
            for (int i = 0; i < refSec.Results[0].Segments.Count; ++i) {
                PathSectionSegment a = refSec.Results[0].Segments[i];
                PathSectionSegment b = shufSec.Results[0].Segments[i];
                Assert.Equal(a.PathSegmentIndex, b.PathSegmentIndex);
                Assert.Equal(a.Kind, b.Kind);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.StartStation), BitConverter.DoubleToInt64Bits(b.StartStation));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.StartHeight), BitConverter.DoubleToInt64Bits(b.StartHeight));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.EndStation), BitConverter.DoubleToInt64Bits(b.EndStation));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.EndHeight), BitConverter.DoubleToInt64Bits(b.EndHeight));
            }
            AssertGapsBitIdentical(refSec.Results[0].Gaps, shufSec.Results[0].Gaps);

            // UpAxis Y: ToPlanHeight(Y) reads (z, x, y) -> build mesh with (v, h, u) = (y, z, x).
            var yBox = new DMesh3(zBox);
            foreach (int vid in yBox.VertexIndices()) {
                Vector3d p = zBox.GetVertex(vid);
                yBox.SetVertex(vid, new Vector3d(p.y, p.z, p.x));
            }
            var ySec = new PathSection(new[] { yBox }, path) { UpAxis = TerrainUpAxis.Y };
            Assert.True(ySec.Compute());
            AssertSegmentsBitIdentical(refSec.Results[0].Segments, ySec.Results[0].Segments);
            AssertGapsBitIdentical(refSec.Results[0].Gaps, ySec.Results[0].Gaps);

            // UpAxis X: ToPlanHeight(X) reads (y, z, x) -> build mesh with (h, u, v) = (z, x, y).
            var xBox = new DMesh3(zBox);
            foreach (int vid in xBox.VertexIndices()) {
                Vector3d p = zBox.GetVertex(vid);
                xBox.SetVertex(vid, new Vector3d(p.z, p.x, p.y));
            }
            var xSec = new PathSection(new[] { xBox }, path) { UpAxis = TerrainUpAxis.X };
            Assert.True(xSec.Compute());
            AssertSegmentsBitIdentical(refSec.Results[0].Segments, xSec.Results[0].Segments);
            AssertGapsBitIdentical(refSec.Results[0].Gaps, xSec.Results[0].Gaps);
        }

        [Fact]
        public void Reuse_ComputeTwice_CacheHitNewPathAndMutationInvalidation()
        {
            DMesh3 box = MakeBox(1.0, -1.0, 0.0, 3.0, 1.0, 4.0);
            var sec = new PathSection(
                new[] { box },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0) });

            // 1. Compute twice with identical inputs -> bit-identical output.
            Assert.True(sec.Compute());
            var firstSegs = sec.Results[0].Segments.ToArray();
            var firstGaps = sec.Results[0].Gaps.ToArray();
            Assert.True(sec.Compute());
            AssertSegmentsBitIdentical(firstSegs, sec.Results[0].Segments);
            AssertGapsBitIdentical(firstGaps, sec.Results[0].Gaps);

            // 2. Change Path (reuses cached DMeshAABBTree3 on unchanged box) -> misses box cleanly.
            sec.Path = new[] { new Vector2d(0.0, 5.0), new Vector2d(4.0, 5.0) };
            Assert.True(sec.Compute());
            Assert.Equal(MeshPathSectionStatus.NoIntersection, sec.Results[0].Status);
            Assert.Single(sec.Results[0].Gaps);

            // 3. Mutate mesh vertices so box now intersects y = 5 (ShapeTimestamp increments) -> cache must invalidate!
            foreach (int vid in box.VertexIndices())
                box.SetVertex(vid, box.GetVertex(vid) + new Vector3d(0.0, 5.0, 0.0));
            Assert.True(sec.Compute());
            Assert.Equal(MeshPathSectionStatus.Ok, sec.Results[0].Status);
            AssertSegmentsBitIdentical(firstSegs, sec.Results[0].Segments);
            AssertGapsBitIdentical(firstGaps, sec.Results[0].Gaps);
        }

        [Fact]
        public void MultiMeshValidation_PartialFailure_InvalidInputs_UnusedNaN_AndCancellation()
        {
            DMesh3 hitMesh = MakeBox(1.0, -1.0, 0.0, 3.0, 1.0, 2.0);
            DMesh3 missMesh = MakeBox(50.0, 50.0, 0.0, 52.0, 52.0, 2.0);
            DMesh3 emptyMesh = new DMesh3();
            DMesh3 nanMesh = MakeBox(1.0, -1.0, 0.0, 3.0, 1.0, 2.0);
            nanMesh.SetVertex(0, new Vector3d(1.0, double.NaN, 0.0));
            DMesh3 unusedNanMesh = MakeBox(1.0, -1.0, 0.0, 3.0, 1.0, 2.0);
            unusedNanMesh.AppendVertex(new Vector3d(double.NaN, double.PositiveInfinity, 0.0)); // unreferenced

            var path = new[] { new Vector2d(0.0, 0.0), new Vector2d(4.0, 0.0) };
            var sec = new PathSection(new DMesh3[] { hitMesh, missMesh, emptyMesh, null, nanMesh, unusedNanMesh }, path);

            Assert.False(sec.Compute());
            Assert.Equal(PathSectionStatus.PartialFailure, sec.Status);
            Assert.Equal(4.0, sec.TotalLength, 12);
            Assert.Equal(6, sec.Results.Count);

            Assert.Equal(MeshPathSectionStatus.Ok, sec.Results[0].Status);
            Assert.Equal(8, sec.Results[0].Segments.Count);

            Assert.Equal(MeshPathSectionStatus.NoIntersection, sec.Results[1].Status);
            Assert.Empty(sec.Results[1].Segments);
            Assert.Single(sec.Results[1].Gaps);
            Assert.Equal(0.0, sec.Results[1].Gaps[0].StartStation);
            Assert.Equal(4.0, sec.Results[1].Gaps[0].EndStation, 12);

            Assert.Equal(MeshPathSectionStatus.EmptyOrNullMesh, sec.Results[2].Status);
            Assert.Empty(sec.Results[2].Segments);
            Assert.Empty(sec.Results[2].Gaps);

            Assert.Equal(MeshPathSectionStatus.EmptyOrNullMesh, sec.Results[3].Status);
            Assert.Empty(sec.Results[3].Segments);
            Assert.Empty(sec.Results[3].Gaps);

            Assert.Equal(MeshPathSectionStatus.NonFiniteCoordinate, sec.Results[4].Status);
            Assert.Empty(sec.Results[4].Segments);
            Assert.Empty(sec.Results[4].Gaps);

            Assert.Equal(MeshPathSectionStatus.Ok, sec.Results[5].Status);
            AssertSegmentsBitIdentical(sec.Results[0].Segments, sec.Results[5].Segments);

            // Global failures: zero-length path segment, <2 points, empty meshes, bad UpAxis, non-finite path, station overflow, cancel.
            var zeroSeg = new PathSection(new[] { hitMesh }, new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0), new Vector2d(2, 0) });
            Assert.False(zeroSeg.Compute());
            Assert.Equal(PathSectionStatus.InvalidInput, zeroSeg.Status);
            Assert.Empty(zeroSeg.Results);

            var shortPath = new PathSection(new[] { hitMesh }, new[] { new Vector2d(0, 0) });
            Assert.False(shortPath.Compute());
            Assert.Equal(PathSectionStatus.InvalidInput, shortPath.Status);

            var noMeshes = new PathSection(new DMesh3[0], path);
            Assert.False(noMeshes.Compute());
            Assert.Equal(PathSectionStatus.InvalidInput, noMeshes.Status);

            var badAxis = new PathSection(new[] { hitMesh }, path) { UpAxis = (TerrainUpAxis)99 };
            Assert.False(badAxis.Compute());
            Assert.Equal(PathSectionStatus.InvalidInput, badAxis.Status);

            var nanPath = new PathSection(new[] { hitMesh }, new[] { new Vector2d(0, 0), new Vector2d(double.PositiveInfinity, 0) });
            Assert.False(nanPath.Compute());
            Assert.Equal(PathSectionStatus.NonFiniteCoordinate, nanPath.Status);

            var overflowPath = new PathSection(new[] { hitMesh }, new[] { new Vector2d(-1e308, 0), new Vector2d(1e308, 0) });
            Assert.False(overflowPath.Compute());
            Assert.Equal(PathSectionStatus.NonFiniteCoordinate, overflowPath.Status);

            var cancelled = new PathSection(new[] { hitMesh }, path) { CancelF = () => true };
            Assert.False(cancelled.Compute());
            Assert.Equal(PathSectionStatus.Cancelled, cancelled.Status);
            Assert.Empty(cancelled.Results);
        }

        [Fact]
        public void Determinism_RepeatedRunsOnTiltedMultiMeshScene_BitIdentical()
        {
            DMesh3 terrain = MakeTerrainGrid(9, 9, -4.0, -4.0, 1.0, (x, y) => Math.Sin(x * 0.5) + 0.3 * y);
            DMesh3 solid = MakeBox(-1.5, -1.5, -1.0, 1.5, 1.5, 2.5);
            Matrix3d rot = Matrix3d.AxisAngleD(Vector3d.AxisZ, 37) * Matrix3d.AxisAngleD(Vector3d.AxisX, 19);
            foreach (int vid in solid.VertexIndices())
                solid.SetVertex(vid, rot * solid.GetVertex(vid));
            var path = new[] { new Vector2d(-5.0, -1.2), new Vector2d(0.3, 0.7), new Vector2d(4.8, -0.9) };

            var refSec = new PathSection(new[] { terrain, solid }, path);
            Assert.True(refSec.Compute());

            for (int run = 0; run < 5; ++run) {
                var s = new PathSection(new[] { terrain, solid }, path);
                Assert.True(s.Compute());
                Assert.Equal(BitConverter.DoubleToInt64Bits(refSec.TotalLength), BitConverter.DoubleToInt64Bits(s.TotalLength));
                for (int mi = 0; mi < 2; ++mi) {
                    AssertSegmentsBitIdentical(refSec.Results[mi].Segments, s.Results[mi].Segments);
                    AssertGapsBitIdentical(refSec.Results[mi].Gaps, s.Results[mi].Gaps);
                }
            }
        }

        [Fact]
        public void Cancellation_MidComputeDuringPreparationAndPanels_ThenInstanceRecoversCleanly()
        {
            // Grid large enough (> 4096 triangles) to hit mid-loop cancel checks in TryGetOrPrepare and panel traversal.
            DMesh3 grid = MakeTerrainGrid(70, 70, 0.0, 0.0, 1.0, (x, y) => 0.2 * x - 0.1 * y + 5.0);
            var path = new[] {
                new Vector2d(-1.0, 10.0), new Vector2d(20.0, 15.0), new Vector2d(40.0, 30.0),
                new Vector2d(60.0, 45.0), new Vector2d(71.0, 55.0)
            };

            var freshRef = new PathSection(new[] { grid }, path);
            Assert.True(freshRef.Compute());

            // 1. Cancel mid-preparation (after initial entry checks pass, inside TryGetOrPrepare loop).
            int prepPolls = 0;
            var sec = new PathSection(new[] { grid }, path) {
                CancelF = () => ++prepPolls >= 4
            };
            Assert.False(sec.Compute());
            Assert.Equal(PathSectionStatus.Cancelled, sec.Status);
            Assert.Empty(sec.Results);
            Assert.True(prepPolls >= 4);

            // 2. Recover cleanly on the same instance after clearing CancelF -> bit-identical to fresh instance.
            sec.CancelF = () => false;
            Assert.True(sec.Compute());
            Assert.Equal(PathSectionStatus.Ok, sec.Status);
            AssertSegmentsBitIdentical(freshRef.Results[0].Segments, sec.Results[0].Segments);
            AssertGapsBitIdentical(freshRef.Results[0].Gaps, sec.Results[0].Gaps);

            // 3. Cancel mid-panel loop (tree is now cached; cancels between panels k=1 and k=2).
            int panelPolls = 0;
            sec.CancelF = () => ++panelPolls >= 5;
            Assert.False(sec.Compute());
            Assert.Equal(PathSectionStatus.Cancelled, sec.Status);
            Assert.Empty(sec.Results);
            Assert.True(panelPolls >= 5);

            // 4. Recover cleanly again -> bit-identical to fresh instance.
            sec.CancelF = () => false;
            Assert.True(sec.Compute());
            AssertSegmentsBitIdentical(freshRef.Results[0].Segments, sec.Results[0].Segments);
            AssertGapsBitIdentical(freshRef.Results[0].Gaps, sec.Results[0].Gaps);
        }

        [Fact]
        public void FloatingPointRange_MixedExponents_AndSubnormalHeights_ExactAndFinite()
        {
            // 1. Subnormal heights (1e-315 .. 3e-315) on unit plan coordinates: must interpolate exactly without zero-error underflow.
            double hLo = 1.0e-315;
            double hHi = 3.0e-315;
            var subMesh = new DMesh3();
            int s0 = subMesh.AppendVertex(new Vector3d(0.0, -1.0, hLo));
            int s1 = subMesh.AppendVertex(new Vector3d(2.0, -1.0, hLo));
            int s2 = subMesh.AppendVertex(new Vector3d(1.0, 1.0, hHi));
            subMesh.AppendTriangle(s0, s1, s2);

            var subSec = new PathSection(
                new[] { subMesh },
                new[] { new Vector2d(-1.0, 0.0), new Vector2d(3.0, 0.0) });
            Assert.True(subSec.Compute());
            Assert.Single(subSec.Results[0].Segments);
            PathSectionSegment seg = subSec.Results[0].Segments[0];
            Assert.Equal(PathSectionSegmentKind.Crossing, seg.Kind);
            Assert.Equal(1.5, seg.StartStation, 12);
            Assert.Equal(2.5, seg.EndStation, 12);
            double expectedMidH = 2.0e-315;
            Assert.True(Math.Abs(seg.StartHeight - expectedMidH) <= 1.0e-320);
            Assert.True(Math.Abs(seg.EndHeight - expectedMidH) <= 1.0e-320);

            // 2. Extreme mixed plan exponents: path spans [0, 2^600] while a small triangle sits near x = 2^-450 (ratio > 2^1022).
            double huge = Math.Pow(2.0, 600);
            double tiny = Math.Pow(2.0, -450);
            var mixedMesh = new DMesh3();
            int m0 = mixedMesh.AppendVertex(new Vector3d(tiny, -1.0, 10.0));
            int m1 = mixedMesh.AppendVertex(new Vector3d(2.0 * tiny, -1.0, 20.0));
            int m2 = mixedMesh.AppendVertex(new Vector3d(1.5 * tiny, 1.0, 30.0));
            mixedMesh.AppendTriangle(m0, m1, m2);

            var mixedSec = new PathSection(
                new[] { mixedMesh },
                new[] { new Vector2d(0.0, 0.0), new Vector2d(huge, 0.0) });
            Assert.True(mixedSec.Compute());
            Assert.Equal(MeshPathSectionStatus.Ok, mixedSec.Results[0].Status);
            Assert.Single(mixedSec.Results[0].Segments);
            PathSectionSegment mSeg = mixedSec.Results[0].Segments[0];
            Assert.Equal(PathSectionSegmentKind.Crossing, mSeg.Kind);
            Assert.True(TerrainContours.IsFinite(mSeg.StartStation) && TerrainContours.IsFinite(mSeg.EndStation));
            Assert.True(TerrainContours.IsFinite(mSeg.StartHeight) && TerrainContours.IsFinite(mSeg.EndHeight));
            Assert.True(Math.Abs(mSeg.StartHeight - 20.0) <= 1e-12);
            Assert.True(Math.Abs(mSeg.EndHeight - 25.0) <= 1e-12);
            // Exact mixed-exponent guard must have routed this >2^1022-spread crossing to BigInteger fallback.
            Assert.True(mixedSec.LastExactOrientFallbacks > 0);
            // Uncovered prefix (0, 1.25*tiny) and suffix (1.75*tiny, huge) are both reported as exact gaps.
            Assert.Equal(2, mixedSec.Results[0].Gaps.Count);
        }

        [Fact]
        public void Complexity_AabbTreePrunesSubLinearly_IncludingFarOutlier_AndFastPathHandlesOrdinaryCrossings()
        {
            // Three-size series (4x triangle growth per step) with a far-away outlier triangle at (1e6, 1e6).
            int[] sizes = new[] { 16, 32, 64 };
            var candidates = new long[sizes.Length];
            var triCounts = new int[sizes.Length];

            for (int si = 0; si < sizes.Length; ++si) {
                int n = sizes[si];
                double step = 64.0 / n;
                DMesh3 grid = MakeTerrainGrid(n, n, 0.0, 0.0, step, (x, y) => 0.3 * x - 0.2 * y + 1.0);
                // Add a distant outlier triangle far from the grid to ensure AABB pruning does not degrade.
                int o0 = grid.AppendVertex(new Vector3d(1e6, 1e6, 0.0));
                int o1 = grid.AppendVertex(new Vector3d(1e6 + 1.0, 1e6, 0.0));
                int o2 = grid.AppendVertex(new Vector3d(1e6, 1e6 + 1.0, 0.0));
                grid.AppendTriangle(o0, o1, o2);

                var path = new[] { new Vector2d(-2.0, 17.3), new Vector2d(66.0, 41.7) };
                var sec = new PathSection(new[] { grid }, path);
                Assert.True(sec.Compute());
                Assert.Equal(MeshPathSectionStatus.Ok, sec.Results[0].Status);

                triCounts[si] = grid.TriangleCount;
                candidates[si] = sec.LastCandidateTriangles;

                // Ordinary tilted crossings must be resolved by the float/DoubleWord fast paths without BigInteger fallback.
                Assert.Equal(0, sec.LastExactOrientFallbacks);
            }

            // On the largest grid (8,193 triangles), AABB traversal must prune > 90% of triangles.
            Assert.True(candidates[2] < triCounts[2] / 10,
                "Expected AABB pruning (< 10% visited), got " + candidates[2] + " / " + triCounts[2]);
            // Growth from 16x16 (513 tris) to 64x64 (8,193 tris, 16x tris) must be strictly sub-linear (~4x, well below 8x).
            Assert.True(candidates[2] < 8 * candidates[0],
                "Expected O(sqrt(N)) growth across 16x triangle increase, got " + candidates[0] + " -> " + candidates[2]);
        }
    }
}
