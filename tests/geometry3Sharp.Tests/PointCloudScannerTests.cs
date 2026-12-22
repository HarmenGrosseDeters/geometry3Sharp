using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class PointCloudScannerTests
    {
        // points uniform by area on the box [0,1] x [0,1] x [0, thickness]; the scanner stands far out along the face normal
        static List<Vector3d> Plate(double thickness, int count, out List<Vector3d> normals, out List<Vector3d> scanner, double noise = 0)
        {
            var rnd = new Random(4);
            var pts = new List<Vector3d>(); normals = new List<Vector3d>(); scanner = new List<Vector3d>();
            var size = new Vector3d(1, 1, thickness);
            double[] area = { size.y * size.z, size.x * size.z, size.x * size.y };
            for (int i = 0; i < count; ++i) {
                double pick = rnd.NextDouble() * (area[0] + area[1] + area[2]);
                int axis = pick < area[0] ? 0 : pick < area[0] + area[1] ? 1 : 2;
                bool high = rnd.Next(2) == 1;
                var p = new Vector3d(rnd.NextDouble() * size.x, rnd.NextDouble() * size.y, rnd.NextDouble() * size.z);
                p[axis] = high ? size[axis] : 0;
                var n = Vector3d.Zero;
                n[axis] = high ? 1 : -1;
                p += noise * (2 * rnd.NextDouble() - 1) * n;
                pts.Add(p); normals.Add(n); scanner.Add(p + 10 * n);
            }
            return pts;
        }

        static int Wrong(PointCloudNormals pn, List<Vector3d> truth) => Enumerable.Range(0, truth.Count).Count(i => pn.Normals[i].Dot(truth[i]) < 0);

        [Theory]
        [InlineData(0.03, 0.0)]
        [InlineData(0.03, 0.001)]
        public void ThinPlate_RefusedByTheProbes_IsOrientedByTheScanner(double thickness, double noise)
        {
            var pts = Plate(thickness, 20000, out var truth, out var scanner, noise);
            Assert.False(new PointCloudNormals(pts).Compute());
            var pn = new PointCloudNormals(pts) { ScannerPositions = scanner };
            Assert.True(pn.Compute(), pn.Status + " " + pn.Error);
            // the points at the rim mix two faces in their neighbourhood
            Assert.True(Wrong(pn, truth) <= pts.Count / 100, $"{Wrong(pn, truth)} wrong");
            Assert.True(pn.BlockedCount <= pts.Count / 100, $"{pn.BlockedCount} blocked");
            Assert.Equal(0, pn.Escalations);
        }

        [Theory]
        [InlineData(1.0)]           // every position mirrored through its point
        [InlineData(0.5)]
        [InlineData(0.15)]          // one scan of several with a wrong pose
        public void PositionsThatContradictThePoints_AreRefused(double share)
        {
            var pts = Plate(0.03, 20000, out _, out var scanner);
            var rnd = new Random(9);
            for (int i = 0; i < pts.Count; ++i)
                if (rnd.NextDouble() < share) scanner[i] = 2 * pts[i] - scanner[i];
            var pn = new PointCloudNormals(pts) { ScannerPositions = scanner };
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.ScannerContradicts, pn.Status);
            Assert.True(pn.BlockedCount > 0.04 * pts.Count);
        }

        [Fact]
        public void SensorBeforeAnotherObject_IsNotBlockedByIt()
        {
            // the line of sight ends at the scanner: a second plate behind it does not block
            var pts = Plate(0.03, 8000, out var truth, out var scanner);
            for (int i = 0; i < pts.Count; ++i) scanner[i] = pts[i] + 0.2 * truth[i];
            int first = pts.Count;
            var behind = Plate(0.03, 8000, out var t2, out var s2);
            for (int i = 0; i < first; ++i) {
                pts.Add(behind[i] + new Vector3d(0, 0, 0.6)); truth.Add(t2[i]); scanner.Add(behind[i] + new Vector3d(0, 0, 0.6) + 0.2 * t2[i]);
            }
            var pn = new PointCloudNormals(pts) { ScannerPositions = scanner };
            Assert.True(pn.Compute(), pn.Status + " " + pn.Error);
            Assert.True(pn.BlockedCount <= pts.Count / 100, $"{pn.BlockedCount} blocked");
        }

        [Fact]
        public void GrazingView_IsNotConfident_AndTheAlphaIsNotEscalated()
        {
            // an open sheet seen from above; one point at its rim is seen almost in its plane, with a free line of sight
            var rnd = new Random(4);
            var pts = Enumerable.Range(0, 4000).Select(i => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), 0)).ToList();
            var scanner = pts.Select(p => p + new Vector3d(0, 0, 10)).ToList();
            pts.Add(new Vector3d(1.001, 0.5, 0)); scanner.Add(pts[4000] + new Vector3d(10, 0, 0.5));
            var pn = new PointCloudNormals(pts) { ScannerPositions = scanner, MinConfidentFraction = 1 };
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.AmbiguousOrientation, pn.Status);
            Assert.Equal(0, pn.BlockedCount);
            Assert.Equal(4000, pn.ConfidentCount);
            Assert.False(pn.Confident[4000]);
            Assert.Equal(0, pn.Escalations);
        }

        [Fact]
        public void Surface_OfAThinPlateWithScannerPositions()
        {
            var pts = Plate(0.08, 2000, out _, out var scanner);
            var surface = new PointCloudSurface(pts) { ScannerPositions = scanner };
            surface.Compute();
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, surface.Status);
            ResultChecks.AssertClosed(surface.Result);
            double volume = MeshMeasurements.VolumeArea(surface.Result, surface.Result.TriangleIndices(), surface.Result.GetVertex).x;
            Assert.InRange(volume, 0.064, 0.11);
        }

        [Theory]
        [InlineData(0)]     // one entry too few
        [InlineData(1)]     // a position that is not finite
        [InlineData(2)]     // a position on its point
        public void InvalidPositions(int fault)
        {
            var pts = Plate(0.03, 200, out _, out var scanner);
            if (fault == 0) scanner.RemoveAt(0);
            else scanner[7] = fault == 1 ? new Vector3d(double.NaN, 0, 0) : pts[7];
            var pn = new PointCloudNormals(pts) { ScannerPositions = scanner };
            Assert.False(pn.Compute());
            Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, pn.Status);
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void Invariant_OverSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            var pts = Plate(0.05, 4000, out var truth, out var scanner, 0.001);
            var reference = new PointCloudNormals(pts) { ScannerPositions = scanner };
            Assert.True(reference.Compute(), reference.Status + reference.Error);
            var moved = new PointCloudNormals(pts.Select(s.Apply).ToList()) { ScannerPositions = scanner.Select(s.Apply).ToList() };
            Assert.True(moved.Compute(), name + ": " + moved.Status + " " + moved.Error);
            if (s.IsExact) {
                for (int i = 0; i < pts.Count; ++i) Assert.Equal(s.ApplyDirection(reference.Normals[i]), moved.Normals[i]);
                Assert.Equal(reference.BlockedCount, moved.BlockedCount);
                Assert.Equal(reference.Confident, moved.Confident);
            } else
                Assert.True(Wrong(moved, truth.Select(s.ApplyDirection).ToList()) <= pts.Count / 100);
        }

        [Fact]
        public void ParallelEqualsSerial_AndReuse()
        {
            var pts = Plate(0.03, 6000, out _, out var scanner, 0.001);
            var parallel = new PointCloudNormals(pts) { ScannerPositions = scanner };
            Assert.True(parallel.Compute());
            var serial = new PointCloudNormals(pts) { ScannerPositions = scanner, Parallel = false };
            Assert.True(serial.Compute());
            Assert.Equal(serial.Normals, parallel.Normals);
            Assert.Equal(serial.Confident, parallel.Confident);
            Assert.Equal(serial.BlockedCount, parallel.BlockedCount);
            int blocked = parallel.BlockedCount;
            Assert.True(parallel.Compute());
            Assert.Equal(blocked, parallel.BlockedCount);
        }

        [Fact]
        public void PointTree_AnyNearSegmentMatchesBruteForce()
        {
            var rnd = new Random(12);
            Func<Vector3d> next = () => new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble() < 0.5 ? 0.5 : rnd.NextDouble());
            var pts = Enumerable.Range(0, 800).Select(i => next()).ToArray();
            var tree = new PointCloudNormals.PointTree(pts);
            int hits = 0;
            for (int q = 0; q < 3000; ++q) {
                Vector3d a = next(), b = q % 7 == 0 ? new Vector3d(a.x + 0.3, a.y, a.z) : next();
                double r = 0.002 + 0.05 * rnd.NextDouble();
                Vector3d d = b - a;
                bool expected = pts.Any(p => (p - a - Math.Max(0, Math.Min(1, (p - a).Dot(d) / d.LengthSquared)) * d).LengthSquared <= r * r);
                Assert.Equal(expected, tree.AnyNearSegment(a, b, r));
                if (expected) ++hits;
            }
            Assert.InRange(hits, 300, 2700);
        }
    }
}
