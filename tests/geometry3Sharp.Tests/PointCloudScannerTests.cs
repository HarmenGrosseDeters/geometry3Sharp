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

        static List<Vector3d> Ball(int count)
                {
                    var rnd = new Random(1);
                    return Enumerable.Range(0, count).Select(i => {
                        double z = 2 * rnd.NextDouble() - 1, a = 2 * Math.PI * rnd.NextDouble(), r = Math.Sqrt(1 - z * z);
                        return new Vector3d(r * Math.Cos(a), r * Math.Sin(a), z);
                    }).ToList();
                }

                /// <summary> positions that were never set (all zero, here inside the solid): every line of sight is free, and every normal would point inward </summary>
                [Theory]
                [InlineData(1.0)]
                [InlineData(0.15)]
                public void PositionsInsideTheSolid_AreRefused(double share)
                {
                    var pts = Ball(4000);
                    var scanner = pts.Select((p, i) => i < share * pts.Count ? Vector3d.Zero : 4 * p).ToList();
                    var pn = new PointCloudNormals(pts) { ScannerPositions = scanner };
                    Assert.False(pn.Compute());
                    Assert.Equal(PointCloudNormals.NormalsStatus.ScannerContradicts, pn.Status);
                    Assert.False(new PointCloudSurface(pts) { ScannerPositions = scanner }.Compute());
                }

                /// <summary> the count of blocked points is the same on reuse; a repeated point counts each time, with its first position </summary>
                [Fact]
                public void BlockedCount_OnReuse_AndWithDuplicates()
                {
                    var pts = Ball(4000);
                    var pn = new PointCloudNormals(pts) { ScannerPositions = pts.Select(p => -4 * p).ToList() };
                    Assert.False(pn.Compute());
                    int blocked = pn.BlockedCount;
                    Assert.False(pn.Compute());
                    Assert.Equal(blocked, pn.BlockedCount);

                    // a blocked point, 401 times: more than 4 % of the points, at less than 4 % of the places
                    var probe = Enumerable.Range(0, 4000).Select(i => i < 100 ? -4 * pts[i] : 4 * pts[i]).ToList();
                    pn = new PointCloudNormals(pts) { ScannerPositions = probe };
                    pn.Compute();
                    int one = Enumerable.Range(0, 100).First(i => !pn.Confident[i]);
                    var scanner = pts.Select(p => 4 * p).ToList();
                    scanner[one] = -4 * pts[one];
                    for (int k = 0; k < 400; ++k) { pts.Add(pts[one]); scanner.Add(4 * pts[one]); }
                    pn = new PointCloudNormals(pts) { ScannerPositions = scanner };
                    pn.Compute();
                    Assert.Equal(401, pn.BlockedCount);
                    Assert.Equal(PointCloudNormals.NormalsStatus.ScannerContradicts, pn.Status);
                }

                /// <summary> a scanner very far from its point or right at it; one at a distance that is no finite number is refused </summary>
                [Fact]
                public void FarAndNearScanners()
                {
                    var pts = Ball(4000);
                    foreach (double d in new[] { 1e12, 1e200, 1.000001 }) {
                        var pn = new PointCloudNormals(pts) { ScannerPositions = pts.Select(p => d * p).ToList() };
                        Assert.True(pn.Compute(), d + " " + pn.Status);
                        Assert.Equal(0, pn.BlockedCount);
                        Assert.All(Enumerable.Range(0, pts.Count), i => Assert.True(pn.Normals[i].Dot(pts[i]) > 0));
                    }
                    var bad = new PointCloudNormals(pts.Select(p => 1e308 * p).ToList()) { ScannerPositions = pts.Select(p => -1.7e308 * p).ToList() };
                    Assert.False(bad.Compute());
                    Assert.Equal(PointCloudNormals.NormalsStatus.InvalidInput, bad.Status);
                }

        /// <summary> noise along the line of sight does not block it: the line starts beyond 4 NoiseSigma </summary>
        [Theory]
        [InlineData(0.03, 8000)]
        [InlineData(0.03, 20000)]
        public void NoisySurface_IsNotBlockedByItsOwnNoise(double noise, int count)
        {
            var rnd = new Random(2);
            var pts = Ball(count).Select(p => p * (1 + noise * (2 * rnd.NextDouble() - 1))).ToList();
            var pn = new PointCloudNormals(pts) { ScannerPositions = pts.Select(p => 4 * p).ToList() };
            Assert.True(pn.Compute(), pn.Status + " " + pn.Error);
            Assert.True(pn.BlockedCount < count / 100, pn.BlockedCount + " blocked");
        }

        /// <summary> from inside a cavity the scanner is right and the probes are not </summary>
        [Fact]
        public void CavityScannedFromInside_WithoutTheProbeCheck()
        {
            var pts = Ball(4000);
            var pn = new PointCloudNormals(pts) { ScannerPositions = pts.Select(p => Vector3d.Zero).ToList(), CheckScannerAgainstProbes = false };
            Assert.True(pn.Compute(), pn.Status + " " + pn.Error);
            Assert.All(Enumerable.Range(0, pts.Count), i => Assert.True(pn.Normals[i].Dot(pts[i]) < 0));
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

        // the probes at the inner side of a thin hollow wall can be sure and wrong: they must not overrule right scanner positions
        [Fact]
        public void HollowSphere_ScannedFromInsideAndOutside_IsNotOverruledByWrongProbes()
        {
            var rnd = new Random(0);
            var pts = new List<Vector3d>(); var scanners = new List<Vector3d>(); var truth = new List<Vector3d>();
            for (int i = 0; i < 8000; ++i) {
                double z = 2 * rnd.NextDouble() - 1, a = 6.283185307 * rnd.NextDouble(), h = Math.Sqrt(1 - z * z);
                var d = new Vector3d(h * Math.Cos(a), h * Math.Sin(a), z);
                bool outer = rnd.NextDouble() < 0.5;
                pts.Add((outer ? 1 : 0.88) * d); scanners.Add(outer ? 3 * d : Vector3d.Zero); truth.Add(outer ? d : -d);
            }
            var normals = new PointCloudNormals(pts) { ScannerPositions = scanners };
            normals.Compute();
            Assert.Equal(PointCloudNormals.NormalsStatus.Success, normals.Status);
            for (int i = 0; i < pts.Count; ++i) Assert.True(normals.Normals[i].Dot(truth[i]) > 0);
        }

        static (List<Vector3d> pts, List<Vector3d> scanners, double truthVol) SphereWithHole(double capRadius, int total = 4400)
        {
            const double radius = 10.0;
            var pole = new Vector3d(0, 0, radius);
            var pts = new List<Vector3d>();
            var scanners = new List<Vector3d>();
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < total; ++i) {
                double y = 1.0 - 2.0 * (i + 0.5) / total;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                var n = new Vector3d(r * Math.Cos(theta), y, r * Math.Sin(theta));
                var p = radius * n;
                if (p.Distance(pole) < capRadius) continue;
                pts.Add(p);
                scanners.Add(p + 30.0 * n);
            }
            double truthVol = (4.0 / 3.0) * Math.PI * radius * radius * radius;
            return (pts, scanners, truthVol);
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int vid in a.VertexIndices()) Assert.Equal(a.GetVertex(vid), b.GetVertex(vid));
            foreach (int tid in a.TriangleIndices()) Assert.Equal(a.GetTriangle(tid), b.GetTriangle(tid));
        }

        [Theory]
        [InlineData(2.5)]
        [InlineData(6.0)]
        public void Surface_WithScannerPositionsAndHole_DoesNotHollowSolid(double capRadius)
        {
            var (pts, scanners, truthVol) = SphereWithHole(capRadius);
            var surface = new PointCloudSurface(pts) { ScannerPositions = scanners };
            Assert.True(surface.Compute(), surface.Status + " " + surface.Error);
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, surface.Status);
            ResultChecks.AssertClosed(surface.Result);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(surface.Result));
            Assert.Equal(0.0, surface.WrapAreaFraction);
            double vol = MeshMeasurements.VolumeArea(surface.Result, surface.Result.TriangleIndices(), surface.Result.GetVertex).x;
            Assert.True(Math.Abs(vol - truthVol) / truthVol < 0.10, $"capRadius={capRadius}: volRelErr={(vol - truthVol) / truthVol:+0.000;-0.000}");
        }

        [Fact]
        public void Surface_WithScannerPositionsAndSmallGap_UsesEnclosingWrap()
        {
            // Small cap hole (~1.1 radius, below wrap Alpha ~1.35): the un-escalated wrap bridges it and encloses the solid,
            // so the wrap fallback MUST stay active (WrapAreaFraction > 0). Also covers A->B reuse: enclosing wrap -> hollow wrap.
            var (pts, scanners, truthVol) = SphereWithHole(1.1);
            var surface = new PointCloudSurface(pts) { ScannerPositions = scanners };
            Assert.True(surface.Compute(), surface.Status + " " + surface.Error);
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, surface.Status);
            ResultChecks.AssertClosed(surface.Result);
            Assert.True(surface.WrapAreaFraction > 0.0, $"expected enclosing wrap to bridge gap, got WrapAreaFraction={surface.WrapAreaFraction}");
            double vol = MeshMeasurements.VolumeArea(surface.Result, surface.Result.TriangleIndices(), surface.Result.GetVertex).x;
            Assert.True(Math.Abs(vol - truthVol) / truthVol < 0.10, $"volRelErr={(vol - truthVol) / truthVol:+0.000;-0.000}");

            // Reuse the same instance on a hollow-wrap cloud: WrapAreaFraction must reset to 0 (no stale state).
            var (hPts, hScanners, hVol) = SphereWithHole(2.5);
            surface.Points = hPts;
            surface.ScannerPositions = hScanners;
            Assert.True(surface.Compute(), surface.Status + " " + surface.Error);
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, surface.Status);
            ResultChecks.AssertClosed(surface.Result);
            Assert.Equal(0.0, surface.WrapAreaFraction);
            double vol2 = MeshMeasurements.VolumeArea(surface.Result, surface.Result.TriangleIndices(), surface.Result.GetVertex).x;
            Assert.True(Math.Abs(vol2 - hVol) / hVol < 0.10, $"reuse hollow volRelErr={(vol2 - hVol) / hVol:+0.000;-0.000}");
        }

        // Slow: runs 10 full PointCloudSurface.Compute() calls (parallel, reuse, serial, band-only, and 6 similarities; ~10 s on 2 cores)
        [Trait("Category", "Slow")]
        [Fact]
        public void Surface_WithScannerPositionsAndHole_InvarianceReuseAndDeterminism()
        {
            var (pts, scanners, truthVol) = SphereWithHole(2.5);
            const double cube = 0.6;
            var parallel = new PointCloudSurface(pts) { ScannerPositions = scanners, CubeSize = cube, Parallel = true };
            Assert.True(parallel.Compute(), parallel.Status + " " + parallel.Error);
            Assert.Equal(0.0, parallel.WrapAreaFraction);
            var first = new DMesh3(parallel.Result);

            // Reuse
            Assert.True(parallel.Compute(), parallel.Status + " " + parallel.Error);
            Assert.Equal(0.0, parallel.WrapAreaFraction);
            AssertSameMesh(first, parallel.Result);

            // Parallel == Serial
            var serial = new PointCloudSurface(pts) { ScannerPositions = scanners, CubeSize = cube, Parallel = false };
            Assert.True(serial.Compute(), serial.Status + " " + serial.Error);
            Assert.Equal(0.0, serial.WrapAreaFraction);
            AssertSameMesh(first, serial.Result);

            // Dense cache == Band-only memo
            var band = new PointCloudSurface(pts) { ScannerPositions = scanners, CubeSize = cube, DenseNodeLimit = 0 };
            Assert.True(band.Compute(), band.Status + " " + band.Error);
            Assert.Equal(0.0, band.WrapAreaFraction);
            AssertSameMesh(first, band.Result);

            // Similarity invariance
            foreach (Similarity s in Similarity.All()) {
                if (s == Similarity.Identity) continue;
                var moved = new PointCloudSurface(pts.Select(s.Apply).ToList()) {
                    ScannerPositions = scanners.Select(s.Apply).ToList(),
                    CubeSize = cube * s.Scale
                };
                Assert.True(moved.Compute(), s.Name + ": " + moved.Status + " " + moved.Error);
                ResultChecks.AssertClosed(moved.Result, s.Name);
                Assert.Equal(0.0, moved.WrapAreaFraction);
                double expectedVol = truthVol * s.Scale * s.Scale * s.Scale;
                double vol = MeshMeasurements.VolumeArea(moved.Result, moved.Result.TriangleIndices(), moved.Result.GetVertex).x;
                Assert.True(Math.Abs(vol - expectedVol) / expectedVol < 0.10, $"{s.Name}: volRelErr={(vol - expectedVol) / expectedVol:+0.000;-0.000}");
                if (s.IsExact) {
                    Assert.Equal(first.VertexCount, moved.Result.VertexCount);
                    Assert.Equal(first.TriangleCount, moved.Result.TriangleCount);
                    foreach (int vid in first.VertexIndices())
                        Assert.Equal(s.Apply(first.GetVertex(vid)), moved.Result.GetVertex(vid));
                }
            }
        }
    }
}
