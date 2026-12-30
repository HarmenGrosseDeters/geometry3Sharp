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
            Assert.True(surface.WrapBypassed, $"capRadius={capRadius}: expected WrapBypassed=true");
            Assert.True(surface.WrapAreaFraction > 0.0, $"capRadius={capRadius}: expected WrapAreaFraction > 0, got {surface.WrapAreaFraction}");
            double vol = MeshMeasurements.VolumeArea(surface.Result, surface.Result.TriangleIndices(), surface.Result.GetVertex).x;
            Assert.True(Math.Abs(vol - truthVol) / truthVol < 0.10, $"capRadius={capRadius}: volRelErr={(vol - truthVol) / truthVol:+0.000;-0.000}");
        }

        [Fact]
        public void Surface_WithScannerPositionsAndSmallGap_UsesEnclosingWrap()
        {
            // Small cap hole (~1.1 radius, below wrap Alpha ~1.35): the un-escalated wrap bridges it and encloses the solid,
            // so the wrap fallback MUST stay active (WrapBypassed == false, WrapAreaFraction > 0). Also covers A->B reuse: enclosing wrap -> hollow wrap.
            var (pts, scanners, truthVol) = SphereWithHole(1.1);
            var surface = new PointCloudSurface(pts) { ScannerPositions = scanners };
            Assert.True(surface.Compute(), surface.Status + " " + surface.Error);
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, surface.Status);
            ResultChecks.AssertClosed(surface.Result);
            Assert.False(surface.WrapBypassed);
            Assert.True(surface.WrapAreaFraction > 0.0, $"expected enclosing wrap to bridge gap, got WrapAreaFraction={surface.WrapAreaFraction}");
            double vol = MeshMeasurements.VolumeArea(surface.Result, surface.Result.TriangleIndices(), surface.Result.GetVertex).x;
            Assert.True(Math.Abs(vol - truthVol) / truthVol < 0.10, $"volRelErr={(vol - truthVol) / truthVol:+0.000;-0.000}");

            // Reuse the same instance on a hollow-wrap cloud: WrapBypassed must flip to true and WrapAreaFraction stays > 0.
            var (hPts, hScanners, hVol) = SphereWithHole(2.5);
            surface.Points = hPts;
            surface.ScannerPositions = hScanners;
            Assert.True(surface.Compute(), surface.Status + " " + surface.Error);
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, surface.Status);
            ResultChecks.AssertClosed(surface.Result);
            Assert.True(surface.WrapBypassed);
            Assert.True(surface.WrapAreaFraction > 0.0, $"reuse hollow WrapAreaFraction={surface.WrapAreaFraction}");
            double vol2 = MeshMeasurements.VolumeArea(surface.Result, surface.Result.TriangleIndices(), surface.Result.GetVertex).x;
            Assert.True(Math.Abs(vol2 - hVol) / hVol < 0.10, $"reuse hollow volRelErr={(vol2 - hVol) / hVol:+0.000;-0.000}");
        }

        static DMesh3 MakeBox(double hx, double hy, double hz)
        {
            return new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(hx, hy, hz)) }.Generate().MakeDMesh();
        }

        static DMesh3 MakeUShapedCup()
        {
            // Closed manifold U-shaped cup: outer [-1,1]^3 minus inner cavity [-0.65,0.65] x [-0.65,0.65] x [-0.65,1.0] (open at +z).
            var m = new DMesh3();
            void Quad(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                int i0 = m.AppendVertex(a), i1 = m.AppendVertex(b), i2 = m.AppendVertex(c), i3 = m.AppendVertex(d);
                m.AppendTriangle(i0, i1, i2);
                m.AppendTriangle(i0, i2, i3);
            }
            const double o = 1.0, r = 0.65, z0 = -1.0, zi = -0.65, z1 = 1.0;
            // Outer bottom (-z), outer sides
            Quad(new Vector3d(-o, -o, z0), new Vector3d(-o, o, z0), new Vector3d(o, o, z0), new Vector3d(o, -o, z0));
            Quad(new Vector3d(-o, -o, z0), new Vector3d(o, -o, z0), new Vector3d(o, -o, z1), new Vector3d(-o, -o, z1));
            Quad(new Vector3d(o, -o, z0), new Vector3d(o, o, z0), new Vector3d(o, o, z1), new Vector3d(o, -o, z1));
            Quad(new Vector3d(o, o, z0), new Vector3d(-o, o, z0), new Vector3d(-o, o, z1), new Vector3d(o, o, z1));
            Quad(new Vector3d(-o, o, z0), new Vector3d(-o, -o, z0), new Vector3d(-o, -o, z1), new Vector3d(-o, o, z1));
            // Top rim (+z)
            Quad(new Vector3d(-o, -o, z1), new Vector3d(o, -o, z1), new Vector3d(r, -r, z1), new Vector3d(-r, -r, z1));
            Quad(new Vector3d(o, -o, z1), new Vector3d(o, o, z1), new Vector3d(r, r, z1), new Vector3d(r, -r, z1));
            Quad(new Vector3d(o, o, z1), new Vector3d(-o, o, z1), new Vector3d(-r, r, z1), new Vector3d(r, r, z1));
            Quad(new Vector3d(-o, o, z1), new Vector3d(-o, -o, z1), new Vector3d(-r, -r, z1), new Vector3d(-r, r, z1));
            // Inner floor (+z normal) and inner walls (normals toward cavity interior)
            Quad(new Vector3d(-r, -r, zi), new Vector3d(r, -r, zi), new Vector3d(r, r, zi), new Vector3d(-r, r, zi));
            Quad(new Vector3d(-r, -r, z1), new Vector3d(r, -r, z1), new Vector3d(r, -r, zi), new Vector3d(-r, -r, zi));
            Quad(new Vector3d(r, -r, z1), new Vector3d(r, r, z1), new Vector3d(r, r, zi), new Vector3d(r, -r, zi));
            Quad(new Vector3d(r, r, z1), new Vector3d(-r, r, z1), new Vector3d(-r, r, zi), new Vector3d(r, r, zi));
            Quad(new Vector3d(-r, r, z1), new Vector3d(-r, -r, z1), new Vector3d(-r, -r, zi), new Vector3d(-r, r, zi));
            var weld = new MergeCoincidentEdges(m) { OnlyUniquePairs = false };
            weld.Apply();
            return new DMesh3(m, true);
        }

        static (List<Vector3d> pts, List<Vector3d> scanners) SampleFromScanners(DMesh3 solid, Vector3d[] views, int totalPoints = 12000, int seed = 17)
        {
            var tree = new DMeshAABBTree3(solid, true);
            var tris = solid.TriangleIndices().ToList();
            var cdf = new double[tris.Count];
            double totalArea = 0;
            for (int i = 0; i < tris.Count; ++i) {
                totalArea += solid.GetTriArea(tris[i]);
                cdf[i] = totalArea;
            }
            var rng = new Random(seed);
            var pts = new List<Vector3d>(totalPoints);
            var scanners = new List<Vector3d>(totalPoints);
            int guard = 0;
            while (pts.Count < totalPoints && guard++ < totalPoints * 40) {
                int vi = rng.Next(views.Length);
                double pick = rng.NextDouble() * totalArea;
                int idx = Array.BinarySearch(cdf, pick);
                if (idx < 0) idx = ~idx;
                if (idx >= tris.Count) idx = tris.Count - 1;
                int tid = tris[idx];
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                solid.GetTriVertices(tid, ref a, ref b, ref c);
                double u = Math.Sqrt(rng.NextDouble()), v = rng.NextDouble();
                Vector3d p = (1 - u) * a + u * (1 - v) * b + u * v * c;
                Vector3d n = solid.GetTriNormal(tid);
                Vector3d toEye = views[vi] - p;
                double dist = toEye.Length;
                if (dist <= 1e-9) continue;
                Vector3d dir = toEye / dist;
                if (n.Dot(dir) <= 0.15) continue;
                double eps = 1e-4 * solid.CachedBounds.MaxDim;
                if (tree.FindNearestHitTriangle(new Ray3d(p + eps * n, dir), dist - eps) != DMesh3.InvalidID) continue;
                pts.Add(p);
                scanners.Add(views[vi]);
            }
            Assert.Equal(totalPoints, pts.Count);
            return (pts, scanners);
        }

        static void AssertSameResult(PointCloudSurface a, PointCloudSurface b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.WrapBypassed, b.WrapBypassed);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.WrapAreaFraction), BitConverter.DoubleToInt64Bits(b.WrapAreaFraction));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.UncoveredFraction), BitConverter.DoubleToInt64Bits(b.UncoveredFraction));
            Assert.Equal(a.ComponentsRemoved, b.ComponentsRemoved);
            AssertSameMesh(a.Result, b.Result);
        }

        static readonly Vector3d[] BoxScanners = {
            new Vector3d(5, 4, 3), new Vector3d(-5, -4, 3), new Vector3d(5, 4, -3)
        };
        static readonly Vector3d[] CupScanners = {
            new Vector3d(5, 4, 4), new Vector3d(-5, 4, 4), new Vector3d(0, -5, 4)
        };

        sealed class BaselineSnapshot
        {
            public List<Vector3d> BoxPts, BoxSc, CupPts, CupSc;
            public PointCloudSurface BoxPar, CupPar;
        }

        static readonly Lazy<BaselineSnapshot> ThreeScanBaseline = new Lazy<BaselineSnapshot>(() => {
            var (boxPts, boxSc) = SampleFromScanners(MakeBox(1, 1, 0.25), BoxScanners, 12000, 17);
            DMesh3 cupMesh = MakeUShapedCup();
            Assert.True(cupMesh.IsClosed(), "cup must be closed manifold");
            var (cupPts, cupSc) = SampleFromScanners(cupMesh, CupScanners, 12000, 17);
            var boxPar = new PointCloudSurface(boxPts) { ScannerPositions = boxSc, Parallel = true };
            Assert.True(boxPar.Compute(), boxPar.Status + " " + boxPar.Error);
            var cupPar = new PointCloudSurface(cupPts) { ScannerPositions = cupSc, Parallel = true };
            Assert.True(cupPar.Compute(), cupPar.Status + " " + cupPar.Error);
            return new BaselineSnapshot { BoxPts = boxPts, BoxSc = boxSc, CupPts = cupPts, CupSc = cupSc, BoxPar = boxPar, CupPar = cupPar };
        });

        [Trait("Category", "Slow")]
        [Fact]
        public void ThreeScanners12k_BoxStaysBypassed_AndCupFallsBackBitIdentical()
        {
            BaselineSnapshot b = ThreeScanBaseline.Value;
            // Box stays bypassed, computes WrapAreaFraction > 0, and stays close to true volume 2.0
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, b.BoxPar.Status);
            ResultChecks.AssertClosed(b.BoxPar.Result);
            Assert.True(b.BoxPar.WrapBypassed, $"expected box to stay bypassed, WrapAreaFraction={b.BoxPar.WrapAreaFraction}");
            Assert.True(b.BoxPar.WrapAreaFraction > 0.0, $"expected box WrapAreaFraction > 0, got {b.BoxPar.WrapAreaFraction}");
            double boxVol = MeshMeasurements.VolumeArea(b.BoxPar.Result, b.BoxPar.Result.TriangleIndices(), b.BoxPar.Result.GetVertex).x;
            Assert.True(Math.Abs(boxVol - 2.0) / 2.0 < 0.15, $"box volRelErr={(boxVol - 2.0) / 2.0:+0.000;-0.000}");

            // U-shaped cup triggers fallback rebuild and equals direct wrap (AllowWrapBypass = false) bit for bit
            var cupDirect = new PointCloudSurface(b.CupPts) { ScannerPositions = b.CupSc, Parallel = true, AllowWrapBypass = false };
            Assert.True(cupDirect.Compute(), cupDirect.Status + " " + cupDirect.Error);
            Assert.False(b.CupPar.WrapBypassed, $"expected cup to fall back to wrap, WrapAreaFraction={b.CupPar.WrapAreaFraction}");
            Assert.True(b.CupPar.WrapAreaFraction > 0.0, $"expected cup WrapAreaFraction > 0, got {b.CupPar.WrapAreaFraction}");
            AssertSameResult(cupDirect, b.CupPar);
        }

        [Trait("Category", "Slow")]
        [Fact]
        public void ThreeScanners12k_ReuseAndParallelEqualsSerial()
        {
            BaselineSnapshot b = ThreeScanBaseline.Value;
            var boxSer = new PointCloudSurface(b.BoxPts) { ScannerPositions = b.BoxSc, Parallel = false };
            Assert.True(boxSer.Compute(), boxSer.Status + " " + boxSer.Error);
            AssertSameResult(b.BoxPar, boxSer);

            var cupSer = new PointCloudSurface(b.CupPts) { ScannerPositions = b.CupSc, Parallel = false };
            Assert.True(cupSer.Compute(), cupSer.Status + " " + cupSer.Error);
            AssertSameResult(b.CupPar, cupSer);

            // Reuse A -> B -> A on one instance (box -> cup -> box): WrapBypassed and WrapAreaFraction reset properly
            var reuse = new PointCloudSurface(b.BoxPts) { ScannerPositions = b.BoxSc, Parallel = true };
            Assert.True(reuse.Compute());
            AssertSameResult(b.BoxPar, reuse);
            reuse.Points = b.CupPts; reuse.ScannerPositions = b.CupSc;
            Assert.True(reuse.Compute());
            AssertSameResult(b.CupPar, reuse);
            reuse.Points = b.BoxPts; reuse.ScannerPositions = b.BoxSc;
            Assert.True(reuse.Compute());
            AssertSameResult(b.BoxPar, reuse);
        }

        public static IEnumerable<object[]> SimilarityFrames() => Similarity.Names();

        [Trait("Category", "Slow")]
        [Theory, MemberData(nameof(SimilarityFrames))]
        public void ThreeScanners12k_BoxAndCup_AreInvariantUnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            BaselineSnapshot b = ThreeScanBaseline.Value;

            var bMov = new PointCloudSurface(b.BoxPts.Select(s.Apply).ToList()) { ScannerPositions = b.BoxSc.Select(s.Apply).ToList() };
            Assert.True(bMov.Compute(), "box " + s.Name + ": " + bMov.Status + " " + bMov.Error);
            Assert.Equal(b.BoxPar.WrapBypassed, bMov.WrapBypassed);
            Assert.True(bMov.WrapAreaFraction > 0.0);
            if (s.IsExact) {
                Assert.Equal(b.BoxPar.Result.VertexCount, bMov.Result.VertexCount);
                Assert.Equal(b.BoxPar.Result.TriangleCount, bMov.Result.TriangleCount);
                foreach (int vid in b.BoxPar.Result.VertexIndices())
                    Assert.Equal(s.Apply(b.BoxPar.Result.GetVertex(vid)), bMov.Result.GetVertex(vid));
            }

            var cMov = new PointCloudSurface(b.CupPts.Select(s.Apply).ToList()) { ScannerPositions = b.CupSc.Select(s.Apply).ToList() };
            Assert.True(cMov.Compute(), "cup " + s.Name + ": " + cMov.Status + " " + cMov.Error);
            Assert.Equal(b.CupPar.WrapBypassed, cMov.WrapBypassed);
            Assert.True(cMov.WrapAreaFraction > 0.0);
            if (s.IsExact) {
                Assert.Equal(b.CupPar.Result.VertexCount, cMov.Result.VertexCount);
                Assert.Equal(b.CupPar.Result.TriangleCount, cMov.Result.TriangleCount);
                foreach (int vid in b.CupPar.Result.VertexIndices())
                    Assert.Equal(s.Apply(b.CupPar.Result.GetVertex(vid)), cMov.Result.GetVertex(vid));
            }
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
            Assert.True(parallel.WrapBypassed);
            Assert.True(parallel.WrapAreaFraction > 0.0);
            var first = new DMesh3(parallel.Result);

            // Reuse
            Assert.True(parallel.Compute(), parallel.Status + " " + parallel.Error);
            Assert.True(parallel.WrapBypassed);
            Assert.True(parallel.WrapAreaFraction > 0.0);
            AssertSameMesh(first, parallel.Result);

            // Parallel == Serial
            var serial = new PointCloudSurface(pts) { ScannerPositions = scanners, CubeSize = cube, Parallel = false };
            Assert.True(serial.Compute(), serial.Status + " " + serial.Error);
            Assert.True(serial.WrapBypassed);
            Assert.True(serial.WrapAreaFraction > 0.0);
            AssertSameMesh(first, serial.Result);

            // Dense cache == Band-only memo
            var band = new PointCloudSurface(pts) { ScannerPositions = scanners, CubeSize = cube, DenseNodeLimit = 0 };
            Assert.True(band.Compute(), band.Status + " " + band.Error);
            Assert.True(band.WrapBypassed);
            Assert.True(band.WrapAreaFraction > 0.0);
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
                Assert.True(moved.WrapBypassed);
                Assert.True(moved.WrapAreaFraction > 0.0);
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
