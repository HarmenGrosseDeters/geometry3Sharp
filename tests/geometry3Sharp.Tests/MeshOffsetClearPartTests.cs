using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The proof that lets MeshOffsetAdaptivePrototype take a large cell (#3201): the part of the cell on one side of a plane is farther from a triangle than a distance.
    /// The box around the triangle says so only where that box is far enough.
    /// </summary>
    [Collection("MeshOffsetAdaptivePrototype switches")]     // (statics of the prototype)
    public class MeshOffsetClearPartTests
    {
        static Vector3d Any(Random rnd, double size) { return size * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1); }

        // the distance of the part of the box to the triangle: both convex, so moving to the nearest point of the other in turn gets there (from above, always between two points of them)
        static double Nearest(AxisAlignedBox3d box, Vector3d n, double s, double sign, Triangle3d tri, Random rnd)
        {
            double best = double.PositiveInfinity;
            for (int start = 0; start < 30; ++start) {
                Vector3d q = Any(rnd, 1);
                for (int j = 0; j < 3; ++j) q[j] *= box.Max[j];
                if (sign * (n.Dot(q) - s) < 0) continue;
                for (int step = 0; step < 60; ++step) {
                    Vector3d t, bary;
                    DistPoint3Triangle3.DistanceSqr(ref q, ref tri, out t, out bary);
                    best = Math.Min(best, q.Distance(t));
                    // the point of the part nearest to t: Dykstra's projections on the box and the half space
                    Vector3d x = t, pb = Vector3d.Zero, ph = Vector3d.Zero;
                    for (int k = 0; k < 60; ++k) {
                        Vector3d y = x + pb;
                        Vector3d inBox = new Vector3d(MathUtil.Clamp(y.x, box.Min.x, box.Max.x), MathUtil.Clamp(y.y, box.Min.y, box.Max.y), MathUtil.Clamp(y.z, box.Min.z, box.Max.z));
                        pb = y - inBox;
                        y = inBox + ph;
                        x = y + sign * Math.Max(0, sign * (s - n.Dot(y))) * n;
                        ph = y - x;
                    }
                    bool inside = Enumerable.Range(0, 3).All(j => x[j] >= box.Min[j] && x[j] <= box.Max[j]) && sign * (n.Dot(x) - s) >= 0;
                    if (!inside) break;
                    q = x;
                }
            }
            return best;
        }

        [Fact]
        public void AProvenDistance_IsNeverMoreThanThatOfTwoPoints_AndMostAreFound()
        {
            var rnd = new Random(7);
            var part = new MeshOffsetAdaptivePrototype.ClearPart();
            int cases = 0, proven = 0, byBox = 0;
            for (int k = 0; k < 400; ++k) {
                Vector3d half = 0.3 * Vector3d.One + 0.7 * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                var box = new AxisAlignedBox3d(-half, half);
                Vector3d n = Any(rnd, 1).Normalized;
                double s = 0.5 * (2 * rnd.NextDouble() - 1), sign = rnd.Next(2) == 0 ? 1 : -1;
                Vector3d a = Any(rnd, 4), b = Any(rnd, 4), c = k % 3 == 0 ? b + Any(rnd, 0.01) : Any(rnd, 4);
                double near = Nearest(box, n, s, sign, new Triangle3d(a, b, c), rnd);
                if (double.IsInfinity(near) || near < 0.05) continue;
                ++cases;
                part.Set(box, n, s, sign > 0);
                Assert.False(part.ProvenAwayFrom(a, b, c, near * near * (1 + 1e-9)), $"{k}: proven farther than {near}");
                double need = 0.8 * near;
                if (part.ProvenAwayFrom(a, b, c, need * need)) ++proven;
                var around = new AxisAlignedBox3d(a, a); around.Contain(b); around.Contain(c);
                var gap = new Vector3d(0, 0, 0);
                for (int j = 0; j < 3; ++j) gap[j] = Math.Max(0, Math.Max(around.Min[j] - box.Max[j], box.Min[j] - around.Max[j]));
                if (gap.Length > need) ++byBox;
            }
            Assert.True(cases > 100 && proven > 0.9 * cases, $"{proven} of {cases} proven");
            Assert.True(proven > 1.5 * byBox, $"{proven} proven, {byBox} by the box of the triangle");
        }

        [Fact]
        public void APlaneThatCutsTheBox_LeavesOnlyItsSide()
        {
            var part = new MeshOffsetAdaptivePrototype.ClearPart();
            var box = new AxisAlignedBox3d(-Vector3d.One, Vector3d.One);
            Vector3d a = new Vector3d(-5, -5, -1.5), b = new Vector3d(5, -5, -1.5), c = new Vector3d(0, 5, -1.5);
            // the triangle is 0.5 below the box and 1.75 below its part above z = 0.25
            foreach (var (s, above, distance) in new[] { (0.25, true, 1.75), (0.25, false, 0.5), (-3.0, true, 0.5) }) {
                part.Set(box, Vector3d.AxisZ, s, above);
                Assert.True(part.ProvenAwayFrom(a, b, c, 0.999 * distance * distance));
                Assert.False(part.ProvenAwayFrom(a, b, c, 1.001 * distance * distance));
            }
            part.Set(box, Vector3d.AxisZ, 3, true);       // (nothing of the box is there)
            Assert.True(part.ProvenAwayFrom(a, b, c, 1e10));
        }

        // the large cells of a turned thin plate: with the proof more of them inside, so fewer triangles (outside its long triangles block none); the result as clean and as near as without it
        [Theory]
        [InlineData(0.3, 1)] [InlineData(-0.12, 1.2)]
        public void WithTheProof_TheOffsetHasFewerTriangles_AndIsAsGood(double d, double fewer)
        {
            DMesh3 m = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(Vector3d.Zero, new Vector3d(3, 2, 0.3)) }.Generate().MakeDMesh();
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25));
            Func<MeshOffsetAdaptivePrototype> run = () => {
                var o = new MeshOffsetAdaptivePrototype(m, d) { RelativeCellSize = 0.25 };
                Assert.True(o.Compute());
                Assert.True(o.BandCertified && o.SurfaceComplete);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
                return o;
            };
            MeshOffsetAdaptivePrototype now = run(), before;
            MeshOffsetAdaptivePrototype.ProveClearParts = false;
            try { before = run(); } finally { MeshOffsetAdaptivePrototype.ProveClearParts = true; }
            Assert.True(fewer * now.Result.TriangleCount <= before.Result.TriangleCount, $"{now.Result.TriangleCount}, before {before.Result.TriangleCount}");
            Assert.Equal("", Invariance.Difference(now.Result, run().Result));
        }
    }
}
