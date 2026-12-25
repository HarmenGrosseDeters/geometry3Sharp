using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.ctA
{
    public class ContouringCertificateHuntTests
    {
        // ---------------------------------------------------------------- inputs

        static ExactInterval C(double v) { return ExactInterval.Of(v); }

        /// <summary> x0 - x + s (y - 5.5)(z - 5.5), a polynomial: smooth, gradient (-1, s (z - 5.5), s (y - 5.5)) </summary>
        sealed class Saddle : IntervalImplicit3d, ImplicitFunction3d
        {
            readonly double x0, s;
            public Saddle(double x0, double s) { this.x0 = x0; this.s = s; }
            public IntervalEnclosure Enclose(ExactInterval x, ExactInterval y, ExactInterval z)
            {
                ExactInterval dy = y - C(5.5), dz = z - C(5.5);
                return new IntervalEnclosure { F = C(x0) - x + C(s) * (dy * dz), Gx = C(-1), Gy = C(s) * dz, Gz = C(s) * dy, Smooth = true };
            }
            public double Value(ref Vector3d p) { return x0 - p.x + s * ((p.y - 5.5) * (p.z - 5.5)); }
        }

        /// <summary>
        /// Two small balls (radius 0.3) at two grid nodes, with faked enclosures over boxes ("smooth, gradient (1, 0, 0), a possible
        /// zero") and the true sign at a point: every cell passes the gradient test, so only the configuration guard can refuse the
        /// cell between the balls (the same device as ACellWithAnExcludedConfiguration_IsRefused_... of the existing tests).
        /// </summary>
        sealed class TwoNodesFaked : IntervalImplicit3d, ImplicitFunction3d
        {
            readonly Vector3d a, b;
            public TwoNodesFaked(Vector3d a, Vector3d b) { this.a = a; this.b = b; }
            public double Value(ref Vector3d p) { return Math.Min((p - a).Length, (p - b).Length) - 0.3; }
            public IntervalEnclosure Enclose(ExactInterval x, ExactInterval y, ExactInterval z)
            {
                ExactInterval f = new ExactInterval(-1, 1);
                if (x.Lo == x.Hi && y.Lo == y.Hi && z.Lo == z.Hi) {
                    Vector3d p = new Vector3d(x.Lo, y.Lo, z.Lo);
                    f = C(Value(ref p));
                }
                return new IntervalEnclosure { F = f, Gx = C(1), Gy = C(0), Gz = C(0), Smooth = true };
            }
        }

        /// <summary> the certificate on the grid of 12^3 unit cells with integer nodes 0 .. 12 </summary>
        static ContouringSmoothCertificate CertifyOnUnitGrid(ImplicitFunction3d implicitF, IntervalImplicit3d field)
        {
            var dc = new DualContouring {
                Implicit = implicitF, InsideIsLess = true, IsoValue = 0, CellSize = 1, Simplify = false,
                Bounds = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(12, 12, 12)), RecordCertificateData = true
            };
            dc.Generate();
            var cert = new ContouringSmoothCertificate { Field = field, Contour = dc, ParallelCompute = false };
            cert.Compute();
            return cert;
        }

        static Vector3i CornerOffset(int c) { return new Vector3i(c & 1, (c >> 1) & 1, (c >> 2) & 1); }

        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i)
                m.AppendVertex(new Vector3d((i & 1) != 0 ? max.x : min.x, (i & 2) != 0 ? max.y : min.y, (i & 4) != 0 ? max.z : min.z));
            int[][] q = { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } };
            foreach (int[] f in q) { m.AppendTriangle(f[0], f[1], f[2]); m.AppendTriangle(f[0], f[2], f[3]); }
            return m;
        }

        /// <summary> unit cells, integer nodes, the contour crosses nothing </summary>
        sealed class EmptyContourGrid : CertificateGrid
        {
            public override double Coord(int axis, int i) { return i; }
            public override int BinSize { get { return 1; } }
            public override void CellFaces(Vector3i min, int size, List<GridFace> faces)
            {
                for (int a = 0; a < 3; ++a)
                    for (int s = 0; s < 2; ++s) { Vector3i m = min; m[a] += s * size; faces.Add(new GridFace(m, a, size)); }
            }
            public override void FaceEdges(GridFace f, List<GridSegment> edges)
            {
                for (int k = 0; k < 4; ++k) {
                    Vector3i c0 = f.Corner(k), c1 = f.Corner((k + 1) % 4), d = c1 - c0;
                    int axis = d.x != 0 ? 0 : d.y != 0 ? 1 : 2;
                    edges.Add(new GridSegment(d[axis] > 0 ? c0 : c1, axis, f.Size));
                }
            }
            public override bool Crossed(GridSegment e) { return false; }
            public override bool NodeInside(Vector3i n) { return false; }
        }

        // ---------------------------------------------------------------- S1, S2: the configuration guard

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void ContouringSmoothCertificate_AdmittedConfiguration_AdmitsABodyDiagonal(int c)
        {
            // "Of the 14 configurations ... five are excluded: two corners of one sign on a body diagonal ..."; "a body diagonal: corners c
            // and 7 - c". Corner c = x + 2 y + 4 z, so the opposite corner has all three bits flipped: 7 - c.
            int mask = (1 << c) | (1 << (7 - c));
            bool two = ContouringSmoothCertificate.AdmittedConfiguration(mask), six = ContouringSmoothCertificate.AdmittedConfiguration(~mask & 255);
            Assert.True(!two && !six, "corners " + c + " and " + (7 - c) + " (mask 0x" + mask.ToString("X2") + "): expected admitted = False, complement False; actual "
                + two + ", complement " + six);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void ContouringSmoothCertificate_Compute_LetsABodyDiagonalCellPass(int c)
        {
            // "The code therefore checks the configuration of every cell itself and refuses the five" (CONTOURING_TOPOLOGY.md 7.13).
            // Balls at the corners c and 7 - c of the cell (5, 5, 5), no other node inside: this cell must be refused for its configuration.
            Vector3i o = new Vector3i(5, 5, 5), na = o + CornerOffset(c), nb = o + CornerOffset(7 - c);
            var f = new TwoNodesFaked(new Vector3d(na.x, na.y, na.z), new Vector3d(nb.x, nb.y, nb.z));
            ContouringSmoothCertificate cert = CertifyOnUnitGrid(f, f);
            var refused = cert.UncertifiedCells.Where(u => u.Reason == SmoothCertificateReason.Configuration).Select(u => u.Cell).ToList();
            Assert.True(refused.Count == 1 && refused[0] == o, "corners " + c + " and " + (7 - c) + " inside: expected cell (5,5,5) refused as Configuration; actual "
                + refused.Count + " cells refused as Configuration");
        }

        [Fact]
        public void ContouringSmoothCertificate_AdmittedConfiguration_RefusesAFaceDiagonal()
        {
            // "at most one face with alternating signs, and the minority sign is not exactly a body diagonal": two corners that differ in
            // exactly two bits lie on a face diagonal, one alternating face, so all twelve are admitted.
            var wrong = new List<string>();
            int tested = 0;
            for (int a = 0; a < 8; ++a)
                for (int b = a + 1; b < 8; ++b) {
                    int d = a ^ b;
                    if ((d & 1) + ((d >> 1) & 1) + ((d >> 2) & 1) != 2) continue;
                    ++tested;
                    if (!ContouringSmoothCertificate.AdmittedConfiguration((1 << a) | (1 << b))) wrong.Add("{" + a + "," + b + "}");
                }
            Assert.Equal(12, tested);
            Assert.True(wrong.Count == 0, "expected 12 of 12 face diagonals admitted, actual refused: " + string.Join(" ", wrong));
        }

        [Theory]
        [InlineData(1.0)]       // corners 3 and 5 of the cell inside
        [InlineData(-1.0)]      // its mirror image in y: corners 1 and 7
        public void ContouringSmoothCertificate_Compute_RefusesAValidSaddleCell(double s)
        {
            // Cell (5,5,5) of a real smooth field, 6 - x + s (y - 5.5)(z - 5.5): gradient box [-1,-1] x [-.5,.5] x [-.5,.5], product
            // 1 - 0.25 - 0.25 = 0.5 > 0, node signs 1 +- 0.25 at x = 5 and +-0.25 at x = 6: two inside corners on a diagonal of the face x = 6.
            // "one of the nine configurations the published argument admits", so the cell is not refused for its configuration, in either mirror image.
            var f = new Saddle(6, s);
            ContouringSmoothCertificate cert = CertifyOnUnitGrid(f, f);
            // (the surface leaves the grid, so the run as a whole is not certified; only the guard's answer on this cell is looked at)
            int refused = cert.UncertifiedCells.Count(u => u.Cell == new Vector3i(5, 5, 5) && u.Reason == SmoothCertificateReason.Configuration);
            Assert.True(refused == 0, "s = " + s + ": expected cell (5,5,5) not refused as Configuration, actual refused " + refused + " time(s)");
        }

        // ---------------------------------------------------------------- S3, S4: the status

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void WindingContouring_CertificateStatus_KeepsTheEarlierContoursCertificate(bool cancel)
        {
            // "the certificate of the last contour"; ContouringCertificateStatus.NotComputed: "not asked for (ComputeTopologyCertificate
            // off), or the contouring failed"
            DMesh3 box = Box(new Vector3d(-0.6113, -0.5871, -0.4129), new Vector3d(0.3887, 0.1629, 0.0871));
            var wc = new WindingContouring(new DMesh3[] { box }, null, 2.0) { ComputeTopologyCertificate = true };
            Assert.NotNull(wc.ContourAdaptive(0.05));
            ContouringCertificateStatus first = wc.CertificateStatus;
            Assert.NotEqual(ContouringCertificateStatus.NotComputed, first);
            if (cancel) wc.CancelF = () => true; else wc.ComputeTopologyCertificate = false;
            DMesh3 second = wc.ContourAdaptive(0.11);
            Assert.Equal(cancel, second == null);
            Assert.True(wc.CertificateStatus == ContouringCertificateStatus.NotComputed, "second contour " + (cancel ? "cancelled" : "without the certificate")
                + ": expected NotComputed, actual " + wc.CertificateStatus + " (the first contour's: " + first + ")");
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void MeshWindingNumberSolidify_TopologyCertificateStatus_IsNotSupportedAfterAFailure(bool emptyMesh)
        {
            // NotComputed: "not asked for ..., or the contouring failed"; NotSupported: "not for this method (the dense grid, marching cubes),
            // several inputs, or an iso value outside (0, 1)". Here: adaptive dual contouring, one input, iso 0.5, and Compute() fails.
            DMesh3 mesh = emptyMesh ? new DMesh3() : Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            var s = new MeshWindingNumberSolidify(mesh) { Adaptive = true, ComputeTopologyCertificate = true, CellSize = emptyMesh ? 0.1 : 1e-9 };
            Assert.False(s.Compute());
            Assert.True(s.TopologyCertificateStatus == ContouringCertificateStatus.NotComputed,
                (emptyMesh ? "empty mesh" : "cell too small") + ": expected NotComputed, actual " + s.TopologyCertificateStatus);
        }

        // ---------------------------------------------------------------- S5

        [Fact]
        public void ContouringTopologyCertificate_Cell_MeetsIsFalseThoughTheLevelSetCrossesTheCell()
        {
            // "meets: set to true if the level set L meets the closed cell". A wall 0.2 thick goes through the whole cell [0,1]^3: its two sheets
            // x = 0.4 and x = 0.6 are in the cell (eg the point (0.4, 0.5, 0.5)), its vertices, all outside the cell, are not.
            DMesh3 wall = Box(new Vector3d(0.4, -1.3, -1.2), new Vector3d(0.6, 2.4, 2.5));
            var cert = new ContouringTopologyCertificate(wall, null, new EmptyContourGrid());
            bool meets;
            ContouringCertificateReason reason = cert.Cell(new Vector3i(0, 0, 0), 1, false, out meets);
            Assert.Equal(ContouringCertificateReason.Edge, reason);
            Assert.True(meets, "expected meets = True (reason " + reason + "), actual " + meets);
        }
    }
}
