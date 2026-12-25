using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace BugHuntCloudR4.PlantedFaults.ctB
{
    public class CertificateHuntTests
    {
        // ---------------------------------------------------------------- S1

        // corner c = x + 2 y + 4 z; the rule of the documentation, written from the corner coordinates
        static bool AdmittedByDefinition(int mask)
        {
            int alternating = 0;
            for (int a = 0; a < 3; ++a)
                for (int side = 0; side < 2; ++side) {
                    int u = 1 << ((a + 1) % 3), v = 1 << ((a + 2) % 3), b = side << a;
                    bool p = (mask >> b & 1) != 0, q = (mask >> (b + u) & 1) != 0, r = (mask >> (b + u + v) & 1) != 0, s = (mask >> (b + v) & 1) != 0;
                    if (p == r && q == s && p != q) alternating++;
                }
            if (alternating > 1) return false;
            for (int c = 0; c < 4; ++c) {
                int diagonal = (1 << c) | (1 << (7 - c));       // opposite in x, y and z
                if (mask == diagonal || mask == (255 ^ diagonal)) return false;
            }
            return true;
        }

        // "So: at most one face with alternating signs, and the minority sign is not exactly a body diagonal."
        // Corners 2 = (0,1,0) and 5 = (1,0,1) are a body diagonal (0x24): must be refused. Corners 3 = (1,1,0) and 5 = (1,0,1) are a
        // diagonal of the face x = 1 (0x28): must be admitted.
        [Fact]
        public void ContouringSmoothCertificate_AdmittedConfiguration_WrongBodyDiagonal()
        {
            var wrong = new List<string>();
            for (int mask = 0; mask < 256; ++mask) {
                bool expected = AdmittedByDefinition(mask), actual = ContouringSmoothCertificate.AdmittedConfiguration(mask);
                if (expected != actual) wrong.Add("0x" + mask.ToString("X2") + ": expected " + expected + ", actual " + actual);
            }
            Assert.True(wrong.Count == 0, string.Join("; ", wrong));
        }

        // (x - cx)^2 + 2.5 (y^2 + z^2) + 3 sg y z - 1 about (cx, 1/32, 1/32): an ellipsoid with the half axes 1, 1, 1/2
        sealed class Ellipsoid : IntervalImplicit3d, ImplicitFunction3d
        {
            const double Cx = -1.0 / 512, C = 1.0 / 32;
            readonly double sg;
            public Ellipsoid(double sg) { this.sg = sg; }
            static ExactInterval K(double v) { return ExactInterval.Of(v); }
            public IntervalEnclosure Enclose(ExactInterval x, ExactInterval y, ExactInterval z)
            {
                ExactInterval X = x - K(Cx), Y = y - K(C), Z = z - K(C);
                return new IntervalEnclosure {
                    F = ExactInterval.Square(X) + K(2.5) * ExactInterval.Square(Y) + K(2.5) * ExactInterval.Square(Z) + K(3 * sg) * (Y * Z) - K(1),
                    Gx = K(2) * X, Gy = K(5) * Y + K(3 * sg) * Z, Gz = K(5) * Z + K(3 * sg) * Y, Smooth = true };
            }
            public double Value(ref Vector3d p)
            {
                double X = p.x - Cx, Y = p.y - C, Z = p.z - C;
                return X * X + 2.5 * (Y * Y + Z * Z) + 3 * sg * Y * Z - 1;
            }
        }

        // The cell (3, 20, 20) of the grid -1.25 + i / 16 has exactly the corners 3 and 5 inside: "at most one face with alternating corner
        // signs, and the minority sign is not a body diagonal: the nine admitted of the 14 configurations". Gx is about -2 there, Gy and Gz
        // within +-0.25: the gradient test passes, and no cell of this ellipsoid may be refused for its configuration. Its mirror image
        // (sg = -1, corners 1 and 7) is the control.
        [Fact]
        public void ContouringSmoothCertificate_Compute_RefusesAnAdmittedConfiguration()
        {
            foreach (double sg in new[] { -1.0, 1.0 }) {
                var f = new Ellipsoid(sg);
                var dc = new DualContouring { Implicit = f, InsideIsLess = true, IsoValue = 0, CellSize = 0.0625, Simplify = false,
                    Bounds = new AxisAlignedBox3d(new Vector3d(-1.25, -1.25, -1.25), new Vector3d(1.25, 1.25, 1.25)), RecordCertificateData = true };
                dc.Generate();
                var cert = new ContouringSmoothCertificate { Field = f, Contour = dc };
                cert.Compute();
                Assert.True(cert.SurfaceCells > 1000, "surface cells " + cert.SurfaceCells + ", run failure " + cert.RunFailure);
                var refused = cert.UncertifiedCells.Where(u => u.Reason == SmoothCertificateReason.Configuration).Select(u => u.Cell.ToString()).ToList();
                Assert.True(refused.Count == 0, "sg = " + sg + ": expected no cell refused as Configuration, actual " + refused.Count + ": " + string.Join("; ", refused));
            }
        }

        // ---------------------------------------------------------------- S2

        // a closed cone of length 1, tip (the largest x) at (0.513, 0.017, 0.019), outward
        static DMesh3 Needle(double halfAngleDeg)
        {
            const int n = 32;
            Vector3d o = new Vector3d(0.013, 0.017, 0.019);
            double r = Math.Tan(halfAngleDeg * Math.PI / 180);
            var m = new DMesh3();
            int tip = m.AppendVertex(o + new Vector3d(0.5, 0, 0));
            for (int i = 0; i < n; ++i) {
                double a = 0.1 + 2 * Math.PI * i / n;
                m.AppendVertex(o + new Vector3d(-0.5, r * Math.Cos(a), r * Math.Sin(a)));
            }
            int c = m.AppendVertex(o + new Vector3d(-0.5, 0, 0));
            for (int i = 0; i < n; ++i) {
                int p = 1 + i, q = 1 + (i + 1) % n;
                m.AppendTriangle(tip, p, q);
                m.AppendTriangle(c, q, p);
            }
            return m;
        }

        // ---------------------------------------------------------------- S3

        // the integer grid, every node outside
        sealed class UnitGrid : CertificateGrid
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

    }
}
