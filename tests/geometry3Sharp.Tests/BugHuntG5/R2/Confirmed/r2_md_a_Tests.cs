using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshDeviation_A_Tests
    {
        static DMesh3 MakeInwardUnitCube()
        {
            DMesh3 m = new DMesh3();
            m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            m.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            m.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            m.AppendVertex(new Vector3d(0.0, 0.0, 1.0));
            m.AppendVertex(new Vector3d(1.0, 0.0, 1.0));
            m.AppendVertex(new Vector3d(1.0, 1.0, 1.0));
            m.AppendVertex(new Vector3d(0.0, 1.0, 1.0));

            int[,] tris = new int[,] {
                { 0, 1, 2 }, { 0, 2, 3 },
                { 4, 6, 5 }, { 4, 7, 6 },
                { 0, 5, 1 }, { 0, 4, 5 },
                { 3, 2, 6 }, { 3, 6, 7 },
                { 0, 7, 4 }, { 0, 3, 7 },
                { 1, 6, 2 }, { 1, 5, 6 }
            };
            for (int i = 0; i < tris.GetLength(0); ++i)
                m.AppendTriangle(tris[i, 0], tris[i, 1], tris[i, 2]);
            return m;
        }

        static Vector3d SpherePoint(double thetaDeg, double phiDeg, double r)
        {
            double th = thetaDeg * Math.PI / 180.0;
            double ph = phiDeg * Math.PI / 180.0;
            return new Vector3d(
                r * Math.Cos(ph) * Math.Cos(th),
                r * Math.Cos(ph) * Math.Sin(th),
                r * Math.Sin(ph));
        }

        static DMesh3 MakeOverhangPolyhedron(double r)
        {
            DMesh3 m = new DMesh3();
            m.AppendVertex(Vector3d.Zero);
            double[,] ring = new double[,] {
                { 60.0, 0.0 },
                { 150.0, 0.0 },
                { 240.0, 0.0 },
                { 330.0, 0.0 },
                { 0.0, 0.0 },
                { 0.0, 45.0 },
                { 90.0, 45.0 },
                { 90.0, 20.0 },
                { 55.0, 20.0 }
            };
            for (int i = 0; i < ring.GetLength(0); ++i)
                m.AppendVertex(SpherePoint(ring[i, 0], ring[i, 1], r));
            m.AppendVertex(new Vector3d(0.0, 0.0, -r));

            for (int i = 0; i < 9; ++i)
                m.AppendTriangle(0, 1 + i, 1 + ((i + 1) % 9));
            int[] capA = new int[] { 1, 2, 3, 4, 5, 9 };
            for (int i = 0; i < capA.Length; ++i)
                m.AppendTriangle(10, capA[(i + 1) % capA.Length], capA[i]);
            m.AppendTriangle(6, 5, 9);
            m.AppendTriangle(6, 9, 8);
            m.AppendTriangle(6, 8, 7);
            return m;
        }

        [Fact]
        public void SignedDistance_ExactInteriorPoint_DoesNotCancelToSqrtEps()
        {
            Vector3d v0 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d v1 = new Vector3d(1000.0, 312.0, 728.0);
            Vector3d v2 = new Vector3d(216.0, 1104.0, 520.0);
            Vector3d p = new Vector3d(420.5, 649.5, 487.5);

            DMesh3 reference = new DMesh3();
            reference.AppendVertex(v0);
            reference.AppendVertex(v1);
            reference.AppendVertex(v2);
            reference.AppendTriangle(0, 1, 2);

            DMesh3 split = new DMesh3();
            split.AppendVertex(v0);
            split.AppendVertex(v1);
            split.AppendVertex(v2);
            split.AppendVertex(p);
            split.AppendTriangle(0, 1, 3);
            split.AppendTriangle(1, 2, 3);
            split.AppendTriangle(2, 0, 3);

            MeshDeviation md = new MeshDeviation(split, reference);
            md.Sign = MeshDeviation.Signs.Unsigned;
            md.ComputeCertifiedBound = true;
            md.ComputeTriangleBounds = true;
            Assert.True(md.Compute());

            Assert.True(md.VertexDeviation[3] < 1e-10);
            Assert.True(md.VertexDeviation[3] <= md.HausdorffUpperBound);
            Assert.True(md.TriangleDeviationUpper[0] <= md.HausdorffUpperBound);
        }

        [Fact]
        public void SignedDistance_OrientInvertedPartsChanged_RecomputesPseudonormals()
        {
            DMesh3 invertedCube = MakeInwardUnitCube();
            MeshDeviation md = new MeshDeviation(invertedCube, invertedCube);
            md.Sign = MeshDeviation.Signs.PseudoNormal;
            md.OrientInvertedParts = true;

            Vector3d p = new Vector3d(2.0, 0.5, 0.5);
            Vector3d c1;
            int t1;
            double dFlipped = md.SignedDistance(p, out c1, out t1);
            Assert.True(Math.Abs(dFlipped - 1.0) < 1e-12);

            md.OrientInvertedParts = false;
            Vector3d c2;
            int t2;
            double dStored = md.SignedDistance(p, out c2, out t2);
            Assert.True(Math.Abs(dStored - (-1.0)) < 1e-12);
        }

        [Fact]
        public void SignedDistance_PseudoNormal_InteriorFacePointNearOverhangVertex_KeepsFaceSign()
        {
            DMesh3 poly = MakeOverhangPolyhedron(10000.0);
            Vector3d v8 = poly.GetVertex(8);
            Vector3d v9 = poly.GetVertex(9);
            Vector3d nUnder = v8.Cross(v9);
            nUnder.Normalize();

            Vector3d c = 4e-10 * v8 + 4e-10 * v9;
            Vector3d p = c + 1e-6 * nUnder;

            MeshDeviation mdExact = new MeshDeviation(poly, poly);
            mdExact.Sign = MeshDeviation.Signs.ExactWindingNumber;
            Vector3d ce;
            int te;
            double dExact = mdExact.SignedDistance(p, out ce, out te);
            Assert.True(dExact > 0.5e-6);

            MeshDeviation mdPseudo = new MeshDeviation(poly, poly);
            mdPseudo.Sign = MeshDeviation.Signs.PseudoNormal;
            mdPseudo.OrientInvertedParts = true;
            Vector3d cp;
            int tp;
            double dPseudo = mdPseudo.SignedDistance(p, out cp, out tp);
            Assert.True(dPseudo > 0.5e-6);
        }

        [Fact]
        public void SignedDistance_OpenSheetWithFarIsolatedVertex_PreservesSign()
        {
            DMesh3 sheet = new DMesh3();
            sheet.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            sheet.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            sheet.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            sheet.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            sheet.AppendVertex(new Vector3d(1e6, 0.0, 0.0));
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);

            MeshDeviation md = new MeshDeviation(sheet, sheet);
            md.Sign = MeshDeviation.Signs.PseudoNormal;
            Vector3d p = new Vector3d(0.5, 0.5, -0.5);
            Vector3d c;
            int tid;
            double d = md.SignedDistance(p, out c, out tid);
            Assert.True(Math.Abs(d - (-0.5)) < 1e-12);
        }

        [Fact]
        public void DeviationStatistics_Histogram_SmallWeightAfterLargeWeight_DoesNotLosePrecision()
        {
            double[] values = new double[] { -1.0, 1.0 };
            double[] weights = new double[] { 1e7, 1e-6 };
            DeviationStatistics stats = DeviationStatistics.Compute(values, weights);
            double[] hist = stats.Histogram(2, -2.0, 2.0);

            Assert.True(Math.Abs(hist[0] - 1e7) < 1e-6);
            Assert.True(Math.Abs(hist[1] - 1e-6) < 1e-12);
        }
    }
}
