using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshTrimLoop_B_Tests
    {
        static DMesh3 Box(int edgeVertices)
        {
            return new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        }

        static DMesh3 FlatGrid(int cells, double h)
        {
            DMesh3 m = new DMesh3();
            for (int j = 0; j <= cells; ++j)
                for (int i = 0; i <= cells; ++i)
                    m.AppendVertex(new Vector3d((i - cells / 2) * h, (j - cells / 2) * h, 1));
            for (int j = 0; j < cells; ++j)
                for (int i = 0; i < cells; ++i) {
                    int a = j * (cells + 1) + i;
                    m.AppendTriangle(a, a + 1, a + cells + 2);
                    m.AppendTriangle(a, a + cells + 2, a + cells + 1);
                }
            return m;
        }

        static DCurve3 Circle(double r, double cx)
        {
            List<Vector3d> p = new List<Vector3d>();
            for (int i = 0; i < 48; ++i)
                p.Add(new Vector3d(cx + r * Math.Cos(2 * Math.PI * i / 48), r * Math.Sin(2 * Math.PI * i / 48), 1));
            return new DCurve3(p, true);
        }

        static double Area(DMesh3 m)
        {
            return m.TriangleIndices().Sum(t => m.GetTriArea(t));
        }

        [Fact]
        public void Trim_MeshOfTwoParts_KeepsThePartWithoutTheCurve()
        {
            DMesh3 m = Box(12);
            DMesh3 other = Box(4);
            MeshTransforms.Translate(other, new Vector3d(5, 0, 0));
            MeshEditor.Append(m, other);
            bool ok = new MeshTrimLoop(m, Circle(0.5, 0), new Vector3d(0, 0, 1)).Trim();
            double otherArea = m.TriangleIndices().Where(t => m.GetTriCentroid(t).x > 3).Sum(t => m.GetTriArea(t));
            Assert.True(Math.Abs(otherArea - 24) < 1e-9, "Trim " + ok + ", area of the other box " + otherArea + " instead of 24");
        }

        [Fact]
        public void Trim_OpenMeshCurveNearTheBorder_RemovesOnlyTheEnclosedRegionOrFails()
        {
            DMesh3 m = FlatGrid(20, 0.1);
            bool ok = new MeshTrimLoop(m, Circle(0.5, 0.45), new Vector3d(0.45, 0, 1)).Trim();
            double exact = 4 - 24 * 0.25 * Math.Sin(2 * Math.PI / 48);
            double area = Area(m);
            if (ok)
                Assert.True(area > exact - 0.4 && m.GetBounds().Min.x < -0.999, "area left " + area + " instead of " + exact + ", bounds " + m.GetBounds());
            else
                Assert.Equal(4.0, area, 9);
        }

        [Fact]
        public void Trim_SmoothingAlphaZero_BoundaryIsOnTheCurve()
        {
            DMesh3 m = Box(20);
            DCurve3 curve = Circle(0.5, 0);
            Assert.True(new MeshTrimLoop(m, curve, new Vector3d(0, 0, 1)) { SmoothingAlpha = 0 }.Trim());
            double d = 0;
            foreach (int v in m.VertexIndices())
                if (m.IsBoundaryVertex(v))
                    d = Math.Max(d, Math.Sqrt(curve.DistanceSquared(m.GetVertex(v))));
            Assert.True(d < 1e-6, "a boundary vertex is " + d + " from the curve");
        }

        [Fact]
        public void Trim_SecondCall_RemovesNothingOutsideTheCurve()
        {
            DMesh3 m = Box(12);
            MeshTrimLoop trim = new MeshTrimLoop(m, Circle(0.5, 0), new Vector3d(0, 0, 1)) { TargetEdgeLength = 0.03 };
            Assert.True(trim.Trim());
            double before = Area(m);
            bool ok = trim.Trim();
            Assert.True(Area(m) > before - 1, "second Trim " + ok + ": area " + before + " -> " + Area(m));
        }

        [Fact]
        public void Trim_TriangleCurveOfThreePointsOnAFlatFace_RemovesTheInsideOnly()
        {
            DMesh3 m = Box(20);
            DCurve3 curve = new DCurve3(new Vector3d[] { new Vector3d(-0.6, -0.6, 1), new Vector3d(0.6, -0.6, 1), new Vector3d(0, 0.6, 1) }, true);
            bool ok = new MeshTrimLoop(m, curve, new Vector3d(0.01, 0.02, 1)).Trim();
            double removed = 24 - Area(m);
            Assert.True(ok);
            Assert.True(Math.Abs(removed - 0.72) < 0.3, "removed area " + removed + " instead of 0.72");
        }
    }
}
