using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshTrimLoop_A_Tests
    {
        static double Area(DMesh3 m)
        {
            double a = 0;
            foreach (int t in m.TriangleIndices())
                a += m.GetTriArea(t);
            return a;
        }

        static DMesh3 Sphere(double radius, int edgeVertices)
        {
            return new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
        }

        static DMesh3 Box21()
        {
            return new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 21, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DCurve3 CapCircle()
        {
            var pts = new List<Vector3d>();
            double r = Math.Sqrt(0.75);
            for (int i = 0; i < 64; ++i) {
                double a = 2 * Math.PI * i / 64;
                pts.Add(new Vector3d(r * Math.Cos(a), 0.5, r * Math.Sin(a)));
            }
            return new DCurve3(pts, true);
        }

        static DCurve3 Polygon(double z, int perSide, params Vector2d[] corners)
        {
            var pts = new List<Vector3d>();
            for (int i = 0; i < corners.Length; ++i) {
                Vector2d a = corners[i], b = corners[(i + 1) % corners.Length];
                for (int j = 0; j < perSide; ++j) {
                    Vector2d q = a + (b - a) * ((double)j / perSide);
                    pts.Add(new Vector3d(q.x, q.y, z));
                }
            }
            return new DCurve3(pts, true);
        }

        [Fact]
        public void SeedPointInsideTheLoopOnACutTriangle_RemovesTheEnclosedSide()
        {
            DMesh3 m = Box21();
            double before = Area(m);
            DCurve3 square = Polygon(1, 60, new Vector2d(-0.55, -0.55), new Vector2d(0.55, -0.55), new Vector2d(0.55, 0.55), new Vector2d(-0.55, 0.55));
            Assert.True(new MeshTrimLoop(m, square, new Vector3d(0.53, 0.01, 1)).Trim());
            Assert.InRange(before - Area(m), 1.15, 1.27);
        }

        [Fact]
        public void LoopWithLongSegmentsOnAFlatFace_RemovesTheEnclosedArea()
        {
            DMesh3 m = Box21();
            double before = Area(m);
            DCurve3 triangle = Polygon(1, 1, new Vector2d(0, 0.6), new Vector2d(0.6, -0.5), new Vector2d(-0.6, -0.5));
            Assert.True(new MeshTrimLoop(m, triangle, new Vector3d(0.011, -0.126, 1)).Trim());
            double facingDown = 0;
            foreach (int t in m.TriangleIndices()) {
                if (Math.Abs(m.GetTriCentroid(t).z - 1) < 1e-6 && m.GetTriNormal(t).z < 0)
                    facingDown += m.GetTriArea(t);
            }
            Assert.True(facingDown < 0.01, "folded over: " + facingDown);
            Assert.InRange(before - Area(m), 0.63, 0.69);
        }

        [Fact]
        public void SecondTrim_KeepsTheMeshOutsideTheLoop()
        {
            DMesh3 m = Sphere(1, 8);
            double full = Area(m);
            var trim = new MeshTrimLoop(m, CapCircle(), new Vector3d(0, 1, 0)) { TargetEdgeLength = 0.08 };
            Assert.True(trim.Trim());
            Assert.InRange(Area(m) / full, 0.73, 0.77);
            try {
                trim.Trim();
            } catch (ArgumentException) {
            }
            Assert.InRange(Area(m) / full, 0.73, 0.77);
        }

        [Fact]
        public void OtherComponentNotTouchedByTheLoop_IsKept()
        {
            DMesh3 m = Sphere(1, 16);
            DMesh3 other = Sphere(0.5, 8);
            MeshTransforms.Translate(other, new Vector3d(5, 0, 0));
            double otherArea = Area(other);
            MeshEditor.Append(m, other);
            Assert.True(new MeshTrimLoop(m, CapCircle(), new Vector3d(0, 1, 0)).Trim());
            double kept = 0;
            foreach (int t in m.TriangleIndices()) {
                if (m.GetTriCentroid(t).x > 3)
                    kept += m.GetTriArea(t);
            }
            Assert.Equal(otherArea, kept, 9);
        }

        [Fact]
        public void OpenMeshCutAlongItsBorder_KeepsTheOldBorderInPlaceWhenTrimSucceeds()
        {
            var m = new DMesh3();
            for (int j = 0; j <= 20; ++j)
                for (int i = 0; i <= 20; ++i)
                    m.AppendVertex(new Vector3d(i * 0.1, j * 0.1, 0));
            for (int j = 0; j < 20; ++j) {
                for (int i = 0; i < 20; ++i) {
                    int a = j * 21 + i;
                    m.AppendTriangle(a, a + 1, a + 22);
                    m.AppendTriangle(a, a + 22, a + 21);
                }
            }
            DCurve3 rightHalf = Polygon(0, 40, new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(1, 2));
            if (new MeshTrimLoop(m, rightHalf, new Vector3d(1.5, 1, 0)).Trim()) {
                Assert.InRange(Area(m), 1.9, 2.1);
                Assert.InRange(m.GetBounds().Min.x, -0.01, 0.01);
            }
        }

        [Fact]
        public void SmoothingAlphaZero_BoundaryLiesOnTheLoop()
        {
            DMesh3 m = Sphere(1, 16);
            DCurve3 circle = CapCircle();
            Assert.True(new MeshTrimLoop(m, circle, new Vector3d(0, 1, 0)) { SmoothingAlpha = 0 }.Trim());
            double off = 0;
            foreach (int e in m.BoundaryEdgeIndices()) {
                Index2i ev = m.GetEdgeV(e);
                off = Math.Max(off, Math.Abs(m.GetVertex(ev.a).y - 0.5));
                off = Math.Max(off, Math.Abs(m.GetVertex(ev.b).y - 0.5));
            }
            Assert.True(off < 0.02, "distance from the plane of the loop: " + off);
        }
    }
}
