using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class MeshUtilConfirmedTests
    {
        private static bool IsFinite(double x)
        {
            return !double.IsNaN(x) && !double.IsInfinity(x);
        }

        private static bool IsFinite(Vector3d v)
        {
            return IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);
        }

        private static DMesh3 MakeFlatSquare(double scale, out int interiorEdgeId)
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(scale, scale, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, scale, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(scale, 0.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            interiorEdgeId = mesh.FindEdge(v0, v1);
            return mesh;
        }

        private static DMesh3 MakeConcaveQuad(double scale, out int interiorEdgeId)
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(0.5 * scale, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, scale, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(2.0 * scale, -scale, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            interiorEdgeId = mesh.FindEdge(v0, v1);
            return mesh;
        }

        private static DMesh3 MakeFlatHexFan(double radius, out int centerVid)
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            centerVid = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int[] ring = new int[6];
            for (int k = 0; k < 6; ++k) {
                double ang = k * Math.PI / 3.0;
                ring[k] = mesh.AppendVertex(new Vector3d(radius * Math.Cos(ang), radius * Math.Sin(ang), 0.0));
            }
            for (int k = 0; k < 6; ++k) {
                mesh.AppendTriangle(centerVid, ring[k], ring[(k + 1) % 6]);
            }
            return mesh;
        }

        private static DMesh3 MakeFlatDiamondForCollapse(double scale, out int centerEdgeId, out Vector3d midpoint)
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(scale, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.5 * scale, scale, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.5 * scale, -scale, 0.0));
            int v4 = mesh.AppendVertex(new Vector3d(-scale, 0.0, 0.0));
            int v5 = mesh.AppendVertex(new Vector3d(2.0 * scale, 0.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            mesh.AppendTriangle(v0, v2, v4);
            mesh.AppendTriangle(v0, v4, v3);
            mesh.AppendTriangle(v1, v5, v2);
            mesh.AppendTriangle(v1, v3, v5);
            centerEdgeId = mesh.FindEdge(v0, v1);
            midpoint = new Vector3d(0.5 * scale, 0.0, 0.0);
            return mesh;
        }

        // mesh/MeshUtil.cs:13-27 - UniformSmooth uses DMesh3.VtxOneRingCentroid which overflows near double.MaxValue
        [Fact]
        public void S01_UniformSmooth_LargeFiniteCoordinatesHalfWeight_StaysFiniteAndAccurate()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(1e308, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1e308, 1e307, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(9e307, 0.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);

            // Exact 1-ring centroid of v0 is (9.5e307, 5e306, 0); midpoint with v0 is (9.75e307, 2.5e306, 0).
            Vector3d res = MeshUtil.UniformSmooth(mesh, v0, 0.5);

            Assert.True(IsFinite(res), "UniformSmooth overflowed to non-finite " + res);
            Assert.True(Math.Abs(res.x - 9.75e307) <= 1e295);
            Assert.True(Math.Abs(res.y - 2.5e306) <= 1e295);
            Assert.True(Math.Abs(res.z) <= 1e295);
        }

        // mesh/MeshUtil.cs:13-27 - UniformSmooth with t = 0 evaluates 0 * Infinity = NaN on large finite meshes
        [Fact]
        public void S02_UniformSmooth_LargeFiniteCoordinatesZeroWeight_ReturnsOriginalVertex()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            Vector3d p0 = new Vector3d(1e308, 0.0, 0.0);
            int v0 = mesh.AppendVertex(p0);
            int v1 = mesh.AppendVertex(new Vector3d(1e308, 1e307, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(9e307, 0.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);

            Vector3d res = MeshUtil.UniformSmooth(mesh, v0, 0.0);

            Assert.True(IsFinite(res), "UniformSmooth(t=0) returned non-finite " + res);
            Assert.Equal(p0, res);
        }

        // mesh/MeshUtil.cs:63-72 - OpeningAngleD flushes edge normals < MathUtil.Epsilon to zero, returning Acos(0) = 90 deg
        [Fact]
        public void S06_OpeningAngleD_SmallScaleCoplanarTriangles_ReturnsZero()
        {
            int eid;
            DMesh3 mesh = MakeFlatSquare(1e-17, out eid);

            double angle = MeshUtil.OpeningAngleD(mesh, eid);

            Assert.True(Math.Abs(angle) <= 1e-6, "Expected 0 deg for coplanar triangles at 1e-17, got " + angle);
        }

        // mesh/MeshUtil.cs:63-72 - OpeningAngleD overflows LengthSquared at large scale, yielding zero normals and 90 deg
        [Fact]
        public void S07_OpeningAngleD_LargeScaleCoplanarTriangles_ReturnsZero()
        {
            int eid;
            DMesh3 mesh = MakeFlatSquare(1e200, out eid);

            double angle = MeshUtil.OpeningAngleD(mesh, eid);

            Assert.True(Math.Abs(angle) <= 1e-6, "Expected 0 deg for coplanar triangles at 1e200, got " + angle);
        }

        // mesh/MeshUtil.cs:79-88 - DiscreteGaussCurvature returns +pi instead of 0 on a flat 6-tri fan at scale 1e-17
        [Fact]
        public void S08_DiscreteGaussCurvature_SmallScaleFlatFan_ReturnsZero()
        {
            int centerVid;
            DMesh3 mesh = MakeFlatHexFan(1e-17, out centerVid);

            double k = MeshUtil.DiscreteGaussCurvature(mesh, centerVid);

            Assert.True(Math.Abs(k) <= 1e-6, "Expected 0 on flat area at 1e-17, got " + k);
        }

        // mesh/MeshUtil.cs:79-88 - DiscreteGaussCurvature returns +pi instead of 0 on a flat 6-tri fan at scale 1e200
        [Fact]
        public void S09_DiscreteGaussCurvature_LargeScaleFlatFan_ReturnsZero()
        {
            int centerVid;
            DMesh3 mesh = MakeFlatHexFan(1e200, out centerVid);

            double k = MeshUtil.DiscreteGaussCurvature(mesh, centerVid);

            Assert.True(Math.Abs(k) <= 1e-6, "Expected 0 on flat area at 1e200, got " + k);
        }

        // mesh/MeshUtil.cs:96-132 - CheckIfCollapseCreatesFlip underflows L^4 dot product to 0 <= 0 on flat mesh at 1e-85
        [Fact]
        public void S10_CheckIfCollapseCreatesFlip_SmallScaleFlatNonFlippingCollapse_ReturnsFalse()
        {
            int eid;
            Vector3d midpoint;
            DMesh3 mesh = MakeFlatDiamondForCollapse(1e-85, out eid, out midpoint);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));

            bool flips = MeshUtil.CheckIfCollapseCreatesFlip(mesh, eid, midpoint);

            Assert.False(flips);
        }

        // mesh/MeshUtil.cs:96-132 - CheckIfCollapseCreatesFlip overflows dot to (+Inf)+(-Inf)=NaN at 1e80 and misses 108-deg flip
        [Fact]
        public void S11_CheckIfCollapseCreatesFlip_LargeScaleOverflowToNaN_DetectsRealFlip()
        {
            double s = 1e80;
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(s, -s, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(-2.0 * s, -s, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, 0.0, s));
            int v4 = mesh.AppendVertex(new Vector3d(0.0, -3.0 * s, 0.0));
            mesh.AppendTriangle(v0, v2, v3); // normal (s^2, s^2, 0) -> (s^2, -2*s^2, 0), unit dot = -1/sqrt(10) < 0
            mesh.AppendTriangle(v2, v0, v1);
            mesh.AppendTriangle(v1, v0, v4);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            int eid = mesh.FindEdge(v0, v1);

            bool flips = MeshUtil.CheckIfCollapseCreatesFlip(mesh, eid, mesh.GetVertex(v1));

            Assert.True(flips);
        }

        // mesh/MeshUtil.cs:142-170 - CheckIfEdgeFlipCreatesFlip flushes FastNormalDirection (L^2 = 1e-16 < Epsilon) to zero at 1e-8
        [Fact]
        public void S13_CheckIfEdgeFlipCreatesFlip_SmallScale1eMinus8PositiveTol_FlatQuadReturnsFalse()
        {
            int eid;
            DMesh3 mesh = MakeFlatSquare(1e-8, out eid);

            bool flips = MeshUtil.CheckIfEdgeFlipCreatesFlip(mesh, eid, 0.5);

            Assert.False(flips);
        }

        // mesh/MeshUtil.cs:142-170 - CheckIfEdgeFlipCreatesFlip with negative tolerance returns false when flip creates a zero-area triangle
        [Fact]
        public void S14_CheckIfEdgeFlipCreatesFlip_NegativeTolDegenerateFlippedTri_ReturnsTrue()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(2.0, -1.0, 0.0)); // collinear with v2 and v1
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v1, v0, v3);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            int eid = mesh.FindEdge(v0, v1);

            bool flips = MeshUtil.CheckIfEdgeFlipCreatesFlip(mesh, eid, -0.1);

            Assert.True(flips);
        }

        // mesh/MeshUtil.cs:142-170 - CheckIfEdgeFlipCreatesFlip with negative tol misses 180-deg concave flip at scale 1e-8
        [Fact]
        public void S15_CheckIfEdgeFlipCreatesFlip_SmallScale1eMinus8NegativeTolConcaveQuad_ReturnsTrue()
        {
            int eid;
            DMesh3 mesh = MakeConcaveQuad(1e-8, out eid);

            bool flips = MeshUtil.CheckIfEdgeFlipCreatesFlip(mesh, eid, -0.1);

            Assert.True(flips);
        }

        // mesh/MeshUtil.cs:142-170 - CheckIfEdgeFlipCreatesFlip with default tol = 0 underflows L^4 dot to 0 <= 0 at 1e-82
        [Fact]
        public void S16_CheckIfEdgeFlipCreatesFlip_DefaultTolSmallScale1eMinus82_FlatQuadReturnsFalse()
        {
            int eid;
            DMesh3 mesh = MakeFlatSquare(1e-82, out eid);

            bool flips = MeshUtil.CheckIfEdgeFlipCreatesFlip(mesh, eid);

            Assert.False(flips);
        }

        // mesh/MeshUtil.cs:142-170 - CheckIfEdgeFlipCreatesFlip with default tol = 0 overflows dot to NaN at 1e80 and misses ~100-deg flip
        [Fact]
        public void S17_CheckIfEdgeFlipCreatesFlip_DefaultTolLargeScale1e80OverflowToNaN_DetectsRealFlip()
        {
            double s = 1e80;
            DMesh3 mesh = new DMesh3(false, false, false, false);
            int v0 = mesh.AppendVertex(new Vector3d(s, s, s));
            int v1 = mesh.AppendVertex(new Vector3d(2.0 * s, -s, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v3 = mesh.AppendVertex(new Vector3d(0.0, 0.0, s));
            mesh.AppendTriangle(v0, v1, v2); // n0 = (1, 2, -3) * s^2
            mesh.AppendTriangle(v1, v0, v3); // n1 = (1, -1, 3) * s^2
            // Flipped: f0 = (1, 2, 0) * s^2, f1 = (1, -1, 0) * s^2; true n1.f0 = -1 < 0, n0.f1 = -1 < 0
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            int eid = mesh.FindEdge(v0, v1);

            bool flips = MeshUtil.CheckIfEdgeFlipCreatesFlip(mesh, eid);

            Assert.True(flips);
        }

        // mesh/MeshUtil.cs:142-170 - CheckIfEdgeFlipCreatesFlip with non-zero tol overflows LengthSquared in Normalized at 1e78
        [Fact]
        public void S18_CheckIfEdgeFlipCreatesFlip_LargeScale1e78NonZeroTol_HandlesFlatAndConcaveQuads()
        {
            int flatEid;
            DMesh3 flatMesh = MakeFlatSquare(1e78, out flatEid);
            int concaveEid;
            DMesh3 concaveMesh = MakeConcaveQuad(1e78, out concaveEid);

            Assert.False(MeshUtil.CheckIfEdgeFlipCreatesFlip(flatMesh, flatEid, 0.5));
            Assert.True(MeshUtil.CheckIfEdgeFlipCreatesFlip(concaveMesh, concaveEid, -0.1));
        }

        // mesh/MeshUtil.cs:200-217 - GetEdgeFlipNormals returns zero vectors at scale 1e-17 on valid non-degenerate triangles
        [Fact]
        public void S20_GetEdgeFlipNormals_SmallScale1eMinus17_ReturnsUnitNormals()
        {
            int eid;
            DMesh3 mesh = MakeFlatSquare(1e-17, out eid);

            Vector3d n1, n2, on1, on2;
            MeshUtil.GetEdgeFlipNormals(mesh, eid, out n1, out n2, out on1, out on2);

            Assert.True(n1.EpsilonEqual(Vector3d.AxisZ, 1e-6), "n1=" + n1);
            Assert.True(n2.EpsilonEqual(Vector3d.AxisZ, 1e-6), "n2=" + n2);
            Assert.True(on1.EpsilonEqual(Vector3d.AxisZ, 1e-6), "on1=" + on1);
            Assert.True(on2.EpsilonEqual(Vector3d.AxisZ, 1e-6), "on2=" + on2);
        }

        // mesh/MeshUtil.cs:200-217 - GetEdgeFlipNormals returns zero vectors at scale 1e200 on valid non-degenerate triangles
        [Fact]
        public void S21_GetEdgeFlipNormals_LargeScale1e200_ReturnsUnitNormals()
        {
            int eid;
            DMesh3 mesh = MakeFlatSquare(1e200, out eid);

            Vector3d n1, n2, on1, on2;
            MeshUtil.GetEdgeFlipNormals(mesh, eid, out n1, out n2, out on1, out on2);

            Assert.True(n1.EpsilonEqual(Vector3d.AxisZ, 1e-6), "n1=" + n1);
            Assert.True(n2.EpsilonEqual(Vector3d.AxisZ, 1e-6), "n2=" + n2);
            Assert.True(on1.EpsilonEqual(Vector3d.AxisZ, 1e-6), "on1=" + on1);
            Assert.True(on2.EpsilonEqual(Vector3d.AxisZ, 1e-6), "on2=" + on2);
        }
    }
}
