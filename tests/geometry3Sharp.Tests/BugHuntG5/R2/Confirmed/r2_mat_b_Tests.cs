using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshAttributeTransfer_B_Tests
    {
        [Fact]
        public void LocalBarycentric_SkinnyAndCollinearTriangles_PreservesAccuracyAndFallback()
        {
            double phi = 0.5;
            double theta = 2e-6;
            Vector3d a = Vector3d.Zero;
            Vector3d b = new Vector3d(Math.Cos(phi), Math.Sin(phi), 0.0);
            Vector3d c = new Vector3d(1.3 * Math.Cos(phi + theta), 1.3 * Math.Sin(phi + theta), 0.0);
            Vector3d p = 0.2 * a + 0.3 * b + 0.5 * c;

            Vector3d w = MeshAttributeTransfer.LocalBarycentric(p, a, b, c, true);
            Assert.True(
                Math.Abs(w.x - 0.2) < 1e-8 && Math.Abs(w.y - 0.3) < 1e-8 && Math.Abs(w.z - 0.5) < 1e-8,
                "Expected barycentric weights near (0.2, 0.3, 0.5), got " + w);

            Vector3d ca = Vector3d.Zero;
            Vector3d cb = new Vector3d(1.0 + 1.0 / 134217728.0, 1.0 + 1.0 / 67108864.0, 1.0 + 1.0 / 33554432.0);
            Vector3d cc = new Vector3d(3.0 * cb.x, 3.0 * cb.y, 3.0 * cb.z);
            Vector3d cp = new Vector3d(0.7 * cc.x, 0.7 * cc.y, 0.7 * cc.z);

            Vector3d wc = MeshAttributeTransfer.LocalBarycentric(cp, ca, cb, cc, true);
            Vector3d reconstructed = wc.x * ca + wc.y * cb + wc.z * cc;
            Assert.True(
                (reconstructed - cp).Length < 1e-12,
                "Expected collinear triangle weights to reconstruct p, got error " + (reconstructed - cp).Length);
        }

        [Fact]
        public void Transfer_NormalSeamAngleZero_DoesNotSplitIdenticalNormals()
        {
            Vector3f n = new Vector3f(1f, 1f, 0f).Normalized;

            DMesh3 source = new DMesh3(true, false, false, false);
            int s0 = source.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int s1 = source.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int s2 = source.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int s3 = source.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            source.SetVertexNormal(s0, n);
            source.SetVertexNormal(s1, n);
            source.SetVertexNormal(s2, n);
            source.SetVertexNormal(s3, n);
            int st0 = source.AppendTriangle(s0, s1, s2);
            int st1 = source.AppendTriangle(s0, s2, s3);

            DMesh3 result = new DMesh3(false, false, false, false);
            int r0 = result.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int r1 = result.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int r2 = result.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int r3 = result.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int rt0 = result.AppendTriangle(r0, r1, r2);
            int rt1 = result.AppendTriangle(r0, r2, r3);

            TriangleProvenance[] provenance = new TriangleProvenance[result.MaxTriangleID];
            provenance[rt0] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = st0, Reversed = false };
            provenance[rt1] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = st1, Reversed = false };

            AttributeTransferOptions options = new AttributeTransferOptions
            {
                SplitAttributeSeams = true,
                SplitGroupSeams = false,
                NormalSeamAngleDeg = 0.0
            };

            int refused;
            int splits = MeshAttributeTransfer.Transfer(result, provenance, new DMesh3[] { source }, options, out refused);

            Assert.Equal(0, refused);
            Assert.Equal(0, splits);
            Assert.Equal(4, result.VertexCount);
        }

        [Fact]
        public void Transfer_SplitSeams_PreservesExistingUntouchedVertexAttributes()
        {
            Vector3f red = new Vector3f(1f, 0f, 0f);
            Vector3f nz = new Vector3f(0f, 0f, 1f);

            DMesh3 result = new DMesh3(true, true, false, true);
            int v0 = result.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = result.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = result.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int v3 = result.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            foreach (int vid in result.VertexIndices())
            {
                result.SetVertexColor(vid, red);
                result.SetVertexNormal(vid, nz);
            }
            int t0 = result.AppendTriangle(v0, v1, v2, 10);
            int t1 = result.AppendTriangle(v0, v2, v3, 20);
            result.SetTriangleGroup(t0, 10);
            result.SetTriangleGroup(t1, 20);

            AttributeTransferOptions options = new AttributeTransferOptions
            {
                TransferUVs = false,
                TransferNormals = false,
                TransferColors = false,
                SplitAttributeSeams = true,
                SplitGroupSeams = true
            };

            int refused;
            int splits = MeshAttributeTransfer.Transfer(result, new TriangleProvenance[0], new DMesh3[0], options, out refused);

            Assert.Equal(0, refused);
            Assert.Equal(2, splits);
            foreach (int vid in result.VertexIndices())
            {
                Assert.True((result.GetVertexColor(vid) - red).Length < 1e-6f);
                Assert.True((result.GetVertexNormal(vid) - nz).Length < 1e-6f);
            }
        }

        [Fact]
        public void Transfer_NormalSeamAngle180_DisablesNormalSeamSplittingAcrossMissingNormals()
        {
            DMesh3 meshA = new DMesh3(true, false, false, false);
            int a0 = meshA.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int a1 = meshA.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a2 = meshA.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            meshA.SetVertexNormal(a0, Vector3f.AxisZ);
            meshA.SetVertexNormal(a1, Vector3f.AxisZ);
            meshA.SetVertexNormal(a2, Vector3f.AxisZ);
            int at0 = meshA.AppendTriangle(a0, a1, a2);

            DMesh3 meshB = new DMesh3(false, false, false, false);
            int b0 = meshB.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b1 = meshB.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int b2 = meshB.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int bt0 = meshB.AppendTriangle(b0, b1, b2);

            DMesh3 result = new DMesh3(false, false, false, false);
            int r0 = result.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int r1 = result.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int r2 = result.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int r3 = result.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int rt0 = result.AppendTriangle(r0, r1, r2);
            int rt1 = result.AppendTriangle(r0, r2, r3);

            TriangleProvenance[] provenance = new TriangleProvenance[result.MaxTriangleID];
            provenance[rt0] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = at0, Reversed = false };
            provenance[rt1] = new TriangleProvenance { MeshIndex = 1, SourceTriangle = bt0, Reversed = false };

            AttributeTransferOptions options = new AttributeTransferOptions
            {
                SplitAttributeSeams = true,
                SplitGroupSeams = false,
                NormalSeamAngleDeg = 180.0
            };

            int refused;
            int splits = MeshAttributeTransfer.Transfer(result, provenance, new DMesh3[] { meshA, meshB }, options, out refused);

            Assert.Equal(0, refused);
            Assert.Equal(0, splits);
            Assert.Equal(4, result.VertexCount);
        }
    }
}
