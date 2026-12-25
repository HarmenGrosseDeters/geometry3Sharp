using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_MeshAttributeTransfer_A_Tests
    {
        [Fact]
        public void LocalBarycentric_ThinAndCollinearTriangles_AvoidsGramDeterminantCancellation()
        {
            Vector3d a = new Vector3d(0.0, 0.0, 0.0);
            Vector3d b = new Vector3d(1.0, 0.0, 0.0);
            Vector3d c = new Vector3d(2.0, 4e-6, 0.0);
            Vector3d p = new Vector3d(1.1, 1.6e-6, 0.0);

            Vector3d w = MeshAttributeTransfer.LocalBarycentric(p, a, b, c, true);

            Assert.True(Math.Abs(w.x - 0.3) < 1e-8);
            Assert.True(Math.Abs(w.y - 0.3) < 1e-8);
            Assert.True(Math.Abs(w.z - 0.4) < 1e-8);

            double s = 1.0 / 134217728.0;
            double x = 1.0 + s;
            double y = 1.0 + 4.0 * s;
            double z = 1.0 + 8.0 * s;
            Vector3d ca = new Vector3d(0.0, 0.0, 0.0);
            Vector3d cb = new Vector3d(x, y, z);
            Vector3d cc = new Vector3d(3.0 * x, 3.0 * y, 3.0 * z);
            Vector3d cp = new Vector3d(2.5 * x, 2.5 * y, 2.5 * z);

            Vector3d wc = MeshAttributeTransfer.LocalBarycentric(cp, ca, cb, cc, true);
            Vector3d rec = wc.x * ca + wc.y * cb + wc.z * cc;

            Assert.True(wc.x >= 0.0 && wc.y >= 0.0 && wc.z >= 0.0);
            Assert.True(Math.Abs((wc.x + wc.y + wc.z) - 1.0) < 1e-12);
            Assert.True(rec.Distance(cp) < 1e-12);
        }

        [Fact]
        public void Transfer_SplitAttributeSeams_PreservesNonTransferredVertexAttributes()
        {
            Vector3f origNormal = Vector3f.AxisZ;
            Vector3f origColor = new Vector3f(0.2f, 0.4f, 0.8f);

            DMesh3 result = new DMesh3(true, true, false, false);
            int r0 = result.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int r1 = result.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int r2 = result.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int r3 = result.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int[] rv = new int[] { r0, r1, r2, r3 };
            for (int i = 0; i < rv.Length; ++i)
            {
                result.SetVertexNormal(rv[i], origNormal);
                result.SetVertexColor(rv[i], origColor);
            }
            int rt0 = result.AppendTriangle(r0, r1, r2);
            int rt1 = result.AppendTriangle(r0, r2, r3);

            DMesh3 srcA = new DMesh3(false, false, true, false);
            int a0 = srcA.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int a1 = srcA.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a2 = srcA.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            srcA.SetVertexUV(a0, new Vector2f(0.0f, 0.0f));
            srcA.SetVertexUV(a1, new Vector2f(1.0f, 0.0f));
            srcA.SetVertexUV(a2, new Vector2f(1.0f, 1.0f));
            int stA = srcA.AppendTriangle(a0, a1, a2);

            DMesh3 srcB = new DMesh3(false, false, true, false);
            int b0 = srcB.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b1 = srcB.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int b2 = srcB.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            srcB.SetVertexUV(b0, new Vector2f(10.0f, 10.0f));
            srcB.SetVertexUV(b1, new Vector2f(11.0f, 11.0f));
            srcB.SetVertexUV(b2, new Vector2f(10.0f, 11.0f));
            int stB = srcB.AppendTriangle(b0, b1, b2);

            TriangleProvenance[] prov = new TriangleProvenance[result.MaxTriangleID];
            prov[rt0] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = stA, Reversed = false };
            prov[rt1] = new TriangleProvenance { MeshIndex = 1, SourceTriangle = stB, Reversed = false };

            AttributeTransferOptions opts = new AttributeTransferOptions
            {
                TransferUVs = true,
                TransferNormals = false,
                TransferColors = false,
                SplitAttributeSeams = true,
                SplitGroupSeams = false
            };

            int refused;
            int splits = MeshAttributeTransfer.Transfer(result, prov, new List<DMesh3> { srcA, srcB }, opts, out refused);

            Assert.Equal(0, refused);
            Assert.Equal(2, splits);
            foreach (int vid in result.VertexIndices())
            {
                Assert.True(result.GetVertexNormal(vid).Distance(origNormal) < 1e-5f);
                Assert.True(result.GetVertexColor(vid).Distance(origColor) < 1e-5f);
            }
        }

        [Fact]
        public void Transfer_NormalSeamAngleZero_DoesNotSplitIdenticalUnitNormals()
        {
            Vector3f uniformNormal = new Vector3f(1.0f, 1.0f, 0.0f).Normalized;

            DMesh3 src = new DMesh3(true, false, false, false);
            int s0 = src.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int s1 = src.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int s2 = src.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int s3 = src.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            src.SetVertexNormal(s0, uniformNormal);
            src.SetVertexNormal(s1, uniformNormal);
            src.SetVertexNormal(s2, uniformNormal);
            src.SetVertexNormal(s3, uniformNormal);
            int st0 = src.AppendTriangle(s0, s1, s2);
            int st1 = src.AppendTriangle(s0, s2, s3);

            DMesh3 result = new DMesh3(false, false, false, false);
            int r0 = result.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int r1 = result.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int r2 = result.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int r3 = result.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int rt0 = result.AppendTriangle(r0, r1, r2);
            int rt1 = result.AppendTriangle(r0, r2, r3);

            TriangleProvenance[] prov = new TriangleProvenance[result.MaxTriangleID];
            prov[rt0] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = st0, Reversed = false };
            prov[rt1] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = st1, Reversed = false };

            AttributeTransferOptions opts = new AttributeTransferOptions
            {
                TransferUVs = false,
                TransferNormals = true,
                TransferColors = false,
                SplitAttributeSeams = true,
                SplitGroupSeams = false,
                NormalSeamAngleDeg = 0.0
            };

            int refused;
            int splits = MeshAttributeTransfer.Transfer(result, prov, new List<DMesh3> { src }, opts, out refused);

            Assert.Equal(0, refused);
            Assert.Equal(0, splits);
            Assert.Equal(4, result.VertexCount);
        }

        [Fact]
        public void Transfer_NormalSeamAngle180_DisablesNormalSplittingAcrossMixedInputs()
        {
            DMesh3 srcWithNormals = new DMesh3(true, false, false, false);
            int a0 = srcWithNormals.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int a1 = srcWithNormals.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int a2 = srcWithNormals.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            srcWithNormals.SetVertexNormal(a0, Vector3f.AxisZ);
            srcWithNormals.SetVertexNormal(a1, Vector3f.AxisZ);
            srcWithNormals.SetVertexNormal(a2, Vector3f.AxisZ);
            int stA = srcWithNormals.AppendTriangle(a0, a1, a2);

            DMesh3 srcWithoutNormals = new DMesh3(false, false, false, false);
            int b0 = srcWithoutNormals.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int b1 = srcWithoutNormals.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int b2 = srcWithoutNormals.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int stB = srcWithoutNormals.AppendTriangle(b0, b1, b2);

            DMesh3 result = new DMesh3(false, false, false, false);
            int r0 = result.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int r1 = result.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int r2 = result.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            int r3 = result.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            int rt0 = result.AppendTriangle(r0, r1, r2);
            int rt1 = result.AppendTriangle(r0, r2, r3);

            TriangleProvenance[] prov = new TriangleProvenance[result.MaxTriangleID];
            prov[rt0] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = stA, Reversed = false };
            prov[rt1] = new TriangleProvenance { MeshIndex = 1, SourceTriangle = stB, Reversed = false };

            AttributeTransferOptions opts = new AttributeTransferOptions
            {
                TransferUVs = false,
                TransferNormals = true,
                TransferColors = false,
                SplitAttributeSeams = true,
                SplitGroupSeams = false,
                NormalSeamAngleDeg = 180.0
            };

            int refused;
            int splits = MeshAttributeTransfer.Transfer(result, prov, new List<DMesh3> { srcWithNormals, srcWithoutNormals }, opts, out refused);

            Assert.Equal(0, refused);
            Assert.Equal(0, splits);
            Assert.Equal(4, result.VertexCount);
        }
    }
}
