using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3165: a coplanar triangle T and the non-coplanar owner triangle of a segment that share an edge e in the same mesh were skipped as a
    /// segment carrier (touch_only); foreign coplanar flat edges that cross e in its interior then split the owner side only and left a
    /// collinear T-junction (4 unbalanced boundary edges) in the exact result. Both input orders, the linear and the legacy coplanar path.
    /// </summary>
    public class ExactCoplanarSharedEdgeTJunctionTests
    {
        static DMesh3 MakeSplitTopBox(double x0, double x1, double y0, double ySplit, double y1, double z0, double z1)
        {
            var m = new DMesh3();
            int t00 = m.AppendVertex(new Vector3d(x0, y0, z1)), t10 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int t0s = m.AppendVertex(new Vector3d(x0, ySplit, z1)), t1s = m.AppendVertex(new Vector3d(x1, ySplit, z1));
            int t01 = m.AppendVertex(new Vector3d(x0, y1, z1)), t11 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int b00 = m.AppendVertex(new Vector3d(x0, y0, z0)), b10 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int b0s = m.AppendVertex(new Vector3d(x0, ySplit, z0)), b1s = m.AppendVertex(new Vector3d(x1, ySplit, z0));
            int b01 = m.AppendVertex(new Vector3d(x0, y1, z0)), b11 = m.AppendVertex(new Vector3d(x1, y1, z0));
            m.AppendTriangle(t00, t10, t1s); m.AppendTriangle(t00, t1s, t0s);
            m.AppendTriangle(t0s, t1s, t11); m.AppendTriangle(t0s, t11, t01);
            m.AppendTriangle(b00, b1s, b10); m.AppendTriangle(b00, b0s, b1s);
            m.AppendTriangle(b0s, b11, b1s); m.AppendTriangle(b0s, b01, b11);
            m.AppendTriangle(b00, b10, t10); m.AppendTriangle(b00, t10, t00);
            m.AppendTriangle(b11, b01, t01); m.AppendTriangle(b11, t01, t11);
            m.AppendTriangle(b10, b1s, t1s); m.AppendTriangle(b10, t1s, t10);
            m.AppendTriangle(b1s, b11, t11); m.AppendTriangle(b1s, t11, t1s);
            m.AppendTriangle(b0s, b00, t00); m.AppendTriangle(b0s, t00, t0s);
            m.AppendTriangle(b01, b0s, t0s); m.AppendTriangle(b01, t0s, t01);
            return m;
        }

        static DMesh3 MakeWedge(double x0, double x1)
        {
            var m = new DMesh3();
            int p0 = m.AppendVertex(new Vector3d(x0, 0, 0)), p1 = m.AppendVertex(new Vector3d(x1, 0, 0));
            int p2 = m.AppendVertex(new Vector3d(x1, -1, 1)), p3 = m.AppendVertex(new Vector3d(x0, -1, 1));
            int p4 = m.AppendVertex(new Vector3d(x1, 0, -1)), p5 = m.AppendVertex(new Vector3d(x0, 0, -1));
            m.AppendTriangle(p0, p2, p1); m.AppendTriangle(p0, p3, p2);
            m.AppendTriangle(p0, p4, p5); m.AppendTriangle(p0, p1, p4);
            m.AppendTriangle(p1, p2, p4); m.AppendTriangle(p0, p5, p3);
            m.AppendTriangle(p2, p5, p4); m.AppendTriangle(p2, p3, p5);
            return m;
        }

        static DMesh3 MakeFanBox(double x0, double x1, double y0, double y1, double z0, double z1, double cx, double cy)
        {
            var m = new DMesh3();
            int[] rT = { m.AppendVertex(new Vector3d(x0, y0, z1)), m.AppendVertex(new Vector3d(x1, y0, z1)),
                         m.AppendVertex(new Vector3d(x1, y1, z1)), m.AppendVertex(new Vector3d(x0, y1, z1)) };
            int[] rB = { m.AppendVertex(new Vector3d(x0, y0, z0)), m.AppendVertex(new Vector3d(x1, y0, z0)),
                         m.AppendVertex(new Vector3d(x1, y1, z0)), m.AppendVertex(new Vector3d(x0, y1, z0)) };
            int ct = m.AppendVertex(new Vector3d(cx, cy, z1)), cb = m.AppendVertex(new Vector3d(cx, cy, z0));
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(ct, rT[i], rT[j]); m.AppendTriangle(cb, rB[j], rB[i]);
                m.AppendTriangle(rB[i], rB[j], rT[j]); m.AppendTriangle(rB[i], rT[j], rT[i]);
            }
            return m;
        }

        static (DMesh3 a, DMesh3 b) Inputs()
        {
            DMesh3 a = MakeSplitTopBox(0, 4, -1, 0, 1, -1, 0);
            MeshEditor.Append(a, MakeWedge(0, 4));
            DMesh3 b = MakeFanBox(0.5, 3.5, -0.5, 0.75, -2, 0, 3.0, 0.25);
            return (a, b);
        }

        [Theory]
        [InlineData(false, true, false)]
        [InlineData(true, true, false)]
        [InlineData(true, false, false)]
        [InlineData(false, true, true)]
        [InlineData(true, true, true)]
        public void Union_IsClosedAndClean_InBothOrders(bool swap, bool linearCoplanar, bool safeRounding)
        {
            var (a, b) = Inputs();
            // (a is two closed solids that touch along an edge; each primitive alone is clean)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(MakeSplitTopBox(0, 4, -1, 0, 1, -1, 0), true));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(MakeWedge(0, 4), true));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
            var op = swap ? new ExactMeshBoolean(b, a, ExactMeshBoolean.Operations.Union) : new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            op.ArrangementLinearCoplanarPairs = linearCoplanar;
            op.SafeRounding = safeRounding;
            op.SimplifyFlatRegions = false;
            op.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
        }

        /// <summary> #3166: the legacy pair-based path (ArrangementLinearCoplanarPairs = false) left the same T-junction for (A, B): an edge shared by a third triangle (unwelded vertices at one position) was taken for a flat edge </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Union_LegacyPath_IsClosedAndClean(bool safeRounding)
        {
            var (a, b) = Inputs();
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { ArrangementLinearCoplanarPairs = false, SafeRounding = safeRounding, SimplifyFlatRegions = false };
            op.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
            Assert.True(op.Result.TriangleCount > 0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
        }

        [Fact]
        public void Union_Chained_WithoutOpenMeshes_Succeeds()
        {
            var (a, b) = Inputs();
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            op.Compute();
            var far = MakeFanBox(10, 11, 0, 1, 0, 1, 10.5, 0.5);
            var op2 = new ExactMeshBoolean(far, op.Result, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = false };
            op2.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op2.Status);
        }

        /// <summary> over all similarities the union is clean, and under the exact ones (scaling by 2^k) it has the same counts and the same corners, scaled </summary>
        [Fact]
        public void Union_IsCleanAndInvariant_OverAllSimilarities()
        {
            var (a0, b0) = Inputs();
            DMesh3 reference = null;
            foreach (var sim in Similarity.All()) {
                DMesh3 a = new DMesh3(a0), b = new DMesh3(b0);
                foreach (int v in a.VertexIndices()) a.SetVertex(v, sim.Apply(a.GetVertex(v)));
                foreach (int v in b.VertexIndices()) b.SetVertex(v, sim.Apply(b.GetVertex(v)));
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { SimplifyFlatRegions = false };
                op.Compute();
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
                if (sim.Name == "identity")
                    reference = op.Result;
                else if (reference != null && sim.IsExact) {
                    Assert.Equal(reference.VertexCount, op.Result.VertexCount);
                    Assert.Equal(reference.TriangleCount, op.Result.TriangleCount);
                    foreach (int v in reference.VertexIndices())
                        Assert.Equal(sim.Apply(reference.GetVertex(v)), op.Result.GetVertex(v));
                }
            }
        }
    }
}
