using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Core
{
    public class BugHuntG5Topic5ConfirmedTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = new DMesh3();
            int v000 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v100 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v110 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v010 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v001 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v101 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v111 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v011 = m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(v000, v010, v110);
            m.AppendTriangle(v000, v110, v100);
            m.AppendTriangle(v001, v101, v111);
            m.AppendTriangle(v001, v111, v011);
            m.AppendTriangle(v000, v100, v101);
            m.AppendTriangle(v000, v101, v001);
            m.AppendTriangle(v110, v010, v011);
            m.AppendTriangle(v110, v011, v111);
            m.AppendTriangle(v000, v001, v011);
            m.AppendTriangle(v000, v011, v010);
            m.AppendTriangle(v100, v110, v111);
            m.AppendTriangle(v100, v111, v101);
            return m;
        }

        static double SignedVolume(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0)
                return 0.0;
            Vector3d c = m.CachedBounds.Center;
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), vid => m.GetVertex(vid) - c).x;
        }

        [Fact]
        public void MeshConvexDecomposition_PreventHullOverlap_DoesNotReturnSuccessWithOverlappingHulls()
        {
            Vector3d p0 = new Vector3d(-0.0910116110508411, -0.09508819096011578, -0.11770331401899004);
            Vector3d p1 = new Vector3d(0.37212213453539666, 0.3973556259508122, 0.18751480076722438);
            Vector3d p2 = new Vector3d(0.09212060380835324, 0.09963380402312653, 0.0029859467153894132);

            Vector3d a = p1 - p0;
            Vector3d b = p2 - p0;
            double ma = Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z)));
            double mb = Math.Max(Math.Abs(b.x), Math.Max(Math.Abs(b.y), Math.Abs(b.z)));
            Vector3d sa = a / ma;
            Vector3d sb = b / mb;
            Vector3d cr = sa.Cross(sb);
            Vector3d badN = cr / cr.Length;

            Vector3d exN = new Vector3d(0.3556521105054616, 0.22738921356721847, -0.9065350086159346);
            Vector3d ab = a.Normalized;
            Vector3d toP2 = b - b.Dot(ab) * ab;
            Vector3d inSide = -toP2.Normalized;

            double depth = 1.2;
            DMesh3 post = new DMesh3();
            post.AppendVertex(p0);
            post.AppendVertex(p1);
            post.AppendVertex(p1 + depth * inSide - 0.15 * exN);
            post.AppendVertex(p0 + depth * inSide - 0.15 * exN);
            post.AppendVertex(p0 - depth * exN);
            post.AppendVertex(p1 - depth * exN);
            post.AppendVertex(p1 + depth * inSide - depth * exN);
            post.AppendVertex(p0 + depth * inSide - depth * exN);
            post.AppendVertex(p2);

            post.AppendTriangle(0, 8, 3);
            post.AppendTriangle(8, 2, 3);
            post.AppendTriangle(8, 1, 2);
            post.AppendTriangle(0, 4, 8);
            post.AppendTriangle(8, 4, 5);
            post.AppendTriangle(8, 5, 1);
            post.AppendTriangle(4, 7, 6);
            post.AppendTriangle(4, 6, 5);
            post.AppendTriangle(3, 2, 6);
            post.AppendTriangle(3, 6, 7);
            post.AppendTriangle(0, 3, 7);
            post.AppendTriangle(0, 7, 4);
            post.AppendTriangle(1, 5, 6);
            post.AppendTriangle(1, 6, 2);
            if (SignedVolume(post) < 0.0)
                post.ReverseOrientation();

            Vector3d bz = badN.Normalized;
            Vector3d bx = Math.Abs(bz.x) < 0.8 ? Vector3d.AxisX : Vector3d.AxisY;
            bx = (bx - bx.Dot(bz) * bz).Normalized;
            Vector3d by = bz.Cross(bx).Normalized;

            double uMin = double.PositiveInfinity, uMax = double.NegativeInfinity, wMax = double.NegativeInfinity, tipV = 0.0;
            foreach (int vid in post.VertexIndices())
            {
                Vector3d r = post.GetVertex(vid) - p0;
                double uu = r.Dot(bx), vv = r.Dot(by), ww = r.Dot(bz);
                if (uu < uMin) uMin = uu;
                if (uu > uMax) uMax = uu;
                if (ww > wMax) { wMax = ww; tipV = vv; }
            }

            double vLo = tipV - 0.15, vHi = tipV + 0.15;
            double uLo = uMin - 0.35, uHi = uMax + 0.35;
            DMesh3 armL = MakeBox(uLo, vLo, 0.001, uMin - 0.01, vHi, wMax + 1.2);
            DMesh3 armR = MakeBox(uMax + 0.01, vLo, 0.001, uHi, vHi, wMax + 1.2);
            DMesh3 bridge = MakeBox(uLo, vLo, wMax + 0.01, uHi, vHi, wMax + 1.2);
            ExactMeshBoolean unionOp = new ExactMeshBoolean(new DMesh3[] { armL, armR, bridge }, ExactMeshBoolean.Operations.Union);
            Assert.True(unionOp.Compute());
            DMesh3 cBracket = unionOp.Result;
            foreach (int vid in cBracket.VertexIndices())
            {
                Vector3d p = cBracket.GetVertex(vid);
                cBracket.SetVertex(vid, p0 + p.x * bx + p.y * by + p.z * bz);
            }

            DMesh3 input = new DMesh3(post);
            MeshEditor.Append(input, cBracket);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true));

            MeshConvexDecomposition decomp = new MeshConvexDecomposition(input);
            bool ok = decomp.Compute();
            Assert.True(ok);
            Assert.Equal(ConvexDecompositionStatus.Success, decomp.Status);
            Assert.True(decomp.PreventHullOverlap);

            double maxOverlapVol = 0.0;
            double maxPenDepth = 0.0;
            for (int i = 0; i < decomp.Pieces.Count; ++i)
            {
                for (int j = i + 1; j < decomp.Pieces.Count; ++j)
                {
                    ExactMeshBoolean interOp = new ExactMeshBoolean(
                        decomp.Pieces[i].Hull, decomp.Pieces[j].Hull, ExactMeshBoolean.Operations.Intersection);
                    if (interOp.Compute() && interOp.Result != null && interOp.Result.TriangleCount > 0)
                    {
                        Vector3d c = interOp.Result.CachedBounds.Center;
                        Vector2d va = MeshMeasurements.VolumeArea(
                            interOp.Result, interOp.Result.TriangleIndices(), vid => interOp.Result.GetVertex(vid) - c);
                        if (va.x > maxOverlapVol) maxOverlapVol = va.x;
                        double pen = va.y > 0.0 ? 2.0 * va.x / va.y : 0.0;
                        if (pen > maxPenDepth) maxPenDepth = pen;
                    }
                }
            }

            Assert.True(
                maxPenDepth <= 1e-6 * decomp.ReferenceScale,
                string.Format("Expected disjoint convex hulls under PreventHullOverlap=true, got overlap volume {0:E4} and penetration depth {1:E4} (ReferenceScale={2:F4})",
                    maxOverlapVol, maxPenDepth, decomp.ReferenceScale));
        }

        [Fact]
        public void MeshWindingNumberGrid_NarrowBand_MatchesFullGridSideOnClosedMeshWithFlippedFace()
        {
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0);
            foreach (int tid in mesh.TriangleIndices())
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (a.x == 0.0 && b.x == 0.0 && c.x == 0.0)
                    mesh.ReverseTriOrientation(tid);
            }
            Quaterniond rot = Quaterniond.AxisAngleD(Vector3d.AxisZ, 12.0);
            foreach (int vid in mesh.VertexIndices())
                mesh.SetVertex(vid, rot * mesh.GetVertex(vid));

            DMeshAABBTree3 tree = new DMeshAABBTree3(mesh, true);
            MeshWindingNumberGrid narrowBand = new MeshWindingNumberGrid(mesh, tree, 0.1);
            narrowBand.Compute();

            MeshWindingNumberGrid fullGrid = new MeshWindingNumberGrid(mesh, tree, 0.1);
            fullGrid.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;
            fullGrid.Compute();

            Vector3i dims = fullGrid.Dimensions;
            int mismatches = 0;
            for (int k = 0; k < dims.z; ++k)
            {
                for (int j = 0; j < dims.y; ++j)
                {
                    for (int i = 0; i < dims.x; ++i)
                    {
                        float wf = fullGrid[i, j, k];
                        float wn = narrowBand[i, j, k];
                        int sf = wf < 0.5f ? -1 : (wf > 0.5f ? 1 : 0);
                        int sn = wn < 0.5f ? -1 : (wn > 0.5f ? 1 : 0);
                        if (sf != sn)
                            mismatches++;
                    }
                }
            }

            Assert.Equal(0, mismatches);
        }

        [Fact]
        public void MeshWindingNumberSolidify_DefaultGridMode_DoesNotTruncateExteriorBulgeOfClosedFlippedFaceMesh()
        {
            DMesh3 mesh = MakeBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0);
            foreach (int tid in mesh.TriangleIndices())
            {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                if (a.x == 0.0 && b.x == 0.0 && c.x == 0.0)
                    mesh.ReverseTriOrientation(tid);
            }

            DMeshAABBTree3 inTree = new DMeshAABBTree3(mesh, true);
            Vector3d probe = new Vector3d(-0.4, 1.0, 1.0);
            double inputWinding = inTree.WindingNumber(probe);
            Assert.True(inputWinding > 0.6);

            MeshWindingNumberSolidify solidify = new MeshWindingNumberSolidify(mesh);
            solidify.GridResolution = 64;
            bool ok = solidify.Compute();
            Assert.True(ok);
            Assert.Equal(string.Empty, solidify.ResultReason);

            DMeshAABBTree3 outTree = new DMeshAABBTree3(solidify.Result, true);
            double resultWinding = outTree.WindingNumber(probe);
            Assert.True(
                resultWinding > 0.5,
                string.Format("Point {0} has input winding {1:F4} > 0.5, but default solidify truncated at minX={2:F4} (result winding={3:F4})",
                    probe, inputWinding, solidify.Result.CachedBounds.Min.x, resultWinding));
        }

        [Fact]
        public void ExactMeshMinkowskiSum_DisjointInvertedComponent_RefusesWithInconsistentOrientation()
        {
            DMesh3 a = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMesh3 inverted = MakeBox(3.0, 0.0, 0.0, 3.8, 0.8, 0.8);
            inverted.ReverseOrientation();
            MeshEditor.Append(a, inverted);

            DMesh3 b = MakeBox(0.0, 0.0, 0.0, 0.5, 0.5, 0.5);

            ExactMeshMinkowskiSum op = new ExactMeshMinkowskiSum(a, b);
            bool ok = op.Compute();

            Assert.False(
                ok,
                string.Format("Expected InconsistentOrientation refusal for operand with disjoint inverted component, got Status={0}, RoundingClean={1}, ExactVolume={2:G8}",
                    op.Status, op.RoundingClean, op.ExactVolume));
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.InconsistentOrientation, op.Status);
        }
    }
}
