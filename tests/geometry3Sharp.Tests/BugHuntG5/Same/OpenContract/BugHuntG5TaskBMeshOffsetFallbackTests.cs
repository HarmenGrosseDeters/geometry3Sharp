using System;
using BugHuntG5.CoreChecker;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Same.OpenContract
{
    public class BugHuntG5TaskBMeshOffsetFallbackTests
    {
        private static DMesh3 MakeBox(Vector3d center, Vector3d extents)
        {
            var gen = new TrivialBox3Generator
            {
                Box = new Box3d(center, extents),
                NoSharedVertices = false
            };
            gen.Generate();
            return gen.MakeDMesh();
        }

        private static DMesh3 Rotate90(DMesh3 src)
        {
            var m = new DMesh3(src, true);
            foreach (int vid in m.VertexIndices())
            {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(-v.y, v.z, -v.x));
            }
            return m;
        }

        private static DMesh3 InverseRotate90(DMesh3 src)
        {
            var m = new DMesh3(src, true);
            foreach (int vid in m.VertexIndices())
            {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(-v.z, -v.x, v.y));
            }
            return m;
        }

        private static RawMesh ToRawMesh(DMesh3 mesh)
        {
            int maxV = mesh.MaxVertexID;
            int[] map = new int[maxV];
            for (int i = 0; i < maxV; ++i) map[i] = -1;
            double[] verts = new double[mesh.VertexCount * 3];
            int vi = 0;
            foreach (int vid in mesh.VertexIndices())
            {
                map[vid] = vi;
                Vector3d p = mesh.GetVertex(vid);
                verts[vi * 3 + 0] = p.x;
                verts[vi * 3 + 1] = p.y;
                verts[vi * 3 + 2] = p.z;
                vi++;
            }
            int[] tris = new int[mesh.TriangleCount * 3];
            int ti = 0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i t = mesh.GetTriangle(tid);
                tris[ti * 3 + 0] = map[t.a];
                tris[ti * 3 + 1] = map[t.b];
                tris[ti * 3 + 2] = map[t.c];
                ti++;
            }
            return new RawMesh(verts, tris);
        }

        [Fact]
        public void MeshOffset_ThinWallHousingInset_FallbackToFinerCell_Rot90MatchesBaseCertified()
        {
            var outer = MakeBox(Vector3d.Zero, new Vector3d(1.0, 0.8, 0.7));
            var inner = MakeBox(Vector3d.Zero, new Vector3d(0.75, 0.55, 0.45));
            inner.ReverseOrientation();
            new MeshEditor(outer).AppendMesh(inner);
            var baseMesh = new DMesh3(outer, true);
            var rotMesh = Rotate90(baseMesh);

            var opBase = new MeshOffset(baseMesh, -0.12)
            {
                RefineUncertified = true,
                FallbackToFinerCell = true
            };
            Assert.True(opBase.Compute());
            Assert.Equal(MeshOffset.Status.Success, opBase.ResultStatus);
            Assert.True(opBase.BandCertified);
            Assert.True(opBase.SurfaceComplete);

            var opRot = new MeshOffset(rotMesh, -0.12)
            {
                RefineUncertified = true,
                FallbackToFinerCell = true
            };
            Assert.True(opRot.Compute());
            Assert.Equal(MeshOffset.Status.Success, opRot.ResultStatus);
            Assert.True(opRot.BandCertified);
            Assert.True(opRot.SurfaceComplete);

            RawMesh rawBase = ToRawMesh(opBase.Result);
            RawMesh rawRot = ToRawMesh(InverseRotate90(opRot.Result));
            double diag = rawBase.BoundingDiagonal();
            var tol = MethodTolerance.OffsetCertified(Math.Max(opBase.MissingBound, opRot.MissingBound) + opBase.BandDeviation + opRot.BandDeviation, diag);
            CheckVerdict verdict = IndependentChecker.CheckSolidsEqual("MeshOffset_ThinWallHousing_Rot90", rawBase, rawRot, tol, 1UL, checkComponentCount: true);
            Assert.True(verdict.Passed, verdict.Summary());
        }
    }
}
