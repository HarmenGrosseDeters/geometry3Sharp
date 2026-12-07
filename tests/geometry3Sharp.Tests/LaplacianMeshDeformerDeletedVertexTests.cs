using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, determinism, and mutant-killing tests for R53 (LaplacianMeshDeformer constraint on a deleted vertex).
    /// </summary>
    public class LaplacianMeshDeformerDeletedVertexTests
    {
        static (DMesh3 mesh, int deletedVid) GridWithDeletedInteriorVertex(int n = 5)
        {
            DMesh3 mesh = new GriddedRectGenerator { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();
            int v = mesh.VertexIndices().First(x => !mesh.IsBoundaryVertex(x) && mesh.FindEdge(0, x) < 0);
            Assert.Equal(MeshResult.Ok, mesh.RemoveVertex(v, true, false));
            Assert.False(mesh.IsVertex(v));
            Assert.True(mesh.IsVertex(0));
            Assert.True(mesh.GetVtxEdgeCount(0) > 0);
            return (mesh, v);
        }

        [Fact]
        public void ConstraintOnDeletedVertex_DoesNotMoveVertex0OrWriteDeletedResultSlot()
        {
            var (baseMesh, deletedVid) = GridWithDeletedInteriorVertex(5);
            Vector3d v0Orig = baseMesh.GetVertex(0);

            // Reference solve without any constraint on deletedVid
            DMesh3 refMesh = new DMesh3(baseMesh);
            var refDef = new LaplacianMeshDeformer(refMesh);
            foreach (int b in refMesh.VertexIndices())
                refDef.SetConstraint(b, refMesh.GetVertex(b), 1.0, false);
            Assert.True(refDef.SolveAndUpdateMesh());

            // 1. SolveAndUpdateMesh (SolveMultipleCG path) with PostFix = true on deleted vertex
            DMesh3 mCg = new DMesh3(baseMesh);
            var defCg = new LaplacianMeshDeformer(mCg);
            foreach (int b in mCg.VertexIndices())
                defCg.SetConstraint(b, mCg.GetVertex(b), 1.0, false);
            defCg.SetConstraint(deletedVid, new Vector3d(9, 9, 9), 1.0, true);
            Vector3d[] resCg = new Vector3d[mCg.MaxVertexID];
            Assert.True(defCg.SolveMultipleCG(resCg));
            Assert.Equal(Vector3d.Zero, resCg[deletedVid]); // kills removing ToIndex[vid] >= 0 in SolveMultipleCG post-fix
            Assert.True(resCg[0].Distance(v0Orig) < 1e-12);
            foreach (int vid in mCg.VertexIndices())
                Assert.Equal(refMesh.GetVertex(vid), resCg[vid]);

            // 2. SolveMultipleRHS path with PostFix = true on deleted vertex
            DMesh3 mRhs = new DMesh3(baseMesh);
            var defRhs = new LaplacianMeshDeformer(mRhs);
            foreach (int b in mRhs.VertexIndices())
                defRhs.SetConstraint(b, mRhs.GetVertex(b), 1.0, false);
            defRhs.SetConstraint(deletedVid, new Vector3d(9, 9, 9), 1.0, true);
            Vector3d[] resRhs = new Vector3d[mRhs.MaxVertexID];
            Assert.True(defRhs.SolveMultipleRHS(resRhs));
            Assert.Equal(Vector3d.Zero, resRhs[deletedVid]); // kills removing ToIndex[vid] >= 0 in SolveMultipleRHS post-fix
            Assert.True(resRhs[0].Distance(v0Orig) < 1e-12);

            // 3. SolveAndUpdateMesh directly with soft (PostFix = false) constraint on deleted vertex
            DMesh3 mSoft = new DMesh3(baseMesh);
            var defSoft = new LaplacianMeshDeformer(mSoft);
            foreach (int b in mSoft.VertexIndices())
                defSoft.SetConstraint(b, mSoft.GetVertex(b), 1.0, false);
            defSoft.SetConstraint(deletedVid, new Vector3d(9, 9, 9), 100.0, false);
            Assert.True(defSoft.SolveAndUpdateMesh());
            Assert.True(mSoft.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal("", Invariance.Difference(refMesh, mSoft));

            // 4. Moved soft and PostFix constraints on vertex 0 (ToIndex[0] == 0) in BOTH CG and RHS paths:
            //    kills mutating i < 0 -> i <= 0 in UpdateForSolve and ToIndex[vid] >= 0 -> > 0 in post-fix loops.
            Vector3d v0Target = v0Orig + new Vector3d(0, 0, 2.0);
            DMesh3 mMoveSoft = new DMesh3(baseMesh);
            var defMoveSoft = new LaplacianMeshDeformer(mMoveSoft);
            foreach (int b in mMoveSoft.VertexIndices())
                defMoveSoft.SetConstraint(b, b == 0 ? v0Target : mMoveSoft.GetVertex(b), b == 0 ? 10.0 : 1.0, false);
            defMoveSoft.SetConstraint(deletedVid, new Vector3d(9, 9, 9), 10.0, false);
            Assert.True(defMoveSoft.SolveAndUpdateMesh());
            Assert.True(mMoveSoft.GetVertex(0).z > v0Orig.z + 1.0, "soft constraint on vertex 0 must take effect");

            Vector3d v0PostFixTarget = v0Orig + new Vector3d(0, 0, 3.0);
            DMesh3 mPostCg = new DMesh3(baseMesh);
            var defPostCg = new LaplacianMeshDeformer(mPostCg);
            foreach (int b in mPostCg.VertexIndices())
                defPostCg.SetConstraint(b, b == 0 ? v0PostFixTarget : mPostCg.GetVertex(b), 1.0, b == 0);
            defPostCg.SetConstraint(deletedVid, new Vector3d(9, 9, 9), 1.0, true);
            Vector3d[] postCg = new Vector3d[mPostCg.MaxVertexID];
            Assert.True(defPostCg.SolveMultipleCG(postCg));
            Assert.Equal(v0PostFixTarget, postCg[0]);
            Assert.Equal(Vector3d.Zero, postCg[deletedVid]);

            DMesh3 mPostRhs = new DMesh3(baseMesh);
            var defPostRhs = new LaplacianMeshDeformer(mPostRhs);
            foreach (int b in mPostRhs.VertexIndices())
                defPostRhs.SetConstraint(b, b == 0 ? v0PostFixTarget : mPostRhs.GetVertex(b), 1.0, b == 0);
            defPostRhs.SetConstraint(deletedVid, new Vector3d(9, 9, 9), 1.0, true);
            Vector3d[] postRhs = new Vector3d[mPostRhs.MaxVertexID];
            Assert.True(defPostRhs.SolveMultipleRHS(postRhs));
            Assert.Equal(v0PostFixTarget, postRhs[0]);
            Assert.Equal(Vector3d.Zero, postRhs[deletedVid]);

            // 5. Reuse: update constraints and re-solve on same deformer matches a fresh instance bit-for-bit.
            defMoveSoft.ClearConstraints();
            foreach (int b in mMoveSoft.VertexIndices())
                defMoveSoft.SetConstraint(b, b == 0 ? v0PostFixTarget : baseMesh.GetVertex(b), 1.0, b == 0);
            defMoveSoft.SetConstraint(deletedVid, new Vector3d(7, 7, 7), 1.0, true);
            Vector3d[] reusedRes = new Vector3d[baseMesh.MaxVertexID];
            Assert.True(defMoveSoft.SolveMultipleCG(reusedRes));
            Assert.Equal(postCg, reusedRes);
        }

        [Fact]
        public void OutOfRangeConstraintId_StillThrowsIndexOutOfRangeException()
        {
            var (mesh, _) = GridWithDeletedInteriorVertex(5);
            var def = new LaplacianMeshDeformer(mesh);
            def.SetConstraint(-1, Vector3d.Zero, 1.0, false);
            Assert.Throws<IndexOutOfRangeException>(() => def.SolveAndUpdateMesh());
        }

        [Fact]
        public void ParallelDeterminism_RepeatedSolvesWithDeletedConstraintAreBitIdentical()
        {
            var (baseMesh, deletedVid) = GridWithDeletedInteriorVertex(5);
            DMesh3 a = new DMesh3(baseMesh);
            DMesh3 b = new DMesh3(baseMesh);
            foreach (DMesh3 m in new[] { a, b }) {
                var def = new LaplacianMeshDeformer(m);
                foreach (int v in m.VertexIndices()) {
                    if (m.IsBoundaryVertex(v))
                        def.SetConstraint(v, m.GetVertex(v) + new Vector3d(0, 0, 0.25), 2.0, false);
                }
                def.SetConstraint(deletedVid, new Vector3d(50, 50, 50), 10.0, true);
                Assert.True(def.SolveAndUpdateMesh());
            }
            Assert.Equal("", Invariance.Difference(a, b));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_DeletedConstraintIgnoredAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            var (baseMesh, deletedVid) = GridWithDeletedInteriorVertex(5);

            DMesh3 refMesh = new DMesh3(baseMesh);
            var refDef = new LaplacianMeshDeformer(refMesh);
            foreach (int v in refMesh.VertexIndices())
                refDef.SetConstraint(v, refMesh.GetVertex(v), 1.0, false);
            refDef.SetConstraint(deletedVid, new Vector3d(9, 9, 9), 5.0, true);
            Assert.True(refDef.SolveAndUpdateMesh());

            DMesh3 moved = Invariance.Transformed(baseMesh, s);
            var def = new LaplacianMeshDeformer(moved);
            foreach (int v in moved.VertexIndices())
                def.SetConstraint(v, moved.GetVertex(v), 1.0, false);
            def.SetConstraint(deletedVid, s.Apply(new Vector3d(9, 9, 9)), 5.0, true);
            Assert.True(def.SolveAndUpdateMesh());
            Assert.True(moved.CheckValidity(false, FailMode.ReturnOnly));
            foreach (int v in moved.VertexIndices())
                Assert.True(moved.GetVertex(v).IsFinite);

            double tol = 1e-6 * s.Scale + 32 * s.Scale * s.Resolution(3);
            Assert.True(moved.GetVertex(0).Distance(s.Apply(baseMesh.GetVertex(0))) <= tol, name);

            if (s.IsExact) {
                DMesh3 back = Invariance.MappedBack(moved, s);
                Assert.Equal("", Invariance.Difference(refMesh, back));
            }
        }
    }
}
