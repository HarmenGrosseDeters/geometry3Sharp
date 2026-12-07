using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R58 (RegionOperator/RegionRemesher.BackPropropagate aborted reinsert and MeshTrimLoop.Trim failure after partial edits).
    /// </summary>
    public class PartialEditRollbackTests
    {
        static DMesh3 TwoTrianglePillow(Func<Vector3d, Vector3d> map)
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(map(Vector3d.Zero));
            mesh.AppendVertex(map(Vector3d.AxisX));
            mesh.AppendVertex(map(Vector3d.AxisY));
            int t0 = mesh.AppendTriangle(0, 1, 2);
            int t1 = mesh.AppendTriangle(0, 2, 1);
            Assert.Equal(0, t0);
            Assert.Equal(1, t1);
            return mesh;
        }

        static DMesh3 Grid(int n) =>
            new GriddedRectGenerator { Width = 1, Height = 1, EdgeVertices = n }.Generate().MakeDMesh();

        static DCurve3 CircleXZ(double radius, int count, Func<Vector3d, Vector3d> map)
        {
            var line = new DCurve3 { Closed = true };
            for (int k = 0; k < count; ++k) {
                double a = k * MathUtil.TwoPI / count;
                line.AppendVertex(map(new Vector3d(radius * Math.Cos(a), 0, radius * Math.Sin(a))));
            }
            return line;
        }

        [Fact]
        public void RegionOperator_AbortedReinsert_DoesNotPolluteCurrentBaseTrianglesOrSubToBaseMap()
        {
            DMesh3 mesh = TwoTrianglePillow(p => p);
            var op = new RegionOperator(mesh, new[] { 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            bool ok = op.BackPropropagate(false);
            Assert.False(ok);
            Assert.Empty(op.CurrentBaseTriangles);
            Assert.DoesNotContain(0, op.CurrentBaseTriangles);
            Assert.Equal(DMesh3.InvalidID, op.ReinsertSubToBaseMapT[0]);
            Assert.True(mesh.IsTriangle(0));

            // A second BackPropropagate must NOT delete unrelated triangle 0.
            Assert.False(op.BackPropropagate(false));
            Assert.True(mesh.IsTriangle(0));
            Assert.Equal(1, mesh.TriangleCount);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void RegionRemesher_AbortedReinsert_DoesNotPolluteCurrentBaseTriangles()
        {
            DMesh3 mesh = TwoTrianglePillow(p => p);
            var remesh = new RegionRemesher(mesh, new[] { 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            bool ok = remesh.BackPropropagate(false);
            Assert.False(ok);
            Assert.Empty(remesh.CurrentBaseTriangles);
            Assert.DoesNotContain(0, remesh.CurrentBaseTriangles);
            Assert.True(mesh.IsTriangle(0));

            Assert.False(remesh.BackPropropagate(false));
            Assert.True(mesh.IsTriangle(0));
            Assert.Equal(1, mesh.TriangleCount);
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        static DMesh3 ThreeTrianglePartialAbortMesh()
        {
            // t0 = (0,1,2) outside region; region = {t2=(3,4,5), t1=(0,2,1)}.
            // On reinsert, submesh tri 0 (t2) inserts cleanly while submesh tri 1 (t1) duplicates t0 and aborts.
            var mesh = new DMesh3();
            mesh.AppendVertex(Vector3d.Zero);
            mesh.AppendVertex(Vector3d.AxisX);
            mesh.AppendVertex(Vector3d.AxisY);
            mesh.AppendVertex(new Vector3d(2, 0, 0));
            mesh.AppendVertex(new Vector3d(3, 0, 0));
            mesh.AppendVertex(new Vector3d(2, 1, 0));
            int t0 = mesh.AppendTriangle(0, 1, 2);
            int t1 = mesh.AppendTriangle(0, 2, 1);
            int t2 = mesh.AppendTriangle(3, 4, 5);
            Assert.Equal(0, t0);
            Assert.Equal(1, t1);
            Assert.Equal(2, t2);
            return mesh;
        }

        [Fact]
        public void RegionOperatorAndRemesher_PartialReinsertAbort_TrackOnlyInsertedTriangles()
        {
            // Kills replacing the !bOK filter loop with Array.Empty<int>() in both RegionOperator and RegionRemesher.
            DMesh3 mOp = ThreeTrianglePartialAbortMesh();
            var op = new RegionOperator(mOp, new[] { 2, 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(op.BackPropropagate(false));
            Assert.Single(op.CurrentBaseTriangles);
            int insertedOp = op.CurrentBaseTriangles[0];
            Assert.NotEqual(0, insertedOp);
            Assert.True(mOp.IsTriangle(0));
            Assert.True(mOp.IsTriangle(insertedOp));
            Assert.Equal(insertedOp, op.ReinsertSubToBaseMapT[0]);
            Assert.Equal(DMesh3.InvalidID, op.ReinsertSubToBaseMapT[1]);
            // Second BackPropropagate removes insertedOp and re-attempts cleanly without deleting triangle 0.
            Assert.False(op.BackPropropagate(false));
            Assert.True(mOp.IsTriangle(0));
            Assert.Equal(2, mOp.TriangleCount);
            Assert.True(mOp.CheckValidity(false, FailMode.ReturnOnly));

            DMesh3 mRem = ThreeTrianglePartialAbortMesh();
            var remesh = new RegionRemesher(mRem, new[] { 2, 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(remesh.BackPropropagate(false));
            Assert.Single(remesh.CurrentBaseTriangles);
            int insertedRem = remesh.CurrentBaseTriangles[0];
            Assert.NotEqual(0, insertedRem);
            Assert.True(mRem.IsTriangle(0));
            Assert.True(mRem.IsTriangle(insertedRem));
            Assert.False(remesh.BackPropropagate(false));
            Assert.True(mRem.IsTriangle(0));
            Assert.Equal(2, mRem.TriangleCount);
            Assert.True(mRem.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void MeshTrimLoop_OpenMeshAndEmptyRemainderFailure_LeaveMeshBitIdentical()
        {
            // 1. Open grid: cutting an interior circle produces 2 boundary loops -> Trim returns false and leaves Mesh untouched.
            DMesh3 grid = Grid(9);
            DMesh3 snapshot = new DMesh3(grid);
            DCurve3 loop = CircleXZ(0.2, 16, p => p);

            var trim = new MeshTrimLoop(grid, loop, Vector3d.Zero);
            Assert.False(trim.Trim());
            Assert.Equal("", Invariance.Difference(snapshot, grid));
            Assert.Equal(snapshot.TriangleCount, grid.TriangleCount);
            Assert.Equal(snapshot.VertexCount, grid.VertexCount);
            Assert.True(grid.CheckValidity(false, FailMode.ReturnOnly));
            // Repeated Trim() on the same instance after failure also returns false and keeps Mesh bit-identical.
            Assert.False(trim.Trim());
            Assert.Equal("", Invariance.Difference(snapshot, grid));

            // 2. Empty remainder (loops.Count == 0): tiny collapsed trim curve does not enclose a cap, so flood fill
            //    selects the whole closed sphere. Master deleted all triangles and threw ArgumentOutOfRangeException;
            //    now Trim returns false and leaves the sphere bit-identical (kills reverting loops.Count != 1 / == 1).
            DMesh3 emptySphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 8 }.Generate().MakeDMesh();
            DMesh3 emptySnap = new DMesh3(emptySphere);
            var tinyLoop = new DCurve3(new[] {
                new Vector3d(0, 1.0, 0),
                new Vector3d(1e-4, 1.0, 0),
                new Vector3d(0, 1.0, 1e-4)
            }, true);
            var emptyTrim = new MeshTrimLoop(emptySphere, tinyLoop, new Vector3d(0, -1.0, 0));
            Assert.False(emptyTrim.Trim());
            Assert.Equal("", Invariance.Difference(emptySnap, emptySphere));
            Assert.Equal(emptySnap.TriangleCount, emptySphere.TriangleCount);
            Assert.True(emptySphere.CheckValidity(false, FailMode.ReturnOnly));

            // 3. Closed sphere with a valid trim still succeeds and yields a valid single-loop open mesh.
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 12 }.Generate().MakeDMesh();
            double y0 = 0.5, ring = Math.Sqrt(0.75);
            var pts = new List<Vector3d>();
            for (int k = 0; k < 32; ++k) {
                double a = k * MathUtil.TwoPI / 32;
                pts.Add(new Vector3d(ring * Math.Cos(a), y0, ring * Math.Sin(a)));
            }
            var sphereTrim = new MeshTrimLoop(sphere, new DCurve3(pts, true), new Vector3d(0, 1.0, 0));
            Assert.True(sphereTrim.Trim());
            Assert.True(sphere.CheckValidity(false, FailMode.ReturnOnly));
            var loops = new MeshBoundaryLoops(sphere);
            Assert.True(loops.Compute());
            Assert.Equal(1, loops.Count);
            foreach (int v in sphere.VertexIndices())
                Assert.True(sphere.GetVertex(v).IsFinite);

            // 4. Two-component closed mesh (large sphere + small sphere): exercises the fallback probe path
            //    (readonly single-component check returns false). Trimming the smaller sphere leaves the larger
            //    closed sphere as LargestByCount (0 loops) -> returns false leaving both spheres bit-identical.
            DMesh3 twoSpheres = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 smallSphere = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(smallSphere, new Vector3d(5, 0, 0));
            MeshEditor.Append(twoSpheres, smallSphere);
            DMesh3 twoSnap = new DMesh3(twoSpheres);
            var smallLoopPts = new List<Vector3d>();
            double sy0 = 0.25, sring = Math.Sqrt(0.25 - sy0 * sy0);
            for (int k = 0; k < 16; ++k) {
                double a = k * MathUtil.TwoPI / 16;
                smallLoopPts.Add(new Vector3d(5.0 + sring * Math.Cos(a), sy0, sring * Math.Sin(a)));
            }
            var smallTrim = new MeshTrimLoop(twoSpheres, new DCurve3(smallLoopPts, true), new Vector3d(5.0, 0.5, 0));
            Assert.False(smallTrim.Trim());
            Assert.Equal("", Invariance.Difference(twoSnap, twoSpheres));
            Assert.Equal(twoSnap.TriangleCount, twoSpheres.TriangleCount);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_AbortedBackPropropagateAndFailedTrim_KeepMeshIntact(string name)
        {
            Similarity s = Similarity.ByName(name);

            // RegionOperator aborted reinsert
            DMesh3 pillow = TwoTrianglePillow(s.Apply);
            var op = new RegionOperator(pillow, new[] { 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(op.BackPropropagate(false));
            Assert.Empty(op.CurrentBaseTriangles);
            Assert.True(pillow.IsTriangle(0));

            // RegionRemesher aborted reinsert
            DMesh3 pillowR = TwoTrianglePillow(s.Apply);
            var remesh = new RegionRemesher(pillowR, new[] { 1 }) {
                ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.AssertAbort
            };
            Assert.False(remesh.BackPropropagate(false));
            Assert.Empty(remesh.CurrentBaseTriangles);
            Assert.True(pillowR.IsTriangle(0));

            // MeshTrimLoop failed open-grid trim leaves mesh bit-identical
            DMesh3 grid = Invariance.Transformed(Grid(9), s);
            DMesh3 snap = new DMesh3(grid);
            DCurve3 loop = CircleXZ(0.2, 16, s.Apply);
            var trim = new MeshTrimLoop(grid, loop, s.Apply(Vector3d.Zero));
            Assert.False(trim.Trim());
            Assert.Equal("", Invariance.Difference(snap, grid));
            Assert.True(grid.CheckValidity(false, FailMode.ReturnOnly));
        }
    }
}
