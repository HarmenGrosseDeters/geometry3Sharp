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
            new GriddedRectGenerator { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();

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

            // 2. Closed sphere with a valid trim still succeeds and yields a valid single-loop open mesh.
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
