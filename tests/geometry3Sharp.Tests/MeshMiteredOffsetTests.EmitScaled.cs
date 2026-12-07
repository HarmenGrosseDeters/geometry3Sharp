// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for ConvexPolyhedron.EmitScaled silently dropping triangles when two faces
    /// share >= 3 vertices and collide on an internal fan diagonal (seed 1013515, #2355).
    /// </summary>
    public class MeshMiteredOffsetTests_EmitScaled
    {
        /// <summary>
        /// Builds a 5-face closed convex polyhedron (edgeBalance == 0, 10 expected triangles) whose
        /// face[0] and face[3] share 3 vertices and fan-triangulate across the same internal diagonal,
        /// hitting DMesh3.NonManifoldID in EmitScaled when AppendTriangle's return value is ignored.
        /// </summary>
        static MeshMiteredOffset.ConvexPolyhedron BuildSharedDiagonalPolyhedron()
        {
            var poly = MeshMiteredOffset.ConvexPolyhedron.CreateBox(1.0);
            Assert.True(poly.Clip(new Vector3d(1, 1, 0).Normalized, 1.0 / Math.Sqrt(2), 1e-12));
            Assert.True(poly.Clip(new Vector3d(1, 2, 0).Normalized, (2.0 - 1e-13) / Math.Sqrt(5), 1e-15));
            Assert.True(poly.Clip(new Vector3d(1, 1, 1).Normalized, 0.0, 1e-11));
            Assert.True(poly.Clip(new Vector3d(-1, 0, 0), 0.0, 1e-14));
            return poly;
        }

        static int ExpectedTriangleCount(MeshMiteredOffset.ConvexPolyhedron poly)
        {
            int count = 0;
            for (int fi = 0; fi < poly.Faces.Count; ++fi)
                count += poly.Faces[fi].Count - 2;
            return count;
        }

        [Fact]
        public void EmitScaled_SharedFanDiagonal_PreservesAllTrianglesAndWindingClosure()
        {
            var poly = BuildSharedDiagonalPolyhedron();
            int expectedTris = ExpectedTriangleCount(poly);
            Assert.Equal(10, expectedTris);

            var dst = new DMesh3();
            Assert.True(poly.EmitScaled(dst, Vector3d.Zero, 1.0, 1e-12));
            Assert.Equal(expectedTris, dst.TriangleCount);
            Assert.True(ExactMeshBoolean.IsWindingClosed(dst), "EmitScaled must emit a winding-closed 2-cycle");
            foreach (int vid in dst.VertexIndices())
                Assert.True(dst.GetVertex(vid).IsFinite);

            // Handing the emitted polyhedron to ExactMeshBoolean must succeed cleanly (not OpenInput).
            var op = new ExactMeshBoolean(dst, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true,
                AllowOpenMeshes = false
            };
            Assert.True(op.Compute(), "ExactMeshBoolean failed: " + op.Status + ": " + op.Error);
            Assert.NotNull(op.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            Assert.True(Invariance.Volume(op.Result) > 0.1, "expected positive solid volume");
        }

        [Fact]
        public void EmitScaled_SharedFanDiagonal_PowerOfTwoScaleAndOriginInvariance()
        {
            var basePoly = BuildSharedDiagonalPolyhedron();
            int expectedTris = ExpectedTriangleCount(basePoly);
            var baseMesh = new DMesh3();
            Assert.True(basePoly.EmitScaled(baseMesh, Vector3d.Zero, 1.0, 1e-12));

            foreach (int exp in new[] { -10, 10 }) {
                double scale = ExactPoint3.ScaleB(1.0, exp);
                double invScale = ExactPoint3.ScaleB(1.0, -exp);
                var poly = BuildSharedDiagonalPolyhedron();
                var scaled = new DMesh3();
                Assert.True(poly.EmitScaled(scaled, Vector3d.Zero, scale, 1e-12));
                Assert.Equal(expectedTris, scaled.TriangleCount);
                Assert.True(ExactMeshBoolean.IsWindingClosed(scaled));

                // Scaling back by 2^-exp must match bit for bit in both coordinates and topology.
                Assert.Equal(baseMesh.VertexCount, scaled.VertexCount);
                Assert.Equal(baseMesh.TriangleCount, scaled.TriangleCount);
                foreach (int vid in scaled.VertexIndices()) {
                    Vector3d back = scaled.GetVertex(vid) * invScale;
                    Assert.Equal(baseMesh.GetVertex(vid), back);
                }
                foreach (int tid in scaled.TriangleIndices())
                    Assert.Equal(baseMesh.GetTriangle(tid), scaled.GetTriangle(tid));
            }

            // UTM-like origin offset still produces a clean, winding-closed polyhedron.
            var utmPoly = BuildSharedDiagonalPolyhedron();
            var utmMesh = new DMesh3();
            Vector3d utmOrigin = new Vector3d(632000.0, 5712000.0, 114.0);
            Assert.True(utmPoly.EmitScaled(utmMesh, utmOrigin, 1.0, 1e-12));
            Assert.Equal(expectedTris, utmMesh.TriangleCount);
            Assert.True(ExactMeshBoolean.IsWindingClosed(utmMesh));
            var utmOp = new ExactMeshBoolean(utmMesh, new DMesh3(), ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true,
                AllowOpenMeshes = false
            };
            Assert.True(utmOp.Compute(), utmOp.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(utmOp.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void EmitScaled_SharedFanDiagonal_DeterminismAndReuse()
        {
            var a = new DMesh3();
            var b = new DMesh3();
            var poly = BuildSharedDiagonalPolyhedron();
            Assert.True(poly.EmitScaled(a, Vector3d.Zero, 1.0, 1e-12));
            Assert.True(poly.EmitScaled(b, Vector3d.Zero, 1.0, 1e-12));
            Assert.Equal(ExpectedTriangleCount(poly), a.TriangleCount);
            Assert.Equal("", Invariance.Difference(a, b));
        }
    }
}
