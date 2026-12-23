using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// (#2641) The offset of a rounded box with noise that was refused with one degenerate triangle left. Only the public API, in a file of its
    /// own, so that it also compiles against the library before the measured drift and fails there (MeshRoundingRepairMeasuredDriftTests has the rest)
    /// </summary>
    public class MeshMiteredOffsetRoundedBoxTests
    {
        [Fact]
        public void Outward_TrianglesInShuffledOrder_IsClean()
        {
            // a cube grid blended towards the sphere by 0.1 with noise 1e-3
            DMesh3 grid = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 6 }.Generate().MakeDMesh();
            var mesh = new DMesh3();
            var rng = new Random(2);
            foreach (int v in grid.VertexIndices()) {
                Vector3d p = grid.GetVertex(v);
                mesh.AppendVertex(Vector3d.Lerp(p, p.Normalized * Math.Sqrt(3), 0.1) + 1e-3 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
            }
            // its triangles shuffled and rotated: the refusal needs this order
            List<Index3i> tris = grid.TriangleIndices().Select(t => grid.GetTriangle(t)).ToList();
            rng = new Random(15839);
            for (int i = tris.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (tris[i], tris[j]) = (tris[j], tris[i]);
            }
            foreach (Index3i f in tris) {
                int k = rng.Next(3);
                mesh.AppendTriangle(f[k], f[(k + 1) % 3], f[(k + 2) % 3]);
            }

            double d = 0.005 * mesh.CachedBounds.DiagonalLength;
            var op = new MeshMiteredOffset {
                Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MiterLimit = 4, CanonicalInputOrderEnabled = false
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            // no vertex of the result is nearer than d
            var tree = new DMeshAABBTree3(mesh, true);
            foreach (Vector3d v in op.Result.Vertices()) {
                Assert.True(tree.FindNearestTriangle(v, out double dSqr) != DMesh3.InvalidID);
                Assert.True(Math.Sqrt(dSqr) >= 0.999 * d);
            }
        }
    }
}
