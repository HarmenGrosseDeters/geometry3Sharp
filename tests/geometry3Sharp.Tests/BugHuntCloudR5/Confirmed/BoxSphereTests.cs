using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.BoxSphere
{
    /// <summary> TrivialBox3Generator, GridBox3Generator, Sphere3Generator_NormalizedCube </summary>
    [Trait("BugHunt", "Confirmed")]
    public class BoxSphereTests
    {
        // signed volume of the triangles, measured from p
        static double Volume(DMesh3 m, Vector3d p)
        {
            double vol = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a) - p, b = m.GetVertex(t.b) - p, c = m.GetVertex(t.c) - p;
                vol += a.Dot(b.Cross(c)) / 6;
            }
            return vol;
        }

        /// <summary>
        /// Box with half-extents (2, 0.5, 1) turned about z by the 3-4-5 angle: volume 4 * 1 * 2 = 8. The corners (2, -0.5) and (2, 0.5)
        /// go to (1.9, 0.8) and (1.3, 1.6): same signs in world axes, so the generator takes them for one corner.
        /// </summary>
        [Fact]
        public void GridBox_TurnedBox_KeepsAllCornersAndVolume()
        {
            Vector3d ax = new Vector3d(0.8, 0.6, 0), ay = new Vector3d(-0.6, 0.8, 0), az = new Vector3d(0, 0, 1);
            var gen = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, ax, ay, az, new Vector3d(2, 0.5, 1)),
                EdgeVertices = 3
            };
            DMesh3 m = gen.Generate().MakeDMesh();
            double vol = Volume(m, Vector3d.Zero);
            // 6 faces * 2 * (3-1)^2 triangles
            Assert.True(m.TriangleCount == 48 && Math.Abs(vol - 8) < 1e-9,
                "triangles " + m.TriangleCount + " (expected 48), volume " + vol + " (expected 8)");
        }

        /// <summary> A sphere at Box.Center: the box given by its center only (half-extents 0). Every vertex must be at distance Radius. </summary>
        [Fact]
        public void Sphere_BoxGivenByCenterOnly_VerticesLieOnSphere()
        {
            Vector3d c = new Vector3d(1, 2, 3);
            var gen = new Sphere3Generator_NormalizedCube {
                Box = new Box3d(c), Radius = 2, EdgeVertices = 4, NoSharedVertices = true
            };
            try {
                gen.Generate();
            } catch (ArgumentException) { return; }      // refusing a box without extent is fine as well
            for (int i = 0; i < gen.vertices.Count; ++i) {
                double d = (gen.vertices[i] - c).Length;
                Assert.True(Math.Abs(d - 2) < 1e-9, "vertex " + i + " at distance " + d + " from the center (expected 2)");
            }
        }

        /// <summary>
        /// Flat box x in [99, 101], y in [-1, 1], z = 0: no vertex may lie outside it. The array has room for 56 vertices, only 20 are
        /// written, the other 36 stay at (0, 0, 0) and become vertices of the mesh.
        /// </summary>
        [Fact]
        public void GridBox_FlatBox_HasNoVerticesOutsideTheBox()
        {
            var gen = new GridBox3Generator {
                Box = new Box3d(new Vector3d(100, 0, 0), new Vector3d(1, 1, 0)), EdgeVertices = 4
            };
            DMesh3 m = gen.Generate().MakeDMesh();
            int outside = 0;
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                if (Math.Abs(v.x - 100) > 1 + 1e-9 || Math.Abs(v.y) > 1 + 1e-9 || Math.Abs(v.z) > 1e-9)
                    outside++;
            }
            Assert.True(outside == 0, outside + " of " + m.VertexCount + " vertices lie outside the box");
        }

        /// <summary>
        /// Convex box around (10, 0, 0): an outward normal n at v has n.(v - center) above 0. The code normalizes v instead of v - center,
        /// eg at (9, -1, 0): n = (0.994, -0.110, 0), which points into the box.
        /// </summary>
        [Fact]
        public void GridBox_ShiftedBox_EdgeNormalsPointOutward()
        {
            Vector3d c = new Vector3d(10, 0, 0);
            var gen = new GridBox3Generator { Box = new Box3d(c, Vector3d.One), EdgeVertices = 3 };
            gen.Generate();
            int inward = 0;
            for (int i = 0; i < gen.vertices.Count; ++i) {
                Vector3d n = gen.normals[i];
                if (n.Dot(gen.vertices[i] - c) <= 0.1)
                    inward++;
            }
            Assert.True(inward == 0, inward + " of " + gen.vertices.Count + " vertex normals do not point out of the box");
        }
    }
}
