using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.CylinderB
{
    [Trait("BugHunt", "Confirmed")]
    public class CylinderBTests
    {
        static MeshGenerator.CircularSection Section(float radius, float y)
        {
            return new MeshGenerator.CircularSection(radius, y);
        }

        // signed volume of the generated triangles (positive: counter-clockwise seen from outside)
        static double SignedVolume(MeshGenerator gen)
        {
            double sum = 0;
            for (int i = 0; i < gen.triangles.Count; ++i) {
                Index3i t = gen.triangles[i];
                Vector3d a = gen.vertices[t.a], b = gen.vertices[t.b], c = gen.vertices[t.c];
                sum += a.Dot(b.Cross(c)) / 6;
            }
            return sum;
        }

        // Radius 1 up to y = 1, then a flat ring out to radius 2, then radius 2: the ring faces down, its normal is (0,-1,0).
        // The code gives it the radial (cos a, 0, sin a), although its vertices are duplicated for sharp edges.
        [Fact]
        public void GeneralizedCylinder_FlatStepHasVerticalNormals()
        {
            const int n = 8;
            var gen = new VerticalGeneralizedCylinderGenerator() {
                Sections = new MeshGenerator.CircularSection[] { Section(1, 0), Section(1, 1), Section(2, 1), Section(2, 2) },
                Slices = n, NoSharedVertices = true
            };
            gen.Generate();
            int found = 0;
            for (int i = 0; i < gen.triangles.Count; ++i) {
                Index3i t = gen.triangles[i];
                if (gen.vertices[t.a].y != 1 || gen.vertices[t.b].y != 1 || gen.vertices[t.c].y != 1)
                    continue;
                found++;
                foreach (int v in new int[] { t.a, t.b, t.c }) {
                    Vector3d normal = (Vector3d)gen.normals[v];
                    Assert.True(normal.Distance(new Vector3d(0, -1, 0)) < 1e-4, "step vertex " + v + ": normal " + normal);
                }
            }
            Assert.Equal(2 * n, found);
        }

        // Radius 2 to 1 over height 3: the slant is (-1,3), the normal (3 cos a, 1, 3 sin a) / sqrt(10). The code gives (cos a, 0, sin a).
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ConeSection_SideNormalsFollowTheSlant(bool capped)
        {
            // capped: sharp edges, so the rim vertices of the side belong to the side alone (9 per ring, the last one on the seam)
            const int slices = 8;
            int n = capped ? slices + 1 : slices;
            MeshGenerator gen = capped
                ? (MeshGenerator)new CappedCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = slices, NoSharedVertices = true }
                : new OpenCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = slices };
            gen.Generate();
            for (int k = 0; k < 2 * n; ++k) {
                Vector3d p = gen.vertices[k];
                double r = k < n ? 2 : 1;
                Vector3d expected = new Vector3d(3 * p.x / r, 1, 3 * p.z / r) * (1.0 / Math.Sqrt(10));
                Vector3d normal = (Vector3d)gen.normals[k];
                Assert.True(normal.Distance(expected) < 1e-4, "vertex " + k + ": normal " + normal + ", expected " + expected);
            }
        }
    }
}
