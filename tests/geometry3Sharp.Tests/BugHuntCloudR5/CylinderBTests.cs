using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.CylinderB
{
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

        // The slant from (R,0) to (0,H) runs along (-R,H), so the normal is (H cos a, R, H sin a) / sqrt(R^2 + H^2).
        // R = 1, H = 4 at angle 0: (0.970, 0.243, 0). The code swaps R and H: (0.243, 0.970, 0).
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Cone_RingNormalsArePerpendicularToTheSlant(bool noSharedVertices)
        {
            const float R = 1, H = 4;
            const int n = 8;
            var gen = new ConeGenerator() { BaseRadius = R, Height = H, Slices = n, NoSharedVertices = noSharedVertices };
            gen.Generate();
            for (int k = 0; k < n; ++k) {
                Vector3d p = gen.vertices[k];
                Vector3d expected = new Vector3d(H * p.x / R, R, H * p.z / R) * (1.0 / Math.Sqrt(R * R + H * H));
                Vector3d normal = (Vector3d)gen.normals[k];
                Assert.True(normal.Distance(expected) < 1e-4, "vertex " + k + ": normal " + normal + ", expected " + expected);
            }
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
            const int n = 8;
            MeshGenerator gen = capped
                ? (MeshGenerator)new CappedCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = n }
                : new OpenCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = n };
            gen.Generate();
            for (int k = 0; k < 2 * n; ++k) {
                Vector3d p = gen.vertices[k];
                double r = k < n ? 2 : 1;
                Vector3d expected = new Vector3d(3 * p.x / r, 1, 3 * p.z / r) * (1.0 / Math.Sqrt(10));
                Vector3d normal = (Vector3d)gen.normals[k];
                Assert.True(normal.Distance(expected) < 1e-4, "vertex " + k + ": normal " + normal + ", expected " + expected);
            }
        }

        // estimate_normal returns the cross product of two unit vectors, whose length is the sine of the angle between them.
        // Capped wedge R = 1, H = 10: 1/sqrt(101) = 0.0995 on both wedge faces. Cone wedge R = 3, H = 4: 3/5 on the end face.
        [Fact]
        public void WedgeFaces_NormalsHaveUnitLength()
        {
            var problems = new List<string>();
            var gens = new MeshGenerator[] {
                new CappedCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 10, EndAngleDeg = 90, Slices = 4, NoSharedVertices = true },
                new ConeGenerator() { BaseRadius = 3, Height = 4, EndAngleDeg = 90, Slices = 4, NoSharedVertices = true } };
            foreach (MeshGenerator gen in gens) {
                gen.Generate();
                for (int k = 0; k < gen.normals.Count; ++k) {
                    double length = ((Vector3d)gen.normals[k]).Length;
                    if (Math.Abs(length - 1) > 1e-4)
                        problems.Add(gen.GetType().Name + " vertex " + k + ": normal length " + length);
                }
            }
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // "-1 if not Capped": the second run has 2 rings of 9 vertices and no centres, but the fields still say 18 and 19.
        [Fact]
        public void GeneralizedCylinder_CapIndicesAreResetWithoutCaps()
        {
            var gen = new VerticalGeneralizedCylinderGenerator() {
                Sections = new MeshGenerator.CircularSection[] { Section(1, 0), Section(2, 3) }, Slices = 8, Capped = true
            };
            gen.Generate();
            Assert.Equal(18, gen.startCapCenterIndex);
            Assert.Equal(19, gen.endCapCenterIndex);
            gen.Capped = false;
            gen.Generate();
            Assert.Equal(18, gen.vertices.Count);
            Assert.Equal(-1, gen.startCapCenterIndex);
            Assert.Equal(-1, gen.endCapCenterIndex);
        }

        // 5 slices make 4 panels in a wedge, so ring vertex 4 is the end of the surface and has u = 1. The code gives 4/5.
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Wedge_TextureReachesTheEnd(bool capped)
        {
            MeshGenerator gen = capped
                ? (MeshGenerator)new CappedCylinderGenerator() { EndAngleDeg = 90, Slices = 5, NoSharedVertices = true }
                : new OpenCylinderGenerator() { EndAngleDeg = 90, Slices = 5, NoSharedVertices = true };
            gen.Generate();
            Assert.True(gen.vertices[4].Distance(new Vector3d(0, 0, 1)) < 1e-5, "vertex 4 is the end of the base arc");
            Assert.Equal(0.0, (double)gen.uv[0].x, 5);
            Assert.Equal(1.0, (double)gen.uv[4].x, 5);
        }

        // A prism / tetrahedron between 90 and 0 degrees: volume 1/2 and 1/6 for unit sizes. The code gives -1/2 and -1/6.
        [Theory]
        [Trait("Kind", "OpenContract")]
        [InlineData(false)]
        [InlineData(true)]
        public void Wedge_DescendingAngleRangeIsNotInsideOut(bool cone)
        {
            MeshGenerator gen = cone
                ? (MeshGenerator)new ConeGenerator() { StartAngleDeg = 90, EndAngleDeg = 0, Slices = 2 }
                : new CappedCylinderGenerator() { StartAngleDeg = 90, EndAngleDeg = 0, Slices = 2 };
            gen.Generate();
            double volume = SignedVolume(gen);
            Assert.True(volume > 0, "signed volume " + volume);
        }
    }
}
