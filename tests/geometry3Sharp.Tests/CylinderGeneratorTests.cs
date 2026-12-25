using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>Cylinder, cone, stacked-section and arrow generators, and MeshGenerator.MakeMesh(SimpleMesh) (#3930).</summary>
    public class CylinderGeneratorTests
    {
        static MeshGenerator.CircularSection Section(float radius, float y) { return new MeshGenerator.CircularSection(radius, y); }

        static double SignedVolume(MeshGenerator g)
        {
            double sum = 0;
            for (int i = 0; i < g.triangles.Count; ++i) {
                Index3i t = g.triangles[i];
                sum += g.vertices[t.a].Dot(g.vertices[t.b].Cross(g.vertices[t.c])) / 6;
            }
            return sum;
        }

        static Vector3d FaceNormal(MeshGenerator g, int i, out double area)
        {
            Index3i t = g.triangles[i];
            Vector3d n = (g.vertices[t.b] - g.vertices[t.a]).Cross(g.vertices[t.c] - g.vertices[t.a]);
            area = n.Length / 2;
            return n.Normalized;
        }

        // smallest cosine between a side triangle (first 'count' triangles) and the normals of its corners
        static double WorstAgreement(MeshGenerator g, int first, int count)
        {
            double worst = 2;
            for (int i = first; i < first + count; ++i) {
                double area;
                Vector3d n = FaceNormal(g, i, out area);
                if (area < 1e-9)
                    continue;
                for (int j = 0; j < 3; ++j)
                    worst = Math.Min(worst, n.Dot((Vector3d)g.normals[g.triangles[i][j]]));
            }
            return worst;
        }

        // radius 2 to 1 over height 3: the normal of the side is (3 cos a, 1, 3 sin a) / sqrt(10)
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void SideNormalsFollowTheSlope(int generator)
        {
            const int slices = 8;
            MeshGenerator g = generator == 0 ? new OpenCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = slices }
                : generator == 1 ? (MeshGenerator)new CappedCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = slices }
                : new VerticalGeneralizedCylinderGenerator() { Sections = new[] { Section(2, 0), Section(1, 3) }, Slices = slices, NoSharedVertices = false };
            g.Generate();
            for (int k = 0; k < 2 * slices; ++k) {
                Vector3d p = g.vertices[k];
                double r = k < slices ? 2 : 1;
                Vector3d expected = new Vector3d(3 * p.x / r, 1, 3 * p.z / r) * (1.0 / Math.Sqrt(10));
                Assert.True(((Vector3d)g.normals[k]).Distance(expected) < 1e-6, "vertex " + k + ": " + g.normals[k]);
            }
        }

        // a flat ring between radius 1 and 2 faces down, one between 2 and 1 faces up
        [Theory]
        [InlineData(1f, 2f, -1.0)]
        [InlineData(2f, 1f, 1.0)]
        public void FlatStepHasVerticalNormals(float below, float above, double y)
        {
            var g = new VerticalGeneralizedCylinderGenerator() {
                Sections = new[] { Section(below, 0), Section(below, 1), Section(above, 1), Section(above, 2) }, Slices = 8 };
            g.Generate();
            // the band of the step is the second one: rings 2 and 3, 9 vertices each
            for (int k = 2 * 9; k < 4 * 9; ++k)
                Assert.True(((Vector3d)g.normals[k]).Distance(new Vector3d(0, y, 0)) < 1e-6, "vertex " + k + ": " + g.normals[k]);
            Assert.True(WorstAgreement(g, 0, 3 * 16) > 0.9);
        }

        // shared rings get the normal halfway between their two bands; an equal-radius stack stays radial
        [Fact]
        public void SharedRingNormalsLieHalfway()
        {
            var g = new VerticalGeneralizedCylinderGenerator() {
                Sections = new[] { Section(1, 0), Section(1, 1), Section(2, 1) }, Slices = 8, NoSharedVertices = false, Capped = false };
            g.Generate();
            double h = Math.Sqrt(0.5);
            Assert.True(((Vector3d)g.normals[0]).Distance(Vector3d.AxisX) < 1e-6, "bottom " + g.normals[0]);
            Assert.True(((Vector3d)g.normals[8]).Distance(new Vector3d(h, -h, 0)) < 1e-6, "corner " + g.normals[8]);
            Assert.True(((Vector3d)g.normals[16]).Distance(-Vector3d.AxisY) < 1e-6, "rim " + g.normals[16]);
        }

        // equal radii: the radial normals, bit for bit
        [Fact]
        public void EqualRadiusStackKeepsTheRadialNormals()
        {
            var g = new VerticalGeneralizedCylinderGenerator() {
                Sections = new[] { Section(1.5f, 0), Section(1.5f, 1), Section(1.5f, 3) }, Slices = 64, NoSharedVertices = false };
            g.Generate();
            for (int k = 0; k < 3 * 64; ++k) {
                float angle = (float)(k % 64) * (float)(Math.PI * 2.0 / 64);
                Vector3f radial = new Vector3f((float)Math.Cos(angle), 0, (float)Math.Sin(angle));
                radial.Normalize();
                Assert.Equal(radial, g.normals[k]);
            }
        }

        // a repeated section has no direction and must not tilt the shared normal; a profile that turns back gives radial
        [Fact]
        public void SharedRingNormalsOfDegenerateBands()
        {
            var repeated = new VerticalGeneralizedCylinderGenerator() {
                Sections = new[] { Section(1, 0), Section(2, 0), Section(2, 0), Section(2, 1) }, Slices = 8, NoSharedVertices = false };
            repeated.Generate();
            Assert.True(((Vector3d)repeated.normals[8]).Distance(-Vector3d.AxisY) < 1e-6, "" + repeated.normals[8]);
            Assert.True(((Vector3d)repeated.normals[16]).Distance(Vector3d.AxisX) < 1e-6, "" + repeated.normals[16]);

            var back = new VerticalGeneralizedCylinderGenerator() {
                Sections = new[] { Section(1, 0), Section(2, 0), Section(1, 0) }, Slices = 8, NoSharedVertices = false, Capped = false };
            back.Generate();
            Assert.Equal(Vector3f.AxisX, back.normals[8]);
        }

        // wedge 0..90 degrees: the start face looks along -z, the end face along -x, both of length 1
        [Theory]
        [InlineData(1f, 1f, false)]
        [InlineData(2f, 0.5f, false)]
        [InlineData(1f, 0f, false)]
        [InlineData(0f, 1f, false)]
        [InlineData(1f, 0f, true)]
        public void WedgeFaceNormalsHaveUnitLength(float baseRadius, float topRadius, bool cone)
        {
            MeshGenerator g = cone
                ? new ConeGenerator() { BaseRadius = baseRadius, Height = 2, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true }
                : (MeshGenerator)new CappedCylinderGenerator() { BaseRadius = baseRadius, TopRadius = topRadius, Height = 2, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true };
            g.Generate();
            int perFace = cone ? 3 : 4, first = g.vertices.Count - 2 * perFace;
            for (int k = 0; k < perFace; ++k) {
                Assert.True(((Vector3d)g.normals[first + k]).Distance(-Vector3d.AxisZ) < 1e-6, "start " + g.normals[first + k]);
                Assert.True(((Vector3d)g.normals[first + perFace + k]).Distance(-Vector3d.AxisX) < 1e-6, "end " + g.normals[first + perFace + k]);
            }
        }

        static MeshGenerator Solid(int kind, float start, float end, bool noShared, bool clockwise = false)
        {
            if (kind == 0)
                return new CappedCylinderGenerator() { Height = 2, TopRadius = 0.5f, Slices = 6, StartAngleDeg = start, EndAngleDeg = end, NoSharedVertices = noShared, Clockwise = clockwise }.Generate();
            return new ConeGenerator() { Height = 2, Slices = 6, StartAngleDeg = start, EndAngleDeg = end, NoSharedVertices = noShared, Clockwise = clockwise }.Generate();
        }

        // angles given from high to low: the same solid, facing outward
        [Theory]
        [InlineData(0, 0f, 90f, false)]
        [InlineData(0, 0f, 90f, true)]
        [InlineData(0, 30f, 390f, false)]
        [InlineData(0, 30f, 390f, true)]
        [InlineData(1, 0f, 90f, false)]
        [InlineData(1, 0f, 90f, true)]
        [InlineData(1, 30f, 390f, false)]
        [InlineData(1, 30f, 390f, true)]
        public void DescendingAnglesGiveTheSameSolid(int kind, float low, float high, bool noShared)
        {
            MeshGenerator up = Solid(kind, low, high, noShared), down = Solid(kind, high, low, noShared);
            Assert.True(SignedVolume(up) > 0.1);
            Assert.True(Math.Abs(SignedVolume(down) - SignedVolume(up)) < 1e-5, SignedVolume(down) + " / " + SignedVolume(up));
            Assert.Equal(up.triangles.Count, down.triangles.Count);
            Assert.True(Math.Abs(SignedVolume(Solid(kind, high, low, noShared, true)) + SignedVolume(up)) < 1e-5);
            // with shared rims the cap triangles use the side's normals, so only the side can be checked there
            int sides = (kind == 0 ? 2 : 1) * (high - low < 359 ? 5 : 6);
            for (int i = 0; i < (noShared ? down.triangles.Count : sides); ++i) {
                double area;
                Vector3d n = FaceNormal(down, i, out area);
                for (int j = 0; j < 3 && area > 1e-9; ++j)
                    Assert.True(n.Dot((Vector3d)down.normals[down.triangles[i][j]]) > 0.3, "triangle " + i);
            }
        }

        [Fact]
        public void DescendingOpenCylinderFacesOutward()
        {
            var g = new OpenCylinderGenerator() { StartAngleDeg = 90, EndAngleDeg = 0, Slices = 6 };
            g.Generate();
            Assert.True(WorstAgreement(g, 0, g.triangles.Count) > 0.9);
            var full = new OpenCylinderGenerator() { StartAngleDeg = 360, EndAngleDeg = 0, Slices = 6 };
            full.Generate();
            Assert.Equal(12, full.triangles.Count);
            Assert.True(WorstAgreement(full, 0, 12) > 0.8);
        }

        [Fact]
        public void ArrowHonoursTheInheritedOptions()
        {
            var shared = new Radial3DArrowGenerator() { Slices = 16, NoSharedVertices = false };
            Assert.True(shared.Generate().MakeDMesh().IsClosed());
            var open = new Radial3DArrowGenerator() { Slices = 16, Capped = false };
            open.Generate();
            Assert.Equal(3 * 2 * 16, open.triangles.Count);
            var plain = new Radial3DArrowGenerator() { Slices = 16 };
            plain.Generate();
            Assert.Equal(4 * 2 * 16, plain.triangles.Count);
            Assert.Equal(6 * 17 + 2 * 17, plain.vertices.Count);
        }

        [Fact]
        public void CapCentresAreResetWithoutCaps()
        {
            var g = new VerticalGeneralizedCylinderGenerator() { Sections = new[] { Section(1, 0), Section(1, 2) }, Slices = 8, NoSharedVertices = false };
            g.Generate();
            Assert.Equal(16, g.startCapCenterIndex);
            Assert.Equal(17, g.endCapCenterIndex);
            g.Capped = false;
            g.Generate();
            Assert.Equal(-1, g.startCapCenterIndex);
            Assert.Equal(-1, g.endCapCenterIndex);
        }

        [Fact]
        public void MakeSimpleMeshAppendsOffsetTrianglesAndGroups()
        {
            var cylinder = new CappedCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 3, Slices = 5 };
            cylinder.Generate();
            var box = new CappedCylinderGenerator() { Slices = 4 }.Generate();
            SimpleMesh m = cylinder.MakeSimpleMesh();
            box.MakeMesh(m);
            box.WantGroups = false;
            box.MakeMesh(m);

            int nc = cylinder.triangles.Count, nb = box.triangles.Count;
            Assert.Equal(nc + 2 * nb, m.TriangleCount);
            Assert.True(m.HasTriangleGroups);
            for (int t = 0; t < nc; ++t) {
                Assert.Equal(cylinder.groups[t], m.GetTriangleGroup(t));
                Assert.Equal(cylinder.triangles[t], m.GetTriangle(t));
            }
            for (int copy = 0; copy < 2; ++copy) {
                int first = cylinder.vertices.Count + copy * box.vertices.Count;
                for (int t = 0; t < nb; ++t) {
                    Index3i expected = box.triangles[t];
                    Assert.Equal(new Index3i(first + expected.a, first + expected.b, first + expected.c), m.GetTriangle(nc + copy * nb + t));
                    Assert.Equal(copy == 0 && box.groups != null ? box.groups[t] : 0, m.GetTriangleGroup(nc + copy * nb + t));
                }
            }
        }

        // sizes scaled: positions scale, normals and volumes follow (bit for bit for powers of two)
        [Fact]
        public void ScaledSizesGiveTheScaledMeshAndTheSameNormals()
        {
            MeshGenerator[] Build(double s) => new MeshGenerator[] {
                new OpenCylinderGenerator() { BaseRadius = (float)(2 * s), TopRadius = (float)s, Height = (float)(3 * s), Slices = 7 },
                new CappedCylinderGenerator() { BaseRadius = (float)(2 * s), TopRadius = 0, Height = (float)(3 * s), Slices = 7, EndAngleDeg = 100, NoSharedVertices = true },
                new ConeGenerator() { BaseRadius = (float)(2 * s), Height = (float)(3 * s), Slices = 7, StartAngleDeg = 100, EndAngleDeg = 0, NoSharedVertices = true },
                new VerticalGeneralizedCylinderGenerator() { Sections = new[] { Section((float)s, 0), Section((float)s, (float)s), Section((float)(2 * s), (float)s) }, Slices = 7, NoSharedVertices = false },
            };
            MeshGenerator[] reference = Build(1);
            foreach (MeshGenerator g in reference)
                g.Generate();
            foreach (Similarity sim in Similarity.All()) {
                // the generators are built along the axes at the origin: only their sizes can change
                if (sim.Translation != Vector3d.Zero || sim.Rotation.EpsilonEqual(Matrix3d.Identity, 0) == false)
                    continue;
                MeshGenerator[] scaled = Build(sim.Scale);
                for (int i = 0; i < reference.Length; ++i) {
                    scaled[i].Generate();
                    for (int v = 0; v < reference[i].vertices.Count; ++v) {
                        if (sim.IsExact) {
                            Assert.Equal(reference[i].normals[v], scaled[i].normals[v]);
                            Assert.Equal(sim.Scale * reference[i].vertices[v], scaled[i].vertices[v]);
                        } else {
                            Assert.True(((Vector3d)reference[i].normals[v]).Distance((Vector3d)scaled[i].normals[v]) < 1e-6, sim + " " + i);
                            Assert.True(reference[i].vertices[v].Distance(scaled[i].vertices[v] / sim.Scale) < 1e-5, sim + " " + i);
                        }
                    }
                }
            }
        }
    }
}
