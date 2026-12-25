using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for experimental <see cref="Cylinder3Generator"/>: double-precision dimensions, free axis/frame,
    /// apothem mode, frustum/cone/open/centered/clockwise options, map/UTM coordinates, exact 2^k scaling,
    /// Similarity.All() invariance, reuse, and invalid input refusals.
    /// </summary>
    public class Cylinder3GeneratorTests
    {
        static double AnalyticalPrismVolume(double r0, double r1, double h, int slices)
        {
            double sector = 0.5 * slices * Math.Sin(2.0 * Math.PI / slices);
            return sector * (h / 3.0) * (r0 * r0 + r0 * r1 + r1 * r1);
        }

        static double SignedVolume(DMesh3 mesh) =>
            MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;

        [Fact]
        public void DefaultCylinder_IsCleanClosedSolidAlongZ()
        {
            DMesh3 m = new Cylinder3Generator { BaseRadius = 2.5, TopRadius = 2.5, Height = 6.0, Slices = 32 }
                .Generate().MakeDMesh();

            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
            AxisAlignedBox3d bb = m.GetBounds();
            Assert.InRange(bb.Min.z, -1e-12, 1e-12);
            Assert.InRange(bb.Max.z, 6.0 - 1e-12, 6.0 + 1e-12);
            double expected = AnalyticalPrismVolume(2.5, 2.5, 6.0, 32);
            Assert.Equal(expected, SignedVolume(m), 9);
            Assert.True(m.HasTriangleGroups);
        }

        [Fact]
        public void FreeAxisAndFrame_ProducesCleanSolidAlignedToArbitraryAxis()
        {
            Vector3d origin = new Vector3d(10.0, -25.0, 7.5);
            Vector3d axis = new Vector3d(1.0, 2.0, 3.0).Normalized;
            Vector3d refU = new Vector3d(-2.0, 1.0, 0.0).Normalized;
            var frame = new Frame3d(origin, refU, axis.Cross(refU).Normalized, axis);

            var gen = new Cylinder3Generator {
                BaseRadius = 3.0,
                TopRadius = 3.0,
                Height = 12.0,
                Slices = 32
            };
            gen.SetFrame(frame);
            DMesh3 m = gen.Generate().MakeDMesh();

            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
            double expected = AnalyticalPrismVolume(3.0, 3.0, 12.0, 32);
            Assert.Equal(expected, SignedVolume(m), 8);

            // Check axial projections span [0, 12] and radial distance from axis is <= 3.0
            double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity, maxR = 0.0;
            foreach (int vid in m.VertexIndices()) {
                Vector3d d = m.GetVertex(vid) - origin;
                double z = d.Dot(axis);
                double r = (d - z * axis).Length;
                if (z < minZ) minZ = z;
                if (z > maxZ) maxZ = z;
                if (r > maxR) maxR = r;
            }
            Assert.Equal(0.0, minZ, 12);
            Assert.Equal(12.0, maxZ, 12);
            Assert.Equal(3.0, maxR, 12);
        }

        [Fact]
        public void UseApothem_MakesSideFaceDistanceExactEverywhere()
        {
            double apothem = 3.2;
            int slices = 24;
            Vector3d axis = new Vector3d(0.3, -0.4, 0.8660254).Normalized;
            DMesh3 m = new Cylinder3Generator {
                Origin = new Vector3d(5, -3, 2),
                Axis = axis,
                BaseRadius = apothem,
                TopRadius = apothem,
                Height = 8.0,
                Slices = slices,
                UseApothem = true
            }.Generate().MakeDMesh();

            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));

            double expectedCircum = apothem / Math.Cos(Math.PI / slices);
            double expectedVol = AnalyticalPrismVolume(expectedCircum, expectedCircum, 8.0, slices);
            Assert.Equal(expectedVol, SignedVolume(m), 8);

            // Every side wall triangle (group 1) must lie at exact radial distance == apothem from axis!
            Vector3d origin = new Vector3d(5, -3, 2);
            int sideCount = 0;
            foreach (int tid in m.TriangleIndices()) {
                if (m.GetTriangleGroup(tid) != 1) continue;
                sideCount++;
                Vector3d n = m.GetTriNormal(tid);
                Vector3d v0 = m.GetTriVertex(tid, 0) - origin;
                double faceDist = Math.Abs(v0.Dot(n));
                Assert.Equal(apothem, faceDist, 12);
            }
            Assert.Equal(2 * slices, sideCount);
        }

        [Fact]
        public void FrustumConesCenteredOpenAndClockwise_AreValid()
        {
            // Tapered frustum
            DMesh3 frustum = new Cylinder3Generator { BaseRadius = 4.0, TopRadius = 1.5, Height = 5.0, Slices = 24 }.Generate().MakeDMesh();
            Assert.True(frustum.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(frustum, true));
            Assert.Equal(AnalyticalPrismVolume(4.0, 1.5, 5.0, 24), SignedVolume(frustum), 8);

            // Pointed cone (TopRadius = 0)
            DMesh3 coneTop = new Cylinder3Generator { BaseRadius = 3.0, TopRadius = 0.0, Height = 5.0, Slices = 24 }.Generate().MakeDMesh();
            Assert.True(coneTop.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(coneTop, true));
            Assert.Equal(AnalyticalPrismVolume(3.0, 0.0, 5.0, 24), SignedVolume(coneTop), 8);

            // Inverted cone (BaseRadius = 0)
            DMesh3 coneBot = new Cylinder3Generator { BaseRadius = 0.0, TopRadius = 3.0, Height = 5.0, Slices = 24 }.Generate().MakeDMesh();
            Assert.True(coneBot.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(coneBot, true));
            Assert.Equal(AnalyticalPrismVolume(0.0, 3.0, 5.0, 24), SignedVolume(coneBot), 8);

            // Centered cylinder spans [-H/2, +H/2]
            DMesh3 centered = new Cylinder3Generator { BaseRadius = 2.0, TopRadius = 2.0, Height = 10.0, Slices = 16, Centered = true }.Generate().MakeDMesh();
            Assert.True(centered.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(centered, true));
            Assert.Equal(-5.0, centered.GetBounds().Min.z, 12);
            Assert.Equal(5.0, centered.GetBounds().Max.z, 12);

            // Open uncapped tube
            DMesh3 tube = new Cylinder3Generator { BaseRadius = 2.0, TopRadius = 2.0, Height = 4.0, Slices = 16, Capped = false }.Generate().MakeDMesh();
            Assert.False(tube.IsClosed());
            Assert.Equal(32, tube.TriangleCount);

            // Clockwise reverses volume sign
            DMesh3 cw = new Cylinder3Generator { BaseRadius = 2.0, TopRadius = 2.0, Height = 4.0, Slices = 16, Clockwise = true }.Generate().MakeDMesh();
            Assert.True(cw.IsClosed());
            Assert.Equal(-AnalyticalPrismVolume(2.0, 2.0, 4.0, 16), SignedVolume(cw), 8);

            // NoSharedVertices keeps seams open for sharp UV/normals
            DMesh3 split = new Cylinder3Generator { BaseRadius = 2.0, TopRadius = 2.0, Height = 4.0, Slices = 16, NoSharedVertices = true }.Generate().MakeDMesh();
            Assert.False(split.IsClosed());
            Assert.Equal(64, split.TriangleCount);
        }

        [Fact]
        public void UtmCoordinatesAndPowerOfTwoScaling_PreserveDoublePrecision()
        {
            Vector3d utm = new Vector3d(632117.25, 5712043.5, 142.75);
            double r = 0.005; // 5 mm radius at UTM 5.7e6 m!
            double h = 0.02;
            DMesh3 atUtm = new Cylinder3Generator {
                Origin = utm,
                Axis = Vector3d.AxisZ,
                BaseRadius = r,
                TopRadius = r,
                Height = h,
                Slices = 32
            }.Generate().MakeDMesh();

            Assert.True(atUtm.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(atUtm, true));
            double expectedVol = AnalyticalPrismVolume(r, r, h, 32);
            Assert.InRange(SignedVolume(atUtm), expectedVol * (1.0 - 1e-6), expectedVol * (1.0 + 1e-6));

            // Exact 2^k scaling produces bit-identical scaled vertex coordinates!
            DMesh3 baseMesh = new Cylinder3Generator {
                Origin = new Vector3d(1.25, -2.5, 0.5),
                Axis = new Vector3d(1, 0, 0),
                ReferenceDirection = new Vector3d(0, 1, 0),
                BaseRadius = 1.5,
                TopRadius = 0.75,
                Height = 4.0,
                Slices = 16
            }.Generate().MakeDMesh();

            foreach (double k in new[] { 0.125, 8.0, 1024.0 }) {
                DMesh3 scaled = new Cylinder3Generator {
                    Origin = new Vector3d(1.25, -2.5, 0.5) * k,
                    Axis = new Vector3d(1, 0, 0),
                    ReferenceDirection = new Vector3d(0, 1, 0),
                    BaseRadius = 1.5 * k,
                    TopRadius = 0.75 * k,
                    Height = 4.0 * k,
                    Slices = 16
                }.Generate().MakeDMesh();
                Assert.Equal(baseMesh.VertexCount, scaled.VertexCount);
                Assert.Equal(baseMesh.TriangleCount, scaled.TriangleCount);
                foreach (int vid in baseMesh.VertexIndices())
                    Assert.Equal(baseMesh.GetVertex(vid) * k, scaled.GetVertex(vid));
            }
        }

        [Fact]
        public void SimilarityInvariance_AllFrames_CleanAndScaledVolume()
        {
            Vector3d baseOrigin = new Vector3d(1.5, -2.0, 0.75);
            Vector3d baseAxis = new Vector3d(1.0, 2.0, 3.0).Normalized;
            Vector3d baseRef = new Vector3d(-2.0, 1.0, 0.0).Normalized;
            double r0 = 2.0, r1 = 1.25, h = 5.0;
            int slices = 24;

            DMesh3 mRef = new Cylinder3Generator {
                Origin = baseOrigin,
                Axis = baseAxis,
                ReferenceDirection = baseRef,
                BaseRadius = r0,
                TopRadius = r1,
                Height = h,
                Slices = slices
            }.Generate().MakeDMesh();
            double volRef = SignedVolume(mRef);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = new Cylinder3Generator {
                    Origin = sim.Apply(baseOrigin),
                    Axis = sim.ApplyDirection(baseAxis),
                    ReferenceDirection = sim.ApplyDirection(baseRef),
                    BaseRadius = r0 * sim.Scale,
                    TopRadius = r1 * sim.Scale,
                    Height = h * sim.Scale,
                    Slices = slices
                }.Generate().MakeDMesh();

                Assert.True(m.IsClosed(), sim.Name);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: true));
                Assert.Equal(mRef.VertexCount, m.VertexCount);
                Assert.Equal(mRef.TriangleCount, m.TriangleCount);
                double volUnscaled = SignedVolume(m) / (sim.Scale * sim.Scale * sim.Scale);
                double tol = Math.Max(1e-6 * volRef, 1e-6 * volRef * sim.Resolution(10.0) * 1e6);
                Assert.True(Math.Abs(volUnscaled - volRef) <= Math.Max(1e-5 * volRef, tol),
                    $"{sim.Name}: vol={volUnscaled} vs ref={volRef}");
            }
        }

        [Fact]
        public void ReuseAndDeterminism_RepeatedGenerateMatchesBitForBit()
        {
            var gen = new Cylinder3Generator {
                Origin = new Vector3d(1, 2, 3),
                Axis = new Vector3d(1, -2, 4),
                BaseRadius = 2.0,
                TopRadius = 1.0,
                Height = 5.0,
                Slices = 20
            };
            DMesh3 m1 = gen.Generate().MakeDMesh();
            DMesh3 m2 = gen.Generate().MakeDMesh();
            Assert.Equal(m1.VertexCount, m2.VertexCount);
            Assert.Equal(m1.TriangleCount, m2.TriangleCount);
            foreach (int vid in m1.VertexIndices())
                Assert.Equal(m1.GetVertex(vid), m2.GetVertex(vid));
        }

        [Fact]
        public void InvalidParameters_ThrowArgumentException()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new Cylinder3Generator { Slices = 2 }.Generate());
            Assert.Throws<ArgumentOutOfRangeException>(() => new Cylinder3Generator { Height = 0.0 }.Generate());
            Assert.Throws<ArgumentOutOfRangeException>(() => new Cylinder3Generator { Height = -1.0 }.Generate());
            Assert.Throws<ArgumentOutOfRangeException>(() => new Cylinder3Generator { BaseRadius = -0.1 }.Generate());
            Assert.Throws<ArgumentOutOfRangeException>(() => new Cylinder3Generator { TopRadius = -0.1 }.Generate());
            Assert.Throws<ArgumentException>(() => new Cylinder3Generator { BaseRadius = 0.0, TopRadius = 0.0 }.Generate());
            Assert.Throws<ArgumentException>(() => new Cylinder3Generator { Axis = Vector3d.Zero }.Generate());
            Assert.Throws<ArgumentException>(() => new Cylinder3Generator { Origin = new Vector3d(double.NaN, 0, 0) }.Generate());
            Assert.Throws<ArgumentException>(() => new Cylinder3Generator { Axis = new Vector3d(double.PositiveInfinity, 0, 0) }.Generate());

            // Extreme-scale non-zero axes must normalize cleanly without vanishing or overflowing
            foreach (double s in new[] { 1e-200, 1e200 }) {
                DMesh3 m = new Cylinder3Generator { Axis = new Vector3d(0, 0, s), BaseRadius = 1.0, TopRadius = 1.0, Height = 2.0, Slices = 16 }.Generate().MakeDMesh();
                Assert.True(m.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            }
        }

        [Fact]
        public void FrustumAndConeSideNormals_TiltWithCorrectAxialSign()
        {
            Vector3d axis = new Vector3d(1.0, -2.0, 3.0).Normalized;
            var cases = new (string name, double rBase, double rTop, double height, bool noShared)[] {
                ("tapered_frustum", 4.0, 1.0, 3.0, false),
                ("inverted_frustum", 1.0, 4.0, 3.0, false),
                ("top_cone_shared", 3.0, 0.0, 4.0, false),
                ("top_cone_split", 3.0, 0.0, 4.0, true),
                ("bottom_cone_shared", 0.0, 3.0, 4.0, false),
                ("bottom_cone_split", 0.0, 3.0, 4.0, true)
            };

            foreach (var (name, rBase, rTop, height, noShared) in cases) {
                DMesh3 m = new Cylinder3Generator {
                    Origin = new Vector3d(5.0, -3.0, 2.0),
                    Axis = axis,
                    BaseRadius = rBase,
                    TopRadius = rTop,
                    Height = height,
                    Slices = 32,
                    NoSharedVertices = noShared
                }.Generate().MakeDMesh();

                Assert.True(m.HasVertexNormals, name);
                double dr = rBase - rTop;
                double expectedAxial = dr / Math.Sqrt(height * height + dr * dr);

                int checkedVerts = 0;
                foreach (int tid in m.TriangleIndices()) {
                    if (m.GetTriangleGroup(tid) != 1)
                        continue;
                    Vector3d triN = m.GetTriNormal(tid);
                    Index3i tri = m.GetTriangle(tid);
                    for (int k = 0; k < 3; ++k) {
                        int vid = tri[k];
                        // In shared-vertex cones, the single shared apex carries the pure axis normal (+/-w);
                        // all ring vertices and split-apex vertices carry the slanted side normal.
                        if (!noShared && (rBase == 0.0 || rTop == 0.0)) {
                            Vector3d d = m.GetVertex(vid) - new Vector3d(5.0, -3.0, 2.0);
                            double rad = (d - d.Dot(axis) * axis).Length;
                            if (rad < 1e-12)
                                continue;
                        }
                        Vector3d vn = (Vector3d)m.GetVertexNormal(vid);
                        double axialDot = vn.Dot(axis);
                        Assert.True(Math.Abs(axialDot - expectedAxial) <= 1e-4,
                            $"{name} vid={vid}: vn.Dot(axis)={axialDot:G9} vs expected={expectedAxial:G9}");
                        Assert.True(vn.Dot(triN) > 0.98,
                            $"{name} vid={vid}: vn.Dot(triN)={vn.Dot(triN):G9}");
                        checkedVerts++;
                    }
                }
                Assert.True(checkedVerts >= 32, name);
            }
        }
    }
}
