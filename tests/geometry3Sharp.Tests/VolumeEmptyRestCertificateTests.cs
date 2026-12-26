using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using static geometry3Sharp.Tests.VolumeIoUSparseSceneTests;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2142 lever 2a: exact empty-rest solid-angle certificate (<see cref="VolumeEmptyRestCertificate"/>) and
    /// O(log C) component-box sampling (<c>docs/internal/design/VOLUME_EMPTY_REST_CERTIFICATE.md</c>).
    /// </summary>
    public class VolumeEmptyRestCertificateTests
    {
        // Builds a manifold, single edge-connected k-turn square helicoid at z in [0, k*dz] around a tiny inner hole
        // (r = 1e-3), facing +z. Each turn is a 1x1 square (exact solid angle 4*pi/6 at z = -0.50 -> w ~= k/6 per turn),
        // so k=4 turns has total area ~= 4.0 and w(0, 0, -0.50) ~= 2/3 > 0.5, while k=2 turns has w ~= 1/3 < 0.5.
        static DMesh3 StackedOpenPlate(int layers, double halfSide = 0.5, double dz = 1e-4)
        {
            var m = new DMesh3();
            double rIn = 1e-3 * halfSide;
            double[] sx = { 1, -1, -1, 1 };
            double[] sy = { 1, 1, -1, -1 };
            int steps = 4 * layers;
            int[] vIn = new int[steps + 1];
            int[] vOut = new int[steps + 1];
            for (int k = 0; k <= steps; ++k) {
                double z = k * (dz * 0.25);
                int q = k & 3;
                vIn[k] = m.AppendVertex(new Vector3d(sx[q] * rIn, sy[q] * rIn, z));
                vOut[k] = m.AppendVertex(new Vector3d(sx[q] * halfSide, sy[q] * halfSide, z));
            }
            for (int k = 0; k < steps; ++k) {
                m.AppendTriangle(vIn[k], vOut[k], vOut[k + 1]);
                m.AppendTriangle(vIn[k], vOut[k + 1], vIn[k + 1]);
            }
            return m;
        }

        static DMesh3 OpenSphere(Vector3d center, double radius, int edgeVerts = 12)
        {
            var m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            m.RemoveTriangle(0, true, false);
            return m;
        }

        // Halo-halved mutant killer (#2142 coordinator condition):
        // A 4-layer stacked 1x1 open plate (area ~= 4.0) has certified halo R ~= sqrt(4 / (1.6*pi)) ~= 0.892.
        // At p = (0, 0, -0.50), the generalized winding number is ~= 0.585 > 0.5 (strictly inside the winding solid).
        // With the full certified halo (R ~= 0.892), p lies inside the sampled region; with the halo halved (R/2 ~= 0.446),
        // p lies strictly outside the sampled region and this test fails immediately.
        [Fact]
        public void FourLayerOpenPlate_SolidOutsideHalvedHalo_IsContainedInCertifiedRegion()
        {
            DMesh3 plate = StackedOpenPlate(layers: 4, halfSide: 0.5, dz: 1e-4);
            // Put a small closed reference box far enough away along +x so clip covers z in [-1.5, 1.5]
            DMesh3 marker = Cube(new Vector3d(5, 0, 0), 0.1);
            DMesh3 scene = new DMesh3(plate);
            MeshEditor.Append(scene, marker);
            DMesh3 oriented = WindingContouring.OrientedCopy(scene);
            var tree = new DMeshAABBTree3(oriented, true);

            // Check orientation: pick the side (-z or +z) where winding is positive (OrientedCopy may keep or flip a flat plate).
            double wNeg = tree.FastWindingNumber(new Vector3d(0, 0, -0.50));
            double wPos = tree.FastWindingNumber(new Vector3d(0, 0, 0.50));
            double sign = wNeg >= wPos ? -1.0 : 1.0;
            Vector3d probe = new Vector3d(0, 0, sign * 0.50);
            double wProbe = tree.FastWindingNumber(probe);
            Assert.True(wProbe > 0.55, $"expected w(probe) > 0.55 at distance 0.50, got {wProbe}");

            // Result includes a box far along z (at sign * 1.2, disjoint from probe at sign * 0.50) so clip spans [-1.5, 1.5]
            // without covering probe: region.Contains(probe) is satisfied solely by the plate's certified halo.
            DMesh3 farBox = Cube(new Vector3d(0, 0, sign * 1.2), 0.1);
            DMesh3 result = new DMesh3(scene);
            MeshEditor.Append(result, farBox);

            MeshRepairMetrics.SampleRegion region = MeshRepairMetrics.sample_region(oriented, result);
            Assert.True(region.CertifiedEmptyRest);
            Assert.False(region.WholeBox);
            // Direct containment check at distance 0.50 (strictly outside halved halo ~0.447, inside certified halo ~0.893)
            Assert.True(region.Contains(probe), $"certified region missed winding>0.5 point {probe} (w={wProbe:F4})");

            // Also verify over a grid around the plate (within clip) that every point with w > 0.5 is contained in region
            AxisAlignedBox3d clip = MeshRepairMetrics.TriangleBounds(oriented);
            clip.Contain(MeshRepairMetrics.TriangleBounds(result));
            clip.Expand(0.01 * clip.DiagonalLength);
            int checkedInside = 0;
            for (int iz = -10; iz <= 10; ++iz) {
                double z = iz * 0.08;
                if (z < clip.Min.z || z > clip.Max.z) continue;
                for (int ix = -4; ix <= 4; ++ix) {
                    double x = ix * 0.15;
                    for (int iy = -4; iy <= 4; ++iy) {
                        double y = iy * 0.15;
                        Vector3d p = new Vector3d(x, y, z);
                        if (clip.Contains(p) && tree.FastWindingNumber(p) > 0.5) {
                            checkedInside++;
                            Assert.True(region.Contains(p), $"certified region missed w>0.5 point {p}");
                        }
                    }
                }
            }
            Assert.True(checkedInside >= 20, $"expected >= 20 winding-solid grid points, got {checkedInside}");

            // Direct TryBuild check on plate + marker with a clip covering z = +-1
            var bigClip = new AxisAlignedBox3d(new Vector3d(-2, -2, -2), new Vector3d(6, 2, 2));
            Assert.True(VolumeEmptyRestCertificate.TryBuild(oriented, null, bigClip, out List<AxisAlignedBox3d> boxes, out _));
            Assert.True(boxes.Any(b => b.Contains(probe)), $"plate-only certificate boxes missed probe {probe}");
        }

        // Six adjacent 1-layer open plates (area ~= 1 each, single-plate radius ~= 0.477 < 0.60):
        // each alone has w < 0.14 at z = +-0.60, together sum(w) ~= 0.78 > 0.5 at z = +-0.60.
        // Without the nearest-box pairwise check (M2), every halo stays at 0.477 and misses the probe at 0.60.
        [Fact]
        public void AdjacentOpenPlates_NearestBoxPairwiseBound_ContainsCombinedSolid()
        {
            DMesh3 combined = new DMesh3();
            for (int i = 0; i < 6; ++i) {
                DMesh3 p = StackedOpenPlate(layers: 1, halfSide: 0.5, dz: 1e-4);
                MeshTransforms.Translate(p, new Vector3d(0, 0, i * 2e-4));
                MeshEditor.Append(combined, p);
            }
            DMesh3 oriented = WindingContouring.OrientedCopy(combined);
            var tree = new DMeshAABBTree3(oriented, true);

            double wNeg = tree.FastWindingNumber(new Vector3d(0, 0, -0.60));
            double wPos = tree.FastWindingNumber(new Vector3d(0, 0, 0.60));
            Vector3d probe = new Vector3d(0, 0, wNeg >= wPos ? -0.60 : 0.60);
            Assert.True(tree.FastWindingNumber(probe) > 0.65);

            var bigClip = new AxisAlignedBox3d(new Vector3d(-2, -2, -2), new Vector3d(2, 2, 2));
            Assert.True(VolumeEmptyRestCertificate.TryBuild(oriented, null, bigClip, out List<AxisAlignedBox3d> boxes, out int comps));
            Assert.Equal(6, comps);
            Assert.True(boxes.Any(b => b.Contains(probe)), $"pairwise certificate missed combined-winding probe {probe}");
        }

        // M3b killer: 6 adjacent 1-layer open plates stacked near the origin (z gap 1e-3, true box gap <= 5e-3),
        // each with a hair-thin (1e-4-wide) strip extending to radius 20 in 6 distinct directions so every pair of
        // AABB centres is >= 10 apart (D_center >= 10 -> (D_center/2)^2 >= 25) while box gaps are <= 5e-3.
        // If BoxDistSqLower uses box centres (mutant M3b), cross terms stay <= 0.016, every halo stays at R0 ~= 0.477,
        // and the certified cover misses probe (0, 0, +-0.60) where combined w ~= 0.78 > 0.5.
        [Fact]
        public void LongAdjacentStrips_BoxDistNotCenterDist_ContainsCombinedSolid()
        {
            // 6 distinct radial directions for thin length-20 strips attached to each 1x1 plate
            var dirs = new[] {
                new Vector3d(1, 0, 0), new Vector3d(-1, 0, 0),
                new Vector3d(0, 1, 0), new Vector3d(0, -1, 0),
                new Vector3d(0.7071067811865475, 0.7071067811865475, 0),
                new Vector3d(-0.7071067811865475, -0.7071067811865475, 0)
            };
            var combined = new DMesh3();
            for (int i = 0; i < 6; ++i) {
                double z = i * 1e-3;
                DMesh3 p = StackedOpenPlate(layers: 1, halfSide: 0.5, dz: 1e-4);
                // Attach a hair-thin (width ~1e-4, length 20, area ~0.001) strip sharing edge (vOut[0], vOut[1])
                // so it belongs to the same connected component and shifts the AABB centre ~10 away from the origin.
                Vector3d d = dirs[i];
                Vector3d perp = new Vector3d(-d.y, d.x, 0) * 5e-5;
                int vA = 1; // vOut[0] in StackedOpenPlate
                int vB = 3; // vOut[1] in StackedOpenPlate
                Vector3d pA = p.GetVertex(vA), pB = p.GetVertex(vB);
                Vector3d along = (pB - pA).Normalized;
                int vMid = p.AppendVertex(pA + along * 1e-4 + perp);
                int vTip = p.AppendVertex(d * 20.0 + perp + new Vector3d(0, 0, 0.5e-4));
                // Bridge triangle (vB, vA, vMid) shares edge (vA, vB) in opposite direction -> manifold, area ~2.5e-5;
                // thin strip triangle (vMid, vA, vTip) shares the 1e-4-long edge (vA, vMid) -> manifold, area ~0.001.
                p.AppendTriangle(vB, vA, vMid);
                p.AppendTriangle(vMid, vA, vTip);
                MeshTransforms.Translate(p, new Vector3d(0, 0, z));
                MeshEditor.Append(combined, p);
            }
            DMesh3 oriented = WindingContouring.OrientedCopy(combined);
            var tree = new DMeshAABBTree3(oriented, true);

            double wNeg = tree.FastWindingNumber(new Vector3d(0, 0, -0.60));
            double wPos = tree.FastWindingNumber(new Vector3d(0, 0, 0.60));
            Vector3d probe = new Vector3d(0, 0, wNeg >= wPos ? -0.60 : 0.60);
            Assert.True(tree.FastWindingNumber(probe) > 0.65, $"expected combined w(probe) > 0.65, got {tree.FastWindingNumber(probe)}");

            var bigClip = new AxisAlignedBox3d(new Vector3d(-25, -25, -5), new Vector3d(25, 25, 5));
            Assert.True(VolumeEmptyRestCertificate.TryBuild(oriented, null, bigClip, out List<AxisAlignedBox3d> boxes, out int comps));
            Assert.Equal(6, comps);
            Assert.True(boxes.Any(b => b.Contains(probe)), $"long-strip certificate missed combined-winding probe {probe}");
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+VolumeEmptyRestCertificateTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class VolumeEmptyRestCertificateTests
            {
                // Large triangle soup (20,000 disjoint 0.05-size triangles in a 10^3 box):
                // must bail out cheaply before PruneContained and overlap indexing (no O(C^2) blowup).
                [Fact]
                public void LargeTriangleSoup_BailsOutFast_NoQuadraticBlowup()
                {
                    var rnd = new Random(42);
                    var soup = new DMesh3();
                    for (int i = 0; i < 20000; ++i) {
                        var p = new Vector3d(rnd.NextDouble() * 10.0, rnd.NextDouble() * 10.0, rnd.NextDouble() * 10.0);
                        int a = soup.AppendVertex(p);
                        int b = soup.AppendVertex(p + new Vector3d(0.05, 0, 0));
                        int c = soup.AppendVertex(p + new Vector3d(0, 0.05, 0));
                        soup.AppendTriangle(a, b, c);
                    }

                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    MeshRepairMetrics.SampleRegion reg = MeshRepairMetrics.sample_region(soup, soup);
                    sw.Stop();
                    Assert.True(reg.WholeBox);
                    Assert.False(reg.CertifiedEmptyRest);
                    Assert.True(sw.ElapsedMilliseconds < 2000, $"20k-triangle soup sample_region took {sw.ElapsedMilliseconds} ms (quadratic regression)");

                    // Cap boundary MaxCertifiedOpenComponents = 1024 vs 1025
                    DMesh3 BuildOpenSoup(int count)
                    {
                        var m = new DMesh3();
                        for (int i = 0; i < count; ++i) {
                            double x = i * 2.0;
                            int a = m.AppendVertex(new Vector3d(x, 0, 0));
                            int b = m.AppendVertex(new Vector3d(x + 0.05, 0, 0));
                            int c = m.AppendVertex(new Vector3d(x, 0.05, 0));
                            m.AppendTriangle(a, b, c);
                        }
                        return m;
                    }
                    DMesh3 atCap = BuildOpenSoup(VolumeEmptyRestCertificate.MaxCertifiedOpenComponents);
                    AxisAlignedBox3d clipAt = MeshRepairMetrics.TriangleBounds(atCap);
                    clipAt.Expand(1.0);
                    Assert.True(VolumeEmptyRestCertificate.TryBuild(atCap, null, clipAt, out _, out int cAt));
                    Assert.Equal(VolumeEmptyRestCertificate.MaxCertifiedOpenComponents, cAt);

                    DMesh3 overCap = BuildOpenSoup(VolumeEmptyRestCertificate.MaxCertifiedOpenComponents + 1);
                    AxisAlignedBox3d clipOver = MeshRepairMetrics.TriangleBounds(overCap);
                    clipOver.Expand(1.0);
                    Assert.False(VolumeEmptyRestCertificate.TryBuild(overCap, null, clipOver, out _, out _));
                }
            }
        }

        // Similarity.All() on PlateScene(17) (self and blob, >64 components, pairwise halos + Stokes caps) and on
        // SampleStrata.BuildCertified (certified_axis_range): exact 2^k frames bit-identical, non-exact frames same verdicts.
        [Fact]
        public void SimilarityAll_PlateScene17_SelfAndBlob_AndCertifiedStrata()
        {
            DMesh3 scene = PlateScene(17), copy = new DMesh3(scene), blob = Blobs(17, 0.5);
            var baseSelfSt = new MeshRepairMetrics.VolumeCheckStats();
            bool baseSelfOk = MeshRepairMetrics.VolumeIoUAtLeast(
                new MeshRepairMetrics.SolidReference(scene), MeshRepairMetrics.SolidReference.Unoriented(copy),
                0.99, out double baseSelfIoU, stats: baseSelfSt, useCells: false);
            var baseBlobSt = new MeshRepairMetrics.VolumeCheckStats();
            bool baseBlobOk = MeshRepairMetrics.VolumeIoUAtLeast(
                new MeshRepairMetrics.SolidReference(scene), MeshRepairMetrics.SolidReference.Unoriented(blob),
                0.99, out double baseBlobIoU, stats: baseBlobSt, useCells: false);
            Assert.True(baseSelfOk);
            Assert.False(baseBlobOk);

            // Two far closed cubes for SampleStrata.BuildCertified / certified_axis_range invariance
            DMesh3 cubes = Cube(Vector3d.Zero, 1.0);
            MeshEditor.Append(cubes, Cube(new Vector3d(50, 50, 50), 1.0));
            AxisAlignedBox3d cubesClip = MeshRepairMetrics.TriangleBounds(cubes);
            cubesClip.Expand(0.01 * cubesClip.DiagonalLength);
            Assert.True(VolumeEmptyRestCertificate.TryBuild(cubes, null, cubesClip, out List<AxisAlignedBox3d> baseCertBoxes, out _));
            SampleStrata baseStrata = SampleStrata.BuildCertified(cubesClip, baseCertBoxes);
            var baseStrataSt = new MeshRepairMetrics.VolumeCheckStats();
            var baseCubesRef = new MeshRepairMetrics.SolidReference(cubes);
            bool baseStrataOk = baseStrata.VolumeIoUAtLeast(baseCubesRef.Inside, baseCubesRef.Inside, 0.99, out double baseStrataIoU, 100000, 1, 4.0, baseStrataSt, pilotAlreadyPassed: true);
            Assert.True(baseStrataOk);

            foreach (Similarity s in Similarity.All()) {
                if (s == Similarity.Identity) continue;
                DMesh3 ts = Invariance.Transformed(scene, s);
                DMesh3 tc = Invariance.Transformed(copy, s);
                DMesh3 tb = Invariance.Transformed(blob, s);
                var refTs = new MeshRepairMetrics.SolidReference(ts);
                var selfSt = new MeshRepairMetrics.VolumeCheckStats();
                bool selfOk = MeshRepairMetrics.VolumeIoUAtLeast(refTs, MeshRepairMetrics.SolidReference.Unoriented(tc), 0.99, out double selfIoU, stats: selfSt, useCells: false);
                var blobSt = new MeshRepairMetrics.VolumeCheckStats();
                bool blobOk = MeshRepairMetrics.VolumeIoUAtLeast(refTs, MeshRepairMetrics.SolidReference.Unoriented(tb), 0.99, out double blobIoU, stats: blobSt, useCells: false);
                Assert.Equal(baseSelfOk, selfOk);
                Assert.Equal(baseBlobOk, blobOk);
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseSelfIoU), BitConverter.DoubleToInt64Bits(selfIoU));
                    Assert.Equal(baseSelfSt.Samples, selfSt.Samples);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseBlobIoU), BitConverter.DoubleToInt64Bits(blobIoU));
                    Assert.Equal(baseBlobSt.Samples, blobSt.Samples);
                }

                // BuildCertified / certified_axis_range under Similarity.All()
                DMesh3 tCubes = Invariance.Transformed(cubes, s);
                AxisAlignedBox3d tClip = MeshRepairMetrics.TriangleBounds(tCubes);
                tClip.Expand(0.01 * tClip.DiagonalLength);
                Assert.True(VolumeEmptyRestCertificate.TryBuild(tCubes, null, tClip, out List<AxisAlignedBox3d> tCertBoxes, out _));
                SampleStrata tStrata = SampleStrata.BuildCertified(tClip, tCertBoxes);
                Assert.NotNull(tStrata);
                Assert.Equal(0.0, tStrata.RestVolume);
                var tStrataSt = new MeshRepairMetrics.VolumeCheckStats();
                var tCubesRef = new MeshRepairMetrics.SolidReference(tCubes);
                bool tStrataOk = tStrata.VolumeIoUAtLeast(tCubesRef.Inside, tCubesRef.Inside, 0.99, out double tStrataIoU, 100000, 1, 4.0, tStrataSt, pilotAlreadyPassed: true);
                Assert.Equal(baseStrataOk, tStrataOk);
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseStrataIoU), BitConverter.DoubleToInt64Bits(tStrataIoU));
                    Assert.Equal(baseStrataSt.Samples, tStrataSt.Samples);
                }
            }
        }

        // Winding-closed component gets exact r = 0 (no halo inflation);
        // an identically-shaped box with one flipped triangle has 0 boundary edges yet ∂C != 0, so it must be treated as open.
        [Fact]
        public void ClosedComponent_ZeroHalo_FlippedTriangleFallbackToOpen()
        {
            DMesh3 closed = Cube(Vector3d.Zero, 0.5);
            var bigClip = new AxisAlignedBox3d(new Vector3d(-5, -5, -5), new Vector3d(5, 5, 5));
            Assert.True(VolumeEmptyRestCertificate.TryBuild(closed, null, bigClip, out List<AxisAlignedBox3d> closedBoxes, out int compsClosed));
            Assert.Equal(1, compsClosed);
            AxisAlignedBox3d tight = MeshRepairMetrics.TriangleBounds(closed);
            Assert.Single(closedBoxes);
            Assert.Equal(tight.Min, closedBoxes[0].Min);
            Assert.Equal(tight.Max, closedBoxes[0].Max);

            // Flip triangle 0: still 0 boundary edges (!IsBoundaryEdge everywhere), but inconsistent orientation -> NOT winding-closed!
            DMesh3 flipped = new DMesh3(closed);
            flipped.ReverseTriOrientation(0);
            Assert.True(flipped.IsClosed());
            Assert.True(VolumeEmptyRestCertificate.TryBuild(flipped, null, bigClip, out List<AxisAlignedBox3d> flippedBoxes, out int compsFlipped));
            Assert.Equal(1, compsFlipped);
            Assert.True(flippedBoxes.Any(b => b.Max.x > tight.Max.x + 0.05 || b.Min.x < tight.Min.x - 0.05),
                "flipped-triangle closed shell has nonzero ∂C and must receive a conservative open halo");
        }

        // Stokes boundary-cap tightness: an open sphere with 1 tiny missing triangle keeps a tight box volume (< 1.3x sphere AABB)
        // instead of inflating by the full 4*pi*R^2 surface area, while still containing every w > 0.5 point.
        [Fact]
        public void OpenSphereWithSmallHole_StokesCapKeepsHaloTight_AndContainsSolid()
        {
            DMesh3 openSph = OpenSphere(Vector3d.Zero, 1.0, 12);
            AxisAlignedBox3d tight = MeshRepairMetrics.TriangleBounds(openSph);
            var bigClip = new AxisAlignedBox3d(new Vector3d(-5, -5, -5), new Vector3d(5, 5, 5));
            Assert.True(VolumeEmptyRestCertificate.TryBuild(openSph, null, bigClip, out List<AxisAlignedBox3d> boxes, out _));
            double sumVol = boxes.Sum(b => b.Volume);
            Assert.True(sumVol < 1.35 * tight.Volume, $"expected tight Stokes cap volume < 1.35x AABB ({tight.Volume:F2}), got {sumVol:F2}");

            var region = new MeshRepairMetrics.SampleRegion(boxes, indexOverlaps: true);
            var tree = new DMeshAABBTree3(openSph, true);
            for (int ix = -4; ix <= 4; ++ix)
                for (int iy = -4; iy <= 4; ++iy)
                    for (int iz = -4; iz <= 4; ++iz) {
                        Vector3d p = new Vector3d(ix * 0.3, iy * 0.3, iz * 0.3);
                        if (tree.FastWindingNumber(p) > 0.5)
                            Assert.True(region.Contains(p), $"Stokes cap region missed solid point {p}");
                    }
        }

        // Lever 2a performance & exact empty-rest early-stop on sparse >64-component scenes (fails on pre-2a code):
        // Before lever 2a, PlateScene(17) vs itself took 103,125 samples (restWeight pinned IoULow to 0.0088);
        // with lever 2a, CertifiedEmptyRest == true and it early-stops at <= 25,000 samples.
        [Fact]
        public void SparsePlates_CertifiedEmptyRest_EarlyStopsOnSelfAndBlob()
        {
            DMesh3 scene17 = PlateScene(17), copy17 = new DMesh3(scene17);
            var reg17 = MeshRepairMetrics.sample_region(scene17, copy17);
            Assert.True(reg17.CertifiedEmptyRest);
            Assert.False(reg17.WholeBox);
            Assert.True(reg17.BoxVolumeSum < 60.0, $"expected tight box volume sum < 60, got {reg17.BoxVolumeSum:F2}");

            var selfStats = new MeshRepairMetrics.VolumeCheckStats();
            bool selfOk = MeshRepairMetrics.VolumeIoUAtLeast(
                new MeshRepairMetrics.SolidReference(scene17), MeshRepairMetrics.SolidReference.Unoriented(copy17),
                0.99, out double selfIoU, stats: selfStats, useCells: false);
            Assert.True(selfOk);
            Assert.Equal(1.0, selfIoU);
            Assert.True(selfStats.Samples <= 25000, $"expected early stop <= 25000 samples (was 103125 pre-2a), got {selfStats.Samples}");
            Assert.True(selfStats.IoULow > 0.99, $"expected IoULow > 0.99, got {selfStats.IoULow}");

            DMesh3 scene32 = PlateScene(32), blob32 = Blobs(32, 0.5);
            var blobStats = new MeshRepairMetrics.VolumeCheckStats();
            bool blobOk = MeshRepairMetrics.VolumeIoUAtLeast(
                new MeshRepairMetrics.SolidReference(scene32), MeshRepairMetrics.SolidReference.Unoriented(blob32),
                0.99, out double blobIoU, stats: blobStats, useCells: false);
            Assert.False(blobOk);
            Assert.InRange(blobIoU, 0.001, 0.2);
            Assert.Equal(100000 / 32, blobStats.Samples);
        }

        // Certified SampleStrata (restWeight = 0 exact) for sparse closed boxes inside a huge scene box:
        // uncertified SampleStrata cannot early-stop at IoU = 1.0 because huge restWeight keeps IoULow < 0.99;
        // BuildCertified sets RestVolume = 0 and early-stops in round 1 (<= 12,500 samples) with IoULow > 0.99.
        [Fact]
        public void CertifiedSampleStrata_HasZeroRestWeight_AndEarlyStopsOnIoUOne()
        {
            DMesh3 scene = Cube(Vector3d.Zero, 1.0);
            MeshEditor.Append(scene, Cube(new Vector3d(50, 50, 50), 1.0));
            AxisAlignedBox3d clip = MeshRepairMetrics.TriangleBounds(scene);
            clip.Expand(0.01 * clip.DiagonalLength);
            Assert.True(VolumeEmptyRestCertificate.TryBuild(scene, null, clip, out List<AxisAlignedBox3d> certBoxes, out _));

            SampleStrata uncert = SampleStrata.Build(clip, scene, null);
            Assert.NotNull(uncert);
            Assert.False(uncert.EmptyRestCertified);
            Assert.True(uncert.RestVolume > 1000.0);

            SampleStrata cert = SampleStrata.BuildCertified(clip, certBoxes);
            Assert.NotNull(cert);
            Assert.True(cert.EmptyRestCertified);
            Assert.Equal(0.0, cert.RestVolume);

            var reference = new MeshRepairMetrics.SolidReference(scene);
            var uncertStats = new MeshRepairMetrics.VolumeCheckStats();
            uncert.VolumeIoUAtLeast(reference.Inside, reference.Inside, 0.99, out _, 100000, 1, 4.0, uncertStats, pilotAlreadyPassed: true);
            Assert.Equal(100000, uncertStats.Samples);

            var certStats = new MeshRepairMetrics.VolumeCheckStats();
            bool ok = cert.VolumeIoUAtLeast(reference.Inside, reference.Inside, 0.99, out double iou, 100000, 1, 4.0, certStats, pilotAlreadyPassed: true);
            Assert.True(ok);
            Assert.Equal(1.0, iou);
            Assert.True(certStats.Samples <= 12500, $"expected certified strata early stop <= 12500, got {certStats.Samples}");
            Assert.True(certStats.IoULow > 0.99, $"expected IoULow > 0.99, got {certStats.IoULow}");
        }

        // Determinism, forced parallel handover == forward serial == reverse serial, and reuse on a certified sparse scene.
        [Fact]
        public void Deterministic_ForcedParallelEqualsSerial_AndReuse()
        {
            DMesh3 scene = PlateScene(17), copy = new DMesh3(scene), blob = Blobs(17, 0.5);
            var refScene = new MeshRepairMetrics.SolidReference(scene);
            var refCopy = MeshRepairMetrics.SolidReference.Unoriented(copy);
            var refBlob = MeshRepairMetrics.SolidReference.Unoriented(blob);

            // Forced parallel handover vs reuse vs forward serial vs reverse serial
            MeshRepairMetrics.VolumeCheckStats stPar = new MeshRepairMetrics.VolumeCheckStats();
            double iouPar = 0;
            bool okPar = false;
            long prevBudget = gParallel.SmallLoopBudgetTicksOnThisThread;
            try {
                gParallel.SmallLoopBudgetTicksOnThisThread = 1;
                okPar = MeshRepairMetrics.VolumeIoUAtLeast(refScene, refBlob, 0.99, out iouPar, stats: stPar, useCells: false);
            } finally {
                gParallel.SmallLoopBudgetTicksOnThisThread = prevBudget;
            }

            var stReuse = new MeshRepairMetrics.VolumeCheckStats();
            bool okReuse = MeshRepairMetrics.VolumeIoUAtLeast(refScene, refBlob, 0.99, out double iouReuse, stats: stReuse, useCells: false);

            foreach (int order in new[] { 0, -1 }) {
                var stSer = new MeshRepairMetrics.VolumeCheckStats();
                double iouSer = 0;
                bool okSer = false;
                bool prevSer = gParallel.SerialOnThisThread;
                int prevOrd = gParallel.SerialOrderOnThisThread;
                try {
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    okSer = MeshRepairMetrics.VolumeIoUAtLeast(refScene, refBlob, 0.99, out iouSer, stats: stSer, useCells: false);
                } finally {
                    gParallel.SerialOrderOnThisThread = prevOrd;
                    gParallel.SerialOnThisThread = prevSer;
                }
                Assert.Equal(okPar, okSer);
                Assert.Equal(BitConverter.DoubleToInt64Bits(iouPar), BitConverter.DoubleToInt64Bits(iouSer));
                Assert.Equal(stPar.Samples, stSer.Samples);
            }

            Assert.False(okPar);
            Assert.Equal(okPar, okReuse);
            Assert.Equal(BitConverter.DoubleToInt64Bits(iouPar), BitConverter.DoubleToInt64Bits(iouReuse));
            Assert.Equal(stPar.Samples, stReuse.Samples);

            // Self-IoU determinism and reuse
            var stSelf1 = new MeshRepairMetrics.VolumeCheckStats();
            bool okSelf1 = MeshRepairMetrics.VolumeIoUAtLeast(refScene, refCopy, 0.99, out double iouSelf1, stats: stSelf1, useCells: false);
            var stSelf2 = new MeshRepairMetrics.VolumeCheckStats();
            bool okSelf2 = MeshRepairMetrics.VolumeIoUAtLeast(refScene, refCopy, 0.99, out double iouSelf2, stats: stSelf2, useCells: false);
            Assert.True(okSelf1 && okSelf2);
            Assert.Equal(BitConverter.DoubleToInt64Bits(iouSelf1), BitConverter.DoubleToInt64Bits(iouSelf2));
            Assert.Equal(stSelf1.Samples, stSelf2.Samples);
        }

        // Similarity.All() on open sphere vs shifted sphere (exercises Stokes boundary cap + closed/open mix):
        // exact 2^k frames are bit-for-bit identical in IoU/missing/extra/samples; non-exact frames give the same verdict.
        [Fact]
        public void SimilarityAll_ExactFramesBitIdentical_AndVerdictsInvariant()
        {
            DMesh3 openSph = OpenSphere(Vector3d.Zero, 1.0, 6);
            DMesh3 shiftedSph = new Sphere3Generator_NormalizedCube() { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            MeshTransforms.Translate(shiftedSph, new Vector3d(0.05, 0, 0));
            var baseStats = new MeshRepairMetrics.VolumeCheckStats();
            bool baseOk = MeshRepairMetrics.VolumeIoUAtLeast(
                new MeshRepairMetrics.SolidReference(openSph), MeshRepairMetrics.SolidReference.Unoriented(shiftedSph),
                0.99, out double baseIoU, stats: baseStats, useCells: false);
            double baseVIoU = MeshRepairMetrics.VolumeIoU(openSph, shiftedSph, out double baseMiss, out double baseExtra, samples: 10000);
            Assert.False(baseOk);
            Assert.InRange(baseVIoU, 0.90, 0.96);

            foreach (Similarity s in Similarity.All()) {
                if (s == Similarity.Identity) continue;
                DMesh3 tsA = Invariance.Transformed(openSph, s);
                DMesh3 tsB = Invariance.Transformed(shiftedSph, s);
                var st = new MeshRepairMetrics.VolumeCheckStats();
                bool ok = MeshRepairMetrics.VolumeIoUAtLeast(
                    new MeshRepairMetrics.SolidReference(tsA), MeshRepairMetrics.SolidReference.Unoriented(tsB),
                    0.99, out double iou, stats: st, useCells: false);
                double viou = MeshRepairMetrics.VolumeIoU(tsA, tsB, out double miss, out double extra, samples: 10000);
                Assert.Equal(baseOk, ok);
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseIoU), BitConverter.DoubleToInt64Bits(iou));
                    Assert.Equal(baseStats.Samples, st.Samples);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseVIoU), BitConverter.DoubleToInt64Bits(viou));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseMiss), BitConverter.DoubleToInt64Bits(miss));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseExtra), BitConverter.DoubleToInt64Bits(extra));
                } else {
                    Assert.True(Math.Abs(baseVIoU - viou) < 0.025, $"{s.Name}: {viou} vs {baseVIoU}");
                }
            }
        }

        // Small open solid + huge flat open sheet (<= 64 and > 64 components): open-sheet halo inflates certRegion
        // well above the small solid, so low-hit / 0-hit paths MUST still consult SampleStrata (#1985/#2005) and never silently return NaN.
        [Theory]
        [InlineData(5)]
        [InlineData(66)]
        public void SmallSolidWithLargeOpenSheet_ConsultsStrata_NeverSilentNaN(int smallCount)
        {
            var input = new DMesh3();
            var result = new DMesh3();
            for (int i = 0; i < smallCount; ++i) {
                Vector3d c = new Vector3d((i % 10) * 1.2, (i / 10) * 1.2, 0);
                // Nearly-closed open sphere (no closed component, so ClosedOnly fallback is null if VolumeIoU returns NaN)
                DMesh3 s = OpenSphere(c, 0.4, 6);
                MeshEditor.Append(input, s);
                if (i < smallCount - 1)
                    MeshEditor.Append(result, Cube(c, 0.3));
            }
            // Large flat open sheet far away (20x20 -> halo radius ~9 -> halo volume ~18k swamps small spheres)
            var sheet = new DMesh3();
            int a = sheet.AppendVertex(new Vector3d(100, -10, -10));
            int b = sheet.AppendVertex(new Vector3d(100, 10, -10));
            int c2 = sheet.AppendVertex(new Vector3d(100, 10, 10));
            int d = sheet.AppendVertex(new Vector3d(100, -10, 10));
            sheet.AppendTriangle(a, b, c2);
            sheet.AppendTriangle(a, c2, d);
            MeshEditor.Append(input, sheet);
            MeshEditor.Append(result, sheet);

            double viou = MeshRepairMetrics.VolumeIoU(input, result, out _, out _, samples: 20000);
            Assert.False(double.IsNaN(viou), $"VolumeIoU silently returned NaN for {smallCount} small solids + huge open sheet");
            Assert.InRange(viou, 0.05, 0.98);

            bool ok = MeshRepairMetrics.VolumeIoUAtLeast(
                new MeshRepairMetrics.SolidReference(input), MeshRepairMetrics.SolidReference.Unoriented(result),
                0.99, out double atLeastIoU, samples: 20000, useCells: false);
            Assert.False(ok);
            Assert.False(double.IsNaN(atLeastIoU));
        }

        // Cap boundary MaxEarlierOverlaps = 32 vs 33 in sample_region:
        // 33 mutually overlapping boxes (32 earlier overlaps on the last box) stay direct SampleRegion;
        // 34 mutually overlapping boxes (33 earlier overlaps > 32) inside a larger scene switch to certified SampleStrata.
        [Fact]
        public void SampleRegion_MaxEarlierOverlapsCap_SwitchesToCertifiedStrata()
        {
            DMesh3 BuildCluster(int overlappingCubes)
            {
                var m = new DMesh3();
                for (int i = 0; i < overlappingCubes; ++i)
                    MeshEditor.Append(m, Cube(new Vector3d(i * 0.01, i * 0.01, i * 0.01), 0.5));
                // Far cube so clip is much larger than the cluster (tighterThanClip == true)
                MeshEditor.Append(m, Cube(new Vector3d(40, 40, 40), 0.5));
                return m;
            }

            DMesh3 atCap = BuildCluster(33); // 33 mutually overlapping cubes -> MaxEarlierOverlaps == 32
            MeshRepairMetrics.SampleRegion regAt = MeshRepairMetrics.sample_region(atCap, null);
            Assert.True(regAt.CertifiedEmptyRest);
            Assert.False(regAt.WholeBox);
            Assert.Equal(32, regAt.MaxEarlierOverlaps);

            DMesh3 overCap = BuildCluster(34); // 34 mutually overlapping cubes -> MaxEarlierOverlaps == 33 > 32
            MeshRepairMetrics.SampleRegion regOver = MeshRepairMetrics.sample_region(overCap, null);
            Assert.True(regOver.CertifiedEmptyRest);
            Assert.True(regOver.WholeBox);
            Assert.NotNull(regOver.Strata);
            Assert.True(regOver.Strata.EmptyRestCertified);
            Assert.Equal(0.0, regOver.Strata.RestVolume);

            var st = new MeshRepairMetrics.VolumeCheckStats();
            bool ok = MeshRepairMetrics.VolumeIoUAtLeast(
                new MeshRepairMetrics.SolidReference(overCap), MeshRepairMetrics.SolidReference.Unoriented(new DMesh3(overCap)),
                0.99, out double iou, stats: st, useCells: false);
            Assert.True(ok);
            Assert.Equal(1.0, iou);
            Assert.True(st.Samples <= 32000, $"expected certified strata fallback early stop <= 32000 (3125 + <=25000), got {st.Samples}");
        }

        // Custom inside predicate (SolidReference with Tree == null) sets certifiedWinding = false so the empty-rest
        // certificate does not clip a synthetic solid lying outside the mesh's component boxes.
        [Fact]
        public void CustomInsidePredicate_WithoutTree_IsNotClippedByMeshCertificate()
        {
            DMesh3 meshA = Cube(Vector3d.Zero, 0.5);
            MeshEditor.Append(meshA, Cube(new Vector3d(10, 0, 0), 0.5));
            DMesh3 meshB = new DMesh3(meshA);
            // Synthetic solid lives at (5, 0, 0) -- strictly outside both closed cubes' boxes, inside scene clip!
            Func<Vector3d, bool> customRef = p => (p - new Vector3d(5, 0, 0)).LengthSquared < 0.25;
            var refCustom = new MeshRepairMetrics.SolidReference(meshA, customRef);
            var resWinding = MeshRepairMetrics.SolidReference.Unoriented(meshB);

            // Without clipping to meshA/meshB's tight boxes, the synthetic solid at (5, 0, 0) is disjoint from meshB -> false, iou ~ 0.
            // If certifiedWinding were erroneously true, meshA/meshB boxes wouldn't cover (5, 0, 0) and it would return NaN/true!
            bool ok = MeshRepairMetrics.VolumeIoUAtLeast(refCustom, resWinding, 0.99, out double iou, samples: 20000, useCells: false);
            Assert.False(ok);
            Assert.Equal(0.0, iou);
        }

        // Robustness: MaxPairwiseOpen boundary (256 vs 257), NaN on tri.b/tri.c (closed & open), infinite extents,
        // extreme scales (2^-600, 2^+600), subnormal Stokes apex, and UTM / huge-offset SampleStrata.BuildCertified.
        [Fact]
        public void EdgeCases_Boundaries_NaN_Extremes_AndLargeOffsetStrata()
        {
            // MaxPairwiseOpen = 256 boundary (256 pairwise vs 257 universal O(k))
            foreach (int count in new[] { 256, 257 }) {
                var many = new DMesh3();
                for (int i = 0; i < count; ++i) {
                    double x = 10.0 * i;
                    int a = many.AppendVertex(new Vector3d(x, 0, 0));
                    int b = many.AppendVertex(new Vector3d(x + 0.05, 0, 0));
                    int c = many.AppendVertex(new Vector3d(x + 0.05, 0.05, 0));
                    many.AppendTriangle(a, b, c);
                }
                AxisAlignedBox3d clip = MeshRepairMetrics.TriangleBounds(many);
                clip.Expand(1.0);
                Assert.True(VolumeEmptyRestCertificate.TryBuild(many, null, clip, out List<AxisAlignedBox3d> boxes, out int comps));
                Assert.Equal(count, comps);
                Assert.True(boxes.Count > 0);
            }

            // Repeated-vertex degenerate triangle: exact zero area -> empty boxes, no NaN/throw
            var rep = new DMesh3();
            int r0 = rep.AppendVertex(new Vector3d(0, 0, 0));
            int r1 = rep.AppendVertex(new Vector3d(0, 0, 0));
            int r2 = rep.AppendVertex(new Vector3d(2, 0, 0));
            rep.AppendTriangle(r0, r1, r2);
            var unitClip = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(3, 1, 1));
            Assert.True(VolumeEmptyRestCertificate.TryBuild(rep, null, unitClip, out List<AxisAlignedBox3d> repBoxes, out _));
            Assert.Empty(repBoxes);

            // Collinear zero-area degenerate triangle: outward-rounded ExactInterval gives tiny finite volume (< 1e-100), no NaN/throw
            var degen = new DMesh3();
            int v0 = degen.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = degen.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = degen.AppendVertex(new Vector3d(2, 0, 0));
            degen.AppendTriangle(v0, v1, v2);
            Assert.True(VolumeEmptyRestCertificate.TryBuild(degen, null, unitClip, out List<AxisAlignedBox3d> degenBoxes, out _));
            Assert.True(degenBoxes.Sum(b => b.Volume) < 1e-100);

            // NaN at tri.a, tri.b, tri.c (including repeated-vertex open triangle and closed mesh with NaN on non-first vertex)
            var badA = new DMesh3();
            badA.AppendTriangle(badA.AppendVertex(new Vector3d(double.NaN, 0, 0)), badA.AppendVertex(new Vector3d(1, 0, 0)), badA.AppendVertex(new Vector3d(0, 1, 0)));
            Assert.False(VolumeEmptyRestCertificate.TryBuild(badA, null, unitClip, out _, out _));

            var badRepC = new DMesh3();
            badRepC.AppendTriangle(badRepC.AppendVertex(new Vector3d(0, 0, 0)), badRepC.AppendVertex(new Vector3d(0, 0, 0)), badRepC.AppendVertex(new Vector3d(double.NaN, 0, 0)));
            Assert.False(VolumeEmptyRestCertificate.TryBuild(badRepC, null, unitClip, out _, out _));

            DMesh3 closedNaN = Cube(Vector3d.Zero, 0.5);
            // Set the highest vertex id to NaN (unlikely to be tri.a on every incident triangle, exercising GetVertex(b/c))
            closedNaN.SetVertex(closedNaN.MaxVertexID - 1, new Vector3d(0, double.NaN, 0));
            Assert.False(VolumeEmptyRestCertificate.TryBuild(closedNaN, null, unitClip, out _, out _));

            // Null input and infinite-extent boxes (-1e308 to +1e308 -> Width == +Infinity) decline cleanly
            Assert.False(VolumeEmptyRestCertificate.TryBuild(null, null, unitClip, out _, out _));
            var infClip = new AxisAlignedBox3d(new Vector3d(-1e308, -1e308, -1e308), new Vector3d(1e308, 1e308, 1e308));
            Assert.False(VolumeEmptyRestCertificate.TryBuild(Cube(Vector3d.Zero, 0.5), null, infClip, out _, out _));
            Assert.Null(SampleStrata.BuildCertified(infClip, new List<AxisAlignedBox3d> { unitClip }));

            // Extreme scales (2^-600, 2^+600) and subnormal Stokes cap coordinates: finite or clean false, never throws/NaN
            foreach (double s in new[] { Math.Pow(2.0, -600), Math.Pow(2.0, 600) }) {
                DMesh3 tiny = OpenSphere(Vector3d.Zero, s, 4);
                AxisAlignedBox3d c = MeshRepairMetrics.TriangleBounds(tiny);
                c.Expand(s);
                bool ok = VolumeEmptyRestCertificate.TryBuild(tiny, null, c, out List<AxisAlignedBox3d> sBoxes, out _);
                if (ok)
                    Assert.All(sBoxes, b => Assert.True(VolumeEmptyRestCertificate.IsFinitePositiveBox(b)));
            }
            var subMesh = new DMesh3();
            int s0 = subMesh.AppendVertex(new Vector3d(double.Epsilon, 3 * double.Epsilon, double.Epsilon));
            int s1 = subMesh.AppendVertex(new Vector3d(3 * double.Epsilon, 3 * double.Epsilon, double.Epsilon));
            int s2 = subMesh.AppendVertex(new Vector3d(3 * double.Epsilon, 5 * double.Epsilon, 3 * double.Epsilon));
            subMesh.AppendTriangle(s0, s1, s2);
            var subClip = new AxisAlignedBox3d(new Vector3d(-1e-300, -1e-300, -1e-300), new Vector3d(1e-300, 1e-300, 1e-300));
            VolumeEmptyRestCertificate.TryBuild(subMesh, null, subClip, out List<AxisAlignedBox3d> subBoxes, out _);
            Assert.All(subBoxes, b => Assert.True(VolumeEmptyRestCertificate.IsFinitePositiveBox(b)));

            // Large-offset / UTM SampleStrata.BuildCertified: stays bounded by MaxCells and returns cleanly without hang/OOM
            foreach (double offset in new[] { 6e6, 1e15 }) {
                var box = new AxisAlignedBox3d(new Vector3d(offset, offset, 0), new Vector3d(offset + 1000, offset + 1000, 1000));
                var parts = new List<AxisAlignedBox3d> {
                    new AxisAlignedBox3d(new Vector3d(offset + 1, offset + 1, 1), new Vector3d(offset + 1.001, offset + 1.001, 1.001)),
                    new AxisAlignedBox3d(new Vector3d(offset + 998, offset + 998, 998), new Vector3d(offset + 998.001, offset + 998.001, 998.001))
                };
                SampleStrata st = SampleStrata.BuildCertified(box, parts);
                Assert.NotNull(st);
                Assert.True(st.EmptyRestCertified);
                Assert.Equal(0.0, st.RestVolume);
                Assert.True(st.HasCore);
            }
        }
    }
}
