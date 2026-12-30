using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3130: inputs on which the search ran out of its budgets (plates with holes) or the hulls of the two halves of a cut overlapped.
    /// </summary>
    public class MeshConvexDecompositionReliabilityTests
    {
        static DMesh3 Prism(int n, double r, double cx, double cy, double z0, double z1)
        {
            var m = new DMesh3();
            foreach (double z in new[] { z0, z1 })
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(cx + r * Math.Cos(2 * Math.PI * i / n), cy + r * Math.Sin(2 * Math.PI * i / n), z));
            for (int i = 1; i + 1 < n; ++i) {
                m.AppendTriangle(0, i + 1, i);
                m.AppendTriangle(n, n + i, n + i + 1);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        // a plate of nx times ny unit cells, each with a hole of radius 0.35
        internal static DMesh3 Plate(int nx, int ny, int sides, double thickness)
        {
            DMesh3 m = MeshConvexDecompositionTests.MakeBox(0, 0, 0, nx, ny, thickness);
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    var cut = new ExactMeshBoolean(m, Prism(sides, 0.35, i + 0.5, j + 0.5, -1, 1 + thickness), ExactMeshBoolean.Operations.Difference);
                    Assert.True(cut.Compute() && cut.RoundingClean, cut.Error);
                    m = cut.Result;
                }
            return m;
        }

        internal static DMesh3 Rotated(DMesh3 mesh, double degrees)
        {
            var m = new DMesh3(mesh);
            Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, rot * m.GetVertex(vid));
            return m;
        }

        // No single cut lowers the excess volume of such a plate much, and a few samples miss the holes: the search sliced the plate
        // into layers or peeled strips off until MaxHulls or MaxDepth stopped it.
        [Theory]
        [InlineData(3, 2, 8, 0.1, 0)]    // needs the check of solved states with all samples
        [InlineData(3, 2, 8, 0.1, 37)]
        [InlineData(3, 3, 6, 0.1, 0)]
        [InlineData(4, 2, 8, 0.5, 37)]
        [InlineData(5, 3, 8, 0.1, 37)]
        [InlineData(4, 4, 6, 0.2, 0)]    // has pieces just above the threshold whose samples are below it
        public void PlateWithHoles_Succeeds(int nx, int ny, int sides, double thickness, double degrees)
        {
            DMesh3 plate = Rotated(Plate(nx, ny, sides, thickness), degrees);
            var d = new MeshConvexDecomposition(plate);
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            // (every piece within the threshold was checked by the operation; here the parts, hulls, volumes and overlaps)
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(plate, d, checkCertifiedConcavity: false);
            Assert.All(d.Pieces, p => Assert.True(p.ConcavityCertified));
            Assert.True(d.MaxConcavity <= d.ConcavityThreshold * d.ReferenceScale);
        }

        // The number of hulls shows what the terms of the search score do: without the section area the plate is cut into layers (19 hulls),
        // without the excess volume the ring needs 13 (upright) and 15 (tilted).
        [Fact]
        public void HullCounts_StayLow()
        {
            DMesh3 plate = Rotated(Plate(2, 1, 8, 0.1), 37);
            var ring = new ExactMeshBoolean(Prism(24, 1.0, 0, 0, 0, 0.2), Prism(24, 0.8, 0, 0, -1, 1), ExactMeshBoolean.Operations.Difference);
            Assert.True(ring.Compute() && ring.RoundingClean, ring.Error);
            foreach (var (name, mesh, most) in new[] { ("plate", plate, 14), ("ring", ring.Result, 11), ("tilted ring", Rotated(ring.Result, 37), 11) }) {
                var d = new MeshConvexDecomposition(mesh);
                Assert.True(d.Compute(), name + ": " + d.Error);
                Assert.True(d.Hulls.Count <= most, $"{name}: {d.Hulls.Count} hulls, at most {most} expected");
            }
        }

        // A plate with one hole in all frames: the weights of the search score must not depend on the units.
        [Fact]
        public void PlateWithHole_SimilarityInvariance()
        {
            DMesh3 plate = Plate(1, 1, 12, 0.1);
            var d0 = new MeshConvexDecomposition(plate);
            Assert.True(d0.Compute(), d0.Error);
            foreach (Similarity sim in Similarity.All()) {
                if (sim == Similarity.RotatedUtmMillimetre)
                    continue;   // (PlateWithHole_RotatedMillimetreUtm_ValidOrRefusedAsOverlap)
                DMesh3 m = Invariance.Transformed(plate, sim);
                var d = new MeshConvexDecomposition(m);
                Assert.True(d.Compute(), sim.Name + ": " + d.Error);
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, checkCertifiedConcavity: false);
                Assert.True(d.Hulls.Count <= 2 * d0.Hulls.Count, $"{sim.Name}: {d.Hulls.Count} hulls instead of {d0.Hulls.Count}");
                if (!sim.IsExact)
                    continue;
                Assert.Equal(d0.Hulls.Count, d.Hulls.Count);
                for (int i = 0; i < d.Hulls.Count; ++i) {
                    DMesh3 back = Invariance.MappedBack(d.Hulls[i], sim);
                    Assert.Equal(d0.Hulls[i].Vertices(), back.Vertices());
                    Assert.Equal(d0.Hulls[i].Triangles(), back.Triangles());
                }
            }
        }

        // A plate of 1 mm at UTM coordinates: writing the hulls back rounds them by up to 5e-10 m, more than the contact tolerance, so two
        // hulls at one cut can overlap. That is refused, never returned as a success.
        [Fact]
        public void PlateWithHole_RotatedMillimetreUtm_ValidOrRefusedAsOverlap()
        {
            DMesh3 plate = Plate(1, 1, 12, 0.1);
            const int angles = 8;
            int refused = 0;
            for (int i = 0; i < angles; ++i) {
                Similarity sim = i == 0 ? Similarity.RotatedUtmMillimetre
                    : new Similarity("angle " + i, 1e-3, Matrix3d.AxisAngleD(new Vector3d(i % 3, 1, i % 2), 7 + 11 * i), new Vector3d(632117.25, 5712043.5, 113.75));
                DMesh3 m = Invariance.Transformed(plate, sim);
                var d = new MeshConvexDecomposition(m) { AllowOverlapFallback = false };
                if (!d.Compute()) {
                    Assert.Contains("overlap", d.Error);
                    refused++;
                    continue;
                }
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, checkCertifiedConcavity: false);
            }
            Assert.InRange(refused, 0, angles - 1);   // (about half of the angles, by the luck of the rounding)
        }

        [Fact]
        public void PlateWithHoles_SerialEqualsParallel_AndReuse()
        {
            DMesh3 plate = Rotated(Plate(1, 1, 8, 0.1), 37);
            var serial = new MeshConvexDecomposition(plate) { MaxThreads = 1 };
            var parallel = new MeshConvexDecomposition(plate) { MaxThreads = 8 };
            Assert.True(serial.Compute(), serial.Error);
            for (int run = 0; run < 2; ++run) {
                Assert.True(parallel.Compute(), parallel.Error);
                Assert.Equal(serial.Counts.OrderBy(k => k.Key), parallel.Counts.OrderBy(k => k.Key));
                Assert.Equal(serial.Hulls.Count, parallel.Hulls.Count);
                for (int i = 0; i < serial.Hulls.Count; ++i) {
                    Assert.Equal(serial.Hulls[i].Vertices(), parallel.Hulls[i].Vertices());
                    Assert.Equal(serial.Hulls[i].Triangles(), parallel.Hulls[i].Triangles());
                }
            }
        }

        // MaxHulls limits the result; the pieces before merging may be more.
        [Fact]
        public void MaxHulls_LimitsTheMergedResult()
        {
            DMesh3 plate = Plate(3, 3, 6, 0.1);
            var free = new MeshConvexDecomposition(plate);
            Assert.True(free.Compute(), free.Error);
            int hulls = free.Hulls.Count;
            Assert.True(free.Counts["merges"] > 2, "the case must need more pieces before merging");

            var tight = new MeshConvexDecomposition(plate) { MaxHulls = hulls };
            Assert.True(tight.Compute(), tight.Error);
            Assert.Equal(hulls, tight.Hulls.Count);

            // too few: refused, with a result that keeps the limit and the volume
            var tooFew = new MeshConvexDecomposition(Plate(1, 1, 12, 0.1)) { MaxHulls = 3 };
            Assert.False(tooFew.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, tooFew.Status);
            Assert.InRange(tooFew.Hulls.Count, 1, 3);
            Assert.Equal(tooFew.InputVolume, tooFew.Pieces.Sum(p => p.PartVolume), 9);
        }

        // If the longer run fails, the state at MaxHulls is still the result.
        [Fact]
        public void MaxHulls_FailureOfTheLongerRun_KeepsThePartialResult()
        {
            var cut = new ExactMeshBoolean(MeshConvexDecompositionTests.MakeBox(0, 0, 0, 3, 3, 0.1), MeshConvexDecompositionTests.MakeBox(1, 1, -1, 2, 2, 1), ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute() && cut.RoundingClean, cut.Error);
            int calls = 0;
            var d = new MeshConvexDecomposition(cut.Result) { MaxHulls = 2, RankedPlanesTestHook = r => ++calls == 2 ? new List<MeshConvexDecomposition.CuttingPlane>() : r };
            Assert.False(d.Compute());
            Assert.Equal(2, calls);
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, d.Status);
            Assert.Equal(2, d.Hulls.Count);
            Assert.Equal(d.InputVolume, d.Pieces.Sum(p => p.PartVolume), 9);
        }

        // The state at MaxHulls is a copy: the longer run goes on with its own pieces.
        [Theory]
        [InlineData(6, 0.03)]
        [InlineData(8, 0.02)]
        public void BackAtMaxHulls_NoPieceIsLost(int maxHulls, double threshold)
        {
            DMesh3 torus = MeshConvexDecompositionTests.BuildTorus(8, 4, 1.0, 0.35);
            var d = new MeshConvexDecomposition(torus) { MaxHulls = maxHulls, ConcavityThreshold = threshold };
            d.Compute();
            Assert.InRange(d.Pieces.Sum(p => p.PartVolume) / d.InputVolume, 1 - 1e-5, 1 + 1e-5);
        }

        // A cut can leave a small separate part in one half, here the top of a bump. The repair of that half must not take it for debris.
        [Fact]
        public void SmallSeparatePartOfAHalf_IsNotLost()
        {
            var q = new Quaterniond(-0.3911564979604842, -0.4017804817082616, -0.824059419397238, 0.08059225722272698);
            // (the triangles matter: the hull of the turned corners, not MakeBox)
            DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) => ConvexHull3.Compute(
                (from x in new[] { x0, x1 } from y in new[] { y0, y1 } from z in new[] { z0, z1 } select q * new Vector3d(x, y, z)).ToList());
            DMesh3 solid = Box(0, 0, 0, 4, 3, 0.5);
            foreach (var (hole, x, y, s) in new[] {
                (false, 2.151297152578503, 1.2383707227364047, 0.004422904645120675), (true, 1.9745750771717052, 0.503530942138066, 0.3393651111413369),
                (false, 0.7522613526099646, 1.127519782226309, 0.5446554976056711), (true, 1.1165515757708584, 0.21348056207107408, 0.005422247386163374) }) {
                var op = new ExactMeshBoolean(solid, hole ? Box(x, y, -1, x + s, y + s, 1) : Box(x, y, 0.25, x + s, y + s, 0.5 + 3 * s),
                    hole ? ExactMeshBoolean.Operations.Difference : ExactMeshBoolean.Operations.Union);
                Assert.True(op.Compute(), op.Error);
                solid = op.Result;
            }
            var d = new MeshConvexDecomposition(solid);
            Assert.True(d.Compute(), d.Error);
            Assert.InRange(d.Pieces.Sum(p => p.PartVolume) / d.InputVolume, 1 - 1e-9, 1 + 1e-9);
            var sides = d.Hulls.Select(h => {
                var hull = new ConvexHull3(h) { BuildMesh = false };
                Assert.True(hull.Compute(), hull.Error);
                MeshConvexDecomposition.HullPlanes(hull, out List<Vector3d> normals, out List<double> offsets);
                return (normals, offsets);
            }).ToList();
            foreach (Vector3d v in solid.Vertices())
                Assert.Contains(sides, h => h.normals.Zip(h.offsets, (n, o) => n.Dot(v) - o).Max() <= 1e-7 * d.ReferenceScale);
        }

        // A plate with a row of low bumps, as raised letters: one cut along the plate leaves the bumps apart. They merge across their gaps.
        [Fact]
        public void RowOfBumpsOnAPlate_OneHullForTheRow()
        {
            DMesh3 plate = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 10, 6, 1);
            var bumps = Enumerable.Range(0, 6).Select(i => MeshConvexDecompositionTests.MakeBox(1 + 1.4 * i, 2.5, 0.5, 2 + 1.4 * i, 3.5, 2.2)).ToArray();
            DMesh3 m = MeshConvexDecompositionTests.ExactUnion(new[] { plate }.Concat(bumps).ToArray());
            foreach (Similarity sim in new[] { Similarity.All().First(s => s.IsExact), Similarity.All().First(s => !s.IsExact) }) {
                DMesh3 moved = Invariance.Transformed(m, sim);
                var d = new MeshConvexDecomposition(moved);
                Assert.True(d.Compute(), d.Error);
                Assert.InRange(d.Hulls.Count, 2, 3);
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(moved, d, d.ConcavityThreshold * d.ReferenceScale);
            }
        }

        // The greedy search weighs the concavity as the tree does. With its full weight it slices the plate thinner until MaxHulls ends it.
        [Fact]
        public void GreedySearch_PlateWithThreeHoles_StaysWithinEightHulls()
        {
            DMesh3 plate = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 7, 3, 0.3);
            for (int i = 0; i < 3; ++i) {
                var cut = new ExactMeshBoolean(plate, MeshConvexDecompositionTests.MakeBox(2 * i + 1, 1, -1, 2 * i + 2, 2, 2), ExactMeshBoolean.Operations.Difference);
                Assert.True(cut.Compute(), cut.Error);
                plate = cut.Result;
            }
            var d = new MeshConvexDecomposition(plate) { SearchStrategy = ConvexSearchStrategy.Greedy, MaxHulls = 8 };
            Assert.True(d.Compute(), d.Error);
        }

        // Two bodies with a gap that a hull over both would close within the threshold stay two hulls.
        [Fact]
        public void SeparateBodies_AreNotMergedAcrossTheirGap()
        {
            DMesh3 m = MeshConvexDecompositionTests.MakeBox(0, 0, 0, 1, 1, 0.1);     // (low: the sides of the gap are near the hull)
            MeshEditor.Append(m, MeshConvexDecompositionTests.MakeBox(1.02, 0, 0, 2.02, 1, 0.1));
            var d = new MeshConvexDecomposition(m);
            Assert.True(d.Compute(), d.Error);
            Assert.Equal(2, d.Hulls.Count);
        }

        // Cuts through three vertices of a tilted torus leave needles on the cut. Their repair must not push a vertex over the cut plane:
        // the hulls of the halves would overlap there.
        [Theory]
        [InlineData(10, 6, 37, 16, 30, 0)]
        [InlineData(10, 6, 37, 28, 18, 39)]
        [InlineData(24, 8, 0, 130, 131, 62)]
        [InlineData(24, 8, 0, 142, 27, 92)]
        public void ExactPlaneCut_HalvesStayOnTheirSide(int n, int k, double degrees, int a, int b, int c)
        {
            DMesh3 torus = Rotated(MeshConvexDecompositionTests.BuildTorus(n, k, 1.0, 0.35), degrees);
            Vector3d p = torus.GetVertex(a);
            Vector3d normal = (torus.GetVertex(b) - p).Cross(torus.GetVertex(c) - p).Normalized;
            double offset = normal.Dot(p);
            Assert.True(MeshConvexDecomposition.ExactPlaneCut(torus, normal, offset, out DMesh3 neg, out DMesh3 pos, out _, out string error), error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(neg, true));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(pos, true));
            double over = Math.Max(neg.Vertices().Max(v => normal.Dot(v) - offset), pos.Vertices().Max(v => offset - normal.Dot(v)));
            Assert.True(over <= 1e-10, $"a vertex lies {over:E1} on the wrong side");
        }

        // An L of 2 mm at UTM coordinates: the coordinate resolution bends its faces by about 1e-7 of its size. One cut is enough, and rounding
        // the parts back can make the two hulls overlap by more than the contact tolerance, which is refused, never returned as a success.
        [Fact]
        public void LBracket_RotatedMillimetreUtm_ValidOrRefusedAsOverlap()
        {
            DMesh3 l = MeshConvexDecompositionTests.BuildLBracket();
            const int angles = 12;
            int refused = 0;
            for (int i = 0; i < angles; ++i) {
                var sim = new Similarity("angle " + i, 1e-3, Matrix3d.AxisAngleD(new Vector3d(i % 3, 1, i % 2), 7 + 11 * i), new Vector3d(632117.25, 5712043.5, 113.75));
                DMesh3 m = Invariance.Transformed(l, sim);
                var d = new MeshConvexDecomposition(m) { ConcavityThreshold = 0.01, MctsIterations = 30, AllowOverlapFallback = false };
                if (!d.Compute()) {
                    Assert.Contains("overlap", d.Error);
                    refused++;
                    continue;
                }
                MeshConvexDecompositionOracleTests.AssertValidDecomposition(m, d, 0.01 * d.ReferenceScale);
                Assert.Equal(2, d.Hulls.Count);
            }
            Assert.True(refused <= 1, $"{refused} of {angles} angles refused");
        }
    }
}
