using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #1983: an open sheet through a box. The repair stage caps the sheet's boundary loop with a flat fill, a closed component without a
    /// solid (a pseudo-solid); in the identity frame it is exactly flat and the exact union drops it, rotated its interior rounds off the cap's
    /// plane by about 1e-16 and slivers of it survived (area 6.6 instead of 6; far from the origin a separate 6-triangle sliver). The exact
    /// resolve now removes closed components whose mean thickness is at most its coordinate rounding (ThinComponentBound), in every frame, and
    /// counts them (ThinComponentsRemoved); the bound is the coordinate rounding of the component (RepresentationBound), so real solids,
    /// however thin or small, stay unless they are flat to rounding.
    /// </summary>
    public class RobustRepairThinComponentTests
    {
        internal static DMesh3 Box(Vector3d c, Vector3d half) { return new TrivialBox3Generator() { Box = new Box3d(c, half) }.Generate().MakeDMesh(); }
        static double Area(DMesh3 m) => m.TriangleIndices().Sum(t => m.GetTriArea(t));

        internal static MeshRobustRepair Repair(DMesh3 m)
        {
            var r = new MeshRobustRepair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SheetThroughABox_EveryFrame_TheCappedSheetIsCounted(string name)
        {
            // (the geometry in every frame: RobustRepairPseudoSolidFrameTests) the capped sheet was removed as no solid, and counted (both
            // sides: twice the sheet's 0.75)
            Similarity s = Similarity.ByName(name);
            var r = Repair(Invariance.Transformed(MeshRobustRepairLostOutsideTests.BoxWithSheetThroughTop(), s));
            Assert.Equal(1, r.ThinComponentsRemoved);
            Assert.True(Math.Abs(r.ThinComponentsArea / (s.Scale * s.Scale) - 1.5) < 1e-6, $"{s.Name}: thin area {r.ThinComponentsArea}");
        }

        // a closed slab of thickness t (in z) and side 1 centred at (2.5, 0.5, 0.5): a separate thin solid next to the unit box
        static DMesh3 BoxAndSlab(double t)
        {
            DMesh3 m = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            MeshEditor.Append(m, Box(new Vector3d(2.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5 * t)));
            return m;
        }

        [Theory]
        [InlineData(1e-3)]
        [InlineData(1e-4)]
        public void ARealThinSolid_ThickerThanTheBound_IsKept(double relThickness)
        {
            // slabs of 1e-3 and 1e-4, far above the bound (256 ulp(3) = 1.1e-13), also above the rounding's relative term (1e-5 of the diagonal).
            // The repair keeps both parts (a cleanup or the resolve must not drop a real solid)
            DMesh3 input = BoxAndSlab(relThickness);
            // (route the input through the exact resolve, as a repair result with a stray triangle would: a self-intersecting sliver triangle)
            int a = input.AppendVertex(new Vector3d(0.2, 0.2, 0.2)), b = input.AppendVertex(new Vector3d(0.8, 0.3, 1.3)), c = input.AppendVertex(new Vector3d(0.3, 0.8, -0.3));
            input.AppendTriangle(a, b, c);
            var r = new MeshRobustRepair(input);
            r.Apply();
            Assert.Equal(0, r.ThinComponentsRemoved);
            double slab = 2 * 1 + 4 * relThickness;
            Assert.True(MeshConnectedComponents.Separate(r.Mesh).Any(m => Math.Abs(Area(m) - slab) < 1e-6 && Math.Abs(Invariance.Volume(m) - relThickness) < 1e-9),
                "the slab was lost");
        }

        // 256 units in the last place of x (the representation bound at the defaults for a box whose largest coordinate is x)
        static double UlpTerm(double x) { return 256 * UlpOf(x); }
        // the next double above x > 0, minus x (from the bits: Math.BitIncrement is not in net48)
        static double UlpOf(double x) { return BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(x) + 1) - x; }

        [Fact]
        public void TheBound_IsTheComponentsCoordinateRounding()
        {
            // RepresentationBound: 256 ulp of the component's largest absolute coordinate, and RoundingAbsoluteTolerance if larger; the relative
            // term (RoundingMaxDisplacement times the diagonal) is not part of it
            var r = new MeshRobustRepair(new DMesh3());
            var slab = new AxisAlignedBox3d(new Vector3d(2, 0, 0.4), new Vector3d(3, 1, 0.6));
            Assert.Equal(UlpTerm(3), r.ThinComponentBound(slab));
            Assert.Equal(UlpTerm(3), r.RepresentationBound(slab, out double ulp));
            Assert.Equal(UlpOf(3), ulp);
            Assert.Equal(UlpTerm(5), r.ThinComponentBound(new AxisAlignedBox3d(new Vector3d(-5, 0, 0), new Vector3d(1, 1, 1))));
            r.RoundingAbsoluteTolerance = 1e-9;
            Assert.Equal(1e-9, r.ThinComponentBound(slab));
            // ResolveRoundingBound (MeasureLostArea's tolerance) is the larger of the relative term and the same representation bound
            r.RoundingAbsoluteTolerance = 0;
            DMesh3 m = BoxAndSlab(1e-3);
            Assert.Equal(Math.Max(1e-5 * MeshRepairMetrics.LargestComponentDiagonal(m), r.RepresentationBound(MeshRepairMetrics.TriangleBounds(m), out _)),
                r.ResolveRoundingBound(m, out _));
        }

        [Fact]
        public void TheBound_DecidesAtTheMeanThickness()
        {
            // the drop rule on a closed slab next to the unit box (largest coordinate 3: bound 256 ulp(3) = 1.1e-13): mean thickness 2 V / A =
            // 2 t / (2 + 4 t), so t = m / (1 - 2 m) for mean thickness m. A slab of 4 times the bound and 1.2 times is kept, 0.9 and 0.5 times
            // removed and counted. (A full repair cannot carry slabs this thin to the resolve: their side triangles are degenerate by area and
            // the repair stage removes them first, so the comparison is pinned here, on the internal predicate.)
            var r = new MeshRobustRepair(new DMesh3());
            double bound = UlpTerm(3);
            foreach (double factor in new[] { 0.5, 0.9, 1.2, 4.0 }) {
                double mean = factor * bound, t = mean / (1 - 2 * mean);
                DMesh3 m = BoxAndSlab(t);
                DMesh3 kept = r.DropThinComponents(m, out int removed, out double area);
                Assert.Equal(factor < 1 ? 1 : 0, removed);
                Assert.Equal(factor < 1 ? 12 : 24, kept.TriangleCount);
                Assert.Equal(factor < 1 ? 2 + 4 * t : 0, area, 9);
            }
            // an open component (a sheet) and a single component are never removed (the first is not closed, the second would leave nothing)
            DMesh3 sheet = BoxAndSlab(0.25 * bound);
            sheet.RemoveTriangle(sheet.TriangleIndices().Last());
            r.DropThinComponents(sheet, out int openRemoved, out _);
            Assert.Equal(0, openRemoved);
            r.DropThinComponents(Box(Vector3d.Zero, new Vector3d(1, 1, 0.25 * bound)), out int single, out _);
            Assert.Equal(0, single);
        }

        static DMesh3 BoxAndCube(double relSide)
        {
            double side = relSide * Math.Sqrt(3);
            DMesh3 m = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            MeshEditor.Append(m, Box(new Vector3d(2, 0.5, 0.5), new Vector3d(side / 2, side / 2, side / 2)));
            return m;
        }

        [Fact]
        public void TheBound_IsTheComponentsOwn_NotTheScenes()
        {
            // MeshRoundingRepair bounds each component by its own largest coordinate: a slab near the origin (largest coordinate 1, bound
            // 256 ulp(1) = 5.7e-14) with a mean thickness of 4 times that is kept although a box 1000 away makes the scene's bound 256 ulp(1001)
            // = 2.9e-11; at 0.5 times it is removed
            var r = new MeshRobustRepair(new DMesh3());
            foreach (double factor in new[] { 0.5, 4.0 }) {
                double mean = factor * UlpTerm(1), t = mean / (1 - 2 * mean);
                DMesh3 m = Box(new Vector3d(1000.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
                MeshEditor.Append(m, Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5 * t)));
                r.DropThinComponents(m, out int removed, out _);
                Assert.Equal(factor < 1 ? 1 : 0, removed);
            }
        }

        [Fact]
        public void AnExactlyFlatClosedComponent_IsRemoved_EvenWithTheBoundOff()
        {
            // a closed component of zero volume (a tetrahedron on the four corners of a unit square: every edge in two triangles, area 2) is no
            // solid at any bound: with RoundingUlpFactor 0 the bound is 0, and mean thickness 0 is at it (at or below, not below)
            var r = new MeshRobustRepair(new DMesh3()) { RoundingUlpFactor = 0 };
            DMesh3 m = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            int a = m.AppendVertex(new Vector3d(2, 0, 0)), b = m.AppendVertex(new Vector3d(3, 0, 0)), c = m.AppendVertex(new Vector3d(3, 1, 0)), d = m.AppendVertex(new Vector3d(2, 1, 0));
            m.AppendTriangle(a, b, c); m.AppendTriangle(a, d, b); m.AppendTriangle(a, c, d); m.AppendTriangle(b, d, c);
            Assert.True(m.IsClosed());
            DMesh3 kept = r.DropThinComponents(m, out int removed, out double area);
            Assert.Equal(1, removed);
            Assert.Equal(2.0, area, 12);
            Assert.Equal(12, kept.TriangleCount);
        }

        [Theory]
        // cubes of side 3e-5, 1e-6 and 1e-9 of the box's diagonal: mean thickness a third of that, far above the coordinate rounding (1e-13)
        [InlineData(3e-5)]
        [InlineData(1e-6)]
        [InlineData(1e-9)]
        public void ASmallCompactSolid_IsNotDropped(double relSide)
        {
            // real solids, however small, are kept by the drop unless they are flat to rounding (with the relative bound, 1e-5 of the diagonal,
            // every cube below about 3e-5 of it was removed: #1216's tiny parts)
            DMesh3 kept = new MeshRobustRepair(new DMesh3()).DropThinComponents(BoxAndCube(relSide), out int removed, out _);
            Assert.Equal(0, removed);
            Assert.Equal(24, kept.TriangleCount);
        }

        [Fact]
        public void ASmallCompactSolid_IsKept_ByTheRepair()
        {
            // a cube of side 3e-5 of the diagonal next to the unit box, through the whole repair (smaller ones go to the repair stage's tiny-part
            // rules, not to this one)
            double side = 3e-5 * Math.Sqrt(3);
            DMesh3 input = BoxAndCube(3e-5);
            // (through the exact resolve, as in ARealThinSolid: a self-intersecting stray triangle in the box)
            int a = input.AppendVertex(new Vector3d(0.2, 0.2, 0.2)), b = input.AppendVertex(new Vector3d(0.8, 0.3, 1.3)), c = input.AppendVertex(new Vector3d(0.3, 0.8, -0.3));
            input.AppendTriangle(a, b, c);
            var r = new MeshRobustRepair(input);
            r.Apply();
            Assert.Equal(0, r.ThinComponentsRemoved);
            Assert.Contains(MeshConnectedComponents.Separate(r.Mesh), m => Math.Abs(Invariance.Volume(m) - side * side * side) < 1e-3 * side * side * side);
        }

        [Fact]
        public void BoxThinPlate_IsKept()
        {
            // the box_thin_plate reproducer (benchmarks/WrapAccuracyProbe): a 16 x 10 x 6 box and a plate 12 x 0.002 x 6 through its top
            // face, 5 of its 6 above. The plate is not removed (mean thickness 0.002, far above the bound), and the result is the one of master
            // (2b64a78e) bit for bit in volume: the union of the box and the plate, 24 triangles up to z = 11. (Its volume, 960.0444 against the
            // input's 960 + 0.12 above the box, shows the resolve's rounding flattening part of the 0.002 plate within its relative bound,
            // 1e-5 of the diagonal: as on master, reported apart, not this change.)
            DMesh3 input = Box(new Vector3d(8, 5, 3), new Vector3d(8, 5, 3));
            MeshEditor.Append(input, Box(new Vector3d(8, 4.991, 8), new Vector3d(6, 0.001, 3)));
            var r = Repair(input);
            Assert.Equal(0, r.ThinComponentsRemoved);
            Assert.Single(MeshConnectedComponents.Separate(r.Mesh));
            Assert.Equal(24, r.Mesh.TriangleCount);
            Assert.Equal(960.0444444444444, Invariance.Volume(r.Mesh), 9);
            Assert.Equal(11.0, r.Mesh.CachedBounds.Max.z);
        }

        [Fact]
        public void Reuse_TheCountIsReset()
        {
            var r = new MeshRobustRepair(MeshRobustRepairLostOutsideTests.BoxWithSheetThroughTop());
            Assert.True(r.Apply());
            Assert.Equal(1, r.ThinComponentsRemoved);
            r.Mesh = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5));
            Assert.True(r.Apply());
            Assert.Equal(0, r.ThinComponentsRemoved);
            Assert.Equal(0.0, r.ThinComponentsArea);
        }
    }
}
