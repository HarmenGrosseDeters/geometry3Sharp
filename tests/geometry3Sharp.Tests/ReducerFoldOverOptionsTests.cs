using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The options of Reducer.PreventFoldOver (BoundaryTriangleMinNormalDot, ReferenceNormalMinLength, off). The
    /// behaviour with the defaults is in ReducerFoldOverTests, which also compiles against upstream.
    /// </summary>
    public class ReducerFoldOverOptionsTests
    {
        /// <summary> an open height field over [0,nx] x [0,ny] (unit cells, two triangles each, normals +z) </summary>
        static DMesh3 Grid(int nx, int ny, Func<int, int, double> z)
        {
            var m = new DMesh3();
            int[,] vid = new int[nx + 1, ny + 1];
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i)
                    vid[i, j] = m.AppendVertex(new Vector3d(i, j, z(i, j)));
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            return m;
        }

        /// <summary> x rounded to a multiple of 2^-30 (the same input on net48 and net10 despite Math.Sin) </summary>
        static double R(double x) => Math.Round(x * (1 << 30)) / (1 << 30);

        // a 40 x 40 hill (amplitude 3) with noise of +-noise/2, all normals up
        static DMesh3 NoisyTerrain(int seed, double noise = 0.8)
        {
            var rnd = new Random(seed);
            return Grid(40, 40, (i, j) => R(3 * Math.Sin(0.2 * i) * Math.Cos(0.15 * j) + noise * (rnd.NextDouble() - 0.5)));
        }

        /// <summary> triangles whose normal does not point up: folded over, or standing on edge (a wall) </summary>
        static int NotUp(DMesh3 m) => m.TriangleIndices().Count(t => !(m.GetTriNormal(t).z > 0));

        static void AssertValid(DMesh3 m)
        {
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m));
        }

        [Fact]
        public void BoundaryTriangleMinNormalDot_ControlsTheWalls()
        {
            // the walls: with only the sign test (BoundaryTriangleMinNormalDot 0) some stay, the default removes them;
            // without PreventFoldOver also folds stay
            int walls(DMesh3 m) => m.TriangleIndices().Count(t => m.GetTriNormal(t).z == 0);
            int signOnly = 0, byDefault = 0, off = 0;
            for (int seed = 1; seed <= 3; ++seed) {
                DMesh3 input = NoisyTerrain(seed);
                DMesh3 a = new DMesh3(input), b = new DMesh3(input), c = new DMesh3(input);
                new Reducer(a) { BoundaryTriangleMinNormalDot = 0 }.ReduceToTriangleCount(input.TriangleCount / 5);
                new Reducer(b).ReduceToTriangleCount(input.TriangleCount / 5);
                new Reducer(c) { PreventFoldOver = false }.ReduceToTriangleCount(input.TriangleCount / 5);
                signOnly += walls(a); byDefault += NotUp(b); off += NotUp(c);
            }
            Assert.True(signOnly > 0, "the sign test alone leaves walls on these inputs");
            Assert.Equal(0, byDefault);
            Assert.True(off > byDefault, "without PreventFoldOver the folds stay");
        }

        [Theory]
        [InlineData(0.005, 30)]
        [InlineData(0.0001, 40)]
        public void ThinPlate_ReachesTheTarget(double thickness, int edgeVertices)
        {
            // on the rim of a thin plate the absorbed normals of both sides cancel: the reference says nothing there and
            // the collapse is not rejected for it (otherwise the plate stops far above its target)
            DMesh3 plate = new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, thickness)), EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            DMesh3 off = new DMesh3(plate);
            new Reducer(plate).ReduceToTriangleCount(12);
            new Reducer(off) { PreventFoldOver = false }.ReduceToTriangleCount(12);
            AssertValid(plate);
            Assert.True(plate.IsClosed());
            Assert.Equal(off.TriangleCount, plate.TriangleCount);
        }

        [Fact]
        public void BoxesTouchingAtAFace_CancellingNormalsAreNoReference()
        {
            // two closed boxes sharing the region of a face (PreventSelfIntersections keeps it): at the shared face the
            // absorbed normals of both boxes cancel. Taken as a reference anyway (ReferenceNormalMinLength 0), it blocks
            // collapses there (478 triangles instead of 476, the count without PreventFoldOver)
            DMesh3 a = new GridBox3Generator() { EdgeVertices = 11, Box = new Box3d(Vector3d.Zero, new Vector3d(10, 10, 10)) }.Generate().MakeDMesh();
            DMesh3 b = new GridBox3Generator() { EdgeVertices = 8, Box = new Box3d(new Vector3d(20, 0, 0), new Vector3d(10, 10, 10)) }.Generate().MakeDMesh();
            new MeshEditor(a).AppendMesh(b);
            new MergeCoincidentEdges(a).Apply();
            a = new DMesh3(a, true);
            DMesh3 guarded = new DMesh3(a), unguarded = new DMesh3(a), off = new DMesh3(a);
            new Reducer(guarded) { MinCollapseTriangleAreaRelative = 0, StepBackError = 0, KeepShape = false, PreventSelfIntersections = true }.ReduceToTriangleCount(194);
            new Reducer(unguarded) { MinCollapseTriangleAreaRelative = 0, StepBackError = 0, KeepShape = false, PreventSelfIntersections = true, ReferenceNormalMinLength = 0 }.ReduceToTriangleCount(194);
            new Reducer(off) { MinCollapseTriangleAreaRelative = 0, StepBackError = 0, KeepShape = false, PreventSelfIntersections = true, PreventFoldOver = false }.ReduceToTriangleCount(194);
            Assert.Equal(off.TriangleCount, guarded.TriangleCount);
            Assert.True(unguarded.TriangleCount > guarded.TriangleCount, $"{unguarded.TriangleCount} vs {guarded.TriangleCount}");
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        public void NoisyTerrain_BoundaryNotPreserved_NoTriangleTurnsDown(int seed)
        {
            // without PreserveBoundaryShape boundary vertices move and an interior vertex can be kept where a boundary
            // vertex was removed: the boundary rule reads the boundary edges of the current mesh, not those of the start.
            // Without PreventFoldOver: seed 1 an interior fold, seed 2 a wall with two boundary edges. (Seed 3 leaves an
            // interior sliver standing nearly vertical, n.z = -0.02, within 90 degrees of its reference: the documented
            // limit of the check.)
            DMesh3 input = NoisyTerrain(seed);
            DMesh3 m = new DMesh3(input);
            new Reducer(m) { PreserveBoundaryShape = false }.ReduceToTriangleCount(input.TriangleCount / 5);
            AssertValid(m);
            Assert.Equal(0, NotUp(m));
        }

        [Fact]
        public void OpenBandsAndStrips_ReachAsWithoutTheCheck()
        {
            // every triangle of a band one cell wide has all three corners on the boundary, so the boundary rule applies
            // to all of them, not only to walls on a straight border: a curved band and a twisted strip must still reach
            // what they reach without PreventFoldOver
            DMesh3 band = new OpenCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 0.3f, Slices = 64 }.Generate().MakeDMesh();
            DMesh3 tall = new OpenCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 3, Slices = 64 }.Generate().MakeDMesh();
            DMesh3 strip = Grid(60, 1, (i, j) => 0);
            foreach (int v in strip.VertexIndices().ToList()) {
                // a quarter turn about the x axis along the strip, and a bend in the xy plane
                Vector3d p = strip.GetVertex(v);
                double t = p.x / 60 * Math.PI / 2, y = p.y - 0.5;
                strip.SetVertex(v, new Vector3d(p.x, 5 * Math.Sin(p.x / 20) + y * Math.Cos(t), y * Math.Sin(t)));
            }
            foreach (var (name, mesh, target) in new[] { ("band", band, 8), ("tall band", tall, 16), ("strip", strip, 8) }) {
                DMesh3 on = new DMesh3(mesh), off = new DMesh3(mesh);
                new Reducer(on).ReduceToTriangleCount(target);
                new Reducer(off) { PreventFoldOver = false }.ReduceToTriangleCount(target);
                AssertValid(on);
                Assert.True(on.TriangleCount <= off.TriangleCount, $"{name}: {on.TriangleCount} triangles, {off.TriangleCount} without the check");
            }
        }

        [Fact]
        public void HugeCoordinates_NoReference_SameReductionAsWithoutTheCheck()
        {
            // at coordinates of 2^540 the cross products overflow: the references and the new normals are infinite, which
            // says nothing, so only the usual check applies (taken as a reference, every collapse would be refused)
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 12, Radius = 1 }.Generate().MakeDMesh();
            MeshTransforms.Scale(sphere, Math.Pow(2, 540));
            DMesh3 on = new DMesh3(sphere), off = new DMesh3(sphere);
            new Reducer(on).ReduceToTriangleCount(100);
            new Reducer(off) { PreventFoldOver = false }.ReduceToTriangleCount(100);
            Assert.True(off.TriangleCount < sphere.TriangleCount, "the usual check reduces at this scale");
            Assert.Equal("", Invariance.Difference(off, on));
        }

        [Trait("Category", "Slow")]
        [Fact]
        public void FusedPass_SameReductionsAsTwoPasses()
        {
            // the flip test and the PreventFoldOver test in one pass over each one-ring (FusedFoldCheck, the default)
            // decide as the two passes did: the same meshes, bit for bit, over terrains, a noisy sphere and the settings
            // of MeshRobustRepair.SimplifyWithin, without preserved boundary and in FastCollapsePass
            var inputs = new System.Collections.Generic.List<(string, DMesh3)>();
            for (int seed = 1; seed <= 4; ++seed)
                foreach (double noise in new[] { 0.4, 0.8, 1.6 }) {
                    var rnd = new Random(seed);
                    inputs.Add(($"terrain {seed} {noise}", Grid(40, 40, (i, j) => R(3 * Math.Sin(0.2 * i) * Math.Cos(0.15 * j) + noise * (rnd.NextDouble() - 0.5)))));
                }
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { EdgeVertices = 30, Radius = 1 }.Generate().MakeDMesh();
            var srnd = new Random(7);
            foreach (int v in sphere.VertexIndices().ToList())
                sphere.SetVertex(v, sphere.GetVertex(v) * (1 + 0.05 * (srnd.NextDouble() - 0.5)));
            inputs.Add(("noisy sphere", sphere));
            var settings = new (string, Action<Reducer, DMesh3>)[] {
                ("to 20 %", (r, m) => r.ReduceToTriangleCount(m.TriangleCount / 5)),
                ("to 2 %", (r, m) => r.ReduceToTriangleCount(m.TriangleCount / 50)),
                ("SimplifyWithin settings", (r, m) => {
                    r.AreaWeightedQuadrics = false; r.MinCollapseTriangleQuality = 0.05; r.EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad);
                    r.ReduceToTriangleCount(m.TriangleCount / 10); }),
                ("boundary not preserved", (r, m) => { r.PreserveBoundaryShape = false; r.ReduceToTriangleCount(m.TriangleCount / 10); }),
                ("fast collapse pass", (r, m) => r.FastCollapsePass(1.5, 3)) };
            foreach (var (name, input) in inputs)
                foreach (var (label, run) in settings) {
                    DMesh3 fused = new DMesh3(input), two = new DMesh3(input);
                    run(new Reducer(fused), input);
                    run(new Reducer(two) { FusedFoldCheck = false }, input);
                    Assert.True(fused.TriangleCount < input.TriangleCount, $"{name}, {label}: nothing collapsed");
                    Assert.True(Invariance.Difference(two, fused) == "", $"{name}, {label}: {Invariance.Difference(two, fused)}");
                }
        }
    }
}
