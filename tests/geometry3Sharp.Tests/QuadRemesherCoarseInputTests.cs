using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #1797: QuadRemesher reported Success with an open fragment of a closed input when the input's edges were about the target edge length or
    /// longer (the stage 2 extraction dropped faces: a unit box of 11 x 11 vertices per side lost 15 faces, the tee of two cylinders kept one
    /// triangle). Now a closed input whose run gives no face or a result with a boundary is run once more on a copy refined by midpoint splits to
    /// edges of at most half the target, and a closed input whose result still has a boundary is not a success (NoFaces, Result the open mesh).
    /// An input whose first run is closed, and every open input, give the same result bit for bit as before.
    /// </summary>
    public class QuadRemesherCoarseInputTests
    {
        const double T = 0.1;

        static DMesh3 UnitBox(int edgeVertices) => QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, edgeVertices);

        public static IEnumerable<object[]> CoarseClosedInputs()
        {
            yield return new object[] { "box-ev11", false };        // mean edge 1.14 T: 15 faces dropped on master
            yield return new object[] { "box-ev3", false };         // edges 5.7 T: NoFaces on master
            yield return new object[] { "sphere-ev12", false };     // mean edge 0.91 T, longest 1.28 T: 9 faces dropped on master
            yield return new object[] { "cylinder", false };        // the cap fans (edges 2.5 T): 2 faces dropped on master
            yield return new object[] { "tee", false };             // a Boolean union: one triangle face on master
            yield return new object[] { "tee", true };              // PreserveCreases: 8 faces dropped on master
            yield return new object[] { "box-cyl", false };         // a Boolean difference: 4 faces dropped on master
            yield return new object[] { "plate", true };            // a plate with two holes: NoFaces (default) / 12 faces dropped (PreserveCreases) on master
        }

        static DMesh3 Input(string name, out double target, out int euler)
        {
            target = T; euler = 2;
            switch (name) {
                case "box-ev11": return UnitBox(11);
                case "box-ev3": return UnitBox(3);
                case "sphere-ev12": return QuadBooleanScenarioShapes.Sphere(Vector3d.Zero, 0.6, 12);
                case "cylinder": return QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.5), 0.25, 32, 16);
            }
            target = QuadBooleanScenarioShapes.TargetOf(name); euler = QuadBooleanScenarioShapes.EulerOf(name);
            return QuadBooleanScenarioShapes.Shape(name);
        }

        [Theory, MemberData(nameof(CoarseClosedInputs))]
        public void CoarseClosedInput_GivesAClosedResult(string name, bool creases)
        {
            double t; int euler;
            DMesh3 m = Input(name, out t, out euler);
            Assert.True(m.IsClosed());
            string before = PortableMath.Hash(m);
            var qr = new QuadRemesher(m) { TargetEdgeLength = t, PreserveCreases = creases };
            qr.Compute();
            PolyMeshMetrics pm = QuadBooleanScenarioShapes.AssertClosed(qr, euler, name);
            Assert.Equal(0, qr.DroppedFaces);
            Assert.True(pm.QuadFraction >= 0.75, name + ": quads " + pm.QuadFraction);
            Assert.Equal(before, PortableMath.Hash(m));         // the caller's mesh is not modified
        }

        // the backstop: with a given Field the input cannot be refined (the field belongs to the mesh); a closed input whose result has a boundary
        // is NoFaces, with the open mesh in Result and the reason in Error (the backstop alone: the fallback of #2338 option A closes this result,
        // QuadHoleFillTests.GivenFieldOpenResult_ClosesByTheFallback)
        [Fact]
        public void ClosedInputWithAGivenField_AndAnOpenResult_IsNotASuccess()
        {
            DMesh3 m = UnitBox(11);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var qr = new QuadRemesher(m) { Field = cf, TargetEdgeLength = T, HoleFallback = false };
            Assert.Equal(QuadRemeshStatus.NoFaces, qr.Compute());
            Assert.False(qr.Success);
            Assert.Contains("do not close up", qr.Error);
            Assert.NotNull(qr.Result);
            Assert.True(PolyMeshMetrics.Compute(qr.Result).BoundaryVertices > 0);
            Assert.True(qr.DroppedFaces > 0);
        }

        // a Reducer result with degenerate triangles (the plate of the scenario reduced to a third), and the same plate under other valid tie-breaks
        // of the Boolean's flat faces (seeds 1 to 9: interior edges flipped where their quad is strictly convex and exactly cocircular, the same
        // exact faces and the same quality). #2338 (known limit, owner 2026-12-07): the extraction's result depends on that tie-break (on master
        // 2026-12-07 seeds 0 and 5 close, seeds 1-4 and 6-8 do not: faces of 8 to 12 sides dropped, faces folded against the normals). The
        // contract is closed as polygons and as triangles, or NoFaces with the reason and the open mesh, never an open Success (a contract test:
        // which seeds close is not pinned, since #2326 changes the plate's tie-breaks and owner 2026-12-07 accepts NoFaces for every seed). One case per seed
        // (the reduced plate of seed 8 has no degenerate triangle)
        // (the 5 s rule: each run refines the copy by 16k to 22k splits)
        public static IEnumerable<object[]> PlateSeeds() => Enumerable.Range(0, 10).Where(seed => seed != 8).Select(seed => new object[] { seed });

        [Theory, MemberData(nameof(PlateSeeds))]
        public void ReducedPlateWithDegenerateTriangles_IsClosedOrRefusedWithAReason(int seed)
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("plate");
            if (seed > 0) m = QuadBooleanScenarioShapes.RandomTieFlips(m, seed);
            new Reducer(m) { MinCollapseTriangleAreaRelative = 0 }.ReduceToTriangleCount(m.TriangleCount / 3);
            m = new DMesh3(m, true);
            Assert.True(m.IsClosed());
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(m));
            var qr = new QuadRemesher(m) { TargetEdgeLength = QuadBooleanScenarioShapes.TargetOf("plate") };
            qr.Compute();
            string what = "reduced plate, seed " + seed;
            if (qr.Status == QuadRemeshStatus.Success) {
                QuadBooleanScenarioShapes.AssertClosed(qr, -2, what);
                return;
            }
            Assert.True(qr.Status == QuadRemeshStatus.NoFaces, what + ": " + qr.Status + " " + qr.Error);
            // (an open result, or a closed one that covers too little of the input, #2227)
            Assert.True(qr.Error.Contains("do not close up") || qr.Error.Contains("below MinOpenCoverage"), what + ": " + qr.Error);
            Assert.True(qr.Result != null && qr.Result.FaceCount > 0, what);
            if (qr.Error.Contains("do not close up"))
                Assert.True(PolyMeshMetrics.Compute(qr.Result).BoundaryVertices > 0 || !QuadBooleanScenarioShapes.TriangulatesClosed(qr.Result), what + ": NoFaces with a closed result");
        }
    }
}
