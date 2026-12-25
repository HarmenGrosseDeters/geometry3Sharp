using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T1.OpenContract
{
    /// <summary>
    /// OpenContract tests for G6 Wave T1: real anomalies where API documentation or guides
    /// do not settle (or contradict each other on) the expected behavior.
    /// </summary>
    public class T1OpenContractTests
    {
        readonly ITestOutputHelper output;
        public T1OpenContractTests(ITestOutputHelper output) { this.output = output; }

        // OC01: PlanarHoleFiller.SetPlane(origin, -normal) specifies the same mathematical plane
        // with opposite normal; SetPlane does not document requiring outward normal sign, yet Fill()
        // returns true and OutputHasCracks=false while creating a non-orientable seam around the hole.
        [Fact]
        public void OC01_PlanarHoleFiller_OppositePlaneNormal_CreatesOrientationSeamWithTrue()
        {
            DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 5);
            DMesh3 holed = T1TestGeometry.CarveFacePatchHole(box,
                p => p.z > 3.99 && p.x > 1.0 && p.x < 3.0 && p.y > 1.0 && p.y < 3.0);
            var loop = new MeshBoundaryLoops(holed)[0];

            var filler = new PlanarHoleFiller(holed);
            filler.SetPlane(new Vector3d(2, 2, 4), -Vector3d.AxisZ);
            filler.AddFillLoop(loop);
            bool ok = filler.Fill();
            string cm = T1IndependentOracle.ClosedManifold(holed);

            output.WriteLine($"OC01: Fill()={ok}, OutputHasCracks={filler.OutputHasCracks}, ClosedManifold='{cm}'");

            Assert.True(!ok || cm == "",
                $"PlanarHoleFiller with reversed plane normal returned Fill()=true, OutputHasCracks={filler.OutputHasCracks}, but created inconsistent seam: {cm}");
        }

        // OC02: MeshPostRepairCleanup.MaxCollapseDisplacement documents bounding interior-interior edge
        // collapses; an interior-to-boundary needle edge collapses without checking MaxCollapseDisplacement
        // or the component volume guard (moving the vertex farther than MaxCollapseDisplacement * diag).
        [Fact]
        public void OC02_PostRepairCleanup_BoundaryAdjacentNeedle_BypassesDisplacementCap()
        {
            DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(10, 10, 10), 2);
            DMesh3 open = T1TestGeometry.CarveFacePatchHole(box, p => p.z < 0.01);
            int vertEdge = -1;
            foreach (int e in open.EdgeIndices()) {
                Index2i ev = open.GetEdgeV(e);
                Vector3d a = open.GetVertex(ev.a), b = open.GetVertex(ev.b);
                if (Math.Abs(a.x) < 1e-9 && Math.Abs(a.y) < 1e-9 && Math.Abs(b.x) < 1e-9 && Math.Abs(b.y) < 1e-9) {
                    vertEdge = e;
                    break;
                }
            }
            Assert.True(vertEdge >= 0);
            open.SplitEdge(vertEdge, out DMesh3.EdgeSplitInfo info);
            open.SetVertex(info.vNew, new Vector3d(0, 0, 0.005));
            double cap = 1e-4 * T1IndependentOracle.Bounds(open).diag; // ~0.001732 < 0.005

            var cl = new MeshPostRepairCleanup(open) { MaxCollapseDisplacement = 1e-4, MaxAspectRatio = 500 };
            cl.Apply();
            bool collapsed = !open.IsVertex(info.vNew);

            output.WriteLine($"OC02: collapsed={collapsed}, edgeLen=0.005, cap={cap:G4}, FixedDegenerate={cl.FixedDegenerate}");

            Assert.False(collapsed,
                $"Interior-to-boundary needle edge of length 0.005 collapsed despite MaxCollapseDisplacement cap {cap:G4}");
        }

        // OC03: SmoothedHoleFill with OffsetDistance > 0 on a 3-vertex hole returns true without
        // applying any offset (fill_once returns -1 before offset extrusion); docs do not exempt
        // 3-vertex loops from OffsetDistance.
        [Fact]
        public void OC03_SmoothedHoleFill_OffsetDistanceOn3VtxLoop_SilentlyIgnored()
        {
            DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 4);
            DMesh3 holed = T1TestGeometry.CarvePatchHole(box, Vector3d.AxisZ, 1);
            var loop = new MeshBoundaryLoops(holed)[0];
            Assert.Equal(3, loop.VertexCount);
            double maxZBefore = T1IndependentOracle.Bounds(holed).max.z;

            var fill = new SmoothedHoleFill(holed, loop) {
                OffsetDirection = Vector3d.AxisZ,
                OffsetDistance = 0.5,
                TargetEdgeLength = 0.5
            };
            bool ok = fill.Apply();
            double maxZAfter = T1IndependentOracle.Bounds(holed).max.z;

            output.WriteLine($"OC03: Apply()={ok}, maxZBefore={maxZBefore:G6}, maxZAfter={maxZAfter:G6}, FillTris={fill.FillTriangles?.Length ?? -1}");

            Assert.True(ok);
            Assert.True(maxZAfter > maxZBefore + 0.1,
                $"SmoothedHoleFill ignored OffsetDistance=0.5 along +Z on 3-vertex loop (maxZ stayed {maxZAfter:G6})");
        }

        // OC04: SmoothedHoleFill.RefineAndFair docs state "TargetEdgeLength does not act on it"
        // (SmoothedHoleFill.cs:103, repair-and-wrapping.md:314), yet the same paragraph and
        // SmoothedHoleFillFairTests.WhereItMakesNoFill_NothingChanges pin skipping RefineAndFair
        // when the preliminary remeshed fill (using TargetEdgeLength, default 2.5) adds no new vertices.
        [Fact]
        public void OC04_SmoothedHoleFill_RefineAndFair_SuppressedByDefaultTargetEdgeLength()
        {
            DMesh3 torus = T1TestGeometry.MakeTorus(Vector3d.Zero, 3.0, 1.0, 20, 12);
            DMesh3 holed = T1TestGeometry.CarveFacePatchHole(torus,
                p => p.x > 1.5 && Math.Abs(p.y) < 0.7 && Math.Abs(p.z) < 0.7 && Math.Sqrt(p.x * p.x + p.z * p.z) < 2.5);

            DMesh3 mSmallEdge = new DMesh3(holed);
            var fSmall = new SmoothedHoleFill(mSmallEdge, new MeshBoundaryLoops(mSmallEdge)[0]) {
                ConstrainToHoleInterior = true,
                RefineAndFair = true,
                TargetEdgeLength = 0.4
            };
            bool okSmall = fSmall.Apply();

            DMesh3 mDefaultEdge = new DMesh3(holed);
            var fDefault = new SmoothedHoleFill(mDefaultEdge, new MeshBoundaryLoops(mDefaultEdge)[0]) {
                ConstrainToHoleInterior = true,
                RefineAndFair = true
            };
            bool okDefault = fDefault.Apply();

            output.WriteLine($"OC04: TargetEdge=0.4 => ok={okSmall}, RefinedAndFaired={fSmall.RefinedAndFaired}, FillVerts={fSmall.FillVertices?.Length ?? -1}, FillTris={fSmall.FillTriangles?.Length ?? -1}");
            output.WriteLine($"OC04: TargetEdge=2.5 (default) => ok={okDefault}, RefinedAndFaired={fDefault.RefinedAndFaired}, FillVerts={fDefault.FillVertices?.Length ?? -1}, FillTris={fDefault.FillTriangles?.Length ?? -1}");

            Assert.True(okSmall && fSmall.RefinedAndFaired);
            Assert.True(okDefault && fDefault.RefinedAndFaired,
                $"RefineAndFair was skipped with default TargetEdgeLength=2.5 (RefinedAndFaired={fDefault.RefinedAndFaired}, FillVerts={fDefault.FillVertices?.Length ?? -1}) even though RefineAndFair succeeded with TargetEdgeLength=0.4");
        }
    }
}
