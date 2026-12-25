using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T1.Confirmed
{
    /// <summary>
    /// Minimal standalone red tests for G6 Wave T1 confirmed findings (F01..F09), ordered by harm.
    /// Every finding uses everyday numbers, compares against an independent oracle / exact hand calculation,
    /// has been independently audited by a fresh adversarial doubter, and fails red on current origin/master.
    /// </summary>
    public class T1ConfirmedFindingsTests
    {
        readonly ITestOutputHelper output;
        public T1ConfirmedFindingsTests(ITestOutputHelper output) { this.output = output; }

        // =========================================================================
        // F01: MeshPostRepairCleanup.refused(eid) blacklists BOTH triangles on a
        // refused short edge (et.a and et.b) and increments RefusedVolumeCollapses for
        // both, poisoning a non-needle coplanar zero-area cap neighbor so its dV=0
        // flip is skipped and an exact zero-area triangle stays in the mesh.
        // =========================================================================
        [Fact]
        public void F01_PostRepairCleanup_RefusedVolumeCollapse_BlacklistsPlanarCapNeighbor()
        {
            DMesh3 m = BuildCubeWithNeedleAndCoplanarCap(out int capTid);
            Assert.Equal("", T1IndependentOracle.ClosedManifold(m));
            double capAreaBefore = 0.5 * (m.GetVertex(m.GetTriangle(capTid).b) - m.GetVertex(m.GetTriangle(capTid).a))
                .Cross(m.GetVertex(m.GetTriangle(capTid).c) - m.GetVertex(m.GetTriangle(capTid).a)).Length;
            Assert.Equal(0.0, capAreaBefore, 15);

            var cleanup = new MeshPostRepairCleanup(m); // all defaults
            cleanup.Apply();

            var oracle = T1IndependentOracle.CheckExactIntersections(cleanup.Mesh);
            output.WriteLine($"F01: FixedDegenerate={cleanup.FixedDegenerate}, RefusedVolumeCollapses={cleanup.RefusedVolumeCollapses}, ZeroAreaRemaining={oracle.ZeroAreaTriangles}, CapStillPresent={cleanup.Mesh.IsTriangle(capTid)}");

            Assert.Equal(0, oracle.ZeroAreaTriangles);
            Assert.True(cleanup.RefusedVolumeCollapses <= 2,
                $"RefusedVolumeCollapses={cleanup.RefusedVolumeCollapses} overcounted non-needle planar cap neighbor (only 2 needles exist)");
        }

        static DMesh3 BuildCubeWithNeedleAndCoplanarCap(out int capTid)
        {
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int b1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(1, 1, 0));
            int b3 = m.AppendVertex(new Vector3d(0, 1, 0));
            int c0 = m.AppendVertex(new Vector3d(0, 0, 1));
            int c1 = m.AppendVertex(new Vector3d(1, 0, 1));
            int c2 = m.AppendVertex(new Vector3d(1, 1, 1));
            int c3 = m.AppendVertex(new Vector3d(0, 1, 1));
            // Exact dyadic coplanar points on x + z = 1.5 + 2^-13 (h = 1/8192 = 0.0001220703125):
            // |pA - pB| = sqrt(2)*h = 1.7263e-4 <= 1e-4*sqrt(3) = 1.7321e-4 (within default MaxCollapseDisplacement)
            // |dV| = (1/3)*0.25*h = 1.017e-5 > volume budget 5.196e-6 (refused by volume guard)
            // T_cap=(pA, pB, pC) has exact area 0 and coplanar neighbor (pA, pC, pD) -> flip has exact dV=0, midDist=0.
            double h = 1.0 / 8192.0;
            int pA = m.AppendVertex(new Vector3d(0.5, 0.5, 1.0 + h));
            int pB = m.AppendVertex(new Vector3d(0.5 + h, 0.5, 1.0));
            int pC = m.AppendVertex(new Vector3d(0.5 + 2.0 * h, 0.5, 1.0 - h));
            int pD = m.AppendVertex(new Vector3d(0.5 + h, 0.5 + 2.0 * h, 1.0));

            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(b0, b3, b2);
            m.AppendTriangle(b0, b1, c1); m.AppendTriangle(b0, c1, c0);
            m.AppendTriangle(b1, b2, c2); m.AppendTriangle(b1, c2, c1);
            m.AppendTriangle(b2, b3, c3); m.AppendTriangle(b2, c3, c2);
            m.AppendTriangle(b3, b0, c0); m.AppendTriangle(b3, c0, c3);

            m.AppendTriangle(c0, pB, pA); // needle 1 (shares edge pB-pA with T_cap)
            m.AppendTriangle(c0, c1, pB);
            m.AppendTriangle(c1, pC, pB); // needle 2 (shares edge pC-pB with T_cap)
            m.AppendTriangle(c1, c2, pC);
            m.AppendTriangle(c2, pD, pC);
            m.AppendTriangle(c2, c3, pD);
            m.AppendTriangle(c3, pA, pD);
            m.AppendTriangle(c3, c0, pA);
            m.AppendTriangle(pA, pC, pD); // coplanar neighbor of T_cap
            capTid = m.AppendTriangle(pA, pB, pC); // exact zero-area planar cap
            return m;
        }

        // =========================================================================
        // F02: MeshWindingNumberSolidify.has_volume sums raw signed volume without
        // per-component |V| (or OrientedCopy), returning Compute()=true with a
        // 0-triangle Result and ResultReason="" on a closed solid thinner than CellSize.
        // =========================================================================
        [Fact]
        public void F02_Solidify_HasVolume_EmptyResultReturnsTrueOnOpposingClosedShells()
        {
            DMesh3 boxA = T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(10, 10, 0.02), 2);
            DMesh3 boxB = T1TestGeometry.MakeGridBox(new Vector3d(20, 0, 0), new Vector3d(30, 10, 0.02), 2);
            boxB.ReverseOrientation();
            DMesh3 input = new DMesh3(boxA);
            MeshEditor.Append(input, boxB);

            Assert.True(input.IsClosed());
            double exactOrientedVol = T1IndependentOracle.SignedVolume(boxA) + Math.Abs(T1IndependentOracle.SignedVolume(boxB)); // 4.0

            var solidify = new MeshWindingNumberSolidify(input) {
                Method = MeshWindingNumberSolidify.Methods.DualContouring,
                Adaptive = false,
                GridResolution = 16
            };
            bool ok = solidify.Compute();
            int resTris = solidify.Result == null ? -1 : solidify.Result.TriangleCount;

            output.WriteLine($"F02: Compute()={ok}, ResultTris={resTris}, ResultReason='{solidify.ResultReason}', UsedCellSize={solidify.UsedCellSize:G6}, ExactOrientedVol={exactOrientedVol:G6}");

            Assert.False(ok,
                $"Compute() returned true with {resTris} triangles and ResultReason='{solidify.ResultReason}' on closed solid of oriented volume {exactOrientedVol:G4} thinner than cellSize {solidify.UsedCellSize:G4}");
            Assert.Equal(MeshWindingNumberSolidify.EmptyResult, solidify.ResultReason);
        }

        // =========================================================================
        // F03: MeshAutoRepair (RemoveModes.Interior -> RemoveOccludedTriangles with
        // PerVertex=true) trusts default-constructed new DMesh3() vertex normals (+Y)
        // verbatim, slicing ~46% off a clean closed outward sphere and returning
        // Apply()=true with a closed manifold of roughly half the volume.
        // =========================================================================
        [Fact]
        public void F03_AutoRepair_RemoveModeInterior_SlicesHalfOfDefaultConstructedOutwardSphere()
        {
            DMesh3 clean = T1TestGeometry.MakeSphere(Vector3d.Zero, 2.0, 6);
            double expectedVol = T1IndependentOracle.SignedVolume(clean);

            // Idiomatic construction into default new DMesh3() (which enables vertex normals initialized to +Y)
            var input = new DMesh3();
            var vmap = new Dictionary<int, int>();
            foreach (int v in clean.VertexIndices())
                vmap[v] = input.AppendVertex(clean.GetVertex(v));
            foreach (int t in clean.TriangleIndices()) {
                Index3i tv = clean.GetTriangle(t);
                input.AppendTriangle(vmap[tv.a], vmap[tv.b], vmap[tv.c]);
            }
            Assert.Equal("", T1IndependentOracle.ClosedManifold(input));

            var repair = new MeshAutoRepair(input) {
                RemoveMode = MeshAutoRepair.RemoveModes.Interior,
                PostRepairCleanup = true
            };
            bool ok = repair.Apply();
            double actualVol = T1IndependentOracle.SignedVolume(repair.Mesh);

            output.WriteLine($"F03: Apply()={ok}, ClosedManifold='{T1IndependentOracle.ClosedManifold(repair.Mesh)}', ExpectedVol={expectedVol:G6}, ActualVol={actualVol:G6}, RelErr={Math.Abs(actualVol - expectedVol) / expectedVol:G4}");

            Assert.True(ok);
            Assert.Equal("", T1IndependentOracle.ClosedManifold(repair.Mesh));
            Assert.Equal("", T1IndependentOracle.CompareSolid(clean, repair.Mesh, 120, 402, 0.01, 0.01, true, 1));
        }

        // =========================================================================
        // F04: SmoothedHoleFill on a 3-vertex hole skips self-intersection check in
        // default KeepSurroundings=true mode (L193 excludes <=3 vertices; L240 checks
        // fill_cuts_mesh only when ConstrainToHoleInterior=true), returning Apply()=true
        // with 8 exact crossing triangle-triangle intersections.
        // =========================================================================
        [Fact]
        public void F04_SmoothedHoleFill_ThreeVertexHole_DefaultModeReturnsTrueWithSelfIntersection()
        {
            DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 4);
            DMesh3 holed = T1TestGeometry.CarvePatchHole(box, Vector3d.AxisZ, 1);
            var loops = new MeshBoundaryLoops(holed);
            Assert.Single(loops.Loops);
            Assert.Equal(3, loops[0].VertexCount);

            Vector3d center = (holed.GetVertex(loops[0].Vertices[0])
                + holed.GetVertex(loops[0].Vertices[1])
                + holed.GetVertex(loops[0].Vertices[2])) / 3.0;
            DMesh3 bar = T1TestGeometry.MakeGridBox(
                center - new Vector3d(0.05, 0.05, 0.5),
                center + new Vector3d(0.05, 0.05, 0.5), 2);
            MeshEditor.Append(holed, bar);

            var loop = new MeshBoundaryLoops(holed)[0];
            var fill = new SmoothedHoleFill(holed, loop); // default KeepSurroundings=true, OffsetDistance=0
            bool ok = fill.Apply();

            var fillSet = new HashSet<int>(fill.FillTriangles ?? new int[0]);
            var oracle = T1IndependentOracle.CheckExactIntersections(holed, fillSet.Count > 0 ? fillSet : null);
            output.WriteLine($"F04: Apply()={ok}, KeepSurroundings={fill.KeepSurroundings}, SurroundingsRemeshed={fill.SurroundingsRemeshed}, FillTris={fillSet.Count}, ExactSI={oracle.TotalIntersections} ({oracle.FirstDetail})");

            Assert.False(ok,
                $"Default SmoothedHoleFill returned true on a 3-vertex hole with {oracle.TotalIntersections} exact self-intersections ({oracle.FirstDetail})");
        }

        // =========================================================================
        // F05: MeshRobustRepair partial pass-through (L1771) omits ConfigureRepair == null,
        // passing all clean parts through (ResultPath=PassThrough, 0 non-probe calls)
        // in direct contradiction to the #1337 guard on L1762 and the class doc.
        // =========================================================================
        [Fact]
        public void F05_RobustRepair_PartialPassThrough_BypassesConfigureRepairOnCleanMultiPart()
        {
            DMesh3 smallBox = T1TestGeometry.MakeGridBox(new Vector3d(0, 0, 0), new Vector3d(0.02, 0.02, 0.02), 2);
            DMesh3 bigBox = T1TestGeometry.MakeGridBox(new Vector3d(2, 0, 0), new Vector3d(4, 2, 2), 2);
            DMesh3 scene = new DMesh3(smallBox);
            MeshEditor.Append(scene, bigBox);

            int nonProbeCalls = 0;
            var repair = new MeshRobustRepair(scene) {
                PassThroughCleanParts = true,
                ConfigureRepair = ar => {
                    if (ar.Mesh != null && ar.Mesh.TriangleCount > 0)
                        nonProbeCalls++;
                    ar.MinEdgeLengthTol = 0.05;
                }
            };
            bool ok = repair.Apply();

            output.WriteLine($"F05: Apply()={ok}, ResultPath={repair.ResultPath}, PassedThroughTriangles={repair.PassedThroughTriangles}, NonProbeConfigureCalls={nonProbeCalls}, ResultTris={repair.Mesh.TriangleCount}");

            Assert.True(nonProbeCalls > 0 && repair.PassedThroughTriangles == 0,
                $"ConfigureRepair was completely bypassed on a clean 2-box scene: ResultPath={repair.ResultPath}, PassedThroughTriangles={repair.PassedThroughTriangles}, nonProbeCalls={nonProbeCalls}");
        }

        // =========================================================================
        // F06: PlanarHoleFiller ignores non-manifold triangles silently dropped by
        // MeshEditor.AppendMesh (L288) on a 100% manifold, 0-bowtie, 0-SI trough whose
        // existing interior edge matches the fill diagonal, returning Fill()=true with
        // OutputHasCracks=false, FailedMerges=0 while the hole remains completely open.
        // =========================================================================
        [Fact]
        public void F06_PlanarHoleFiller_SilentAppendDrop_ReturnsTrueWithOpenHoleOnManifoldTrough()
        {
            // Clean 6-triangle manifold trough below z = 0 with 0 bowties, 0 self-intersections,
            // a single planar 4-vertex boundary loop [0,4]^2 on z = 0, and existing interior edge (v1, v3).
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(4, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(4, 4, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 4, 0));
            int p1 = mesh.AppendVertex(new Vector3d(1, 1, -2));
            int p2 = mesh.AppendVertex(new Vector3d(3, 3, -2));
            mesh.AppendTriangle(v1, p1, v3);
            mesh.AppendTriangle(v1, v0, p1);
            mesh.AppendTriangle(v3, p1, v0);
            mesh.AppendTriangle(v3, p2, v1);
            mesh.AppendTriangle(v3, v2, p2);
            mesh.AppendTriangle(v1, p2, v2);

            Assert.Equal("", T1IndependentOracle.ManifoldConsistent(mesh, out int bdryCount));
            Assert.Equal(4, bdryCount);
            Assert.Equal(0, T1IndependentOracle.CheckExactIntersections(mesh).TotalIntersections);

            var loops = new MeshBoundaryLoops(mesh);
            Assert.Single(loops.Loops);
            var targetLoop = loops[0];
            Assert.Equal(4, targetLoop.VertexCount);
            var captured = T1IndependentOracle.CaptureLoopBoundaryEdges(mesh, targetLoop);

            int trisBefore = mesh.TriangleCount;
            var filler = new PlanarHoleFiller(mesh);
            filler.SetPlane(new Vector3d(2, 2, 0), Vector3d.AxisZ);
            filler.AddFillLoop(targetLoop);
            bool ok = filler.Fill();
            string loopCheck = T1IndependentOracle.VerifyLoopClosed(mesh, captured);

            output.WriteLine($"F06: Fill()={ok}, TrisBefore={trisBefore}, TrisAfter={mesh.TriangleCount}, OutputHasCracks={filler.OutputHasCracks}, FailedMerges={filler.FailedMerges}, FailedInsertions={filler.FailedInsertions}, LoopCheck='{loopCheck}'");

            Assert.True(!ok || loopCheck == "",
                $"PlanarHoleFiller.Fill() returned true with OutputHasCracks={filler.OutputHasCracks} and FailedMerges={filler.FailedMerges}, but hole remained open: {loopCheck}");
        }

        // =========================================================================
        // F07: PlanarHoleFiller.Fill() never resets OutputHasCracks on entry, so
        // reusing the same instance on the same mesh after a failed Fill() leaves
        // OutputHasCracks=true even when the second Fill() returns true with
        // FailedMerges=0 and produces a closed manifold.
        // =========================================================================
        [Fact]
        public void F07_PlanarHoleFiller_Reuse_LeavesOutputHasCracksStaleTrue()
        {
            DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(4, 4, 4), 2);
            DMesh3 mesh = T1TestGeometry.CarveFacePatchHole(box, p => p.z > 3.99);
            DMesh3 saved = new DMesh3(mesh);
            var loop = new MeshBoundaryLoops(mesh)[0];

            var filler = new PlanarHoleFiller(mesh);
            filler.AddFillLoop(loop);

            // Call 1: offset plane z=4.2 -> merge fails cleanly with OutputHasCracks=true
            filler.SetPlane(new Vector3d(2, 2, 4.2), Vector3d.AxisZ);
            bool ok1 = filler.Fill();
            bool cracks1 = filler.OutputHasCracks;

            // Restore same DMesh3 instance in place (keeping edgeLoop.Mesh == filler.Mesh) and retry on z=4.0
            mesh.Copy(saved);
            filler.SetPlane(new Vector3d(2, 2, 4.0), Vector3d.AxisZ);
            bool ok2 = filler.Fill();
            string cm2 = T1IndependentOracle.ClosedManifold(mesh);

            output.WriteLine($"F07: Call1 ok={ok1} cracks={cracks1} | Call2 ok={ok2} cracks={filler.OutputHasCracks} failedMerges={filler.FailedMerges} closedManifold='{cm2}'");

            Assert.False(ok1);
            Assert.True(cracks1);
            Assert.True(ok2);
            Assert.Equal(0, filler.FailedMerges);
            Assert.Equal("", cm2);
            Assert.False(filler.OutputHasCracks, "OutputHasCracks stayed true on reuse even though Fill() returned true with FailedMerges=0 and produced a closed manifold");
        }

        // =========================================================================
        // F08: MeshAutoRepair runs do_remove_inside() BEFORE repair_orientation()
        // (L295), so RemoveModes.Occluded deletes 100% of a clean unoccluded
        // inverted closed cube (with no vertex normals) and returns Apply()=false.
        // =========================================================================
        [Fact]
        public void F08_AutoRepair_RemoveModeOccluded_DeletesEntireInvertedClosedCube()
        {
            DMesh3 clean = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(2, 2, 2), 2);
            DMesh3 inverted = new DMesh3(clean, false, false, false, false); // no vertex normals
            inverted.ReverseOrientation();

            var repair = new MeshAutoRepair(inverted) {
                RemoveMode = MeshAutoRepair.RemoveModes.Occluded,
                PostRepairCleanup = true
            };
            bool ok = repair.Apply();
            double actualVol = repair.Mesh.TriangleCount > 0 ? T1IndependentOracle.SignedVolume(repair.Mesh) : 0.0;

            output.WriteLine($"F08: Apply()={ok}, ResultTris={repair.Mesh.TriangleCount}, ExpectedVol=8, ActualVol={actualVol:G6}");

            Assert.True(ok, "MeshAutoRepair with RemoveModes.Occluded destroyed a single unoccluded inverted cube (Apply=false)");
            Assert.Equal("", T1IndependentOracle.ClosedManifold(repair.Mesh));
            Assert.Equal("", T1IndependentOracle.CompareSolid(clean, repair.Mesh, 100, 401, 1e-4, 1e-3, true, 1));
        }

        // =========================================================================
        // F09: MeshWindingNumberSolidify.Compute() with CellSize=0 and GridResolution=0
        // (Adaptive=false, default) computes cellSize=+Infinity, passes !(cellSize > 0)
        // and 16^3 <= MaxGridNodes, and throws an unhandled internal ArgumentException
        // from MeshWindingNumberGrid.Compute instead of returning false.
        // =========================================================================
        [Fact]
        public void F09_Solidify_CellSizeZeroGridResolutionZero_ThrowsInsteadOfReturningFalse()
        {
            DMesh3 box = T1TestGeometry.MakeGridBox(Vector3d.Zero, new Vector3d(2, 2, 2), 2);
            var solidify = new MeshWindingNumberSolidify(box) {
                CellSize = 0,
                GridResolution = 0,
                Adaptive = false
            };

            Exception thrown = null;
            bool ok = false;
            try {
                ok = solidify.Compute();
            } catch (Exception ex) {
                thrown = ex;
            }

            output.WriteLine($"F09: ok={ok}, thrown={(thrown == null ? "none" : thrown.GetType().Name + ": " + thrown.Message)}, UsedCellSize={solidify.UsedCellSize:R}");

            Assert.Null(thrown);
            Assert.False(ok, "Compute() must return false when CellSize=0 and GridResolution=0");
        }
    }
}
