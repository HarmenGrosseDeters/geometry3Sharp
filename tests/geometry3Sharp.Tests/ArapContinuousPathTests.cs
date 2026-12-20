// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ArapContinuousPathTests
    {
        static Vector3d V(double x, double y, double z) => new Vector3d(x, y, z);

        // Two disconnected components in one DMesh3:
        // - Stationary wall: 2x2 grid covering [-1, 1] x [-1, 1] at z = 0 (all corners anchored as handles).
        // - Moving plate: 2x2 grid covering [-0.4, 0.4] x [-0.4, 0.4] at z = +1 (boundary ring handled, center vertex free).
        static DMesh3 MakeTunnelingScene(out List<int> wallHandles, out List<int> plateHandles, out int plateCenter)
        {
            var m = new DMesh3();
            wallHandles = new List<int>();
            plateHandles = new List<int>();

            int[] wallGrid = new int[9];
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    int v = m.AppendVertex(V(-1.0 + i, -1.0 + j, 0.0));
                    wallGrid[j * 3 + i] = v;
                    if (i != 1 || j != 1) wallHandles.Add(v);
                }
            AddGridTris(m, wallGrid, 3);

            int[] plateGrid = new int[9];
            plateCenter = -1;
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    int v = m.AppendVertex(V(-0.4 + 0.4 * i, -0.4 + 0.4 * j, 1.0));
                    plateGrid[j * 3 + i] = v;
                    if (i == 1 && j == 1) plateCenter = v;
                    else plateHandles.Add(v);
                }
            AddGridTris(m, plateGrid, 3);
            return m;
        }

        static void AddGridTris(DMesh3 m, int[] g, int side)
        {
            for (int j = 0; j < side - 1; ++j)
                for (int i = 0; i < side - 1; ++i) {
                    int v00 = g[j * side + i];
                    int v10 = v00 + 1;
                    int v01 = v00 + side;
                    int v11 = v01 + 1;
                    m.AppendTriangle(v00, v10, v11);
                    m.AppendTriangle(v00, v11, v01);
                }
        }

        static Dictionary<int, Vector3d> TargetHandles(DMesh3 m, List<int> wallHandles, List<int> plateHandles, Vector3d plateShift)
        {
            var h = new Dictionary<int, Vector3d>(wallHandles.Count + plateHandles.Count);
            foreach (int v in wallHandles) h[v] = m.GetVertex(v);
            foreach (int v in plateHandles) h[v] = m.GetVertex(v) + plateShift;
            return h;
        }

        static Vector3d[] PositionsOf(DMesh3 m)
        {
            var p = new Vector3d[m.MaxVertexID];
            foreach (int vid in m.VertexIndices()) p[vid] = m.GetVertex(vid);
            return p;
        }

        static void AssertFiniteAndClean(DMesh3 start, DMesh3 end)
        {
            Assert.NotNull(end);
            foreach (int v in end.VertexIndices())
                Assert.True(end.GetVertex(v).IsFinite);
            Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(end));
            var sweep = new MeshSweepCollision(start, PositionsOf(end)) { CollectAll = false };
            Assert.Equal(MeshSweepStatus.NoCollision, sweep.Compute());
        }

        [Fact]
        public void TunnelingMotion_DiscreteMisses_ContinuousDetectsAndBacktracks()
        {
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> handles = TargetHandles(mesh, wall, plate, V(0, 0, -2.0));

            // Discrete end-state check passes at HandleFraction = 1.0 (plate jumps from z=+1 to z=-1 across wall at z=0).
            var disc = new ArapMeshDeformer(mesh);
            disc.Options.CheckSelfIntersections = true;
            var rDisc = disc.Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, rDisc.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, rDisc.SelfIntersections);
            Assert.Equal(1.0, rDisc.HandleFraction);
            Assert.True(double.IsPositiveInfinity(rDisc.FirstContactTime));

            // Continuous check catches tunneling!
            var cont = new ArapMeshDeformer(mesh);
            cont.Options.VerifyContinuousPath = true;
            var rCont = cont.Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, rCont.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, rCont.SelfIntersections);
            Assert.True(rCont.FirstContactTime > 0.0 && rCont.FirstContactTime <= 0.5 + 1e-12,
                $"expected contact time in (0, 0.5], got {rCont.FirstContactTime:R}");
            Assert.Equal(1.0, rCont.HandleFraction);

            // With BacktrackToClean + VerifyContinuousPath, stops strictly before the wall on a continuously clean pose.
            var bt = new ArapMeshDeformer(mesh);
            bt.Options.VerifyContinuousPath = true;
            bt.Options.BacktrackToClean = true;
            bt.Options.BacktrackSteps = 8;
            var rBt = bt.Compute(handles);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, rBt.SelfIntersections);
            Assert.True(rBt.HandleFraction > 0.0 && rBt.HandleFraction < 0.5,
                $"expected backtracked fraction in (0, 0.5), got {rBt.HandleFraction}");
            Assert.True(rBt.Mesh.GetVertex(center).z > 0.0);
            AssertFiniteAndClean(mesh, rBt.Mesh);
        }

        [Fact]
        public void ComputePathAndSolvePath_CleanAndStoppedAtContact()
        {
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> cleanTarget = TargetHandles(mesh, wall, plate, V(0, 0, -0.5));
            Dictionary<int, Vector3d> blockTarget = TargetHandles(mesh, wall, plate, V(0, 0, -2.0));

            var arap = new ArapMeshDeformer(mesh);
            var prep = arap.Prepare(cleanTarget.Keys);
            Assert.Equal(ArapMeshDeformer.Status.Success, prep.Status);

            // Clean multi-step path reaches HandleFraction = 1.0
            var rCleanC = arap.ComputePath(cleanTarget, steps: 4);
            var rCleanS = arap.SolvePath(prep, cleanTarget, steps: 4);
            Assert.Equal(ArapMeshDeformer.Status.Success, rCleanC.Status);
            Assert.Equal(ArapMeshDeformer.Status.Success, rCleanS.Status);
            Assert.Equal(1.0, rCleanC.HandleFraction);
            Assert.Equal(1.0, rCleanS.HandleFraction);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, rCleanC.SelfIntersections);
            Assert.True(double.IsPositiveInfinity(rCleanC.FirstContactTime));
            AssertFiniteAndClean(mesh, rCleanC.Mesh);
            AssertFiniteAndClean(mesh, rCleanS.Mesh);

            // Blocked path with steps = 3 steps from z = 1/3 to z = -1/3 (discretely clean, tunnels across z = 0 -> PathIntersects!).
            var rBlock = arap.SolvePath(prep, blockTarget, steps: 3);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rBlock.Status);
            Assert.False(rBlock.Converged);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, rBlock.SelfIntersections);
            Assert.True(rBlock.HandleFraction > 0.0 && rBlock.HandleFraction < 0.5);
            Assert.True(rBlock.FirstContactTime >= rBlock.HandleFraction && rBlock.FirstContactTime <= 0.5 + 1e-12);
            Assert.True(rBlock.Mesh.GetVertex(center).z > 0.0);
            AssertFiniteAndClean(mesh, rBlock.Mesh);

            // Blocked path with steps = 4 lands exactly on z = 0 at step 2 (discrete Intersects).
            var rBlockDisc = arap.SolvePath(prep, blockTarget, steps: 4);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rBlockDisc.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Intersects, rBlockDisc.SelfIntersections);
            Assert.Equal(0.25, rBlockDisc.HandleFraction);
            AssertFiniteAndClean(mesh, rBlockDisc.Mesh);

            // With BacktrackToClean enabled inside ComputePath, advances closer to z = 0 while staying clean.
            arap.Options.BacktrackToClean = true;
            arap.Options.BacktrackSteps = 6;
            var rBlockBt = arap.ComputePath(blockTarget, steps: 3);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rBlockBt.Status);
            Assert.True(rBlockBt.HandleFraction > rBlock.HandleFraction && rBlockBt.HandleFraction < 0.5);
            Assert.True(rBlockBt.FirstContactTime >= rBlockBt.HandleFraction && rBlockBt.FirstContactTime <= 0.5 + 1e-12);
            AssertFiniteAndClean(mesh, rBlockBt.Mesh);
        }

        [Fact]
        public void Path_InvalidInputs_AndSelfIntersectingStart()
        {
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> target = TargetHandles(mesh, wall, plate, V(0, 0, -0.25));
            var arap = new ArapMeshDeformer(mesh);
            var prep = arap.Prepare(target.Keys);

            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.ComputePath(target, steps: 0).Status);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.ComputePath(target, steps: -3).Status);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(prep, target, steps: 0).Status);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(null, target, steps: 2).Status);

            var badTarget = new Dictionary<int, Vector3d>(target);
            badTarget[wall[0]] = V(double.NaN, 0, 0);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.ComputePath(badTarget, steps: 2).Status);

            var badInit = new Dictionary<int, Vector3d> { { 9999, V(0, 0, 0) } };
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(prep, target, steps: 2, initialPositions: badInit).Status);

            // Stale preparation after mesh edit
            var editMesh = new DMesh3(mesh);
            var editArap = new ArapMeshDeformer(editMesh);
            var stalePrep = editArap.Prepare(target.Keys);
            editMesh.AppendVertex(V(10, 10, 10));
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, editArap.SolvePath(stalePrep, target, steps: 2).Status);

            // Self-intersecting input mesh: plate already sits on z = 0 intersecting the wall -> StoppedAtContact + InputIntersects + Mesh == null!
            DMesh3 badMesh = new DMesh3(mesh);
            foreach (int v in plate) badMesh.SetVertex(v, badMesh.GetVertex(v) + V(0, 0, -1.0));
            badMesh.SetVertex(center, badMesh.GetVertex(center) + V(0, 0, -1.0));
            Assert.True(gs.MeshRepairMetrics.HasSelfIntersections(badMesh));
            var badArap = new ArapMeshDeformer(badMesh);
            Dictionary<int, Vector3d> badMeshTarget = TargetHandles(badMesh, wall, plate, V(0, 0, 0.5));
            var rInputBad = badArap.ComputePath(badMeshTarget, steps: 2);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rInputBad.Status);
            Assert.Null(rInputBad.Mesh);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.InputIntersects, rInputBad.SelfIntersections);
            Assert.Equal(0.0, rInputBad.HandleFraction);
            Assert.Equal(0.0, rInputBad.FirstContactTime);
        }

        [Fact]
        public void DefaultBitIdentity_ParallelDeterminism_Reuse_AndSimilarityAll()
        {
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> target = TargetHandles(mesh, wall, plate, V(0, 0, -2.0));

            // Default VerifyContinuousPath == false stays bit-identical to plain Compute.
            var dOff = new ArapMeshDeformer(mesh);
            var rOff = dOff.Compute(target);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.NotChecked, rOff.SelfIntersections);
            Assert.True(double.IsPositiveInfinity(rOff.FirstContactTime));

            // ContinuousPathParallel true vs false determinism (plus reuse).
            var dPar = new ArapMeshDeformer(mesh);
            dPar.Options.VerifyContinuousPath = true;
            dPar.Options.ContinuousPathParallel = true;
            var rPar = dPar.Compute(target);
            var rPar2 = dPar.Compute(target);

            var dSer = new ArapMeshDeformer(mesh);
            dSer.Options.VerifyContinuousPath = true;
            dSer.Options.ContinuousPathParallel = false;
            var rSer = dSer.Compute(target);

            Assert.Equal(rPar.SelfIntersections, rSer.SelfIntersections);
            Assert.Equal(rPar2.SelfIntersections, rPar.SelfIntersections);
            Assert.Equal(BitConverter.DoubleToInt64Bits(rPar.FirstContactTime), BitConverter.DoubleToInt64Bits(rSer.FirstContactTime));
            Assert.Equal(BitConverter.DoubleToInt64Bits(rPar.FirstContactTime), BitConverter.DoubleToInt64Bits(rPar2.FirstContactTime));

            // Similarity.All() invariance on tunneling detection.
            foreach (Similarity sim in Similarity.All()) {
                var sm = new DMesh3(mesh);
                foreach (int v in sm.VertexIndices()) sm.SetVertex(v, sim.Apply(sm.GetVertex(v)));
                var sh = new Dictionary<int, Vector3d>(target.Count);
                foreach (var kv in target) sh[kv.Key] = sim.Apply(kv.Value);
                var sa = new ArapMeshDeformer(sm);
                sa.Options.VerifyContinuousPath = true;
                var sr = sa.Compute(sh);
                Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, sr.SelfIntersections);
                Assert.True(sr.FirstContactTime > 0.0 && sr.FirstContactTime <= 0.5 + 1e-6);
                if (sim.IsExact)
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rPar.FirstContactTime), BitConverter.DoubleToInt64Bits(sr.FirstContactTime));
            }
        }
    }
}
