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
                    int v10 = g[j * side + i + 1];
                    int v01 = g[(j + 1) * side + i];
                    int v11 = g[(j + 1) * side + i + 1];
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

        static void AssertMeshesBitEqual(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            foreach (int vid in a.VertexIndices()) {
                Vector3d pa = a.GetVertex(vid), pb = b.GetVertex(vid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.x), BitConverter.DoubleToInt64Bits(pb.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.y), BitConverter.DoubleToInt64Bits(pb.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.z), BitConverter.DoubleToInt64Bits(pb.z));
            }
        }

        static void AssertFiniteAndClean(DMesh3 start, DMesh3 end, IReadOnlyDictionary<int, Vector3d> expectedHandles = null)
        {
            Assert.NotNull(end);
            Assert.Equal(start.VertexCount, end.VertexCount);
            Assert.Equal(start.TriangleCount, end.TriangleCount);
            foreach (int v in end.VertexIndices())
                Assert.True(end.GetVertex(v).IsFinite);
            if (expectedHandles != null)
                foreach (var kv in expectedHandles)
                    Assert.Equal(kv.Value, end.GetVertex(kv.Key));
            Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(end));
            var sweep = new MeshSweepCollision(start, PositionsOf(end)) { CollectAll = false };
            Assert.Equal(MeshSweepStatus.NoCollision, sweep.Compute());
        }

        [Fact]
        public void TunnelingMotion_DiscreteMisses_ContinuousDetectsAndBacktracks()
        {
            List<int> wall, plate;
            int center;
            // Shift -3.5 moves plate from z=+1 to z=-2.5. At t=0.5 (z=-0.75) it is discretely clean
            // across the wall at z=0, so only the continuous check inside Backtrack rejects t=0.5.
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> handles = TargetHandles(mesh, wall, plate, V(0, 0, -3.5));

            // Discrete end-state check passes at HandleFraction = 1.0 (plate jumps from z=+1 to z=-2.5 across wall at z=0).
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
            Assert.True(rCont.FirstContactTime > 0.0 && rCont.FirstContactTime <= (1.0 / 3.5) + 1e-12,
                $"expected contact time in (0, 1/3.5], got {rCont.FirstContactTime:R}");
            Assert.Equal(1.0, rCont.HandleFraction);

            // With BacktrackToClean + VerifyContinuousPath, stops strictly before the wall on a continuously clean pose.
            // Kills M5: ignoring the continuous check in Backtrack accepts t=0.5 (z=-0.75).
            var bt = new ArapMeshDeformer(mesh);
            bt.Options.VerifyContinuousPath = true;
            bt.Options.BacktrackToClean = true;
            bt.Options.BacktrackSteps = 8;
            var rBt = bt.Compute(handles);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, rBt.SelfIntersections);
            Assert.True(rBt.HandleFraction > 0.0 && rBt.HandleFraction < 1.0 / 3.5,
                $"expected backtracked fraction in (0, 1/3.5), got {rBt.HandleFraction}");
            Assert.True(rBt.Mesh.GetVertex(center).z > 0.0);
            Assert.True(double.IsPositiveInfinity(rBt.FirstContactTime));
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
            AssertFiniteAndClean(mesh, rCleanC.Mesh, cleanTarget);
            AssertFiniteAndClean(mesh, rCleanS.Mesh, cleanTarget);
            AssertMeshesBitEqual(rCleanC.Mesh, rCleanS.Mesh);
            Assert.Equal(rCleanC.Iterations, rCleanS.Iterations);
            Assert.Equal(BitConverter.DoubleToInt64Bits(rCleanC.Energy), BitConverter.DoubleToInt64Bits(rCleanS.Energy));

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

            // Reuse: clean -> blocked -> clean on the same instance with BacktrackToClean off again.
            arap.Options.BacktrackToClean = false;
            var rCleanAgain = arap.ComputePath(cleanTarget, steps: 4);
            Assert.Equal(ArapMeshDeformer.Status.Success, rCleanAgain.Status);
            AssertMeshesBitEqual(rCleanC.Mesh, rCleanAgain.Mesh);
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
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.ComputePath(null, steps: 2).Status);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(prep, target, steps: 0).Status);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(null, target, steps: 2).Status);

            var badTarget = new Dictionary<int, Vector3d>(target);
            badTarget[wall[0]] = V(double.NaN, 0, 0);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.ComputePath(badTarget, steps: 2).Status);

            var shortTarget = new Dictionary<int, Vector3d>(target);
            shortTarget.Remove(wall[0]);
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(prep, shortTarget, steps: 2).Status);

            var badInit = new Dictionary<int, Vector3d> { { 9999, V(0, 0, 0) } };
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(prep, target, steps: 2, initialPositions: badInit).Status);

            // OptionsAreValid checks
            arap.Options.MaxIterations = 0;
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.ComputePath(target, steps: 2).Status);
            arap.Options.MaxIterations = 200;
            arap.Options.BacktrackToClean = true;
            arap.Options.BacktrackSteps = 0;
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, arap.SolvePath(prep, target, steps: 2).Status);
            arap.Options.BacktrackToClean = false;
            arap.Options.BacktrackSteps = 6;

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
        public void OutOfCcdRange_FailsExplicitly_NeverSilentSuccess()
        {
            // F1: coordinates beyond CcdSolver.InputRange (2^1000) cause MeshSweepCollision.InvalidInput.
            // ArapMeshDeformer must return NumericalRange with Mesh == null (never PathIntersects or Success+Clean).
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            double huge = Math.Pow(2.0, 1005);
            foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, huge * mesh.GetVertex(v));
            Dictionary<int, Vector3d> target = TargetHandles(mesh, wall, plate, V(0, 0, -2.0 * huge));

            var arap = new ArapMeshDeformer(mesh);
            arap.Options.VerifyContinuousPath = true;
            var r1 = arap.Compute(target);
            Assert.Equal(ArapMeshDeformer.Status.NumericalRange, r1.Status);
            Assert.Null(r1.Mesh);

            arap.Options.BacktrackToClean = true;
            var r2 = arap.Compute(target);
            Assert.Equal(ArapMeshDeformer.Status.NumericalRange, r2.Status);
            Assert.Null(r2.Mesh);

            var r3 = arap.ComputePath(target, steps: 2);
            Assert.Equal(ArapMeshDeformer.Status.NumericalRange, r3.Status);
            Assert.Null(r3.Mesh);
        }

        [Fact]
        public void EdgeCases_Steps1_NonCompact_AllHandles_InitialPos_AndExactEndHandle()
        {
            // steps == 1 blocked (lastOk == null) with and without BacktrackToClean
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> blockTarget = TargetHandles(mesh, wall, plate, V(0, 0, -2.0));
            var arap = new ArapMeshDeformer(mesh);
            var rStep1 = arap.ComputePath(blockTarget, steps: 1);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rStep1.Status);
            Assert.Equal(0.0, rStep1.HandleFraction);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, rStep1.SelfIntersections);
            Assert.True(rStep1.FirstContactTime >= 0.0 && rStep1.FirstContactTime <= 0.5 + 1e-12);
            AssertFiniteAndClean(mesh, rStep1.Mesh);

            arap.Options.BacktrackToClean = true;
            arap.Options.BacktrackSteps = 6;
            var rStep1Bt = arap.ComputePath(blockTarget, steps: 1);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rStep1Bt.Status);
            Assert.True(rStep1Bt.HandleFraction > 0.0 && rStep1Bt.HandleFraction < 0.5);
            Assert.True(rStep1Bt.FirstContactTime >= rStep1Bt.HandleFraction);
            AssertFiniteAndClean(mesh, rStep1Bt.Mesh);

            // initialPositions != null on a clean multi-step path
            arap.Options.BacktrackToClean = false;
            Dictionary<int, Vector3d> cleanTarget = TargetHandles(mesh, wall, plate, V(0, 0, -0.5));
            var initPos = new Dictionary<int, Vector3d>();
            foreach (int vid in mesh.VertexIndices()) initPos[vid] = mesh.GetVertex(vid);
            var rInit = arap.ComputePath(cleanTarget, steps: 2, initialPositions: initPos);
            Assert.Equal(ArapMeshDeformer.Status.Success, rInit.Status);
            AssertFiniteAndClean(mesh, rInit.Mesh, cleanTarget);

            // Non-compact vertex IDs (remove a dummy vertex so IDs have a gap)
            var nc = new DMesh3(mesh);
            int dummy = nc.AppendVertex(V(99, 99, 99));
            nc.RemoveVertex(dummy, false);
            int extra = nc.AppendVertex(V(100, 100, 100));
            nc.RemoveVertex(extra, false);
            var ncArap = new ArapMeshDeformer(nc);
            var rNc = ncArap.ComputePath(cleanTarget, steps: 3);
            Assert.Equal(ArapMeshDeformer.Status.Success, rNc.Status);
            AssertFiniteAndClean(nc, rNc.Mesh, cleanTarget);

            // AllHandles == true (tunneling detected cleanly)
            var allHandles = new Dictionary<int, Vector3d>();
            foreach (int vid in mesh.VertexIndices())
                allHandles[vid] = plate.Contains(vid) || vid == center ? mesh.GetVertex(vid) + V(0, 0, -2.0) : mesh.GetVertex(vid);
            var allArap = new ArapMeshDeformer(mesh);
            var rAll = allArap.ComputePath(allHandles, steps: 1);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rAll.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, rAll.SelfIntersections);

            // F4: ScaleHandles exactness at t == 1.0 (r = 1.0, h = 1e-17 => r + 1.0 * (h - r) == 0.0 != 1e-17).
            var tri = new DMesh3();
            int t0 = tri.AppendVertex(V(1.0, 0.0, 0.0));
            int t1 = tri.AppendVertex(V(1.0, 1.0, 0.0));
            int t2 = tri.AppendVertex(V(0.0, 1.0, 0.0));
            tri.AppendTriangle(t0, t1, t2);
            var triHandles = new Dictionary<int, Vector3d> {
                { t0, V(1e-17, 0.0, 0.0) },
                { t1, V(1.0, 1.0, 0.0) },
                { t2, V(0.0, 1.0, 0.0) }
            };
            var rExactEnd = new ArapMeshDeformer(tri).ComputePath(triHandles, steps: 1);
            Assert.Equal(ArapMeshDeformer.Status.Success, rExactEnd.Status);
            Assert.Equal(BitConverter.DoubleToInt64Bits(1e-17), BitConverter.DoubleToInt64Bits(rExactEnd.Mesh.GetVertex(t0).x));
        }

        [Fact]
        public void DefaultBitIdentity_ParallelDeterminism_Reuse_AndSimilarityAll()
        {
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> target = TargetHandles(mesh, wall, plate, V(0, 0, -2.0));

            // Default VerifyContinuousPath == false stays bit-identical across runs.
            var dOff = new ArapMeshDeformer(mesh);
            var rOff = dOff.Compute(target);
            var dOff2 = new ArapMeshDeformer(mesh);
            dOff2.Options.VerifyContinuousPath = false;
            var rOff2 = dOff2.Compute(target);
            Assert.Equal(ArapMeshDeformer.Status.Success, rOff.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.NotChecked, rOff.SelfIntersections);
            Assert.True(double.IsPositiveInfinity(rOff.FirstContactTime));
            Assert.Equal(1, rOff.Iterations);
            Assert.Equal(0.0, rOff.Residual);
            Assert.True(rOff.Energy >= 0.0 && rOff.Energy < 1e-24);
            Assert.True(rOff.Mesh.GetVertex(center).Distance(V(0, 0, -1)) < 1e-14);
            AssertMeshesBitEqual(rOff.Mesh, rOff2.Mesh);
            Assert.Equal(rOff.Iterations, rOff2.Iterations);
            Assert.Equal(BitConverter.DoubleToInt64Bits(rOff.Residual), BitConverter.DoubleToInt64Bits(rOff2.Residual));
            Assert.Equal(BitConverter.DoubleToInt64Bits(rOff.Energy), BitConverter.DoubleToInt64Bits(rOff2.Energy));

            // ContinuousPathParallel true vs false determinism (plus reuse) on Compute and ComputePath.
            var dPar = new ArapMeshDeformer(mesh);
            dPar.Options.VerifyContinuousPath = true;
            dPar.Options.ContinuousPathParallel = true;
            var rPar = dPar.Compute(target);
            var rPar2 = dPar.Compute(target);
            var rPathPar = dPar.ComputePath(target, steps: 3);

            var dSer = new ArapMeshDeformer(mesh);
            dSer.Options.VerifyContinuousPath = true;
            dSer.Options.ContinuousPathParallel = false;
            var rSer = dSer.Compute(target);
            var rPathSer = dSer.ComputePath(target, steps: 3);

            Assert.Equal(rPar.SelfIntersections, rSer.SelfIntersections);
            Assert.Equal(rPar2.SelfIntersections, rPar.SelfIntersections);
            Assert.Equal(BitConverter.DoubleToInt64Bits(rPar.FirstContactTime), BitConverter.DoubleToInt64Bits(rSer.FirstContactTime));
            Assert.Equal(BitConverter.DoubleToInt64Bits(rPar.FirstContactTime), BitConverter.DoubleToInt64Bits(rPar2.FirstContactTime));
            AssertMeshesBitEqual(rPar.Mesh, rSer.Mesh);
            Assert.Equal(rPathPar.Status, rPathSer.Status);
            Assert.Equal(rPathPar.HandleFraction, rPathSer.HandleFraction);
            Assert.Equal(BitConverter.DoubleToInt64Bits(rPathPar.FirstContactTime), BitConverter.DoubleToInt64Bits(rPathSer.FirstContactTime));
            AssertMeshesBitEqual(rPathPar.Mesh, rPathSer.Mesh);

            // Similarity.All() invariance on Compute and ComputePath tunneling detection.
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
                var spr = sa.ComputePath(sh, steps: 3);
                Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, spr.Status);
                Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, spr.SelfIntersections);
                if (sim.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rPar.FirstContactTime), BitConverter.DoubleToInt64Bits(sr.FirstContactTime));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(rPathPar.FirstContactTime), BitConverter.DoubleToInt64Bits(spr.FirstContactTime));
                    Assert.Equal(rPathPar.HandleFraction, spr.HandleFraction);
                    foreach (int v in rPathPar.Mesh.VertexIndices()) {
                        Vector3d expected = sim.Apply(rPathPar.Mesh.GetVertex(v));
                        Vector3d actual = spr.Mesh.GetVertex(v);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(actual.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(actual.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(actual.z));
                    }
                }
            }
        }

        [Fact]
        public void SingleStep_InputIntersectsWithCleanEndPose_ReportsInputIntersects()
        {
            // Kills M7: start mesh already self-intersects (plate at z=0 overlapping wall),
            // target moves plate to z=+1 (discretely clean end pose, path collides at t=0).
            List<int> wall, plate;
            int center;
            DMesh3 badMesh = MakeTunnelingScene(out wall, out plate, out center);
            foreach (int v in plate) badMesh.SetVertex(v, badMesh.GetVertex(v) + V(0, 0, -1.0));
            badMesh.SetVertex(center, badMesh.GetVertex(center) + V(0, 0, -1.0));
            Assert.True(gs.MeshRepairMetrics.HasSelfIntersections(badMesh));

            Dictionary<int, Vector3d> escapeTarget = TargetHandles(badMesh, wall, plate, V(0, 0, 1.0));

            var arapNoBt = new ArapMeshDeformer(badMesh);
            arapNoBt.Options.VerifyContinuousPath = true;
            arapNoBt.Options.BacktrackToClean = false;
            var rNoBt = arapNoBt.Compute(escapeTarget);
            Assert.Equal(ArapMeshDeformer.Status.Success, rNoBt.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.InputIntersects, rNoBt.SelfIntersections);
            Assert.Equal(1.0, rNoBt.HandleFraction);
            Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(rNoBt.Mesh));

            var arapBt = new ArapMeshDeformer(badMesh);
            arapBt.Options.VerifyContinuousPath = true;
            arapBt.Options.BacktrackToClean = true;
            var rBt = arapBt.Compute(escapeTarget);
            Assert.Equal(ArapMeshDeformer.Status.Success, rBt.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.InputIntersects, rBt.SelfIntersections);
            Assert.Equal(1.0, rBt.HandleFraction);
            Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(rBt.Mesh));
        }

        [Fact]
        public void SingleStep_SweepIterationLimit_IsConservativelyTreatedAsContact()
        {
            // Kills M1: when MeshSweepCollision returns IterationLimit on a grazing miss,
            // VerifyContinuousPath must report PathIntersects (never Clean).
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            // Move plate from z=+1 down to z=+1e-15 (never touches wall at z=0).
            Dictionary<int, Vector3d> nearMiss = TargetHandles(mesh, wall, plate, V(0, 0, -(1.0 - 1e-15)));
            var tightOpts = new CcdOptions { MaxIterations = 1 };

            var cold = new ArapMeshDeformer(mesh);
            var endPose = cold.Compute(nearMiss);
            Assert.Equal(ArapMeshDeformer.Status.Success, endPose.Status);
            Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(endPose.Mesh));

            var directSweep = new MeshSweepCollision(mesh, PositionsOf(endPose.Mesh)) {
                Options = tightOpts,
                CollectAll = false
            };
            Assert.Equal(MeshSweepStatus.IterationLimit, directSweep.Compute());

            var arap = new ArapMeshDeformer(mesh);
            arap.Options.VerifyContinuousPath = true;
            arap.ContinuousPathCcdOptions = tightOpts;
            var res = arap.Compute(nearMiss);
            Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, res.SelfIntersections);
            Assert.True(res.FirstContactTime >= 0.0 && res.FirstContactTime <= 1.0);
        }

        [Fact]
        public void ComputePath_WarmStart_UsesPreviousCleanPoseForNextStep()
        {
            // Kills M6: verifies step 2 of ComputePath(steps: 2) is bit-identical to Solve(prep, target, step1.Mesh)
            // and differs from a cold Solve(prep, target, null) (which uses Procrustes + harmonic initialization).
            int nx = 6, ny = 3;
            var m = new DMesh3();
            int[] grid = new int[nx * ny];
            var fixedLeft = new List<int>();
            var movingRight = new List<int>();
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int v = m.AppendVertex(V(i * 0.5, (j - 1) * 0.5, 0.0));
                    grid[j * nx + i] = v;
                    if (i == 0) fixedLeft.Add(v);
                    else if (i == nx - 1) movingRight.Add(v);
                }
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    int v00 = grid[j * nx + i];
                    int v10 = grid[j * nx + i + 1];
                    int v01 = grid[(j + 1) * nx + i];
                    int v11 = grid[(j + 1) * nx + i + 1];
                    m.AppendTriangle(v00, v10, v11);
                    m.AppendTriangle(v00, v11, v01);
                }

            double c = Math.Cos(0.5), s = Math.Sin(0.5);
            var target = new Dictionary<int, Vector3d>();
            var mid = new Dictionary<int, Vector3d>();
            foreach (int v in fixedLeft) {
                Vector3d p = m.GetVertex(v);
                target[v] = p;
                mid[v] = p;
            }
            foreach (int v in movingRight) {
                Vector3d p = m.GetVertex(v);
                Vector3d t = V(p.x, c * p.y - s * p.z, s * p.y + c * p.z);
                target[v] = t;
                mid[v] = V(p.x + 0.5 * (t.x - p.x), p.y + 0.5 * (t.y - p.y), p.z + 0.5 * (t.z - p.z));
            }

            var arap = new ArapMeshDeformer(m);
            arap.Options.EnergyTolerance = 0.0;
            arap.Options.MaxIterations = 500;
            var prep = arap.Prepare(target.Keys);
            Assert.Equal(ArapMeshDeformer.Status.Success, prep.Status);

            var rStep1 = arap.Solve(prep, mid);
            Assert.Equal(ArapMeshDeformer.Status.Success, rStep1.Status);
            var step1Pos = new Dictionary<int, Vector3d>(rStep1.Mesh.VertexCount);
            foreach (int vid in rStep1.Mesh.VertexIndices()) step1Pos[vid] = rStep1.Mesh.GetVertex(vid);

            var rWarm = arap.Solve(prep, target, step1Pos);
            var rCold = arap.Solve(prep, target, null);
            var rPath = arap.SolvePath(prep, target, steps: 2);

            Assert.Equal(ArapMeshDeformer.Status.Success, rPath.Status);
            Assert.Equal(1.0, rPath.HandleFraction);
            Assert.Equal(rWarm.Iterations, rPath.Iterations);
            Assert.Equal(BitConverter.DoubleToInt64Bits(rWarm.Energy), BitConverter.DoubleToInt64Bits(rPath.Energy));
            AssertMeshesBitEqual(rWarm.Mesh, rPath.Mesh);
            Assert.NotEqual(rCold.Iterations, rPath.Iterations);
        }

        [Fact]
        public void ComputePath_NonRigidBendTowardWall_FirstContactTimeWithinBounds()
        {
            // Exercises stepped backtracking on a non-rigid bending sheet approaching a static wall;
            // documents the defensive failToi clamp (M2) in SolvePathCore.
            var m = new DMesh3();
            int[] wallGrid = new int[9];
            var handles = new Dictionary<int, Vector3d>();
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    int v = m.AppendVertex(V(1.0 + 0.5 * i, -0.5 + 0.5 * j, -0.6 + 0.6 * i));
                    wallGrid[j * 3 + i] = v;
                    handles[v] = m.GetVertex(v);
                }
            AddGridTris(m, wallGrid, 3);

            int nx = 5, ny = 2;
            int[] sheet = new int[nx * ny];
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int v = m.AppendVertex(V(-0.5 + 0.35 * i, -0.25 + 0.5 * j, 0.0));
                    sheet[j * nx + i] = v;
                    if (i == 0) handles[v] = m.GetVertex(v);
                    else if (i == nx - 1) handles[v] = m.GetVertex(v) + V(1.6, 0.0, 0.3);
                }
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    int v00 = sheet[j * nx + i];
                    int v10 = sheet[j * nx + i + 1];
                    int v01 = sheet[(j + 1) * nx + i];
                    int v11 = sheet[(j + 1) * nx + i + 1];
                    m.AppendTriangle(v00, v10, v11);
                    m.AppendTriangle(v00, v11, v01);
                }

            var arap = new ArapMeshDeformer(m);
            arap.Options.BacktrackToClean = true;
            arap.Options.BacktrackSteps = 6;
            var res = arap.ComputePath(handles, steps: 3);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, res.Status);
            Assert.True(res.FirstContactTime >= res.HandleFraction && res.FirstContactTime <= 1.0,
                $"expected FirstContactTime in [{res.HandleFraction}, 1], got {res.FirstContactTime:R}");
            AssertFiniteAndClean(m, res.Mesh);
        }

        [Fact]
        public void SteppedBacktrack_TunnelingTrial_IsRejectedAndMapsFirstContactTime()
        {
            // Kills M16 (trial sweep ignored in stepped backtrack) and M6 (drops t in tm = currentFrac + t * span * trialToi).
            // Shift -3.5 moves plate from z=+1 to z=-2.5; first bisection trial t=0.5 lands discretely clean at z=-0.75 across z=0.
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> target = TargetHandles(mesh, wall, plate, V(0, 0, -3.5));

            var arap = new ArapMeshDeformer(mesh);
            arap.Options.BacktrackToClean = true;
            arap.Options.BacktrackSteps = 8;
            var r = arap.ComputePath(target, steps: 1);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, r.Status);
            Assert.True(r.HandleFraction > 0.0 && r.HandleFraction < 1.0 / 3.5,
                $"expected HandleFraction in (0, 1/3.5), got {r.HandleFraction}");
            Assert.True(r.Mesh.GetVertex(center).z > 0.0);
            Assert.True(r.FirstContactTime >= r.HandleFraction && r.FirstContactTime <= 1.0 / 3.5 + 1e-12,
                $"expected FirstContactTime in [{r.HandleFraction}, 1/3.5], got {r.FirstContactTime:R}");
            AssertFiniteAndClean(mesh, r.Mesh);
        }

        [Fact]
        public void Backtrack_SweepIterationLimitOnTrial_IsRejectedSingleStepAndStepped()
        {
            // Kills M11 (single-step Backtrack accepts IterationLimit) and M16b (stepped backtrack accepts IterationLimit).
            // Shift -2*(1-1e-15): at trial t=0.5 the plate moves from z=+1 to z=+1e-15 (discretely clean),
            // and MeshSweepCollision with MaxIterations=1 returns IterationLimit.
            List<int> wall, plate;
            int center;
            DMesh3 mesh = MakeTunnelingScene(out wall, out plate, out center);
            Dictionary<int, Vector3d> nearMissAtHalf = TargetHandles(mesh, wall, plate, V(0, 0, -2.0 * (1.0 - 1e-15)));

            var arap = new ArapMeshDeformer(mesh);
            arap.Options.VerifyContinuousPath = true;
            arap.Options.BacktrackToClean = true;
            arap.Options.BacktrackSteps = 1;
            arap.ContinuousPathCcdOptions = new CcdOptions { MaxIterations = 1 };

            var rSingle = arap.Compute(nearMissAtHalf);
            Assert.Equal(0.0, rSingle.HandleFraction);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, rSingle.SelfIntersections);
            Assert.True(double.IsPositiveInfinity(rSingle.FirstContactTime));

            var rStepped = arap.ComputePath(nearMissAtHalf, steps: 1);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, rStepped.Status);
            Assert.Equal(0.0, rStepped.HandleFraction);
            AssertFiniteAndClean(mesh, rStepped.Mesh);
        }

        // #2708: c lies 1e-9 off the edge a-b of the other triangle (a sliver). Turning the mesh by 0.5 degrees is a rigid motion, but the
        // conservative sweep reports a contact at time 0; only the exact certification shows that there is none.
        static DMesh3 SliverPair(out Dictionary<int, Vector3d> turned)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(V(0, 0, 0)), b = m.AppendVertex(V(1, 0, 0)), c = m.AppendVertex(V(0.5, 1e-9, 0)), e = m.AppendVertex(V(0.5, -1, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(b, a, e);
            var q = new Quaterniond(Vector3d.AxisZ, 0.5);
            turned = new Dictionary<int, Vector3d>();
            foreach (int v in m.VertexIndices()) turned[v] = q * m.GetVertex(v);
            return m;
        }

        [Fact]
        public void ConservativeFalseContact_IsCertifiedExactly_SingleStepAndStepped()
        {
            DMesh3 mesh = SliverPair(out Dictionary<int, Vector3d> turned);
            Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(mesh));
            var end = new Vector3d[mesh.MaxVertexID];
            foreach (var kv in turned) end[kv.Key] = kv.Value;
            Assert.Equal(MeshSweepStatus.Collision, new MeshSweepCollision(mesh, end).Compute());   // the premise: a false positive

            foreach (bool backtrack in new[] { false, true }) {
                var d = new ArapMeshDeformer(mesh);
                d.Options.VerifyContinuousPath = true;
                d.Options.BacktrackToClean = backtrack;
                foreach (var res in new[] { d.Compute(turned), d.ComputePath(turned, steps: 4), d.ComputePath(turned, steps: 4) }) {   // reuse
                    Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
                    Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, res.SelfIntersections);
                    Assert.Equal(1.0, res.HandleFraction);
                    foreach (var kv in turned) Assert.Equal(kv.Value, res.Mesh.GetVertex(kv.Key));
                }
            }

            // a minimum separation cannot be certified exactly: the conservative contact stands, and it is not an input error. The
            // parts stay about 1e-9 apart, so only the larger separation is violated (#3526: the smaller one was a false contact)
            foreach (double ms in new[] { 1e-12, 2e-9 }) {
                var sep = new ArapMeshDeformer(mesh);
                sep.Options.VerifyContinuousPath = true;
                sep.ContinuousPathCcdOptions = new CcdOptions { MinSeparation = ms };
                var blocked = sep.Compute(turned);
                Assert.Equal(ArapMeshDeformer.Status.Success, blocked.Status);
                Assert.Equal(ms < 1e-9 ? ArapMeshDeformer.SelfIntersectionStatus.Clean : ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, blocked.SelfIntersections);
            }
        }

        // #3527: two triangles that cross at the start and are pulled apart: no pair of primitives has a first contact on the way, but
        // the start is not clean, so the verdict is not Clean
        [Fact]
        public void CrossingInput_PulledApart_IsNotClean()
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(V(-4, -4, 0)), m.AppendVertex(V(4, -4, 0)), m.AppendVertex(V(0, 4, 0)));
            m.AppendTriangle(m.AppendVertex(V(0, 0, -1)), m.AppendVertex(V(0.25, 0, 3)), m.AppendVertex(V(-0.25, 0.125, 3)));
            var handles = new Dictionary<int, Vector3d>();
            foreach (int v in m.VertexIndices()) handles[v] = m.GetVertex(v) + (v < 3 ? Vector3d.Zero : V(0, 0, 8));
            var d = new ArapMeshDeformer(m);
            d.Options.VerifyContinuousPath = true;
            var res = d.Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
            Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(res.Mesh));
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.InputIntersects, res.SelfIntersections);
            Assert.Equal(0, res.FirstContactTime);
        }

        [Fact]
        public void ConservativeFalseContact_Similarities_NeverClaimAnIntersectingPose()
        {
            DMesh3 mesh = SliverPair(out Dictionary<int, Vector3d> turned);
            foreach (Similarity sim in Similarity.All()) {
                var sm = new DMesh3(mesh);
                foreach (int v in sm.VertexIndices()) sm.SetVertex(v, sim.Apply(sm.GetVertex(v)));
                var sh = new Dictionary<int, Vector3d>();
                foreach (var kv in turned) sh[kv.Key] = sim.Apply(kv.Value);
                var d = new ArapMeshDeformer(sm);
                d.Options.VerifyContinuousPath = true;
                var res = d.ComputePath(sh, steps: 4);
                if (res.Mesh != null) Assert.False(gs.MeshRepairMetrics.HasSelfIntersections(res.Mesh), sim.ToString());
                if (sim.IsExact) {   // 2^k frames: the same verdict and the same pose bit for bit
                    Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
                    foreach (var kv in sh) Assert.Equal(kv.Value, res.Mesh.GetVertex(kv.Key));
                }
            }
        }
    }
}
