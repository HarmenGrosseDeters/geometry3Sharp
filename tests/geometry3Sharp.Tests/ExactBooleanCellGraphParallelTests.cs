using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Reflection;
using System.Security.Cryptography;
using System.Threading;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Determinism, bit-identity, and exactness tests for the parallelized classify_cell_graph,
    /// classify_decisions, cg_radial_order, and same_plane_normal_dot_sign paths (#4570).
    /// </summary>
    [Collection("GParallelCallerFirst")]
    public class ExactBooleanCellGraphParallelTests
    {
        sealed class Snapshot
        {
            public ExactMeshBoolean.BooleanStatus Status;
            public string Error;
            public bool UsedCellGraph;
            public string MeshHash;
            public int Patches, Cells, Anchors, ChainReused, Fast1, Fast2, RadFb;

            public string CountersText()
            {
                return string.Format("used={0} p={1} c={2} a={3} cr={4} f1={5} f2={6} rf={7}",
                    UsedCellGraph, Patches, Cells, Anchors, ChainReused, Fast1, Fast2, RadFb);
            }
        }

        static string HashMesh(DMesh3 m)
        {
            if (m == null)
                return "<null>";
            using (var sha = SHA256.Create()) {
                var vbuf = new byte[24];
                foreach (int vid in m.VertexIndices()) {
                    Vector3d v = m.GetVertex(vid);
                    Buffer.BlockCopy(BitConverter.GetBytes(v.x), 0, vbuf, 0, 8);
                    Buffer.BlockCopy(BitConverter.GetBytes(v.y), 0, vbuf, 8, 8);
                    Buffer.BlockCopy(BitConverter.GetBytes(v.z), 0, vbuf, 16, 8);
                    sha.TransformBlock(vbuf, 0, 24, null, 0);
                }
                var tbuf = new byte[12];
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    Buffer.BlockCopy(BitConverter.GetBytes(t.a), 0, tbuf, 0, 4);
                    Buffer.BlockCopy(BitConverter.GetBytes(t.b), 0, tbuf, 4, 4);
                    Buffer.BlockCopy(BitConverter.GetBytes(t.c), 0, tbuf, 8, 4);
                    sha.TransformBlock(tbuf, 0, 12, null, 0);
                }
                sha.TransformFinalBlock(new byte[0], 0, 0);
                return m.VertexCount + ":" + m.TriangleCount + ":" + BitConverter.ToString(sha.Hash);
            }
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var box = new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));
            return new TrivialBox3Generator { Box = new Box3d(box) }.Generate().MakeDMesh();
        }

        static DMesh3 MakeSphere(Vector3d center, double radius, int edgeVerts = 12)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 Combine(params DMesh3[] parts)
        {
            var dst = new DMesh3();
            foreach (DMesh3 p in parts) {
                var map = new Dictionary<int, int>();
                foreach (int v in p.VertexIndices())
                    map[v] = dst.AppendVertex(p.GetVertex(v));
                foreach (int t in p.TriangleIndices()) {
                    Index3i f = p.GetTriangle(t);
                    dst.AppendTriangle(map[f.a], map[f.b], map[f.c]);
                }
            }
            return dst;
        }

        static DMesh3 Reversed(DMesh3 src)
        {
            var m = new DMesh3(src, true);
            m.ReverseOrientation();
            return m;
        }

        // Closed triangular prism wedge sharing edge (0,0,0)->(0,0,1), radiating in [ang0, ang1].
        static DMesh3 MakeWedge(double ang0, double ang1, double radius, double z0, double z1)
        {
            var m = new DMesh3();
            int b0 = m.AppendVertex(new Vector3d(0, 0, z0));
            int b1 = m.AppendVertex(new Vector3d(radius * Math.Cos(ang0), radius * Math.Sin(ang0), z0));
            int b2 = m.AppendVertex(new Vector3d(radius * Math.Cos(ang1), radius * Math.Sin(ang1), z0));
            int t0 = m.AppendVertex(new Vector3d(0, 0, z1));
            int t1 = m.AppendVertex(new Vector3d(radius * Math.Cos(ang0), radius * Math.Sin(ang0), z1));
            int t2 = m.AppendVertex(new Vector3d(radius * Math.Cos(ang1), radius * Math.Sin(ang1), z1));
            // Outward winding for ang1 > ang0
            m.AppendTriangle(b0, b2, b1);
            m.AppendTriangle(t0, t1, t2);
            m.AppendTriangle(b0, b1, t1);
            m.AppendTriangle(b0, t1, t0);
            m.AppendTriangle(b1, b2, t2);
            m.AppendTriangle(b1, t2, t1);
            m.AppendTriangle(b2, b0, t0);
            m.AppendTriangle(b2, t0, t2);
            return m;
        }

        static DMesh3 MakeEdgeFan(int wedgeCount, double offsetAngle = 0.0, double widthFrac = 0.25, double z0 = 0.0, double z1 = 1.0)
        {
            var wedges = new DMesh3[wedgeCount];
            double step = 2.0 * Math.PI / wedgeCount;
            double half = step * widthFrac;
            for (int i = 0; i < wedgeCount; ++i) {
                double a = offsetAngle + i * step;
                wedges[i] = MakeWedge(a, a + half, 2.0, z0, z1);
            }
            return Combine(wedges);
        }

        static Snapshot RunBoolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations opKind, bool refuseInsideOut,
            bool serial, int serialOrder, int maxThreads, int parallelFrom, int blockSize, int minPatches = 1, int minMeshes = 2, bool chainDedup = true)
        {
            return RunBoolean(new[] { a, b }, opKind, refuseInsideOut, serial, serialOrder, maxThreads, parallelFrom, blockSize, minPatches, minMeshes, chainDedup);
        }

        static Snapshot RunBoolean(DMesh3[] meshes, ExactMeshBoolean.Operations opKind, bool refuseInsideOut,
            bool serial, int serialOrder, int maxThreads, int parallelFrom, int blockSize, int minPatches = 1, int minMeshes = 2, bool chainDedup = true)
        {
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            int prevMax = gParallel.MaxThreadsOnThisThread;
            int prevPF = ExactMeshEdgeGroups.ParallelFrom;
            int prevBS = ExactMeshEdgeGroups.BlockSize;
            try {
                gParallel.SerialOnThisThread = serial;
                gParallel.SerialOrderOnThisThread = serialOrder;
                gParallel.MaxThreadsOnThisThread = maxThreads;
                ExactMeshEdgeGroups.ParallelFrom = parallelFrom;
                ExactMeshEdgeGroups.BlockSize = blockSize;

                var op = new ExactMeshBoolean(meshes, opKind) {
                    RefuseInsideOutInputs = refuseInsideOut,
                    CellGraphMinMeshes = minMeshes,
                    CellGraphMinPatches = minPatches,
                    CellGraphChainDedup = chainDedup
                };
                op.Compute();
                return new Snapshot {
                    Status = op.Status,
                    Error = op.Error ?? "",
                    UsedCellGraph = op.UsedCellGraph,
                    MeshHash = HashMesh(op.Result),
                    Patches = op.CellGraphPatches,
                    Cells = op.CellGraphCells,
                    Anchors = op.CellGraphAnchorRays,
                    ChainReused = op.CellGraphChainReused,
                    Fast1 = op.CellGraphFastCase1,
                    Fast2 = op.CellGraphFastCase2,
                    RadFb = op.CellGraphRadialFallbacks
                };
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.MaxThreadsOnThisThread = prevMax;
                ExactMeshEdgeGroups.ParallelFrom = prevPF;
                ExactMeshEdgeGroups.BlockSize = prevBS;
            }
        }

        static void AssertSame(Snapshot expected, Snapshot actual, string label)
        {
            Assert.Equal(expected.Status, actual.Status);
            Assert.Equal(expected.Error, actual.Error);
            Assert.True(expected.MeshHash == actual.MeshHash, label + ": mesh hash differs (" + expected.MeshHash + " vs " + actual.MeshHash + ")");
            Assert.True(expected.CountersText() == actual.CountersText(), label + ": counters differ (" + expected.CountersText() + " vs " + actual.CountersText() + ")");
        }

        static DMesh3 MakeTriMesh(List<Vector3d[]> tris)
        {
            var m = new DMesh3();
            foreach (var tri in tris) {
                int a = m.AppendVertex(tri[0]);
                int b = m.AppendVertex(tri[1]);
                int c = m.AppendVertex(tri[2]);
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        static Vector3d[] ScaledInPlane(Vector3d p0, Vector3d p1, Vector3d p2, double s, bool flip)
        {
            Vector3d c = (p0 + p1 + p2) / 3.0;
            Vector3d q0 = c + (p0 - c) * s;
            Vector3d q1 = c + (p1 - c) * s;
            Vector3d q2 = c + (p2 - c) * s;
            return flip ? new[] { q0, q2, q1 } : new[] { q0, q1, q2 };
        }

        [Fact]
        public void SamePlaneNormalDotSign_MatchesExactLimbSignsDot_RandomAndNearlyCoplanar()
        {
            var listA = new List<Vector3d[]>();
            var listB = new List<Vector3d[]>();

            // Exact coplanar pairs covering all 3 dominant axes (0, 1, 2) and exact normal-axis ties,
            // in both same and reversed orientations, with in-plane translation/scaling.
            Vector3d[][] seeds = new[] {
                new[] { new Vector3d(0, 0, 0), new Vector3d(0, 2, 0), new Vector3d(0, 0, 3) },     // axis 0 (X)
                new[] { new Vector3d(0, 0, 0), new Vector3d(0, 0, 3), new Vector3d(2, 0, 0) },     // axis 1 (Y)
                new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0, 3, 0) },     // axis 2 (Z)
                new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 1), new Vector3d(0, 1, 1) },     // tie (1, 1, -1)
                new[] { new Vector3d(0, 0, 0), new Vector3d(1, -1, 0), new Vector3d(0, 0, 1) },    // tie |nx| == |ny|
                new[] { new Vector3d(0, 0, 0), new Vector3d(0, 1, -1), new Vector3d(1, 0, 0) },    // tie |ny| == |nz|
            };
            foreach (var s in seeds) {
                listA.Add(s);
                listB.Add(ScaledInPlane(s[0], s[1], s[2], 1.5, false)); // same orientation, same plane
                listB.Add(ScaledInPlane(s[0], s[1], s[2], 0.5, true));  // opposite orientation, same plane
            }

            // Nearly coplanar pairs at 1e-12, 1e-9, 1e-6, 1e-3 perturbations (both orientations).
            double[] epsilons = new[] { 1e-12, 1e-9, 1e-6, 1e-3 };
            foreach (double eps in epsilons) {
                listB.Add(new[] { new Vector3d(eps, 0, 0), new Vector3d(0, 2, eps), new Vector3d(0, 0, 3) });
                listB.Add(new[] { new Vector3d(eps, 0, 0), new Vector3d(0, 0, 3), new Vector3d(0, 2, eps) });
                listB.Add(new[] { new Vector3d(0, 0, eps), new Vector3d(2, 0, 0), new Vector3d(0, 3, -eps) });
                listB.Add(new[] { new Vector3d(0, 0, eps), new Vector3d(0, 3, -eps), new Vector3d(2, 0, 0) });
            }

            // Random triangles in both orientations.
            var rng = new Random(4570);
            for (int i = 0; i < 24; ++i) {
                var p0 = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                var p1 = p0 + new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                var p2 = p0 + new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                if ((p1 - p0).Cross(p2 - p0).Length < 1e-4)
                    continue;
                listA.Add(new[] { p0, p1, p2 });
                listB.Add(new[] { p0, p2, p1 });
            }

            DMesh3 mA = MakeTriMesh(listA);
            DMesh3 mB = MakeTriMesh(listB);
            var op = new ExactMeshBoolean(mA, mB, ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true
            };

            int fastPos = 0, fastNeg = 0, fallbackCount = 0;
            int checkedPairs = 0;
            op.PatchesReadyForTests = () => {
                // Access internal Arrangement via reflection during PatchesReadyForTests while arr is live.
                var arr = (ExactMeshArrangement)typeof(ExactMeshBoolean)
                    .GetField("arr", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)
                    .GetValue(op);
                Assert.NotNull(arr);
                int nT = arr.Triangles.Count;
                for (int i = 0; i < nT; ++i) {
                    if (arr.Triangles[i].Degenerate)
                        continue;
                    var Ti = arr.Triangles[i];
                    int cpi = arr.CanonicalPlane(4 * i);
                    for (int j = 0; j < nT; ++j) {
                        if (arr.Triangles[j].Degenerate)
                            continue;
                        var Tj = arr.Triangles[j];
                        int cpj = arr.CanonicalPlane(4 * j);
                        int got = op.same_plane_normal_dot_sign(i, j);
                        int expected = ExactLimbSigns.Dot(Ti.NX, Ti.NY, Ti.NZ, Tj.NX, Tj.NY, Tj.NZ);
                        Assert.Equal(expected, got);
                        checkedPairs++;
                        if (i != j) {
                            if (cpi == cpj && Ti.Axis == Tj.Axis) {
                                if (got > 0) fastPos++;
                                else if (got < 0) fastNeg++;
                            } else {
                                fallbackCount++;
                            }
                        }
                    }
                }
            };

            op.Compute();
            Assert.True(checkedPairs > 1000, "Expected thorough pairwise check, got " + checkedPairs);
            Assert.True(fastPos > 0, "Expected same-plane +1 fast-path hits");
            Assert.True(fastNeg > 0, "Expected same-plane -1 fast-path hits");
            Assert.True(fallbackCount > 0, "Expected non-coplanar fallback hits");
        }

        sealed class Scene
        {
            public string Name;
            public DMesh3[] Meshes;
            public ExactMeshBoolean.Operations OpKind;
            public bool RefuseIO;
            public bool ExpectCg;
            public int MinPatches;
            public int MinMeshes;
        }

        [Fact]
        public void AdversarialScenes_ParallelEqualsSerial_HashAndAllSevenCounters()
        {
            var scenes = new List<Scene>();

            // 1. Coplanar overlaps (zero-net & non-zero stacks, forces CG.1 deltas and CG.2a direction guard)
            DMesh3 copA = Combine(
                MakeBox(0, 0, 0, 2, 2, 2),
                MakeBox(0.5, 0.5, 0, 1.5, 1.5, 2));
            DMesh3 copB = Combine(
                MakeBox(0, 0, 0, 2, 2, 2),
                Reversed(MakeBox(0.5, 0.5, 0, 1.5, 1.5, 2)));
            scenes.Add(new Scene { Name = "coplanar_overlaps", Meshes = new[] { copA, copB }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 2a. Many sheets around one edge (12 wedges -> deg <= 32 insertion sort in cg_radial_order)
            scenes.Add(new Scene { Name = "edge_fan_12", Meshes = new[] { MakeEdgeFan(12, 0.0), MakeBox(-3, -3, 0.3, 3, 3, 0.7) }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 2b. Many sheets around one edge (36 wedges -> deg > 32 merge sort in cg_radial_order)
            scenes.Add(new Scene { Name = "edge_fan_36", Meshes = new[] { MakeEdgeFan(36, 0.0), MakeBox(-3, -3, 0.3, 3, 3, 0.7) }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 2c. Two overlapping 18-wedge fans sharing the Z-axis (72 faces, deg > 32, alternating (0,0)->(1,0)->(1,1)->(0,1) windings).
            // Use Union so pre-arrangement Intersection culling does not bypass CellGraph (arr.CulledCount must be 0).
            double step18 = 2.0 * Math.PI / 18;
            DMesh3 fanA = MakeEdgeFan(18, 0.0, 0.6, 0.0, 1.0);
            DMesh3 fanB = MakeEdgeFan(18, step18 * 0.3, 0.6, 0.1, 0.9);
            scenes.Add(new Scene { Name = "edge_fan_72_overlap", Meshes = new[] { fanA, fanB }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 3a. Closed loops without an anchor (pure chainMask == 3 loops) + 2 disjoint components (multiple anchor rays)
            DMesh3 loopA = Combine(MakeSphere(new Vector3d(0, 0, 0), 1.0, 12), MakeSphere(new Vector3d(6, 0, 0), 1.0, 12));
            DMesh3 loopB = Combine(MakeSphere(new Vector3d(0.6, 0, 0), 1.0, 12), MakeSphere(new Vector3d(6.6, 0, 0), 1.0, 12));
            scenes.Add(new Scene { Name = "closed_loops_two_comps", Meshes = new[] { loopA, loopB }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 3b. Open chains between triple junctions (3 mutually overlapping spheres -> chainLen >= 2 open chains in Pass 3b-ii)
            DMesh3[] threeSpheres = new[] {
                MakeSphere(new Vector3d(0, 0, 0), 1.0, 8),
                MakeSphere(new Vector3d(0.9, 0, 0), 1.0, 8),
                MakeSphere(new Vector3d(0.45, 0.75, 0), 1.0, 8)
            };
            scenes.Add(new Scene { Name = "open_chains_three_spheres", Meshes = threeSpheres, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 3 });

            // 4a. Nested and inside-out bodies (RefuseInsideOutInputs = true -> identical refusal status/error)
            DMesh3 hollow = Combine(MakeBox(0, 0, 0, 4, 4, 4), Reversed(MakeBox(1, 1, 1, 3, 3, 3)));
            DMesh3 ioBody = Reversed(MakeBox(1.5, 1.5, 1.5, 2.5, 2.5, 2.5));
            scenes.Add(new Scene { Name = "nested_inside_out_refused", Meshes = new[] { hollow, ioBody }, OpKind = ExactMeshBoolean.Operations.Union, RefuseIO = true, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 4b. Nested and inside-out bodies (RefuseInsideOutInputs = false -> identical output mesh & counters)
            scenes.Add(new Scene { Name = "nested_inside_out_allowed", Meshes = new[] { hollow, ioBody }, OpKind = ExactMeshBoolean.Operations.Union, RefuseIO = false, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 5. Several solids meeting along one shared edge (deg 3, 4, 5, 6+ boundary edges)
            DMesh3 sharedA = Combine(MakeBox(0, 0, 0, 1, 1, 2), MakeBox(-1, -1, 0, 0, 0, 2));
            DMesh3 sharedB = Combine(MakeBox(0, -1, 0.2, 1, 0, 1.8), MakeBox(-1, 0, 0.2, 0, 1, 1.8));
            scenes.Add(new Scene { Name = "several_solids_shared_edge", Meshes = new[] { sharedA, sharedB }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            // 6. Empty and tiny inputs
            scenes.Add(new Scene { Name = "empty_plus_box", Meshes = new[] { new DMesh3(), MakeBox(0, 0, 0, 1, 1, 1) }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = false, MinPatches = 1, MinMeshes = 2 });
            scenes.Add(new Scene { Name = "tiny_disjoint_boxes", Meshes = new[] { MakeBox(0, 0, 0, 1, 1, 1), MakeBox(3, 0, 0, 4, 1, 1) }, OpKind = ExactMeshBoolean.Operations.Union, ExpectCg = true, MinPatches = 1, MinMeshes = 2 });

            foreach (var s in scenes) {
                Snapshot serialRef = RunBoolean(s.Meshes, s.OpKind, s.RefuseIO, true, 0, 1, int.MaxValue, 8192, s.MinPatches, s.MinMeshes, true);
                if (s.ExpectCg) {
                    Assert.True(serialRef.UsedCellGraph, s.Name + ": expected UsedCellGraph = true");
                    // Compare against the independent non-CellGraph exact winding reference.
                    Snapshot perPatchRef = RunBoolean(s.Meshes, s.OpKind, s.RefuseIO, true, 0, 1, int.MaxValue, 8192, s.MinPatches, int.MaxValue, true);
                    Assert.Equal(perPatchRef.Status, serialRef.Status);
                    Assert.Equal(perPatchRef.Error, serialRef.Error);
                    Assert.True(perPatchRef.MeshHash == serialRef.MeshHash,
                        s.Name + ": CellGraph hash differs from per-patch reference (" + perPatchRef.MeshHash + " vs " + serialRef.MeshHash + ")");
                }
                if (s.Name == "closed_loops_two_comps" || s.Name == "open_chains_three_spheres") {
                    Assert.True(serialRef.ChainReused > 0, s.Name + ": expected chain reuse");
                    if (s.Name == "closed_loops_two_comps")
                        Assert.Equal(2, serialRef.Anchors);
                    Snapshot dedupOff = RunBoolean(s.Meshes, s.OpKind, s.RefuseIO, true, 0, 1, int.MaxValue, 8192, s.MinPatches, s.MinMeshes, false);
                    Assert.True(dedupOff.MeshHash == serialRef.MeshHash,
                        s.Name + ": dedup hash differs from undeduplicated CellGraph (" + dedupOff.MeshHash + " vs " + serialRef.MeshHash + ")");
                    Assert.Equal(
                        dedupOff.Fast1 + dedupOff.Fast2 + dedupOff.RadFb,
                        serialRef.Fast1 + serialRef.Fast2 + serialRef.RadFb + serialRef.ChainReused);
                }
                if (s.Name == "nested_inside_out_refused")
                    Assert.Equal(ExactMeshBoolean.BooleanStatus.InsideOutInput, serialRef.Status);
                if (s.Name == "edge_fan_36")
                    Assert.True(serialRef.RadFb > 0, s.Name + ": expected radial fallback for 36-wedge fan");
                if (s.Name == "edge_fan_72_overlap") {
                    Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, serialRef.Status);
                    Assert.True(serialRef.RadFb > 0, s.Name + ": expected radial fallback for 72-face overlapping fan");
                }

                foreach (int ord in new[] { -1, 17 }) {
                    Snapshot sOrd = RunBoolean(s.Meshes, s.OpKind, s.RefuseIO, true, ord, 1, 1, 4, s.MinPatches, s.MinMeshes, true);
                    AssertSame(serialRef, sOrd, s.Name + " serialOrder=" + ord);
                }

                foreach (int threads in new[] { 1, 2, 4, 16 }) {
                    for (int rep = 0; rep < 2; ++rep) {
                        Snapshot par = RunBoolean(s.Meshes, s.OpKind, s.RefuseIO, false, 0, threads, 1, 4, s.MinPatches, s.MinMeshes, true);
                        AssertSame(serialRef, par, string.Format("{0} threads={1} rep={2}", s.Name, threads, rep));
                    }
                }
            }
        }

        [Fact]
        public void CgRadialOrder_DegOver32MergeSort_MatchesExactRadialOrder()
        {
            Vector3d e0 = new Vector3d(0, 0, 0);
            Vector3d e1 = new Vector3d(0, 0, 4);
            var rng = new Random(4570);
            var sc = new ExactMeshBoolean.CgRadialScratch();

            foreach (int deg in new[] { 33, 40, 65 }) {
                var angles = new double[deg];
                for (int k = 0; k < deg; ++k)
                    angles[k] = 2.0 * Math.PI * k / deg;
                // Make two pages share the exact same angle to verify stability of the merge sort.
                angles[deg - 1] = angles[deg / 3];
                // Shuffle deterministically so input is unsorted.
                for (int k = deg - 1; k > 0; --k) {
                    int j = rng.Next(k + 1);
                    double tmp = angles[k];
                    angles[k] = angles[j];
                    angles[j] = tmp;
                }

                var meshes = new List<DMesh3>(deg);
                for (int k = 0; k < deg; ++k) {
                    double r = 1.0 + 0.05 * (k % 7);
                    double z = 0.5 + 0.03 * (k % 5);
                    Vector3d p = new Vector3d(r * Math.Cos(angles[k]), r * Math.Sin(angles[k]), z);
                    var m = new DMesh3();
                    m.AppendVertex(e0);
                    m.AppendVertex(e1);
                    m.AppendVertex(p);
                    if ((k & 1) == 0)
                        m.AppendTriangle(0, 1, 2);
                    else
                        m.AppendTriangle(1, 0, 2);
                    meshes.Add(m);
                }

                var arr = new ExactMeshArrangement(meshes) { SelfIntersections = true };
                arr.Compute();

                int p0 = arr.VertexPoints[0][0];
                int p1 = arr.VertexPoints[0][1];
                Assert.NotEqual(p0, p1);
                var tris = new List<Index3i>(deg);
                var outTris = new List<ExactMeshArrangement.OutputTriangle>(deg);
                var list = new List<int>(deg);
                var bePieces = new int[deg];
                for (int k = 0; k < deg; ++k) {
                    Assert.Equal(p0, arr.VertexPoints[k][0]);
                    Assert.Equal(p1, arr.VertexPoints[k][1]);
                    Index3i t = meshes[k].GetTriangle(0);
                    int[] vp = arr.VertexPoints[k];
                    var it = new Index3i(vp[t.a], vp[t.b], vp[t.c]);
                    tris.Add(it);
                    outTris.Add(new ExactMeshArrangement.OutputTriangle { A = it.a, B = it.b, C = it.c });
                    list.Add(k);
                    bePieces[k] = k;
                }

                foreach (var edge in new[] { Tuple.Create(p0, p1), Tuple.Create(p1, p0) }) {
                    int u = edge.Item1, v = edge.Item2;
                    ExactMeshBoolean.RadialOrder refOrder = ExactMeshBoolean.radial_order(arr, tris, list, u, v, true);
                    ExactMeshBoolean.cg_radial_order(arr, outTris, bePieces, 0, deg, u, v, sc);
                    for (int k = 0; k < deg; ++k) {
                        Assert.Equal(refOrder.Pieces[k], sc.Order[k]);
                        Assert.Equal(refOrder.Direction[k], sc.DirSign[k]);
                    }
                }
            }
        }

        static DMesh3 MakeGridBox(double x0, double y0, double z0, double x1, double y1, double z1, int edgeVerts = 4)
        {
            var box = new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));
            return new GridBox3Generator { Box = new Box3d(box), EdgeVertices = edgeVerts }.Generate().MakeDMesh();
        }

        static DMesh3 MakeOpenBoxMissingTop(double x0, double y0, double z0, double x1, double y1, double z1, int edgeVerts = 4)
        {
            DMesh3 m = MakeGridBox(x0, y0, z0, x1, y1, z1, edgeVerts);
            var remove = new List<int>();
            foreach (int tid in m.TriangleIndices()) {
                if (Math.Abs(m.GetTriCentroid(tid).z - z1) < 1e-6)
                    remove.Add(tid);
            }
            foreach (int tid in remove)
                m.RemoveTriangle(tid);
            return m;
        }

        static DMesh3 MakeFlatSheet(double x0, double y0, double x1, double y1, double z, int cells = 4)
        {
            var m = new DMesh3();
            var vids = new int[cells + 1, cells + 1];
            for (int iy = 0; iy <= cells; ++iy) {
                double y = y0 + (y1 - y0) * iy / cells;
                for (int ix = 0; ix <= cells; ++ix) {
                    double x = x0 + (x1 - x0) * ix / cells;
                    vids[ix, iy] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int iy = 0; iy < cells; ++iy) {
                for (int ix = 0; ix < cells; ++ix) {
                    int a = vids[ix, iy];
                    int b = vids[ix + 1, iy];
                    int c = vids[ix + 1, iy + 1];
                    int d = vids[ix, iy + 1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        sealed class DecisionSnapshot
        {
            public ExactMeshBoolean.BooleanStatus Status;
            public string Error;
            public string MeshHash;
            public int[] OpenWithoutEffect;
            public bool[] OutsideZeroOne;
        }

        static DecisionSnapshot RunDecisionScenario(DMesh3[] meshes, ExactMeshBoolean.Operations opKind,
            bool allowOpen, bool refuseInsideOut, List<ExactMeshBoolean.InputRole> roles,
            bool serial, int maxThreads, int parallelFrom, int blockSize)
        {
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            int prevMax = gParallel.MaxThreadsOnThisThread;
            int prevPF = ExactMeshEdgeGroups.ParallelFrom;
            int prevBS = ExactMeshEdgeGroups.BlockSize;
            try {
                gParallel.SerialOnThisThread = serial;
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.MaxThreadsOnThisThread = maxThreads;
                ExactMeshEdgeGroups.ParallelFrom = parallelFrom;
                ExactMeshEdgeGroups.BlockSize = blockSize;

                var op = new ExactMeshBoolean(meshes, opKind) {
                    AllowOpenMeshes = allowOpen,
                    RefuseInsideOutInputs = refuseInsideOut,
                    Roles = roles
                };
                op.Compute();
                int[] openNoEffect = null;
                if (op.OpenInputsWithoutEffect != null) {
                    openNoEffect = new int[op.OpenInputsWithoutEffect.Count];
                    for (int i = 0; i < openNoEffect.Length; ++i)
                        openNoEffect[i] = op.OpenInputsWithoutEffect[i];
                }
                return new DecisionSnapshot {
                    Status = op.Status,
                    Error = op.Error ?? "",
                    MeshHash = HashMesh(op.Result),
                    OpenWithoutEffect = openNoEffect,
                    OutsideZeroOne = op.WindingOutsideZeroOneOfInput == null ? null : (bool[])op.WindingOutsideZeroOneOfInput.Clone()
                };
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.MaxThreadsOnThisThread = prevMax;
                ExactMeshEdgeGroups.ParallelFrom = prevPF;
                ExactMeshEdgeGroups.BlockSize = prevBS;
            }
        }

        static void AssertDecisionSame(DecisionSnapshot expected, DecisionSnapshot actual, string label)
        {
            Assert.True(expected.Status == actual.Status, label + ": status differs (" + expected.Status + " vs " + actual.Status + ")");
            Assert.True(expected.Error == actual.Error, label + ": error differs ('" + expected.Error + "' vs '" + actual.Error + "')");
            Assert.True(expected.MeshHash == actual.MeshHash, label + ": hash differs (" + expected.MeshHash + " vs " + actual.MeshHash + ")");
            Assert.Equal(expected.OpenWithoutEffect, actual.OpenWithoutEffect);
            Assert.Equal(expected.OutsideZeroOne, actual.OutsideZeroOne);
        }

        [Fact]
        public void ClassifyDecisions_ParallelMergesFlagsAndReports_MatchesSerial()
        {
            var sheetRoles = new List<ExactMeshBoolean.InputRole> {
                ExactMeshBoolean.InputRole.Solid,
                ExactMeshBoolean.InputRole.Sheet
            };

            // 1. Open input without effect: reversed open box inside closed box in Difference
            //    (matters[1] == true, effect[1] == false -> OpenInputsWithoutEffect == [1]).
            DMesh3[] openNoEffectMeshes = new[] {
                MakeGridBox(0, 0, 0, 2, 2, 2, 4),
                Reversed(MakeOpenBoxMissingTop(0.5, 0.5, 0.5, 1.5, 1.5, 1.5, 4))
            };
            DecisionSnapshot openNoEffRef = RunDecisionScenario(openNoEffectMeshes, ExactMeshBoolean.Operations.Difference, true, true, null, true, 1, int.MaxValue, 8192);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, openNoEffRef.Status);
            Assert.Equal(new[] { 1 }, openNoEffRef.OpenWithoutEffect);

            // 2. Open input with effect: outward open box inside closed box in Difference
            //    (matters[1] == true, effect[1] == true -> OpenInputsWithoutEffect is empty).
            DMesh3[] openWithEffectMeshes = new[] {
                MakeGridBox(0, 0, 0, 2, 2, 2, 4),
                MakeOpenBoxMissingTop(0.5, 0.5, 0.5, 1.5, 1.5, 1.5, 4)
            };
            DecisionSnapshot openWithEffRef = RunDecisionScenario(openWithEffectMeshes, ExactMeshBoolean.Operations.Difference, true, true, null, true, 1, int.MaxValue, 8192);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, openWithEffRef.Status);
            Assert.Empty(openWithEffRef.OpenWithoutEffect);

            // 3. Double-layered closed solid (winding == 2 -> WindingOutsideZeroOneOfInput == [false, true]).
            DMesh3[] doubleWindingMeshes = new[] {
                MakeGridBox(0, 0, 0, 2, 2, 2, 4),
                Combine(MakeGridBox(0.2, 0.2, 0.2, 1.8, 1.8, 1.8, 4), MakeGridBox(0.4, 0.4, 0.4, 1.6, 1.6, 1.6, 4))
            };
            DecisionSnapshot dblRef = RunDecisionScenario(doubleWindingMeshes, ExactMeshBoolean.Operations.Union, false, true, null, true, 1, int.MaxValue, 8192);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, dblRef.Status);
            Assert.Equal(new[] { false, true }, dblRef.OutsideZeroOne);

            // 4. Inside-out closed input combined with an enclosing closed box and an enclosing open box:
            //    replay must include openWinding, otherwise mesh 0's negative-winding pieces drop out of insideOutEffect.
            DMesh3[] ioOpenMeshes = new[] {
                Reversed(MakeGridBox(0, 0, 0, 2, 2, 2, 4)),
                MakeGridBox(-1, -1, -1, 3, 3, 3, 4),
                MakeOpenBoxMissingTop(-0.5, -0.5, -0.5, 2.5, 2.5, 2.5, 4)
            };
            DecisionSnapshot ioOpenRef = RunDecisionScenario(ioOpenMeshes, ExactMeshBoolean.Operations.Intersection, true, true, null, true, 1, int.MaxValue, 8192);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.InsideOutInput, ioOpenRef.Status);
            Assert.True(ioOpenRef.OutsideZeroOne[0]);

            // 5. Sheet role cutting a subdivided closed box.
            DMesh3[] sheetMeshes = new[] {
                MakeGridBox(0, 0, 0, 2, 2, 2, 4),
                MakeFlatSheet(-1, -1, 3, 3, 1.0, 4)
            };
            DecisionSnapshot sheetRef = RunDecisionScenario(sheetMeshes, ExactMeshBoolean.Operations.Difference, true, true, sheetRoles, true, 1, int.MaxValue, 8192);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, sheetRef.Status);

            foreach (int threads in new[] { 1, 4, 16 }) {
                string tag = "threads=" + threads;
                AssertDecisionSame(openNoEffRef, RunDecisionScenario(openNoEffectMeshes, ExactMeshBoolean.Operations.Difference, true, true, null, false, threads, 1, 4), "open_no_effect " + tag);
                AssertDecisionSame(openWithEffRef, RunDecisionScenario(openWithEffectMeshes, ExactMeshBoolean.Operations.Difference, true, true, null, false, threads, 1, 4), "open_with_effect " + tag);
                AssertDecisionSame(dblRef, RunDecisionScenario(doubleWindingMeshes, ExactMeshBoolean.Operations.Union, false, true, null, false, threads, 1, 4), "double_winding " + tag);
                AssertDecisionSame(ioOpenRef, RunDecisionScenario(ioOpenMeshes, ExactMeshBoolean.Operations.Intersection, true, true, null, false, threads, 1, 4), "inside_out_open " + tag);
                AssertDecisionSame(sheetRef, RunDecisionScenario(sheetMeshes, ExactMeshBoolean.Operations.Difference, true, true, sheetRoles, false, threads, 1, 4), "sheet_role " + tag);
            }
        }

        [Fact]
        public void ClassifyDecisions_InsideOutReplayOrder_MatchesSerial()
        {
            var op = new ExactMeshBoolean(
                new[] {
                    Reversed(MakeGridBox(0, 0, 0, 2, 2, 2, 4)),
                    MakeGridBox(-1, -1, -1, 3, 3, 3, 4)
                },
                ExactMeshBoolean.Operations.Intersection) {
                RefuseInsideOutInputs = false,
                RecordCertificate = true,
                RecordStacks = true
            };
            op.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);

            BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
            var arr = (ExactMeshArrangement)typeof(ExactMeshBoolean).GetField("arr", flags).GetValue(op);
            Assert.NotNull(arr);
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            int n = output.Count;
            Assert.True(n >= 64, "Expected at least 64 pieces across multiple blocks, got " + n);

            var stack = op.StacksPerPiece;
            var representative = new bool[n];
            var piecePatch = new int[n];
            for (int i = 0; i < n; ++i) {
                representative[i] = stack[i] == null || stack[i][0] == output[i].Source;
                piecePatch[i] = output[i].Mesh == 0 ? 0 : 1;
            }
            // On every piece of reversed mesh 0, give mesh 0 negative winding and mesh 1 winding +1
            // so the front side (and back side when WeightOf is +1 or -1) changes under Intersection.
            var patchWinding = new[] { new[] { 0, -1, 1, 1 }, new int[0] };
            op.RefuseInsideOutInputs = true;

            MethodInfo classifyDecisions = typeof(ExactMeshBoolean).GetMethod("classify_decisions", flags);
            MethodInfo measureEffect = typeof(ExactMeshBoolean).GetMethod("measure_inside_out_effect", flags);
            FieldInfo effectField = typeof(ExactMeshBoolean).GetField("insideOutEffect", flags);
            Assert.NotNull(classifyDecisions);
            Assert.NotNull(measureEffect);
            Assert.NotNull(effectField);

            Index3i[] CapturePieces(bool serial, int maxThreads, int parallelFrom, int blockSize,
                out int[] changeKeys, out long[] volumeBits, out long[] areaBits, out long[] reachBits)
            {
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                int prevMax = gParallel.MaxThreadsOnThisThread;
                int prevPF = ExactMeshEdgeGroups.ParallelFrom;
                int prevBS = ExactMeshEdgeGroups.BlockSize;
                try {
                    gParallel.SerialOnThisThread = serial;
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.MaxThreadsOnThisThread = maxThreads;
                    ExactMeshEdgeGroups.ParallelFrom = parallelFrom;
                    ExactMeshEdgeGroups.BlockSize = blockSize;

                    var keep = new bool[n];
                    var flip = new bool[n];
                    classifyDecisions.Invoke(op, new object[] {
                        output, stack, representative, piecePatch, patchWinding, null, null, null, 2, keep, flip
                    });
                    measureEffect.Invoke(op, new object[0]);
                    object eff = effectField.GetValue(op);
                    Assert.NotNull(eff);
                    Type effType = eff.GetType();
                    var pieces = (List<Index3i>)effType.GetField("Pieces").GetValue(eff);
                    var changesObj = effType.GetField("Changes").GetValue(eff);
                    var changesList = (System.Collections.IList)changesObj;
                    changeKeys = new int[changesList.Count * 4];
                    if (changesList.Count > 0) {
                        Type chType = changesList[0].GetType();
                        FieldInfo fPiece = chType.GetField("Piece");
                        FieldInfo fMesh = chType.GetField("Mesh");
                        FieldInfo fFront = chType.GetField("Front");
                        FieldInfo fBack = chType.GetField("Back");
                        for (int k = 0; k < changesList.Count; ++k) {
                            object ch = changesList[k];
                            changeKeys[4 * k] = (int)fPiece.GetValue(ch);
                            changeKeys[4 * k + 1] = (int)fMesh.GetValue(ch);
                            changeKeys[4 * k + 2] = (int)fFront.GetValue(ch);
                            changeKeys[4 * k + 3] = (int)fBack.GetValue(ch);
                        }
                    }
                    double[] vol = (double[])effType.GetField("Volume").GetValue(eff);
                    double[] area = (double[])effType.GetField("Area").GetValue(eff);
                    double[] reach = (double[])effType.GetField("Reach").GetValue(eff);
                    volumeBits = Array.ConvertAll(vol, BitConverter.DoubleToInt64Bits);
                    areaBits = Array.ConvertAll(area, BitConverter.DoubleToInt64Bits);
                    reachBits = Array.ConvertAll(reach, BitConverter.DoubleToInt64Bits);
                    return pieces.ToArray();
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    gParallel.MaxThreadsOnThisThread = prevMax;
                    ExactMeshEdgeGroups.ParallelFrom = prevPF;
                    ExactMeshEdgeGroups.BlockSize = prevBS;
                }
            }

            int[] refChanges; long[] refVol; long[] refArea; long[] refReach;
            Index3i[] refPieces = CapturePieces(true, 1, int.MaxValue, 8192, out refChanges, out refVol, out refArea, out refReach);
            Assert.True(refPieces.Length >= 64, "Expected at least 64 inside-out pieces across multiple blocks, got " + refPieces.Length);

            foreach (int threads in new[] { 1, 4, 16 }) {
                int[] parChanges; long[] parVol; long[] parArea; long[] parReach;
                Index3i[] parPieces = CapturePieces(false, threads, 1, 4, out parChanges, out parVol, out parArea, out parReach);
                Assert.Equal(refPieces, parPieces);
                Assert.Equal(refChanges, parChanges);
                Assert.Equal(refVol, parVol);
                Assert.Equal(refArea, parArea);
                Assert.Equal(refReach, parReach);
            }
        }

        [Fact]
        public void ClassifyDecisions_WindingPredicate_RunsOnCallerThreadOnly()
        {
            DMesh3 a = MakeGridBox(0, 0, 0, 2, 2, 2, 5);
            DMesh3 b = MakeGridBox(0.5, 0.5, 0.5, 1.5, 1.5, 1.5, 5);
            int callerThread = Thread.CurrentThread.ManagedThreadId;

            Snapshot RunWithPredicate(bool serial, int maxThreads, int parallelFrom, int blockSize,
                out int calls, out ConcurrentDictionary<int, int> seenThreads)
            {
                int localCalls = 0;
                var localThreads = new ConcurrentDictionary<int, int>();
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevOrder = gParallel.SerialOrderOnThisThread;
                int prevMax = gParallel.MaxThreadsOnThisThread;
                int prevPF = ExactMeshEdgeGroups.ParallelFrom;
                int prevBS = ExactMeshEdgeGroups.BlockSize;
                try {
                    gParallel.SerialOnThisThread = serial;
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.MaxThreadsOnThisThread = maxThreads;
                    ExactMeshEdgeGroups.ParallelFrom = parallelFrom;
                    ExactMeshEdgeGroups.BlockSize = blockSize;

                    var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                        WindingPredicate = w => {
                            localThreads.TryAdd(Thread.CurrentThread.ManagedThreadId, 1);
                            Interlocked.Increment(ref localCalls);
                            return w[0] > 0 || w[1] > 0;
                        }
                    };
                    op.Compute();
                    calls = localCalls;
                    seenThreads = localThreads;
                    return new Snapshot {
                        Status = op.Status,
                        Error = op.Error ?? "",
                        UsedCellGraph = op.UsedCellGraph,
                        MeshHash = HashMesh(op.Result),
                        Patches = op.CellGraphPatches,
                        Cells = op.CellGraphCells,
                        Anchors = op.CellGraphAnchorRays,
                        ChainReused = op.CellGraphChainReused,
                        Fast1 = op.CellGraphFastCase1,
                        Fast2 = op.CellGraphFastCase2,
                        RadFb = op.CellGraphRadialFallbacks
                    };
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                    gParallel.SerialOrderOnThisThread = prevOrder;
                    gParallel.MaxThreadsOnThisThread = prevMax;
                    ExactMeshEdgeGroups.ParallelFrom = prevPF;
                    ExactMeshEdgeGroups.BlockSize = prevBS;
                }
            }

            int refCalls; ConcurrentDictionary<int, int> refThreads;
            Snapshot serialRef = RunWithPredicate(true, 1, int.MaxValue, 8192, out refCalls, out refThreads);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, serialRef.Status);
            Assert.True(refCalls > 0);
            Assert.Single(refThreads);
            Assert.True(refThreads.ContainsKey(callerThread));

            foreach (int threads in new[] { 4, 16 }) {
                int parCalls; ConcurrentDictionary<int, int> parThreads;
                Snapshot par = RunWithPredicate(false, threads, 1, 4, out parCalls, out parThreads);
                AssertSame(serialRef, par, "predicate threads=" + threads);
                Assert.True(parCalls > 0);
                Assert.True(parThreads.Count == 1 && parThreads.ContainsKey(callerThread),
                    "WindingPredicate ran on non-caller thread(s) at maxThreads=" + threads + ": count=" + parThreads.Count);
            }
        }

        [Fact]
        public void ClassifyDecisions_InsideOutReplay_ReadsSheetsAndRegionsLikeTheWorker()
        {
            // classify_decisions called directly with made labels: mesh 0 has winding number -2 in front of its pieces, mesh 1 is given as
            // sheet labels, -1 only in front of the odd and only behind the even pieces, and each stack holds a second triangle of one region
            // (which counts once). The serial run records the changes in the worker, the parallel one in the replay.
            var op = new ExactMeshBoolean(new[] { MakeGridBox(0, 0, 0, 2, 2, 2, 4), MakeGridBox(0.5, 0.5, 0, 1.5, 1.5, 3, 4) }, ExactMeshBoolean.Operations.Union);
            op.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
            BindingFlags flags = BindingFlags.Instance | BindingFlags.NonPublic;
            var arr = (ExactMeshArrangement)typeof(ExactMeshBoolean).GetField("arr", flags).GetValue(op);
            MethodInfo classifyDecisions = typeof(ExactMeshBoolean).GetMethod("classify_decisions", flags);
            FieldInfo effectField = typeof(ExactMeshBoolean).GetField("insideOutEffect", flags);
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            int n = output.Count, stacks = 0;
            var stack = new List<int>[n];
            var representative = new bool[n];
            var sheetFront = new[] { null, new sbyte[n] };
            var sheetBack = new[] { null, new sbyte[n] };
            for (int i = 0; i < n; ++i) {
                int source = output[i].Source;
                representative[i] = output[i].Mesh == 0;
                ((i % 2 == 1) ? sheetFront : sheetBack)[1][i] = -1;
                for (int t = 0; representative[i] && stack[i] == null && t < arr.Triangles.Count; ++t)
                    if (t != source && arr.Triangles[t].Mesh == 0 && arr.RegionKey(t) == arr.RegionKey(source)) {
                        stack[i] = new List<int> { source, t };
                        stacks += i % 2;
                    }
            }
            Assert.True(stacks > 0, "no stack with two triangles of one region");

            string Changes(bool serial, int parallelFrom)
            {
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevPF = ExactMeshEdgeGroups.ParallelFrom, prevBS = ExactMeshEdgeGroups.BlockSize;
                try {
                    gParallel.SerialOnThisThread = serial;
                    ExactMeshEdgeGroups.ParallelFrom = parallelFrom;
                    ExactMeshEdgeGroups.BlockSize = 4;
                    classifyDecisions.Invoke(op, new object[] {
                        output, stack, representative, new int[n], new[] { new[] { 0, -2 } }, null, sheetFront, sheetBack, 2, new bool[n], new bool[n]
                    });
                    object effect = effectField.GetValue(op);
                    Assert.NotNull(effect);
                    var text = new System.Text.StringBuilder();
                    foreach (object change in (System.Collections.IEnumerable)effect.GetType().GetField("Changes").GetValue(effect))
                        foreach (string name in new[] { "Piece", "Mesh", "Front", "Back" })
                            text.Append(change.GetType().GetField(name).GetValue(change)).Append(name == "Back" ? ';' : ' ');
                    return text.ToString();
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                    ExactMeshEdgeGroups.ParallelFrom = prevPF;
                    ExactMeshEdgeGroups.BlockSize = prevBS;
                }
            }

            string expected = Changes(true, int.MaxValue);
            Assert.Contains(" 1 0 1;", expected);      // (an input that is negative only behind changes nothing in front)
            Assert.Contains(" 1 1 0;", expected);
            Assert.Equal(expected, Changes(false, 1));
        }
    }
}
