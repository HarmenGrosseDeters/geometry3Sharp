using System;
using System.Collections.Generic;
using System.Security.Cryptography;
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
    }
}
