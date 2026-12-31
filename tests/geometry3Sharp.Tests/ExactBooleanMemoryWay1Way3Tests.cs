using System;
using System.Collections.Generic;
using System.Security.Cryptography;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for #4570 Way 1 (dropping non-representative coplanar stacks when not needed)
    /// and Way 3 (patch-indexed CellGraph deltas and patchWinding).
    /// </summary>
    [Collection("GParallelCallerFirst")]
    public class ExactBooleanMemoryWay1Way3Tests
    {
        static string HashMesh(DMesh3 mesh)
        {
            if (mesh == null)
                return "null";
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(mesh.VertexCount * 24 + mesh.TriangleCount * 12 + 16);
                void PutInt(int v)
                {
                    buf.Add((byte)v); buf.Add((byte)(v >> 8)); buf.Add((byte)(v >> 16)); buf.Add((byte)(v >> 24));
                }
                void PutDouble(double d)
                {
                    long bits = BitConverter.DoubleToInt64Bits(d);
                    for (int s = 0; s < 64; s += 8)
                        buf.Add((byte)(bits >> s));
                }
                PutInt(mesh.VertexCount);
                PutInt(mesh.TriangleCount);
                foreach (int vid in mesh.VertexIndices()) {
                    PutInt(vid);
                    Vector3d p = mesh.GetVertex(vid);
                    PutDouble(p.x); PutDouble(p.y); PutDouble(p.z);
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    PutInt(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    PutInt(t.a); PutInt(t.b); PutInt(t.c);
                }
                return mesh.VertexCount + ":" + mesh.TriangleCount + ":" + BitConverter.ToString(sha.ComputeHash(buf.ToArray()));
            }
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return new TrivialBox3Generator {
                Box = new Box3d(
                    new Vector3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)),
                    new Vector3d(0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)))
            }.Generate().MakeDMesh();
        }

        static DMesh3 Reversed(DMesh3 src)
        {
            var m = new DMesh3(src);
            m.ReverseOrientation();
            return m;
        }

        static DMesh3 MakeOpenBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = MakeBox(x0, y0, z0, x1, y1, z1);
            var drop = new List<int>();
            foreach (int tid in m.TriangleIndices()) {
                Vector3d c = m.GetTriCentroid(tid);
                if (Math.Abs(c.z - z1) < 1e-9)
                    drop.Add(tid);
            }
            Assert.NotEmpty(drop);
            foreach (int tid in drop)
                m.RemoveTriangle(tid);
            return m;
        }

        [Fact]
        public void Way1_ClosedCoplanarAndOpenDoubled_MatchReferencesAndRecordStacks()
        {
            // (a) Closed coplanar overlap with partial overlap (exercises legacy src.Coplanar and non-rep stack guard).
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 2);
            DMesh3 c = Reversed(MakeBox(0, 0, 0, 1.2, 2, 2));

            var closedBase = new ExactMeshBoolean(new[] { a, b, c }, ExactMeshBoolean.Operations.Union) {
                RecordStacks = true,
                ArrangementLinearCoplanarPairs = false,
                CellGraphMinMeshes = int.MaxValue
            };
            closedBase.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, closedBase.Status);
            string closedHash = HashMesh(closedBase.Result);
            Assert.NotNull(closedBase.StacksPerPiece);
            int nonNullStacks = 0;
            int nonRepWithStack = 0;
            for (int i = 0; i < closedBase.StacksPerPiece.Length; ++i) {
                var st = closedBase.StacksPerPiece[i];
                if (st != null) {
                    nonNullStacks++;
                    if (st.Count >= 2 && st[1] < st[0])
                        nonRepWithStack++;
                }
            }
            Assert.True(nonNullStacks > 0, "Expected non-null coplanar stacks when RecordStacks = true");
            Assert.True(nonRepWithStack > 0, "Expected non-representative pieces to keep stacks when RecordStacks = true");

            foreach (int threads in new[] { 1, 4 }) {
                foreach (bool recStacks in new[] { false, true }) {
                    bool prevSerial = gParallel.SerialOnThisThread;
                    int prevMax = gParallel.MaxThreadsOnThisThread;
                    try {
                        gParallel.SerialOnThisThread = (threads == 1);
                        gParallel.MaxThreadsOnThisThread = threads;
                        var op = new ExactMeshBoolean(new[] { a, b, c }, ExactMeshBoolean.Operations.Union) {
                            RecordStacks = recStacks,
                            ArrangementLinearCoplanarPairs = false,
                            CellGraphMinMeshes = 2,
                            CellGraphMinPatches = 1
                        };
                        op.Compute();
                        Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
                        Assert.Equal(closedHash, HashMesh(op.Result));
                        if (recStacks) {
                            Assert.Equal(closedBase.StacksPerPiece.Length, op.StacksPerPiece.Length);
                            for (int i = 0; i < closedBase.StacksPerPiece.Length; ++i) {
                                var exp = closedBase.StacksPerPiece[i];
                                var act = op.StacksPerPiece[i];
                                Assert.Equal(exp == null, act == null);
                                if (exp != null)
                                    Assert.Equal(exp, act);
                            }
                        } else {
                            Assert.Null(op.StacksPerPiece);
                        }
                    } finally {
                        gParallel.SerialOnThisThread = prevSerial;
                        gParallel.MaxThreadsOnThisThread = prevMax;
                    }
                }
            }

            // (b) Open coplanar/doubled boxes: must keep non-rep stacks for trace_open_winding.
            DMesh3 oa = MakeOpenBox(0, 0, 0, 2, 2, 2);
            DMesh3 ob = MakeOpenBox(0, 0, 0, 1.5, 2, 2);
            string openRefHash = null;
            foreach (bool traced in new[] { false, true }) {
                foreach (bool recStacks in new[] { false, true }) {
                    foreach (int threads in new[] { 1, 4 }) {
                        bool prevSerial = gParallel.SerialOnThisThread;
                        int prevMax = gParallel.MaxThreadsOnThisThread;
                        try {
                            gParallel.SerialOnThisThread = (threads == 1);
                            gParallel.MaxThreadsOnThisThread = threads;
                            var op = new ExactMeshBoolean(oa, ob, ExactMeshBoolean.Operations.Union) {
                                AllowOpenMeshes = true,
                                TracedOpenWinding = traced,
                                RecordStacks = recStacks
                            };
                            op.Compute();
                            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, op.Status);
                            string h = HashMesh(op.Result);
                            if (openRefHash == null)
                                openRefHash = h;
                            else
                                Assert.Equal(openRefHash, h);
                        } finally {
                            gParallel.SerialOnThisThread = prevSerial;
                            gParallel.MaxThreadsOnThisThread = prevMax;
                        }
                    }
                }
            }

            // (c) Active coplanar plane path (IsOnActiveCoplanarPlane) with RecordStacks false vs true and legacy.
            DMesh3 FineBox(double x0, double y0, double z0, double x1, double y1, double z1, int n)
            {
                return new GridBox3Generator() {
                    Box = new Box3d(
                        new Vector3d((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                        new Vector3d((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)),
                    EdgeVertices = n
                }.Generate().MakeDMesh();
            }
            var fc = new DMesh3(FineBox(0.5, 0.5, 0.5, 1.5, 1.5, 1, 3));
            new MeshEditor(fc).AppendMesh(FineBox(0.75, 0.5, 0.5, 1.75, 1.5, 1, 3));
            var activeInputs = new List<DMesh3> {
                FineBox(0, 0, 0, 2, 2, 1, 4),
                FineBox(0.25, 0.25, 1, 2.25, 2.25, 2, 4),
                fc,
                FineBox(0.1, 0.4, 0.2, 1.9, 1.6, 1, 3)
            };
            var actLegacy = new ExactMeshBoolean(activeInputs, ExactMeshBoolean.Operations.Union) {
                ArrangementLinearCoplanarPairs = false,
                RecordStacks = false
            };
            var actLinOff = new ExactMeshBoolean(activeInputs, ExactMeshBoolean.Operations.Union) {
                ArrangementLinearCoplanarPairs = true,
                ArrangementLinearProxyCostRatio = 0,
                RecordStacks = false
            };
            var actLinOn = new ExactMeshBoolean(activeInputs, ExactMeshBoolean.Operations.Union) {
                ArrangementLinearCoplanarPairs = true,
                ArrangementLinearProxyCostRatio = 0,
                RecordStacks = true
            };
            Assert.True(actLegacy.Compute(), actLegacy.Error);
            Assert.True(actLinOff.Compute(), actLinOff.Error);
            Assert.True(actLinOn.Compute(), actLinOn.Error);
            Assert.True(actLinOff.Arrangement.HasActiveCoplanarPlanes);
            Assert.True(actLinOn.Arrangement.HasActiveCoplanarPlanes);
            string actHash = HashMesh(actLegacy.Result);
            Assert.Equal(actHash, HashMesh(actLinOff.Result));
            Assert.Equal(actHash, HashMesh(actLinOn.Result));
            int actNonRep = 0;
            for (int i = 0; i < actLinOn.StacksPerPiece.Length; ++i) {
                var st = actLinOn.StacksPerPiece[i];
                if (st != null && st.Count >= 2 && st[1] < st[0])
                    actNonRep++;
            }
            Assert.True(actNonRep > 0, "Expected non-representative stacks on active coplanar plane when RecordStacks = true");

            // (d) coplanar_walk copy-back path with RecordStacks = false vs CoplanarWalk = false.
            var walkOff = new ExactMeshBoolean(new[] { a, b }, ExactMeshBoolean.Operations.Difference) {
                ArrangementLinearCoplanarPairs = false,
                RegionClipping = false,
                CoplanarWalk = false,
                RecordStacks = false
            };
            var walkOn = new ExactMeshBoolean(new[] { a, b }, ExactMeshBoolean.Operations.Difference) {
                ArrangementLinearCoplanarPairs = false,
                RegionClipping = false,
                CoplanarWalk = true,
                CoplanarWalkMinPieces = 0,
                CoplanarWalkMinCoplanar = 0,
                RecordStacks = false
            };
            Assert.True(walkOff.Compute(), walkOff.Error);
            Assert.True(walkOn.Compute(), walkOn.Error);
            Assert.False(walkOn.Arrangement.HasActiveCoplanarPlanes);
            Assert.Equal(HashMesh(walkOff.Result), HashMesh(walkOn.Result));
        }
    }
}
