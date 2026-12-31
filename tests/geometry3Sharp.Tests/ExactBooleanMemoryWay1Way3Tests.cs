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

        [Fact]
        public void Way3_PatchIndexedDeltasAndWinding_AllPathsMatch()
        {
            // (a) Multi-patch closed boolean: CellGraph vs per-patch, 1t vs 4t (kills PM1, PM2, PM3).
            DMesh3 a = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 b = MakeBox(0.8, 0.3, -0.2, 2.8, 1.7, 1.4);
            DMesh3 c = MakeBox(0.2, 0.8, 0.5, 1.4, 2.5, 2.4);
            var perPatch = new ExactMeshBoolean(new[] { a, b, c }, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = int.MaxValue
            };
            Assert.True(perPatch.Compute(), perPatch.Error);
            string refHash = HashMesh(perPatch.Result);
            foreach (int threads in new[] { 1, 4 }) {
                bool prevSerial = gParallel.SerialOnThisThread;
                int prevMax = gParallel.MaxThreadsOnThisThread;
                try {
                    gParallel.SerialOnThisThread = (threads == 1);
                    gParallel.MaxThreadsOnThisThread = threads;
                    var cellGraph = new ExactMeshBoolean(new[] { a, b, c }, ExactMeshBoolean.Operations.Union) {
                        CellGraphMinMeshes = 2,
                        CellGraphMinPatches = 1
                    };
                    Assert.True(cellGraph.Compute(), cellGraph.Error);
                    Assert.True(cellGraph.UsedCellGraph);
                    Assert.Equal(refHash, HashMesh(cellGraph.Result));
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                    gParallel.MaxThreadsOnThisThread = prevMax;
                }
            }

            // (a2) Coplanar 3-box CellGraph scene with non-null stack deltas (kills PM1).
            DMesh3 ca = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 cb = MakeBox(0.5, 0.5, 0, 2.5, 1.5, 2);
            DMesh3 cc = Reversed(MakeBox(0, 0, 0, 1.2, 2, 2));
            var copPp = new ExactMeshBoolean(new[] { ca, cb, cc }, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = int.MaxValue
            };
            var copCg = new ExactMeshBoolean(new[] { ca, cb, cc }, ExactMeshBoolean.Operations.Union) {
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            Assert.True(copPp.Compute(), copPp.Error);
            Assert.True(copCg.Compute(), copCg.Error);
            Assert.True(copCg.UsedCellGraph);
            Assert.Equal(HashMesh(copPp.Result), HashMesh(copCg.Result));

            // (b) Sheet cut (exercises label_sheets with piecePatch).
            var sheet = new DMesh3();
            int v0 = sheet.AppendVertex(new Vector3d(-1, -1, 1.0));
            int v1 = sheet.AppendVertex(new Vector3d(3, -1, 1.0));
            int v2 = sheet.AppendVertex(new Vector3d(3, 3, 1.0));
            int v3 = sheet.AppendVertex(new Vector3d(-1, 3, 1.0));
            sheet.AppendTriangle(v0, v1, v2);
            sheet.AppendTriangle(v0, v2, v3);
            var sheetOp = new ExactMeshBoolean(new[] { a, sheet }, ExactMeshBoolean.Operations.Difference) {
                Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }
            };
            Assert.True(sheetOp.Compute(), sheetOp.Error);
            Assert.True(sheetOp.Result.TriangleCount > 0);
            Assert.InRange(Math.Abs(MeshMeasurements.VolumeArea(sheetOp.Result, sheetOp.Result.TriangleIndices(), sheetOp.Result.GetVertex).x), 3.9, 4.1);

            // (c) Open-mesh per-patch (exercises open_winding_per_patch with piecePatch).
            DMesh3 oa = MakeOpenBox(0, 0, 0, 2, 2, 2);
            var opPerPatch = new ExactMeshBoolean(oa, b, ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PerPatchOpenWinding = true,
                TracedOpenWinding = false
            };
            var opPerPiece = new ExactMeshBoolean(oa, b, ExactMeshBoolean.Operations.Union) {
                AllowOpenMeshes = true,
                PerPatchOpenWinding = false,
                TracedOpenWinding = false
            };
            Assert.True(opPerPatch.Compute(), opPerPatch.Error);
            Assert.True(opPerPiece.Compute(), opPerPiece.Error);
            Assert.Equal(HashMesh(opPerPiece.Result), HashMesh(opPerPatch.Result));

            // (d) Inside-out refusal with partially overlapping inverted box.
            DMesh3 inv = Reversed(MakeBox(1.5, 0.5, 0.5, 3.0, 1.5, 1.5));
            var io = new ExactMeshBoolean(a, inv, ExactMeshBoolean.Operations.Union) {
                RefuseInsideOutInputs = true
            };
            Assert.False(io.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.InsideOutInput, io.Status);

            // (e) Doubled mesh with RecordStacks = true (exercises non-rep + rep pieces sharing a patch class).
            DMesh3 dupA = MakeBox(0, 0, 0, 2, 2, 2);
            DMesh3 dupB = MakeBox(0, 0, 0, 2, 2, 2);
            var dupCg = new ExactMeshBoolean(dupA, dupB, ExactMeshBoolean.Operations.Union) {
                RecordStacks = true,
                CellGraphMinMeshes = 2,
                CellGraphMinPatches = 1
            };
            var dupPp = new ExactMeshBoolean(dupA, dupB, ExactMeshBoolean.Operations.Union) {
                RecordStacks = true,
                CellGraphMinMeshes = int.MaxValue
            };
            Assert.True(dupCg.Compute(), dupCg.Error);
            Assert.True(dupPp.Compute(), dupPp.Error);
            Assert.Equal(HashMesh(dupPp.Result), HashMesh(dupCg.Result));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Counts_SameWithAndWithoutRetainClassification(bool linearPairs)
        {
            var meshes = new DMesh3[4];
            for (int i = 0; i < 4; ++i) {
                meshes[i] = new GridBox3Generator {
                    Box = new Box3d(new Vector3d(0.25 * i, 0.125 * i, 0.0), new Vector3d(1.0, 1.0, 1.0)),
                    EdgeVertices = 4
                }.Generate().MakeDMesh();
            }

            var withoutRetain = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union) {
                RetainClassification = false
            };
            var withRetain = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union) {
                RetainClassification = true
            };
            if (linearPairs) {
                withoutRetain.ArrangementLinearProxyCostRatio = 0;
                withRetain.ArrangementLinearProxyCostRatio = 0;
            } else {
                withoutRetain.ArrangementLinearCoplanarPairs = false;
                withRetain.ArrangementLinearCoplanarPairs = false;
            }

            Assert.True(withoutRetain.Compute(), withoutRetain.Error);
            Assert.True(withRetain.Compute(), withRetain.Error);
            Assert.True(withRetain.Counts["coplanar_tests"] > 0);
            Assert.Equal(withRetain.Counts.Count, withoutRetain.Counts.Count);
            foreach (KeyValuePair<string, long> kv in withRetain.Counts) {
                Assert.True(withoutRetain.Counts.TryGetValue(kv.Key, out long actual), "Missing count key: " + kv.Key);
                Assert.True(kv.Value == actual, $"Counts[{kv.Key}]: expected {kv.Value} (RetainClassification=true), got {actual} (false)");
            }
        }
    }
}
