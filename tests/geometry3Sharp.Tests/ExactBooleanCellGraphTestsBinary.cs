using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Differential, invariance, gate, reuse, and determinism tests for closed binary (2-mesh)
    /// cell-graph classification (ExactMeshBoolean.CellGraphMinMeshes = 2, #1047 lever 1 / #1630).
    /// Class name matches FullyQualifiedName~ExactBooleanCellGraphTests in stryker-mesh-boolean-1.json.
    /// </summary>
    public class ExactBooleanCellGraphTestsBinary
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max, int sub = 2)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            return new GridBox3Generator {
                Box = new Box3d(center, ext),
                EdgeVertices = sub
            }.Generate().MakeDMesh();
        }

        // Two orthogonal sets of parallel bars merged into 2 meshes (nx bars along X in A, ny bars along Y in B).
        // For (6, 6): 84 patches (>= 64), 49 cells, 1 anchor ray.
        static DMesh3[] MakeBinaryBarGrid(int nx, int ny)
        {
            var meshA = new DMesh3();
            var edA = new MeshEditor(meshA);
            for (int i = 0; i < nx; ++i)
                edA.AppendMesh(MakeBox(
                    new Vector3d(-(ny + 0.5), i * 2.0 - 0.4, -0.4),
                    new Vector3d(ny + 0.5, i * 2.0 + 0.4, 0.4)));
            var meshB = new DMesh3();
            var edB = new MeshEditor(meshB);
            for (int j = 0; j < ny; ++j) {
                double cx = (j - (ny - 1) * 0.5) * 2.0;
                edB.AppendMesh(MakeBox(
                    new Vector3d(cx - 0.4, -0.5, -0.3),
                    new Vector3d(cx + 0.4, (nx - 1) * 2.0 + 0.5, 0.5)));
            }
            return new[] { meshA, meshB };
        }

        // (#1630) capped cylinder with its 2-ulp x-shifted copy.
        static DMesh3[] MakeShiftedCylinder(int slices)
        {
            var a = new CappedCylinderGenerator {
                BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = slices
            }.Generate().MakeDMesh();
            double maxAbs = a.Vertices().Max(v => Math.Abs(v.x));
            double ulp = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(maxAbs) + 1) - maxAbs;
            double step = 2.0 * ulp;
            var b = new DMesh3(a);
            foreach (int vid in b.VertexIndices()) {
                Vector3d v = b.GetVertex(vid);
                v.x += step;
                b.SetVertex(vid, v);
            }
            return new[] { a, b };
        }

        // Two manifold meshes sharing exact coplanar planes (z = 0 and z = 1, both same-orientation and
        // opposite-orientation coplanar stacks) and producing >= 64 patches with clean manifold outputs for all 3 ops.
        static DMesh3[] MakeBinaryCoplanarGrid()
        {
            var meshA = new DMesh3();
            var edA = new MeshEditor(meshA);
            for (int i = 0; i < 6; ++i)
                edA.AppendMesh(MakeBox(
                    new Vector3d(-6.5, i * 2.0 - 0.4, 0.0),
                    new Vector3d(6.5, i * 2.0 + 0.4, 1.0)));

            var meshB = new DMesh3();
            var edB = new MeshEditor(meshB);
            for (int j = 0; j < 6; ++j) {
                double cx = (j - 2.5) * 2.0;
                // Same-orientation coplanar stacks on z = 0 and z = 1 where bars cross
                edB.AppendMesh(MakeBox(
                    new Vector3d(cx - 0.4, -0.5, 0.0),
                    new Vector3d(cx + 0.4, 10.5, 1.0)));
            }
            // Opposite-orientation coplanar stack on z = 1 (flush on top of meshA's first bar, offset in z = [1, 2])
            edB.AppendMesh(MakeBox(
                new Vector3d(-5.5, -0.3, 1.0),
                new Vector3d(5.5, 0.3, 2.0)));
            return new[] { meshA, meshB };
        }

        // Concentric nested shells (outer box with inner cavity in mesh A, pierced by a 7x7 bar grid in mesh B).
        static DMesh3[] MakeBinaryNestedShells()
        {
            DMesh3 outer = MakeBox(new Vector3d(-8, -1, -2), new Vector3d(8, 13, 2));
            DMesh3 inner = MakeBox(new Vector3d(-6, 1, -1), new Vector3d(6, 11, 1));
            inner.ReverseOrientation();
            var meshA = new DMesh3(outer);
            new MeshEditor(meshA).AppendMesh(inner);

            // Second mesh: disjoint vertical posts piercing both outer and inner cavity walls (> 64 patches)
            var meshB = new DMesh3();
            var edB = new MeshEditor(meshB);
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 5; ++j) {
                    double cx = -4.5 + i * 3.0;
                    double cy = 2.0 + j * 2.0;
                    edB.AppendMesh(MakeBox(
                        new Vector3d(cx - 0.3, cy - 0.3, -2.5),
                        new Vector3d(cx + 0.3, cy + 0.3, 2.5)));
                }
            return new[] { meshA, meshB };
        }

        static DMesh3[] ClonePair(DMesh3[] pair) => new[] { new DMesh3(pair[0]), new DMesh3(pair[1]) };

        static ulong HashMesh(DMesh3 mesh)
        {
            ulong h = 14695981039346656037UL;
            void Mix(ulong v) { h ^= v; h *= 1099511628211UL; }
            Mix((ulong)mesh.VertexCount);
            Mix((ulong)mesh.TriangleCount);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                Mix((ulong)vid);
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Mix((ulong)tid);
                Mix((ulong)t.a);
                Mix((ulong)t.b);
                Mix((ulong)t.c);
            }
            return h;
        }

        static (ExactMeshBoolean on, ExactMeshBoolean off) RunBinaryDifferential(
            DMesh3[] pair, Ops op, bool cullOutsideA = false)
        {
            var on = new ExactMeshBoolean(ClonePair(pair), op) {
                CullOutsideA = cullOutsideA
            };
            var off = new ExactMeshBoolean(ClonePair(pair), op) {
                CullOutsideA = cullOutsideA,
                CellGraphMinMeshes = int.MaxValue
            };
            Assert.True(on.Compute(), on.Error ?? on.Status.ToString());
            Assert.True(off.Compute(), off.Error ?? off.Status.ToString());
            return (on, off);
        }

        static void AssertBitIdenticalAndClean(ExactMeshBoolean on, ExactMeshBoolean off, string label = "", bool allowEmpty = false)
        {
            Assert.True(on.UsedCellGraph, $"{label}: expected default binary cell graph ON (patches={on.Patches}, culled={on.Counts["t3a_culled"]})");
            Assert.False(off.UsedCellGraph, $"{label}: expected reference OFF");
            Assert.Equal(HashMesh(off.Result), HashMesh(on.Result));
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            if (!allowEmpty || on.Result.TriangleCount > 0)
                ResultChecks.AssertClean(on.Result);
        }

        [Theory]
        [InlineData(Ops.Union)]
        [InlineData(Ops.Intersection)]
        [InlineData(Ops.Difference)]
        public void BinaryBarGrid_DefaultActivatesAndMatchesPerPatchBitForBit(Ops op)
        {
            DMesh3[] pair = MakeBinaryBarGrid(6, 6);
            // With CullOutsideA = false all triangles enter the arrangement (CulledCount == 0), exercising all 3 ops.
            var (on, off) = RunBinaryDifferential(pair, op, cullOutsideA: false);
            Assert.True(on.Patches >= 64, $"Expected >= 64 patches, got {on.Patches}");
            AssertBitIdenticalAndClean(on, off, $"bars6x6 {op}");
            Assert.Equal(1, on.CellGraphAnchorRays);
        }

        [Theory]
        [InlineData(20, Ops.Union)]
        [InlineData(20, Ops.Intersection)]
        [InlineData(20, Ops.Difference)]
        [InlineData(30, Ops.Union)]
        [InlineData(60, Ops.Union)]
        public void BinaryShiftedCylinder_Issue1630_DefaultActivatesAndMatchesPerPatchBitForBit(int slices, Ops op)
        {
            DMesh3[] pair = MakeShiftedCylinder(slices);
            // For Union (default CullOutsideA = true), CulledCount is always 0.
            // For Intersection/Difference, the 2-ulp shift leaves both cylinders overlapping everywhere (CulledCount == 0).
            var on = new ExactMeshBoolean(ClonePair(pair), op) { RecordCertificate = true };
            var off = new ExactMeshBoolean(ClonePair(pair), op) {
                CellGraphMinMeshes = int.MaxValue,
                RecordCertificate = true
            };
            Assert.True(on.Compute(), on.Error ?? on.Status.ToString());
            Assert.True(off.Compute(), off.Error ?? off.Status.ToString());
            Assert.Equal(0, on.Counts["t3a_culled"]);
            Assert.True(on.Patches >= 64, $"Expected >= 64 patches at slices={slices}, got {on.Patches}");
            // Verify pre-rounding classification and assembled mesh bit-for-bit (prevents vacuous pass when
            // SafeRounding collapses the 2-ulp-thin Difference sliver to an empty mesh).
            Assert.Equal(off.CertificateKeep, on.CertificateKeep);
            Assert.Equal(off.CertificateFlip, on.CertificateFlip);
            Assert.Equal(HashMesh(off.CertificateAssembled), HashMesh(on.CertificateAssembled));
            Assert.True(on.CertificateAssembled.TriangleCount > 0);
            AssertBitIdenticalAndClean(on, off, $"cyl{slices} {op}", allowEmpty: op == Ops.Difference);
            Assert.Equal(1, on.CellGraphAnchorRays);
        }

        [Theory]
        [InlineData(Ops.Union)]
        [InlineData(Ops.Intersection)]
        [InlineData(Ops.Difference)]
        public void BinaryCoplanarStacks_AndNestedShells_DefaultActivatesAndMatchesPerPatchBitForBit(Ops op)
        {
            DMesh3[] cop = MakeBinaryCoplanarGrid();
            var (copOn, copOff) = RunBinaryDifferential(cop, op, cullOutsideA: false);
            Assert.True(copOn.Patches >= 64, $"Expected >= 64 coplanar patches, got {copOn.Patches}");
            AssertBitIdenticalAndClean(copOn, copOff, $"coplanar {op}");

            DMesh3[] nested = MakeBinaryNestedShells();
            var (nesOn, nesOff) = RunBinaryDifferential(nested, op, cullOutsideA: false);
            Assert.True(nesOn.Patches >= 64, $"Expected >= 64 nested patches, got {nesOn.Patches}");
            AssertBitIdenticalAndClean(nesOn, nesOff, $"nested {op}");
        }

        [Fact]
        public void BinaryGates_OpenMesh_CulledCount_BelowMinPatches_StayOnPerPatch()
        {
            // 1. Open binary input (>= 64 patches) must stay on per-patch / open path.
            DMesh3[] openPair = MakeBinaryBarGrid(6, 6);
            openPair[1].RemoveTriangle(0, false, false);
            var openOn = new ExactMeshBoolean(ClonePair(openPair), Ops.Union) { AllowOpenMeshes = true };
            var openOff = new ExactMeshBoolean(ClonePair(openPair), Ops.Union) {
                AllowOpenMeshes = true,
                CellGraphMinMeshes = int.MaxValue
            };
            Assert.True(openOn.Compute(), openOn.Error ?? openOn.Status.ToString());
            Assert.True(openOff.Compute(), openOff.Error ?? openOff.Status.ToString());
            Assert.False(openOn.UsedCellGraph, "Open binary input must not activate cell graph");
            Assert.Equal(HashMesh(openOff.Result), HashMesh(openOn.Result));

            // 2. Binary Difference with default CullOutsideA = true and actually culled triangles stays off.
            DMesh3[] cullPair = MakeBinaryBarGrid(6, 6);
            // Append a far box to B entirely outside A's bounding box -> CulledCount > 0.
            new MeshEditor(cullPair[1]).AppendMesh(MakeBox(new Vector3d(100, 100, 100), new Vector3d(102, 102, 102)));
            var cullOp = new ExactMeshBoolean(ClonePair(cullPair), Ops.Difference) { CullOutsideA = true };
            Assert.True(cullOp.Compute(), cullOp.Error ?? cullOp.Status.ToString());
            Assert.True(cullOp.Counts["t3a_culled"] > 0);
            Assert.False(cullOp.UsedCellGraph, "Binary Difference with CulledCount > 0 must stay off cell graph");
            ResultChecks.AssertClean(cullOp.Result);

            // 3. Binary Union strictly below CellGraphMinPatches (4x4 bars = 40 patches < 64) stays off.
            DMesh3[] smallPair = MakeBinaryBarGrid(4, 4);
            var smallOp = new ExactMeshBoolean(ClonePair(smallPair), Ops.Union);
            Assert.True(smallOp.Compute(), smallOp.Error ?? smallOp.Status.ToString());
            Assert.True(smallOp.Patches < smallOp.CellGraphMinPatches, $"Expected < 64 patches, got {smallOp.Patches}");
            Assert.False(smallOp.UsedCellGraph, "Binary boolean with < 64 patches must stay off cell graph");
            ResultChecks.AssertClean(smallOp.Result);

            // 4. Exact boundary check on CellGraphMinMeshes = 2 vs 3 (kills mutating default 2 -> 3).
            DMesh3[] boundaryPair = MakeBinaryBarGrid(6, 6);
            var defOp = new ExactMeshBoolean(ClonePair(boundaryPair), Ops.Union);
            Assert.Equal(2, defOp.CellGraphMinMeshes);
            Assert.True(defOp.Compute(), defOp.Error ?? defOp.Status.ToString());
            Assert.True(defOp.UsedCellGraph);
            ResultChecks.AssertClean(defOp.Result);
        }

        public static IEnumerable<object[]> SimilarityNames()
        {
            foreach (var s in Similarity.All())
                yield return new object[] { s.Name };
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void BinaryCellGraph_SimilarityAllInvariance(string simName)
        {
            Similarity sim = Similarity.All().First(s => s.Name == simName);
            DMesh3[] basePair = MakeBinaryBarGrid(6, 6);
            DMesh3[] xPair = { Invariance.Transformed(basePair[0], sim), Invariance.Transformed(basePair[1], sim) };

            var (on, off) = RunBinaryDifferential(xPair, Ops.Union, cullOutsideA: false);
            AssertBitIdenticalAndClean(on, off, sim.Name);

            if (sim.IsExact) {
                var baseOn = new ExactMeshBoolean(ClonePair(basePair), Ops.Union);
                Assert.True(baseOn.Compute(), baseOn.Error ?? baseOn.Status.ToString());
                Assert.True(baseOn.UsedCellGraph);
                Assert.Equal(baseOn.CellGraphPatches, on.CellGraphPatches);
                Assert.Equal(baseOn.CellGraphCells, on.CellGraphCells);
                Assert.Equal(baseOn.CellGraphAnchorRays, on.CellGraphAnchorRays);
                Assert.Equal("", Invariance.Difference(baseOn.Result, Invariance.MappedBack(on.Result, sim)));
            }
        }

        [Fact]
        public void BinaryCellGraph_ReuseAndSerialParallelDeterminism()
        {
            DMesh3[] bars = MakeBinaryBarGrid(6, 6);

            // 1. Instance reuse: ON (default 2) -> OFF (int.MaxValue) -> ON (default 2).
            var reused = new ExactMeshBoolean(ClonePair(bars), Ops.Union);
            Assert.True(reused.Compute(), reused.Error ?? reused.Status.ToString());
            Assert.True(reused.UsedCellGraph);
            ulong h1 = HashMesh(reused.Result);
            ResultChecks.AssertClean(reused.Result);

            reused.CellGraphMinMeshes = int.MaxValue;
            Assert.True(reused.Compute(), reused.Error ?? reused.Status.ToString());
            Assert.False(reused.UsedCellGraph);
            Assert.Equal(h1, HashMesh(reused.Result));
            Assert.False(reused.Counts.ContainsKey("cell_graph_cells"));

            reused.CellGraphMinMeshes = 2;
            Assert.True(reused.Compute(), reused.Error ?? reused.Status.ToString());
            Assert.True(reused.UsedCellGraph);
            Assert.Equal(h1, HashMesh(reused.Result));
            ResultChecks.AssertClean(reused.Result);

            // 2. Serial (forward and reversed) vs parallel determinism on both bars6x6 and cyl20_2ulp.
            foreach (DMesh3[] pair in new[] { bars, MakeShiftedCylinder(20) }) {
                var parOp = new ExactMeshBoolean(ClonePair(pair), Ops.Union);
                Assert.True(parOp.Compute(), parOp.Error ?? parOp.Status.ToString());
                Assert.True(parOp.UsedCellGraph);
                ulong parHash = HashMesh(parOp.Result);
                ResultChecks.AssertClean(parOp.Result);

                foreach (int order in new[] { 0, -1 }) {
                    bool wasSerial = gParallel.SerialOnThisThread;
                    int wasOrder = gParallel.SerialOrderOnThisThread;
                    gParallel.SerialOnThisThread = true;
                    gParallel.SerialOrderOnThisThread = order;
                    try {
                        var serialOp = new ExactMeshBoolean(ClonePair(pair), Ops.Union);
                        Assert.True(serialOp.Compute(), serialOp.Error ?? serialOp.Status.ToString());
                        Assert.True(serialOp.UsedCellGraph);
                        Assert.Equal(parHash, HashMesh(serialOp.Result));
                        Assert.Equal(parOp.CellGraphCells, serialOp.CellGraphCells);
                        Assert.Equal(parOp.CellGraphAnchorRays, serialOp.CellGraphAnchorRays);
                    } finally {
                        gParallel.SerialOnThisThread = wasSerial;
                        gParallel.SerialOrderOnThisThread = wasOrder;
                    }
                }
            }
        }
    }
}
