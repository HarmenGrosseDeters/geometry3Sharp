// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 R1: early classification and culling of connected regions of input triangles of an open mesh
    /// with no intersection with another Antipodal open mesh and finite Biot-Savart gradient bound before
    /// merge.crossings and triangulation. Uses only base-compatible APIs so tools/new_tests_on_base.py
    /// compiles and runs every test here directly against origin/master.
    /// </summary>
    public class ExactMeshBooleanTestsOpenRegionCull
    {
        internal static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices, bool openTop)
        {
            DMesh3 m = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            double cutZ = openTop ? max.z : min.z;
            foreach (int t in m.TriangleIndices().ToArray()) {
                double cz = m.GetTriCentroid(t).z;
                if (openTop ? cz > cutZ - 1e-9 : cz < cutZ + 1e-9)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        // Open sheet containing a dense grid of crossed self-intersecting fins (2 * nu * nv triangles + nu cross fins).
        // When placed wholly inside or outside another open box/cup far from its rim, R1 culls all triangles before merge/CDT.
        internal static DMesh3 DenseOpenCrossedPatch(Vector3d origin, double sizeX, double sizeY, int nx, int ny, double finHeight)
        {
            var m = new DMesh3();
            var vGrid = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix) {
                for (int iy = 0; iy <= ny; ++iy) {
                    vGrid[ix, iy] = m.AppendVertex(new Vector3d(
                        origin.x + sizeX * ix / nx,
                        origin.y + sizeY * iy / ny,
                        origin.z));
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    int a = vGrid[ix, iy], b = vGrid[ix + 1, iy], c = vGrid[ix + 1, iy + 1], d = vGrid[ix, iy + 1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            // Crossed open fins orthogonal to Z = origin.z, slicing across every grid row at tilted y positions.
            for (int f = 0; f < ny; ++f) {
                double y = origin.y + sizeY * (f + 0.37) / ny;
                int v00 = m.AppendVertex(new Vector3d(origin.x + 0.05 * sizeX, y, origin.z - finHeight));
                int v10 = m.AppendVertex(new Vector3d(origin.x + 0.95 * sizeX, y, origin.z - finHeight));
                int v11 = m.AppendVertex(new Vector3d(origin.x + 0.95 * sizeX, y, origin.z + finHeight));
                int v01 = m.AppendVertex(new Vector3d(origin.x + 0.05 * sizeX, y, origin.z + finHeight));
                m.AppendTriangle(v00, v10, v11);
                m.AppendTriangle(v00, v11, v01);
            }
            return m;
        }

        // Combined open mesh A = an outer open box that intersects B + an isolated (or self-intersecting) dense open knot inside B.
        internal static void BuildR1Scene(bool knotInsideB, out DMesh3 a, out DMesh3 b)
        {
            b = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 4, openTop: true);
            a = OpenBox(new Vector3d(1.5, 1.5, 1.5), new Vector3d(5.0, 5.0, 5.0), 3, openTop: false);
            DMesh3 knot = knotInsideB
                ? DenseOpenCrossedPatch(new Vector3d(0.4, 0.4, 0.5), 0.9, 0.9, 10, 10, 0.15)
                : DenseOpenCrossedPatch(new Vector3d(-3.0, -3.0, 0.5), 0.9, 0.9, 10, 10, 0.15);
            MeshEditor.Append(a, knot);
        }

        internal static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op, bool safeRounding = true)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                SafeRounding = safeRounding
            };
        }

        internal static void AssertValidOpenResult(ExactMeshBoolean r, string what, bool allowEmpty = false)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.NotNull(r.Result);
            if (!allowEmpty)
                Assert.True(r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            if (r.SafeRounding)
                Assert.True(r.RoundingClean, $"{what}: rounding not clean");
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(r.Result, false);
            MeshRobustRepair.Defects allowed = MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.Equal(MeshRobustRepair.Defects.None, defects & ~allowed);
        }

        internal static ulong MeshBitHash(DMesh3 mesh)
        {
            ulong h = 14695981039346656037UL;
            void mix(ulong x)
            {
                h ^= x;
                h *= 1099511628211UL;
            }
            mix((ulong)mesh.VertexCount);
            mix((ulong)mesh.TriangleCount);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                mix(unchecked((ulong)BitConverter.DoubleToInt64Bits(v.x)));
                mix(unchecked((ulong)BitConverter.DoubleToInt64Bits(v.y)));
                mix(unchecked((ulong)BitConverter.DoubleToInt64Bits(v.z)));
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                mix((ulong)t.a);
                mix((ulong)t.b);
                mix((ulong)t.c);
            }
            return h;
        }

        [Fact]
        public void DenseOpenKnot_Union_Difference_Intersection_CullsRegionsBeforeTriangulation()
        {
            BuildR1Scene(knotInsideB: true, out DMesh3 aIn, out DMesh3 b);
            BuildR1Scene(knotInsideB: false, out DMesh3 aOut, out _);

            ExactMeshBoolean union = NewOp(aIn, b, Ops.Union);
            Assert.True(union.Compute(), union.Error);
            AssertValidOpenResult(union, "Union knotInsideB");
            Assert.Equal(0x626897BA704BEC56UL, MeshBitHash(union.Result));
            long unionCulled = union.Counts.ContainsKey("r1_open_culled") ? union.Counts["r1_open_culled"] : 0;
            Assert.True(unionCulled >= 200, $"expected r1_open_culled >= 200 in Union, got {unionCulled}");
            Assert.True(union.Counts["predicted_pieces"] < 300, $"expected predicted_pieces < 300 in Union, got {union.Counts["predicted_pieces"]}");
            Assert.True(union.Counts["pieces"] < 300, $"expected pieces < 300 in Union, got {union.Counts["pieces"]}");

            ExactMeshBoolean diffA = NewOp(aIn, b, Ops.Difference);
            Assert.True(diffA.Compute(), diffA.Error);
            AssertValidOpenResult(diffA, "Difference(A, B) knotInsideB");
            Assert.Equal(0xACC79C00EB260A1FUL, MeshBitHash(diffA.Result));
            long diffACulled = diffA.Counts.ContainsKey("r1_open_culled") ? diffA.Counts["r1_open_culled"] : 0;
            Assert.True(diffACulled >= 200, $"expected r1_open_culled >= 200 in Difference(A, B), got {diffACulled}");
            Assert.True(diffA.Counts["pieces"] < 300, $"expected pieces < 300 in Difference(A, B), got {diffA.Counts["pieces"]}");

            ExactMeshBoolean diffB = NewOp(b, aOut, Ops.Difference);
            Assert.True(diffB.Compute(), diffB.Error);
            AssertValidOpenResult(diffB, "Difference(B, A) knotOutsideB");
            Assert.Equal(0x4400611DCDF4B257UL, MeshBitHash(diffB.Result));
            long diffBCulled = diffB.Counts.ContainsKey("r1_open_culled") ? diffB.Counts["r1_open_culled"] : 0;
            Assert.True(diffBCulled >= 200, $"expected r1_open_culled >= 200 in Difference(B, A), got {diffBCulled}");
            Assert.True(diffB.Counts["pieces"] < 300, $"expected pieces < 300 in Difference(B, A), got {diffB.Counts["pieces"]}");

            ExactMeshBoolean inter = NewOp(aOut, b, Ops.Intersection);
            Assert.True(inter.Compute(), inter.Error);
            AssertValidOpenResult(inter, "Intersection(A, B) knotOutsideB");
            Assert.Equal(0xC3D6102C3D67E115UL, MeshBitHash(inter.Result));
            long interCulled = inter.Counts.ContainsKey("r1_open_culled") ? inter.Counts["r1_open_culled"] : 0;
            Assert.True(interCulled >= 200, $"expected r1_open_culled >= 200 in Intersection, got {interCulled}");
            Assert.True(inter.Counts["pieces"] < 300, $"expected pieces < 300 in Intersection, got {inter.Counts["pieces"]}");
        }

        [Fact]
        public void OpenRegionCull_SerialEqualsParallel_RepeatedAndReused()
        {
            BuildR1Scene(knotInsideB: true, out DMesh3 a, out DMesh3 b);

            ExactMeshBoolean par1 = NewOp(a, b, Ops.Union);
            Assert.True(par1.Compute(), par1.Error);
            AssertValidOpenResult(par1, "par1");
            long culled = par1.Counts.ContainsKey("r1_open_culled") ? par1.Counts["r1_open_culled"] : 0;
            Assert.True(culled >= 200, $"expected r1_open_culled >= 200, got {culled}");

            // Repeat Compute() on the same instance
            DMesh3 firstResult = new DMesh3(par1.Result);
            Assert.True(par1.Compute(), par1.Error);
            Assert.Equal("", Invariance.Difference(firstResult, par1.Result));
            Assert.Equal(culled, par1.Counts["r1_open_culled"]);

            // Serial execution matches parallel bit-for-bit
            ExactMeshBoolean ser = NewOp(a, b, Ops.Union);
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(ser.Compute(), ser.Error);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.Equal("", Invariance.Difference(firstResult, ser.Result));
            Assert.Equal(culled, ser.Counts["r1_open_culled"]);
            Assert.Equal(par1.Counts["r1_open_evals"], ser.Counts["r1_open_evals"]);
        }

        [Fact]
        public void OpenRegionCull_SimilarityAll_ExactScalesBitIdentical()
        {
            BuildR1Scene(knotInsideB: true, out DMesh3 a, out DMesh3 b);
            ExactMeshBoolean baseline = NewOp(a, b, Ops.Union);
            Assert.True(baseline.Compute(), baseline.Error);
            AssertValidOpenResult(baseline, "baseline");
            long baseCulled = baseline.Counts.ContainsKey("r1_open_culled") ? baseline.Counts["r1_open_culled"] : 0;
            Assert.True(baseCulled >= 200);

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ta = Invariance.Transformed(a, sim);
                DMesh3 tb = Invariance.Transformed(b, sim);
                ExactMeshBoolean op = NewOp(ta, tb, Ops.Union);
                Assert.True(op.Compute(), $"{sim.Name}: {op.Error}");
                AssertValidOpenResult(op, sim.Name);
                long c = op.Counts.ContainsKey("r1_open_culled") ? op.Counts["r1_open_culled"] : 0;
                Assert.True(c >= 200, $"{sim.Name}: expected r1_open_culled >= 200, got {c}");
                if (sim.IsExact) {
                    DMesh3 back = Invariance.MappedBack(op.Result, sim);
                    Assert.Equal("", Invariance.Difference(baseline.Result, back));
                    Assert.Equal(baseCulled, c);
                }
            }
        }

        [Fact]
        public void PreAndInFlightCancellation_ResetsCleanlyAndRecoversOnReuse()
        {
            BuildR1Scene(knotInsideB: true, out DMesh3 a, out DMesh3 b);
            var cts = new CancellationTokenSource();
            cts.Cancel();

            ExactMeshBoolean op = NewOp(a, b, Ops.Union);
            op.Cancellation = cts.Token;
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, op.Status);
            Assert.Null(op.Result);

            op.Cancellation = CancellationToken.None;
            Assert.True(op.Compute(), op.Error);
            AssertValidOpenResult(op, "post-cancel reuse");
            Assert.True(op.Counts["r1_open_culled"] >= 200);

            // Mid-flight cancellation during classification/triangulation after Patches is populated, plus clean reuse
            DMesh3 bDense = OpenBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 12, openTop: true);
            DMesh3 aDense = OpenBox(new Vector3d(1.5, 1.5, 1.5), new Vector3d(5.0, 5.0, 5.0), 12, openTop: false);
            MeshEditor.Append(aDense, DenseOpenCrossedPatch(new Vector3d(0.4, 0.4, 0.5), 0.9, 0.9, 14, 14, 0.15));
            ExactMeshBoolean refDense = NewOp(aDense, bDense, Ops.Union);
            Assert.True(refDense.Compute(), refDense.Error);
            long refDenseCulled = refDense.Counts["r1_open_culled"];

            bool sawMidCancel = false;
            foreach (int delayMs in new[] { 0, 0, 2, 5 }) {
                using (var flightCts = new CancellationTokenSource()) {
                    ExactMeshBoolean inFlight = NewOp(aDense, bDense, Ops.Union);
                    inFlight.Cancellation = flightCts.Token;
                    int stop = 0;
                    TimeSpan delay = TimeSpan.FromMilliseconds(delayMs);
                    var watcher = new Thread(() => {
                        while (Volatile.Read(ref stop) == 0) {
                            if (inFlight.Patches > 0) {
                                var sw = Stopwatch.StartNew();
                                while (sw.Elapsed < delay && Volatile.Read(ref stop) == 0)
                                    Thread.SpinWait(20);
                                flightCts.Cancel();
                                return;
                            }
                            Thread.SpinWait(20);
                        }
                    }) { IsBackground = true };
                    watcher.Start();
                    bool ok = inFlight.Compute();
                    Volatile.Write(ref stop, 1);
                    watcher.Join();

                    if (ok == false) {
                        sawMidCancel = true;
                        Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, inFlight.Status);
                        Assert.Null(inFlight.Result);
                        inFlight.Cancellation = CancellationToken.None;
                        Assert.True(inFlight.Compute(), inFlight.Error);
                        AssertValidOpenResult(inFlight, $"base post-mid-cancel reuse ({delayMs} ms)");
                    }
                    Assert.Equal("", Invariance.Difference(refDense.Result, inFlight.Result));
                    Assert.Equal(refDenseCulled, inFlight.Counts["r1_open_culled"]);
                }
            }
            Assert.True(sawMidCancel, "expected mid-flight cancellation during R1 open-winding classification");
        }
    }
}
