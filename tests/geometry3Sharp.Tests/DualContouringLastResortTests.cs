// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression tests for #2135 (DualContouring Candidate 1: cell-constrained lastResort and
    /// per-patch in-cell separation). Uses only APIs present on base so new_tests_on_base verifies failure
    /// on the unpatched library.
    /// </summary>
    [Collection("DualContouringDiagnostics")]
    public class DualContouringLastResortTests
    {
        class Fn : ImplicitFunction3d
        {
            public Func<Vector3d, double> F;
            public double Value(ref Vector3d p) => F(p);
        }

        static DMesh3 RunChainUpToRepair(string chainText)
        {
            var chain = PipelineChain.Parse(chainText);
            DMesh3 m = PipelineFuzzer.BuildInput(chain);
            var stepMap = PipelineFuzzer.AllSteps.ToDictionary(s => s.Name);
            foreach (var spec in chain.Steps) {
                if (spec.Name == "RobustRepair") break;
                var res = stepMap[spec.Name].Run(m, new Random(spec.Seed));
                if (res.Mesh != null) m = res.Mesh;
            }
            return m;
        }

        static DMesh3 OpenBumpPatch(int n, double bump, double rotDeg)
        {
            var m = new DMesh3();
            int[,] v = new int[n + 1, n + 1];
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) {
                    double x = -0.5 + (double)i / n;
                    double y = -0.5 + (double)j / n;
                    double z = bump * Math.Cos(Math.PI * x) * Math.Cos(Math.PI * y);
                    v[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            if (rotDeg != 0)
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, rotDeg));
            return m;
        }

        [Theory]
        [InlineData("patch 6 43 | Remesh 455130 | SimilarityTransform 327548 | RobustRepair 26845")]
        [InlineData("patch 6 43 | Remesh 455130 | FarOffset 41387 | SimilarityTransform 327548 | RobustRepair 26845")]
        public void RotatedOpenPatch_2135C_And_D_ZeroSelfIntersectionsAndSolidifyWithinBudget(string chainText)
        {
            // Fails on master: DualContouring left 1,080 / 1,060 self-intersections and MeshRobustRepair fell back
            // to AlphaWrap (~16-21 s). Also kills mutant (iii) (hpoints instead of edgePoints on multi-patch cells).
            DMesh3 input = RunChainUpToRepair(chainText);

            int dcCalls = 0;
            int maxLeft = -1;
            Action<DualContouring> prev = DualContouring.GenerateFinished;
            DualContouring.GenerateFinished = dc => {
                dcCalls++;
                maxLeft = Math.Max(maxLeft, dc.SelfIntersectionsLeft);
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, dc.NonManifoldTriangles);
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dc.Mesh));
            };
            try {
                var sw = Stopwatch.StartNew();
                var rr = new MeshRobustRepair(input);
                bool ok = rr.Apply();
                sw.Stop();

                Assert.True(ok, $"MeshRobustRepair failed: {rr.ResultReason}");
                Assert.True(dcCalls > 0);
                Assert.Equal(0, maxLeft);
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, rr.ResultPath);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh));
                Assert.True(rr.Mesh.IsClosed());
                Assert.True(rr.Mesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(rr.Mesh));
                Assert.True(sw.ElapsedMilliseconds < 10000, $"MeshRobustRepair took {sw.ElapsedMilliseconds} ms");
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }

        [Fact]
        public void RotatedOpenPatch_SimilarityAll_ZeroSelfIntersectionsAndPowerOfTwoBitIdentical()
        {
            // Fails on master in the 'rotated' frame (left 24 self-intersections).
            DMesh3 basePatch = OpenBumpPatch(8, 0.15, 37);

            Action<DualContouring> prev = DualContouring.GenerateFinished;
            DualContouring.GenerateFinished = dc => {
                Assert.Equal(0, dc.SelfIntersectionsLeft);
                Assert.True(dc.SelfIntersectionFree);
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dc.Mesh));
            };
            try {
                var sRef = new MeshWindingNumberSolidify(basePatch) {
                    GridResolution = 64,
                    Adaptive = true,
                    MinVolumeIoU = 0,
                    ReduceTolerance = 0,
                    CleanupResult = false
                };
                Assert.True(sRef.Compute());
                DMesh3 refMesh = sRef.Result;
                Assert.True(refMesh.IsClosed() && refMesh.CheckValidity(false, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(refMesh));
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(refMesh));

                foreach (Similarity sim in Similarity.All()) {
                    DMesh3 transformed = Invariance.Transformed(basePatch, sim);
                    var s = new MeshWindingNumberSolidify(transformed) {
                        GridResolution = 64,
                        Adaptive = true,
                        MinVolumeIoU = 0,
                        ReduceTolerance = 0,
                        CleanupResult = false
                    };
                    Assert.True(s.Compute(), sim.Name);
                    Assert.True(s.Result.IsClosed(), sim.Name);
                    Assert.True(s.Result.CheckValidity(false, FailMode.ReturnOnly), sim.Name);
                    Assert.True(Invariance.AllFinite(s.Result), sim.Name);
                    Assert.Equal(0, MeshRepairMetrics.SelfIntersections(s.Result));

                    if (sim.IsExact) {
                        Assert.Equal(refMesh.VertexCount, s.Result.VertexCount);
                        Assert.Equal(refMesh.TriangleCount, s.Result.TriangleCount);
                        Assert.Equal(
                            refMesh.TriangleIndices().Select(t => refMesh.GetTriangle(t)).ToArray(),
                            s.Result.TriangleIndices().Select(t => s.Result.GetTriangle(t)).ToArray());
                        foreach (int v in refMesh.VertexIndices())
                            Assert.Equal(refMesh.GetVertex(v), sim.Inverse(s.Result.GetVertex(v)));
                    }
                }
            } finally {
                DualContouring.GenerateFinished = prev;
            }
        }

        [Fact]
        public void SharpFeatures_RotatedBoxEdgesAndDihedralsPreserved()
        {
            DMesh3 box = new TrivialBox3Generator() {
                Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.35, 0.25)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            MeshTransforms.Rotate(box, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));

            double cell = box.CachedBounds.DiagonalLength / 48.0;
            var s = new MeshWindingNumberSolidify(box) {
                Adaptive = true,
                CellSize = cell,
                MinVolumeIoU = 0,
                ReduceTolerance = 0,
                CleanupResult = false
            };
            Assert.True(s.Compute());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s.Result));
            Assert.True(s.Result.IsClosed() && s.Result.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(s.Result));

            var tree = new DMeshAABBTree3(box, true);
            var dists = new List<double>(s.Result.VertexCount);
            double maxDist = 0;
            foreach (int v in s.Result.VertexIndices()) {
                Vector3d p = s.Result.GetVertex(v);
                int nearT = tree.FindNearestTriangle(p);
                double d = Math.Sqrt(MeshQueries.TriDistanceSqr(box, nearT, p));
                dists.Add(d);
                if (d > maxDist) maxDist = d;
            }
            dists.Sort();
            double p95 = dists[(int)(dists.Count * 0.95)];
            Assert.True(maxDist < 0.35 * cell, $"max distance to rotated box {maxDist / cell:F3} cells");
            Assert.True(p95 < 0.02 * cell, $"95th percentile distance to rotated box {p95 / cell:F4} cells");

            int sharpEdges = 0;
            foreach (int eid in s.Result.EdgeIndices()) {
                Index2i et = s.Result.GetEdgeT(eid);
                if (et.b == DMesh3.InvalidID) continue;
                double deg = Vector3d.AngleD(s.Result.GetTriNormal(et.a), s.Result.GetTriNormal(et.b));
                if (deg >= 85.0 && deg <= 95.0) sharpEdges++;
            }
            Assert.True(sharpEdges >= 40, $"expected >= 40 sharp ~90 deg edges on rotated box, got {sharpEdges}");
        }

        [Fact]
        public void ReuseAndDeterminism_BitIdenticalSerialParallelAndRepeated()
        {
            // Determinism (parallel vs serial and repeated runs) on #2135 C's winding field (reaches round 6+).
            DMesh3 input = RunChainUpToRepair("patch 6 43 | Remesh 455130 | SimilarityTransform 327548 | RobustRepair 26845");
            var tree = new DMeshAABBTree3(input, true);
            tree.WindingNumber(Vector3d.Zero);
            AxisAlignedBox3d b = input.CachedBounds;
            double cell = b.DiagonalLength / 96.0;
            AxisAlignedBox3d padded = new AxisAlignedBox3d(b.Min - 2 * cell * Vector3d.One, b.Max + 2 * cell * Vector3d.One);
            Func<Vector3d, double> fwn = p => tree.FastWindingNumber(p);
            DualContouring.HermiteFunc hermite = (Vector3d a, Vector3d bb, Vector3d crossing, out Vector3d hp, out Vector3d hn) => {
                int tid = tree.FindNearestTriangle(crossing);
                if (tid == DMesh3.InvalidID) { hp = crossing; hn = Vector3d.AxisZ; return false; }
                DistPoint3Triangle3 q = MeshQueries.TriangleDistance(input, tid, crossing);
                hp = q.TriangleClosest;
                hn = input.GetTriNormal(tid);
                return hn.LengthSquared > 0;
            };

            DualContouring MakeDC(bool parallel) => new DualContouring() {
                Implicit = new Fn { F = fwn },
                IsoValue = 0.5,
                InsideIsLess = false,
                Bounds = padded,
                CellSize = cell,
                HermiteF = hermite,
                ParallelCompute = parallel
            };

            var dcPar1 = MakeDC(true);
            dcPar1.Generate();
            Assert.Equal(0, dcPar1.SelfIntersectionsLeft);
            Assert.True(dcPar1.SelfIntersectionFree);
            Assert.True(dcPar1.Mesh.IsClosed());
            Assert.True(dcPar1.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(dcPar1.Mesh));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(dcPar1.Mesh));

            var dcPar2 = MakeDC(true);
            dcPar2.Generate();

            var dcSer = MakeDC(false);
            dcSer.Generate();

            // Reuse one DualContouring instance on the generate_uniform() path across two distinct fields:
            // first run on a box (with Simplify = false so generate_uniform() executes), then reconfigure to #2135 C's
            // winding field + HermiteF, call FindCrossings() + Generate(), and compare bit-for-bit against fresh dcPar1.
            var dcReused = new DualContouring() {
                Implicit = new Fn { F = p => Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) - 0.5 },
                InsideIsLess = true,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)),
                CellSize = 0.2,
                Simplify = false,
                ParallelCompute = true
            };
            dcReused.FindCrossings();
            dcReused.Generate();
            Assert.Equal(0, dcReused.SelfIntersectionsLeft);
            Assert.True(dcReused.SelfIntersectionFree);
            Assert.True(dcReused.Mesh.IsClosed());
            Assert.True(dcReused.Mesh.CheckValidity(false, FailMode.ReturnOnly));

            dcReused.Implicit = new Fn { F = fwn };
            dcReused.IsoValue = 0.5;
            dcReused.InsideIsLess = false;
            dcReused.Bounds = padded;
            dcReused.CellSize = cell;
            dcReused.HermiteF = hermite;
            dcReused.FindCrossings();
            dcReused.Generate();
            Assert.Equal(0, dcReused.SelfIntersectionsLeft);
            Assert.True(dcReused.SelfIntersectionFree);

            foreach (var other in new[] { dcPar2, dcSer, dcReused }) {
                Assert.Equal(dcPar1.Mesh.VertexCount, other.Mesh.VertexCount);
                Assert.Equal(dcPar1.Mesh.TriangleCount, other.Mesh.TriangleCount);
                Assert.Equal(
                    dcPar1.Mesh.TriangleIndices().Select(t => dcPar1.Mesh.GetTriangle(t)).ToArray(),
                    other.Mesh.TriangleIndices().Select(t => other.Mesh.GetTriangle(t)).ToArray());
                foreach (int v in dcPar1.Mesh.VertexIndices())
                    Assert.Equal(dcPar1.Mesh.GetVertex(v), other.Mesh.GetVertex(v));
            }
        }
    }
}
