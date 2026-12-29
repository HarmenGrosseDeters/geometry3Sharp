using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit, determinism, and bit-identity tests for #4570 Cure 2 prototype switches:
    /// (a) StageIntersectWrites, (b) UseKeyIndexReadCache, (c) ScheduleHeaviestFirst.
    /// </summary>
    public class ExactArrangementCure2Tests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            return new TrivialBox3Generator {
                Box = new Box3d((lo + hi) * 0.5, (hi - lo) * 0.5)
            }.Generate().MakeDMesh();
        }

        static DMesh3 OpenPlate(double z, double lo, double hi)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(lo, lo, z));
            int v1 = m.AppendVertex(new Vector3d(hi, lo, z));
            int v2 = m.AppendVertex(new Vector3d(hi, hi, z));
            int v3 = m.AppendVertex(new Vector3d(lo, hi, z));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v2, v3);
            return m;
        }

        static DMesh3 Sphere(int n, Vector3d center, double radius)
        {
            var m = new Sphere3Generator_NormalizedCube {
                EdgeVertices = n,
                Radius = radius
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static void WithCure2(bool a, bool b, bool c, Action body, bool forceStage1t = false, bool forceLpt1t = false)
        {
            bool pa = ExactMeshArrangement.DefaultStageIntersectWrites;
            bool pb = ExactMeshArrangement.DefaultUseKeyIndexReadCache;
            bool pc = ExactMeshArrangement.DefaultScheduleHeaviestFirst;
            bool pf = ExactMeshArrangement.ForceStageIntersectOnSingleThread;
            bool pl = ExactMeshArrangement.ForceLptOnSingleThread;
            try {
                ExactMeshArrangement.DefaultStageIntersectWrites = a;
                ExactMeshArrangement.DefaultUseKeyIndexReadCache = b;
                ExactMeshArrangement.DefaultScheduleHeaviestFirst = c;
                ExactMeshArrangement.ForceStageIntersectOnSingleThread = forceStage1t;
                ExactMeshArrangement.ForceLptOnSingleThread = forceLpt1t;
                body();
            } finally {
                ExactMeshArrangement.DefaultStageIntersectWrites = pa;
                ExactMeshArrangement.DefaultUseKeyIndexReadCache = pb;
                ExactMeshArrangement.DefaultScheduleHeaviestFirst = pc;
                ExactMeshArrangement.ForceStageIntersectOnSingleThread = pf;
                ExactMeshArrangement.ForceLptOnSingleThread = pl;
            }
        }

        static readonly (bool a, bool b, bool c, string name)[] Configs = {
            (true, false, false, "a"),
            (false, true, false, "b"),
            (false, false, true, "c"),
            (true, true, true, "abc")
        };

        [Fact]
        public void OverlappingAndCoplanarBooleans_AreBitIdenticalAcrossAllCure2Parts()
        {
            var cases = new (string name, DMesh3 m1, DMesh3 m2, ExactMeshBoolean.Operations op)[] {
                ("spheres_union", Sphere(10, Vector3d.Zero, 1.0), Sphere(10, new Vector3d(0.6, 0.3, 0.2), 1.0), ExactMeshBoolean.Operations.Union),
                ("spheres_diff", Sphere(10, Vector3d.Zero, 1.0), Sphere(10, new Vector3d(0.6, 0.3, 0.2), 1.0), ExactMeshBoolean.Operations.Difference),
                ("coplanar_boxes", Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1)), Box(new Vector3d(0.5, 0.5, 0), new Vector3d(2.5, 1.5, 1)), ExactMeshBoolean.Operations.Union),
                ("subdivided_coplanar", new DMesh3(Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1))), new DMesh3(Box(new Vector3d(0.25, 0.25, 0), new Vector3d(1.75, 1.75, 1))), ExactMeshBoolean.Operations.Difference),
            };
            // Subdivide coplanar box to exercise large coplanar sets / CoplanarWalk.
            for (int k = 0; k < 2; ++k) {
                var rem = new Remesher(cases[3].m1);
                rem.SetTargetEdgeLength(0.4);
                rem.BasicRemeshPass();
            }

            foreach (var tc in cases) {
                DMesh3 baseline = null;
                int baseInter = 0, basePre = 0;
                WithCure2(false, false, false, () => {
                    var op = new ExactMeshBoolean(tc.m1, tc.m2, tc.op);
                    Assert.True(op.Compute(), $"{tc.name} baseline: {op.Error}");
                    baseline = op.Result;
                    baseInter = op.IntersectingPairs;
                    basePre = op.ArrangementPreDecidedPairs;
                });

                foreach (var cfg in Configs) {
                    WithCure2(cfg.a, cfg.b, cfg.c, () => {
                        var op = new ExactMeshBoolean(tc.m1, tc.m2, tc.op);
                        Assert.True(op.Compute(), $"{tc.name} {cfg.name}: {op.Error}");
                        string diff = Invariance.Difference(baseline, op.Result);
                        Assert.True(diff == "", $"{tc.name} {cfg.name}: {diff}");
                        Assert.Equal(baseInter, op.IntersectingPairs);
                        Assert.Equal(basePre, op.ArrangementPreDecidedPairs);
                    });
                }
            }
        }

        [Fact]
        public void OpenBoolean_Imprint_AndSweptVolume_AreBitIdenticalAcrossAllCure2Parts()
        {
            DMesh3 box = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 plate = OpenPlate(0.5, -0.5, 1.5);
            DMesh3 cutter = Box(new Vector3d(0.2, 0.2, -0.5), new Vector3d(0.8, 0.8, 0.5));
            DMesh3 tool = Sphere(5, Vector3d.Zero, 0.5);
            var path = new[] { Vector3d.Zero, new Vector3d(0.6, 0, 0), new Vector3d(0.6, 0.5, 0.3) };

            DMesh3 openBase = null, impBase = null, sweepBase = null;
            WithCure2(false, false, false, () => {
                var ob = new ExactMeshBoolean(box, plate, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
                Assert.True(ob.Compute(), ob.Error);
                openBase = ob.Result;

                var imp = new ExactMeshImprint { Target = box, Cutter = cutter };
                Assert.True(imp.Compute(), imp.Error);
                impBase = imp.Result;

                var sv = new ExactMeshSweptVolume(tool, path);
                Assert.True(sv.Compute(), sv.Error);
                sweepBase = sv.Result;
            });

            foreach (var cfg in Configs) {
                WithCure2(cfg.a, cfg.b, cfg.c, () => {
                    var ob = new ExactMeshBoolean(box, plate, ExactMeshBoolean.Operations.Union) { AllowOpenMeshes = true };
                    Assert.True(ob.Compute(), ob.Error);
                    Assert.Equal("", Invariance.Difference(openBase, ob.Result));

                    var imp = new ExactMeshImprint { Target = box, Cutter = cutter };
                    Assert.True(imp.Compute(), imp.Error);
                    Assert.Equal("", Invariance.Difference(impBase, imp.Result));

                    var sv = new ExactMeshSweptVolume(tool, path);
                    Assert.True(sv.Compute(), sv.Error);
                    Assert.Equal("", Invariance.Difference(sweepBase, sv.Result));
                });
            }
        }

        [Fact]
        public void SerialOrderAdversary_AndForceSingleThreadHooks_AreBitIdentical()
        {
            DMesh3 a = Sphere(8, Vector3d.Zero, 1.0);
            DMesh3 b = Sphere(8, new Vector3d(0.5, 0.4, 0.1), 1.0);
            DMesh3 c = Box(new Vector3d(-0.6, -0.4, -0.5), new Vector3d(0.8, 0.9, 0.7));

            DMesh3 baseline = null;
            WithCure2(false, false, false, () => {
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                Assert.True(op.Compute(), op.Error);
                baseline = op.Result;
            });

            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { 0, -1, 1, 2 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    WithCure2(true, true, true, () => {
                        var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                        Assert.True(op.Compute(), op.Error);
                        Assert.Equal("", Invariance.Difference(baseline, op.Result));
                    }, forceStage1t: true, forceLpt1t: true);

                    // Direct single-thread no-lock path (forceStage1t: false).
                    WithCure2(true, true, false, () => {
                        var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                        Assert.True(op.Compute(), op.Error);
                        Assert.Equal("", Invariance.Difference(baseline, op.Result));
                    }, forceStage1t: false, forceLpt1t: false);
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Three-mesh arrangement reuse + HashSalt + SingleShard with all Cure 2 switches enabled.
            WithCure2(true, true, true, () => {
                var arr = new ExactMeshArrangement(new List<DMesh3> { a, b, c }) {
                    HashSalt = 12345,
                    SingleShard = true,
                    SelfIntersections = true
                };
                arr.Compute();
                int pts = arr.PointCount, tris = arr.Output.Count, edges = arr.ConstraintEdges.Count;
                Assert.True(pts > 0 && tris > 0 && edges > 0);
                arr.Compute();
                Assert.Equal(pts, arr.PointCount);
                Assert.Equal(tris, arr.Output.Count);
                Assert.Equal(edges, arr.ConstraintEdges.Count);
            }, forceStage1t: true, forceLpt1t: true);
        }

        [Fact]
        public void KeyCache_HandlesHitMissOverwrite_AndClampPow2()
        {
            Assert.Equal(256, ExactMeshArrangement.KeyCache.ClampPow2(10, 256, 16384));
            Assert.Equal(512, ExactMeshArrangement.KeyCache.ClampPow2(300, 256, 16384));
            Assert.Equal(16384, ExactMeshArrangement.KeyCache.ClampPow2(100000, 256, 16384));

            var cache = new ExactMeshArrangement.KeyCache(16);
            var k1 = new ExactMeshArrangement.PointKey(ExactMeshArrangement.PointKind.EdgePlane, 10, 20, 0);
            var k2 = new ExactMeshArrangement.PointKey(ExactMeshArrangement.PointKind.EdgePlane, 11, 20, 0);
            Assert.False(cache.TryGet(in k1, 5, out _));
            cache.Put(in k1, 5, 0); // id == 0 must work (stored as IdPlusOne = 1)
            Assert.True(cache.TryGet(in k1, 5, out int id1));
            Assert.Equal(0, id1);
            // Same slot overwrite (hash 21 & 15 == 5):
            Assert.False(cache.TryGet(in k2, 21, out _));
            cache.Put(in k2, 21, 42);
            Assert.True(cache.TryGet(in k2, 21, out int id2));
            Assert.Equal(42, id2);
            Assert.False(cache.TryGet(in k1, 5, out _));
        }

        [Fact]
        public void ForRangeHeavyFirst_VisitsEveryIndexOnce_AndRethrowsSingleException()
        {
            foreach (var (count, heavy) in new[] { (0, 0), (1, 0), (1, 1), (7, 3), (200, 12), (500, 500), (500, 0) }) {
                var hits = new int[count];
                gParallel.ForRangeHeavyFirst(count, heavy, () => 0, (i, local) => {
                    System.Threading.Interlocked.Increment(ref hits[i]);
                });
                Assert.All(hits, h => Assert.Equal(1, h));

                Array.Clear(hits, 0, hits.Length);
                gParallel.ForRangeHeavyFirst(count, heavy, (i) => {
                    System.Threading.Interlocked.Increment(ref hits[i]);
                });
                Assert.All(hits, h => Assert.Equal(1, h));
            }

            Assert.Throws<InvalidOperationException>(() =>
                gParallel.ForRangeHeavyFirst(100, 5, (i) => {
                    if (i == 3) throw new InvalidOperationException("boom");
                }));
        }
    }
}
