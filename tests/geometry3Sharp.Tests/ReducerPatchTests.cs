using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Reducer.PatchMode: the reduction in patches on all cores, against the one on one core </summary>
    public class ReducerPatchTests
    {
        const int Patch = 1500;         // (small patches, so that small meshes have many)

        static DMesh3 Bumpy(int n = 40)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = n, Radius = 10 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p * (1 + 0.04 * PortableMath.Sin(0.9 * p.x) * PortableMath.Cos(0.7 * p.y) + 0.02 * PortableMath.Sin(1.7 * p.z + p.x)));
            }
            return m;
        }

        // a wavy sheet with a hole, two groups, open borders
        static DMesh3 Sheet(int n = 90)
        {
            DMesh3 m = DMesh3.WithoutNormals();
            m.EnableTriangleGroups();
            for (int y = 0; y <= n; ++y)
                for (int x = 0; x <= n; ++x)
                    m.AppendVertex(new Vector3d(x, y, 1.5 * PortableMath.Sin(0.13 * x) * PortableMath.Cos(0.17 * y)));
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    if (Math.Abs(x - n / 2) < 6 && Math.Abs(y - n / 3) < 5) continue;
                    int a = y * (n + 1) + x, g = x < n / 2 ? 1 : 2;
                    m.AppendTriangle(a, a + 1, a + n + 2, g);
                    m.AppendTriangle(a, a + n + 2, a + n + 1, g);
                }
            var compact = new DMesh3(m, true);
            for (int v = compact.MaxVertexID - 1; v >= 0; --v)
                if (compact.IsVertex(v) && compact.GetVtxEdgeCount(v) == 0) compact.RemoveVertex(v);
            return new DMesh3(compact, true);
        }

        static Reducer Make(DMesh3 m, ReducerPatchMode mode = ReducerPatchMode.On)
        {
            return new Reducer(m) { PatchMode = mode, PatchTriangles = Patch };
        }

        static DMesh3 Reduced(DMesh3 m, int count, Action<Reducer> set = null, ReducerPatchStatus expected = ReducerPatchStatus.Used)
        {
            var c = new DMesh3(m);
            Reducer r = Make(c);
            set?.Invoke(r);
            r.ReduceToTriangleCount(count);
            Assert.Equal(expected, r.PatchStatus);
            Assert.Equal("", r.PatchesNotUsedBecause);
            return c;
        }

        static DMesh3 OnOneCore(DMesh3 m, int count, Action<Reducer> set = null)
        {
            var c = new DMesh3(m);
            var r = new Reducer(c);
            set?.Invoke(r);
            r.ReduceToTriangleCount(count);
            return c;
        }

        // ids, positions and triangles, bit for bit
        static void AssertSame(DMesh3 a, DMesh3 b, double scale = 1)
        {
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertex(v) * scale, b.GetVertex(v));
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
        }

        static bool Same(DMesh3 a, DMesh3 b)
        {
            return a.VertexCount == b.VertexCount && a.TriangleIndices().SequenceEqual(b.TriangleIndices()) && a.VertexIndices().SequenceEqual(b.VertexIndices())
                && a.VertexIndices().All(v => a.GetVertex(v) == b.GetVertex(v));
        }

        [Theory]
        [InlineData(0.5, false)]
        [InlineData(0.1, false)]
        [InlineData(0.3, true)]
        public void SameResultWithAnyNumberOfThreadsAndInAnyOrder(double share, bool guard)
        {
            DMesh3 m = Bumpy();
            int count = (int)(m.TriangleCount * share);
            Action<Reducer> set = r => r.PreventSelfIntersections = guard;
            DMesh3 first = Reduced(m, count, set);
            try {
                foreach (int threads in new[] { 1, 2, 4, 8, 0, 0 }) {
                    gParallel.MaxThreadsOnThisThread = threads;
                    AssertSame(first, Reduced(m, count, set));
                }
                gParallel.MaxThreadsOnThisThread = 0;
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 11 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    AssertSame(first, Reduced(m, count, set));
                }
            } finally { gParallel.MaxThreadsOnThisThread = 0; gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(0.2)]
        [InlineData(0.07)]
        public void CountShapeAndTopologyAreThoseOfOneCore(double share)
        {
            DMesh3 m = Bumpy();
            int count = (int)(m.TriangleCount * share);
            DMesh3 one = OnOneCore(m, count), patches = Reduced(m, count);
            Assert.False(Same(one, patches));           // (else the patches did nothing)
            Assert.Equal(one.TriangleCount, patches.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(patches));
            Assert.True(patches.CheckValidity(eFailMode: FailMode.ReturnOnly));
            MeshFidelityMetrics a = Fidelity(m, one), b = Fidelity(m, patches);
            Assert.True(Mean(b) <= 1.05 * Mean(a), $"mean {Mean(b)} against {Mean(a)}");
            Assert.True(Largest(b) <= 1.5 * Largest(a), $"largest {Largest(b)} against {Largest(a)}");
        }

        static MeshFidelityMetrics Fidelity(DMesh3 m, DMesh3 r)
        {
            var f = new MeshFidelityMetrics(m, r) { SurfaceSamples = 10000, EdgeSamples = 2000, VolumeSamples = 0, Curvature = false, OuterSurface = false };
            f.Compute();
            return f;
        }
        static double Mean(MeshFidelityMetrics f) { return Math.Max(f.DistanceMeshToReference, f.DistanceReferenceToMesh); }
        static double Largest(MeshFidelityMetrics f) { return Math.Max(f.MaxDistanceMeshToReference, f.MaxDistanceReferenceToMesh); }

        [Theory]
        [InlineData(0.4)]
        [InlineData(0.1)]
        public void TheBordersOfThePatchesDoNotShow(double share)
        {
            // as many triangles near the borders as after the reduction on one core (dense borders would show as lines)
            DMesh3 m = Bumpy(60);
            int count = (int)(m.TriangleCount * share);
            var borders = new List<Vector3d>();
            DMesh3 patches = Reduced(m, count, r => r.BorderPositions = borders), one = OnOneCore(m, count);
            double radius = Math.Sqrt(MeshMeasurements.AreaT(m, m.TriangleIndices()) / count);
            var grid = new PointHashGrid3d<int>(radius, -1);
            for (int i = 0; i < borders.Count; ++i) grid.InsertPoint(i, borders[i]);
            int near(DMesh3 x) => x.TriangleIndices().Count(t => { Vector3d c = x.GetTriCentroid(t); return grid.FindNearestInRadius(c, radius, i => c.Distance(borders[i])).Key != -1; });
            int a = near(one), b = near(patches);
            Assert.InRange(a, count / 10, count * 9 / 10);
            Assert.InRange(b / (double)a, 0.95, 1.06);
        }

        [Fact]
        public void IdsGroupsAndOpenBordersAreKept()
        {
            DMesh3 m = Sheet();
            int count = m.TriangleCount / 5;
            DMesh3 r = Reduced(m, count), one = OnOneCore(m, count);
            Assert.InRange(r.TriangleCount, count - 1, count);
            foreach (int t in r.TriangleIndices()) Assert.Equal(m.GetTriangleGroup(t), r.GetTriangleGroup(t));
            // the border of the sheet and of its hole: two loops through vertices that stayed where they were
            var loops = new MeshBoundaryLoops(r);
            Assert.Equal(2, loops.Count);
            foreach (EdgeLoop loop in loops)
                foreach (int v in loop.Vertices) Assert.Equal(m.GetVertex(v), r.GetVertex(v));
            Assert.Equal(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y, MeshMeasurements.VolumeArea(r, r.TriangleIndices(), r.GetVertex).y, 0);
            foreach (EdgeLoop loop in loops) {
                AxisAlignedBox3d b = loop.GetBounds();
                Assert.Contains(new MeshBoundaryLoops(m), l => l.GetBounds().Min.xy == b.Min.xy && l.GetBounds().Max.xy == b.Max.xy);
            }
        }

        sealed class AskedTarget : IProjectionTarget
        {
            public readonly HashSet<int> Asked = new HashSet<int>();
            public Vector3d Project(Vector3d p, int identifier = -1) { lock (Asked) Asked.Add(identifier); return new Vector3d(p.x, p.y, 0.25); }
        }

        [Fact]
        public void ConstraintsHoldAndTheirTargetsAreAskedWithTheMeshsOwnIds()
        {
            DMesh3 m = Sheet();
            var target = new AskedTarget();
            var constraints = new MeshConstraints();
            var pinned = new List<int>(); var onTarget = new HashSet<int>();
            foreach (int v in m.VertexIndices()) {
                if (v % 97 == 5) { constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned); pinned.Add(v); }
                else if (m.GetVertex(v).x % 9 == 4 && !m.IsBoundaryVertex(v)) { constraints.SetOrUpdateVertexConstraint(v, new VertexConstraint(target)); onTarget.Add(v); }
            }
            // (lines on a target: their vertices and their edges)
            foreach (int e in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(e);
                if (onTarget.Contains(ev.a) && onTarget.Contains(ev.b)) constraints.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip, target));
                else if (e % 211 == 0) constraints.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoCollapse));
            }
            DMesh3 r = Reduced(m, m.TriangleCount / 3, x => x.SetExternalConstraints(constraints));
            foreach (int v in pinned) { Assert.True(r.IsVertex(v)); Assert.Equal(m.GetVertex(v), r.GetVertex(v)); }
            Assert.True(target.Asked.Count > 50, target.Asked.Count + " asked");     // (two neighbours on a line are joined on its target)
            Assert.Subset(onTarget, target.Asked);
            Assert.Contains(target.Asked, v => v > m.MaxVertexID / 2);
            // (constraints of edges and vertices that are gone are gone too)
            for (int v = 0; v < m.MaxVertexID; ++v)
                if (!r.IsVertex(v)) Assert.False(constraints.HasVertexConstraint(v));
            for (int e = 0; e < m.MaxEdgeID; ++e)
                if (!r.IsEdge(e)) Assert.False(constraints.HasEdgeConstraint(e));
        }

        [Fact]
        public void ReduceToMaxQuadricErrorEndsWhereOneCoreDoes()
        {
            DMesh3 m = Bumpy();
            var a = new DMesh3(m); var b = new DMesh3(m);
            new Reducer(a).ReduceToMaxQuadricError(1e-3);
            Reducer r = Make(b);
            r.ReduceToMaxQuadricError(1e-3);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Assert.InRange(a.TriangleCount, m.TriangleCount / 20, m.TriangleCount * 3 / 4);
            Assert.InRange(b.TriangleCount / (double)a.TriangleCount, 0.97, 1.03);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
        }

        [Fact]
        public void PatchesThatCrossAreReducedAgainOnOneCore()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 4;
            DMesh3 one = OnOneCore(m, count, r => r.PreventSelfIntersections = true);
            // a vertex pushed through the other side, as if two patches had crossed
            DMesh3 r2 = Reduced(m, count, r => {
                r.PreventSelfIntersections = true;
                r.AfterPatches = x => { int v = x.VertexIndices().First(); x.SetVertex(v, -2 * x.GetVertex(v)); };
            }, ReducerPatchStatus.PatchesCrossed);
            AssertSame(one, r2);
        }

        [Fact]
        public void TheCheckAfterwardsRepeatsWithTheGuardAsOnOneCore()
        {
            DMesh3 m = Bumpy();
            var c = new DMesh3(m);
            Reducer r = Make(c);
            bool pushed = false;
            r.AfterPatches = x => { if (pushed) return; pushed = true; int v = x.VertexIndices().First(); x.SetVertex(v, -2 * x.GetVertex(v)); };
            r.ReduceToTriangleCount(m.TriangleCount / 4);
            Assert.Equal(ReducerCheckStatus.Repeated, r.CheckStatus);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(c));
        }

        sealed class OwnReducer : Reducer { public OwnReducer(DMesh3 m) : base(m) { } }

        [Fact]
        public void WhatNeedsOneCoreRunsThereAndSaysWhy()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 2;
            void check(string why, Action<Reducer> set, Action<Reducer> run = null, Func<DMesh3, Reducer> make = null)
            {
                make = make ?? (x => new Reducer(x));
                run = run ?? (r => r.ReduceToTriangleCount(count));
                DMesh3 a = new DMesh3(m), b = new DMesh3(m);
                Reducer off = make(a), on = make(b);
                on.PatchMode = ReducerPatchMode.On; on.PatchTriangles = Patch;
                set(off); set(on);
                run(off); run(on);
                Assert.Equal(ReducerPatchStatus.NotUsed, off.PatchStatus);
                Assert.Equal(ReducerPatchStatus.NotSupported, on.PatchStatus);
                Assert.Equal(why, on.PatchesNotUsedBecause);
                AssertSame(a, b);
            }
            check("subclass", r => { }, make: x => new OwnReducer(x));
            check("ReduceToVertexCount", r => { }, r => r.ReduceToVertexCount(m.VertexCount / 2));
            check("ReduceToEdgeLength", r => { }, r => r.ReduceToEdgeLength(1));
            check("MaxDeviation", r => r.MaxDeviation = 0.5);
            check("PairCoincidentVertices", r => r.PairCoincidentVertices = true);
            var far = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 }.Generate().MakeDMesh();
            MeshTransforms.Translate(far, new Vector3d(40, 0, 0));
            check("KeepClearOf", r => r.KeepClearOf = new DMeshAABBTree3(far, true));
            MeshEditor.Append(m, far);
            check("PreventSelfIntersections on several parts", r => r.PreventSelfIntersections = true);
        }

        [Fact]
        public void OffIsTheDefaultAndAutomaticGoesByTheSizeOnly()
        {
            DMesh3 m = Bumpy();
            var c = new DMesh3(m);
            var r = new Reducer(c);
            Assert.Equal(ReducerPatchMode.Off, r.PatchMode);
            r.ReduceToTriangleCount(m.TriangleCount / 2);
            Assert.Equal(ReducerPatchStatus.NotUsed, r.PatchStatus);
            var d = new DMesh3(m);
            Reducer automatic = Make(d, ReducerPatchMode.Automatic);
            automatic.ReduceToTriangleCount(m.TriangleCount / 2);
            Assert.True(m.TriangleCount < Reducer.AutoPatchTriangles);
            Assert.Equal(ReducerPatchStatus.TooSmall, automatic.PatchStatus);
            AssertSame(c, d);
        }

        [Fact]
        public void AutomaticUsesPatchesFromItsSizeOn()
        {
            int n = 1;
            while (12 * n * n < Reducer.AutoPatchTriangles) ++n;
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = n + 1 }.Generate().MakeDMesh();
            Assert.True(m.TriangleCount >= Reducer.AutoPatchTriangles);
            var r = new Reducer(m) { PatchMode = ReducerPatchMode.Automatic, CheckSelfIntersections = false };
            r.ReduceToTriangleCount(m.TriangleCount * 9 / 10);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
        }

        [Fact]
        public void InvariantUnderSimilarities()
        {
            DMesh3 m = Bumpy();
            int count = m.TriangleCount / 6;
            DMesh3 reference = Reduced(m, count);
            double mean = Mean(Fidelity(m, reference));
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(m);
                foreach (int v in m.VertexIndices()) moved.SetVertex(v, s.Apply(m.GetVertex(v)));
                DMesh3 r = Reduced(moved, count);
                Assert.Equal(reference.TriangleCount, r.TriangleCount);
                if (s.IsExact) {
                    AssertSame(reference, r, s.Scale);
                    continue;
                }
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
                foreach (int v in r.VertexIndices()) r.SetVertex(v, s.Inverse(r.GetVertex(v)));
                Assert.InRange(Mean(Fidelity(m, r)), 0.9 * mean, 1.1 * mean);
            }
        }

        [Fact]
        public void ASecondReductionWithTheSameObjectIsThatOfANewOne()
        {
            DMesh3 m = Bumpy();
            var a = new DMesh3(m);
            Reducer r = Make(a);
            r.ReduceToTriangleCount(m.TriangleCount / 2);
            var b = new DMesh3(a);
            r.ReduceToTriangleCount(m.TriangleCount / 5);
            Assert.Equal(ReducerPatchStatus.Used, r.PatchStatus);
            Reducer fresh = Make(b);
            fresh.ReduceToTriangleCount(m.TriangleCount / 5);
            AssertSame(b, a);
            // nothing left to do: the status of the last call
            r.ReduceToTriangleCount(m.TriangleCount);
            Assert.Equal(ReducerPatchStatus.NotUsed, r.PatchStatus);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ACancelLeavesAValidMesh(bool guard)
        {
            DMesh3 m = Bumpy();
            int asked = 0;
            Reducer all = Make(new DMesh3(m));
            all.PreventSelfIntersections = guard;
            all.Progress = new ProgressCancel(() => { Interlocked.Increment(ref asked); return false; });
            all.ReduceToTriangleCount(m.TriangleCount / 10);
            Assert.True(asked > 30);
            for (int k = 1; k < 8; ++k) {
                var c = new DMesh3(m);
                int left = asked * k / 8;
                Reducer r = Make(c);
                r.PreventSelfIntersections = guard;
                r.Progress = new ProgressCancel(() => Interlocked.Decrement(ref left) < 0);
                r.ReduceToTriangleCount(m.TriangleCount / 10);
                Assert.True(c.CheckValidity(eFailMode: FailMode.ReturnOnly));
                Assert.True(c.IsClosed());
                Assert.InRange(c.TriangleCount, m.TriangleCount / 10, m.TriangleCount);
                if (guard) Assert.False(MeshRepairMetrics.HasSelfIntersections(c));
            }
        }

        [Fact]
        public void EverySettingReachesThePatches()
        {
            // public settings that a patch does not need: what the whole mesh does (once), what runs on one core, debugging
            var whole = new HashSet<string> { "PatchMode", "CheckSelfIntersections", "MaxDeviation", "MaxDeviationTwoSided", "MaxDeviationDepth", "FastCollapseEndpointFallback",
                "PairCoincidentVertices", "KeepClearOf", "MinComponentVolumeRelative", "PreserveBoundaryShape", "DebugEdges", "ENABLE_DEBUG_CHECKS", "ENABLE_PROFILING" };
            var from = new Reducer(new DMesh3()); var to = new Reducer(new DMesh3());
            object other(object x) => x is bool b ? !b : x is double d ? d + 0.125 : x is int i ? i + 1 : x is Enum e ? Enum.GetValues(e.GetType()).Cast<object>().First(o => !o.Equals(e)) : null;
            int seen = 0;
            foreach (MemberInfo f in typeof(Reducer).GetMembers(BindingFlags.Public | BindingFlags.Instance)) {
                var field = f as FieldInfo; var property = f as PropertyInfo;
                if (whole.Contains(f.Name) || (field == null && (property == null || property.GetSetMethod() == null)))
                    continue;
                object get(Reducer r) => field != null ? field.GetValue(r) : property.GetValue(r);
                object value = f.Name == "Progress" ? new ProgressCancel(() => false) : other(get(from));
                Assert.True(value != null, f.Name + ": is it a setting for the patches?");
                if (field != null) field.SetValue(from, value); else property.SetValue(from, value);
                value = get(from);
                Assert.False(Equals(value, get(to)), f.Name);
                from.CopySettingsTo(to);
                Assert.True(Equals(value, get(to)), f.Name + " does not reach the patches");
                ++seen;
            }
            Assert.True(seen >= 15);
        }
    }
}
