using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Reducer with constraints (#4663): an edge is ranked by the point its collapse will use, the fixed vertex, not by the best point. Else an edge from a crease to
    /// a fixed vertex inside a flat face counts as free and pulls the crease into the face.
    /// </summary>
    public class ReducerPinnedOrderTests
    {
        // an L-shaped block whose faces are cut into cells of two triangles, turned
        static DMesh3 Block(int cells, bool turned = true)
        {
            var m = new DMesh3(false);
            var ids = new Dictionary<Vector3i, int>();
            Quaterniond turn = Quaterniond.AxisAngleD(new Vector3d(0.3, 0.5, 0.8).Normalized, turned ? 37 : 0);
            Func<Vector3i, bool> inside = c => c.x >= 0 && c.y >= 0 && c.z >= 0 && c.x < 2 * cells && c.y < 2 * cells && c.z < cells && (c.x < cells || c.y < cells);
            Func<Vector3i, int> vertex = p => {
                if (ids.TryGetValue(p, out int v) == false)
                    ids[p] = v = m.AppendVertex(turn * (new Vector3d(p.x, p.y, p.z) / cells));
                return v;
            };
            for (int x = 0; x < 2 * cells; ++x)
                for (int y = 0; y < 2 * cells; ++y)
                    for (int z = 0; z < cells; ++z) {
                        var c = new Vector3i(x, y, z);
                        if (inside(c) == false)
                            continue;
                        for (int axis = 0; axis < 3; ++axis)
                            for (int side = 0; side < 2; ++side) {
                                Vector3i next = c;
                                next[axis] += side == 0 ? -1 : 1;
                                if (inside(next))
                                    continue;
                                Vector3i u = Vector3i.Zero, w = Vector3i.Zero, o = c;
                                u[(axis + 1) % 3] = 1;
                                w[(axis + 2) % 3] = 1;
                                o[axis] += side;
                                int p0 = vertex(o), p1 = vertex(o + u), p2 = vertex(o + u + w), p3 = vertex(o + w);
                                bool first = (x + y + z) % 2 == 0;
                                foreach (Index3i t in first ? new[] { new Index3i(p0, p1, p2), new Index3i(p0, p2, p3) } : new[] { new Index3i(p0, p1, p3), new Index3i(p1, p2, p3) })
                                    Assert.True((side == 1 ? m.AppendTriangle(t) : m.AppendTriangle(new Index3i(t.a, t.c, t.b))) >= 0);
                            }
                    }
            Assert.True(m.IsClosed());
            return m;
        }

        static bool InsideFace(DMesh3 m, int v)
        {
            Vector3d[] n = m.VtxTrianglesItr(v).Select(m.GetTriNormal).ToArray();
            return n.All(x => x.Dot(n[0]) > 0.999);
        }

        // every 19th vertex inside a face, every 19th of all, or the border of a round patch
        static MeshConstraints Pins(DMesh3 m, string kind)
        {
            var cons = new MeshConstraints();
            if (kind == "patch") {
                Vector3d at = m.GetVertex(0);
                Func<int, bool> near = t => m.GetTriCentroid(t).Distance(at) < 0.8;
                foreach (int e in m.EdgeIndices()) {
                    Index2i t = m.GetEdgeT(e), v = m.GetEdgeV(e);
                    if (near(t.a) == near(t.b))
                        continue;
                    cons.SetOrUpdateEdgeConstraint(e, EdgeConstraint.FullyConstrained);
                    cons.SetOrUpdateVertexConstraint(v.a, VertexConstraint.Pinned);
                    cons.SetOrUpdateVertexConstraint(v.b, VertexConstraint.Pinned);
                }
            } else {
                foreach (int v in m.VertexIndices())
                    if (v % 19 == 7 && (kind == "all" || InsideFace(m, v)))
                        cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            }
            return cons;
        }

        static Reducer Reduce(DMesh3 m, MeshConstraints cons, double share, bool old = false)
        {
            var r = new Reducer(m) { CostConstrainedPoint = !old, KeepShape = false };
            if (cons != null)
                r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount((int)(share * m.TriangleCount));
            return r;
        }

        static double Largest(DMesh3 a, DMesh3 b)
        {
            double size = a.GetBounds().DiagonalLength;
            var h = new MeshHausdorffDistance(a, b) { Tolerance = 1e-4 * size };
            h.Compute();
            return h.LowerBound / size;
        }

        [Theory]
        [InlineData("inside")]
        [InlineData("all")]
        [InlineData("patch")]
        public void FlatFacesWithFixedVertices_KeepTheShape(string kind)
        {
            DMesh3 m = Block(8);
            double worst = 0;
            foreach (double share in new[] { 0.9, 0.5, 0.2 }) {
                DMesh3 now = new DMesh3(m), old = new DMesh3(m);
                MeshConstraints cons = Pins(now, kind);
                int[] pinned = m.VertexIndices().Where(v => cons.GetVertexConstraint(v).Fixed).ToArray();
                Assert.True(pinned.Length > 10);
                Reducer r = Reduce(now, cons, share);
                Assert.True(r.TargetReached && now.IsClosed() && now.CheckValidity(false, FailMode.ReturnOnly));
                Assert.All(pinned, v => Assert.True(now.IsVertex(v) && now.GetVertex(v) == m.GetVertex(v)));
                Assert.True(Largest(m, now) < 1e-6 && Math.Abs(MeshMeasurements.VolumeArea(now, now.TriangleIndices(), now.GetVertex).x - 3) < 1e-6, $"{share}: {Largest(m, now)}");
                Reduce(old, Pins(old, kind), share, true);
                worst = Math.Max(worst, Largest(m, old));
            }
            Assert.True(worst > 0.01, "the old rule has to show the fault");
        }

        [Fact]
        public void WithoutFixedVertices_NothingChanges()
        {
            foreach (DMesh3 m in new[] { Block(6), new Sphere3Generator_NormalizedCube { EdgeVertices = 16 }.Generate().MakeDMesh() })
                foreach (MeshConstraints cons in new[] { null, new MeshConstraints() }) {
                    DMesh3 now = new DMesh3(m), old = new DMesh3(m);
                    Reduce(now, cons, 0.2);
                    Reduce(old, cons, 0.2, true);
                    Assert.Equal("", Invariance.Difference(old, now));
                }
        }

        // the cuts that PartitionedReducer holds are its own: it keeps the old rule, so its results stay as they were
        [Fact]
        public void PartitionedReducer_KeepsItsResults()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 24 }.Generate().MakeDMesh();
            Func<Action<Reducer>, DMesh3> reduce = configure => {
                var p = new PartitionedReducer { MinTriangles = 1000, Configure = configure };
                DMesh3 r = p.Reduce(m, 1e-4);
                Assert.True(p.UsedPartition);
                return r;
            };
            DMesh3 plain = reduce(null);
            Assert.Equal("", Invariance.Difference(plain, reduce(r => r.CostConstrainedPoint = false)));
            Assert.NotEqual("", Invariance.Difference(plain, reduce(r => r.CostConstrainedPoint = true)));      // (the input can tell the two apart)
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Block(6), reference = new DMesh3(m), moved = Invariance.Transformed(m, s), input = new DMesh3(moved);
            Reduce(reference, Pins(reference, "all"), 0.3);
            Reducer r = Reduce(moved, Pins(m, "all"), 0.3);
            Assert.True(r.TargetReached && Largest(input, moved) < 1e-6, $"{Largest(input, moved)}");
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                Assert.Equal("", Invariance.Difference(reference, Invariance.MappedBack(moved, s)));
        }

        [Fact]
        public void SecondReductionAndSecondRun_GiveTheSame()
        {
            DMesh3 m = Block(6), a = new DMesh3(m), b = new DMesh3(m);
            Reducer ra = Reduce(a, Pins(m, "all"), 0.6), rb = Reduce(b, Pins(m, "all"), 0.6);
            ra.ReduceToTriangleCount(m.TriangleCount / 5);
            rb.ReduceToTriangleCount(m.TriangleCount / 5);
            Assert.Equal("", Invariance.Difference(a, b));
            Assert.True(Largest(m, a) < 1e-6);
        }

        class Shifted : IProjectionTarget
        {
            public Func<Vector3d, Vector3d> F;
            public int Calls;
            public Vector3d Project(Vector3d p, int identifier = -1) { ++Calls; return F(p); }
        }

        // a vertex on a target is kept where it is when its neighbour has none, like a fixed one
        [Fact]
        public void VertexOnATarget_CountsLikeAFixedOne()
        {
            DMesh3 m = Block(8), now = new DMesh3(m), old = new DMesh3(m);
            Func<MeshConstraints> targets = () => {
                var cons = new MeshConstraints();
                foreach (int v in m.VertexIndices())
                    if (v % 19 == 7 && InsideFace(m, v))
                        cons.SetOrUpdateVertexConstraint(v, new VertexConstraint(new Shifted { F = p => p }));
                return cons;
            };
            Reduce(now, targets(), 0.3);
            Reduce(old, targets(), 0.3, true);
            Assert.True(Largest(m, now) < 1e-6 && Largest(m, old) > 0.01, $"{Largest(m, now)} {Largest(m, old)}");
        }

        // both ends on one target: the edge costs what the point on the target costs, so a line that would be pulled off the face stays
        [Fact]
        public void EdgeOnATarget_IsRankedByThePointOnIt()
        {
            DMesh3 m = Block(8, false), now = new DMesh3(m), old = new DMesh3(m);
            Func<MeshConstraints> line = () => {
                var cons = new MeshConstraints();
                var target = new Shifted { F = p => new Vector3d(p.x, p.y, 1.1) };       // (above the top face)
                foreach (int e in m.EdgeIndices()) {
                    Index2i v = m.GetEdgeV(e);
                    if (new[] { v.a, v.b }.All(x => m.GetVertex(x).y == 0.5 && m.GetVertex(x).z == 1 && m.GetVertex(x).x > 0 && m.GetVertex(x).x < 2)) {
                        cons.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip, target));
                        cons.SetOrUpdateVertexConstraint(v.a, new VertexConstraint(target));
                        cons.SetOrUpdateVertexConstraint(v.b, new VertexConstraint(target));
                    }
                }
                return cons;
            };
            Reduce(now, line(), 0.3);
            Reduce(old, line(), 0.3, true);
            Assert.True(Largest(m, now) < 1e-6 && Largest(m, old) > 0.01, $"{Largest(m, now)} {Largest(m, old)}");
        }

        // records what it is asked, and its answer depends a little on the last one
        class Remembering : IProjectionTarget
        {
            public readonly List<Vector3d> Asked = new List<Vector3d>();
            public readonly HashSet<int> Threads = new HashSet<int>();
            Vector3d last;
            public Vector3d Project(Vector3d p, int identifier = -1)
            {
                lock (Asked) {
                    Asked.Add(p);
                    Threads.Add(Environment.CurrentManagedThreadId);
                    last = p.Normalized * (1 + 1e-3 * last.x);
                    return last;
                }
            }
        }

        // the caller's target is asked on the caller's thread and in one order, also while the queue is filled in parallel, and for the best point, not the middle of the edge
        [Fact]
        public void Target_IsAskedInOrderOnTheCallersThread_ForTheBestPoint()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 20 }.Generate().MakeDMesh();
            // (edges on the target that share no triangle, else none of them could collapse)
            var used = new HashSet<int>();
            var line = new List<int>();
            foreach (int e in m.EdgeIndices()) {
                Index2i v = m.GetEdgeV(e);
                int[] around = new[] { v.a, v.b }.Concat(m.VtxVerticesItr(v.a)).Concat(m.VtxVerticesItr(v.b)).ToArray();
                if (around.Any(used.Contains))
                    continue;
                used.UnionWith(around);
                line.Add(e);
            }
            Assert.True(line.Count > 50);
            Func<DMesh3, Remembering> run = c => {
                var target = new Remembering();
                var cons = new MeshConstraints();
                foreach (int e in line) {
                    Index2i v = m.GetEdgeV(e);
                    cons.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip, target));
                    cons.SetOrUpdateVertexConstraint(v.a, new VertexConstraint(target));
                    cons.SetOrUpdateVertexConstraint(v.b, new VertexConstraint(target));
                }
                long before = gParallel.SmallLoopBudgetTicksOnThisThread;
                gParallel.SmallLoopBudgetTicksOnThisThread = -1;        // (the parallel path)
                try {
                    var r = new Reducer(c);
                    r.SetExternalConstraints(cons);
                    r.ReduceToTriangleCount(m.TriangleCount / 3);
                } finally {
                    gParallel.SmallLoopBudgetTicksOnThisThread = before;
                }
                Assert.Equal(new[] { Environment.CurrentManagedThreadId }, target.Threads);
                return target;
            };
            DMesh3 first = new DMesh3(m);
            Remembering asked = run(first);
            Assert.True(line.Count(first.IsEdge) < line.Count, "no edge on the target was collapsed");
            for (int i = 0; i < line.Count; ++i) {
                Vector3d middle = m.GetEdgePoint(line[i], 0.5), p = asked.Asked[i];
                Assert.True(p.Distance(middle) < 0.05 && p.Length > middle.Length + 1e-4, $"{i}: {p} at the edge around {middle}");
            }
            for (int k = 0; k < 3; ++k) {
                DMesh3 again = new DMesh3(m);
                run(again);
                Assert.Equal("", Invariance.Difference(first, again));
            }
        }
    }
}
