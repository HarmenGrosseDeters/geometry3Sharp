using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2363: an input with sub-resolution edges whose slivers fold back was refused with a vertex distance below 0.9 d; a refused
    // input now runs once more with those edges collapsed.
    public class MeshMiteredOffsetNeedleEdgeTests
    {
        // a cube sphere in which one edge is split next to its end and the new vertex pushed sideways by about 2e-9, so that the two new
        // slivers can fold back (seeds 231 and 288 are refused without the collapse)
        static DMesh3 FoldedNeedleSphere(int seed)
        {
            var rng = new Random(seed);
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 }.Generate().MakeDMesh();
            int e = m.EdgeIndices().ElementAt(rng.Next(m.EdgeCount));
            Index2i ev = m.GetEdgeV(e);
            Vector3d a = m.GetVertex(ev.a), b = m.GetVertex(ev.b);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo info, 1e-3));
            var dir = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
            m.SetVertex(info.vNew, a + 1.5e-9 * (b - a).Normalized + 2.25e-9 * dir);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            return m;
        }

        static MeshMiteredOffset Run(DMesh3 m, double d)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d };
            op.Compute();
            return op;
        }

        static void AssertCleanOffset(MeshMiteredOffset op, DMesh3 input, double d, string at)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, at + ": " + op.Status + " " + op.Error);
            Assert.True(op.Result.IsClosed(), at);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            var tree = new DMeshAABBTree3(input, true);
            foreach (int v in op.Result.VertexIndices()) {
                tree.FindNearestTriangle(op.Result.GetVertex(v), out double distSq);
                Assert.True(distSq >= 0.81 * d * d, at + ": vertex " + v);
            }
        }

        [Theory]
        [InlineData(231)]
        [InlineData(288)]
        public void FoldedNeedle_IsOffsetByTheCollapseRun(int seed)
        {
            DMesh3 m = FoldedNeedleSphere(seed);
            var op = Run(m, 0.03);
            AssertCleanOffset(op, m, 0.03, "seed " + seed);
            Assert.Equal(1, op.NeedleRuns);
        }

        [Fact]
        public void FoldedNeedle_Similarities_AndReuse()
        {
            DMesh3 m = FoldedNeedleSphere(231);
            var reference = Run(m, 0.03);
            AssertCleanOffset(reference, m, 0.03, "reference");
            int checkedFrames = 0;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 framed = Invariance.Transformed(m, s);
                double d = s.ApplyLength(0.03);
                // (the translated frames round the needle of 2e-9 to their ulp: where that leaves no clean solid there is nothing to offset)
                if (MeshRobustRepair.NotCleanReason(framed) != "") continue;
                checkedFrames++;
                var op = Run(framed, d);
                AssertCleanOffset(op, framed, d, s.Name);
                if (s.IsExact && s.Scale != 1 && !s.IsRotated && s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
            Assert.True(checkedFrames >= Similarity.All().Count() - 3, "frames checked: " + checkedFrames);
            // reuse: the same input again gives the same result, and a plain input afterwards does not run the collapse
            var instance = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.03 };
            Assert.True(instance.Compute(), instance.Error);
            Assert.True(instance.Compute(), instance.Error);
            Assert.Equal("", Invariance.Difference(reference.Result, instance.Result));
            instance.Mesh = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 }.Generate().MakeDMesh();
            Assert.True(instance.Compute(), instance.Error);
            Assert.Equal(0, instance.NeedleRuns);
        }

        // short edges in an input that the first run offsets: no second run
        [Fact]
        public void ShortEdges_WithoutRefusal_DoNotRunTheCollapse()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            int e = m.EdgeIndices().First();
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out _, 1e-9));
            var op = Run(m, 0.1);
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal(0, op.NeedleRuns);
        }

        // a thin blade stays refused after the collapse run, with the refusal of the first run
        [Fact]
        public void CollapseRunThatRefuses_KeepsTheFirstError()
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(-1, 0, 0)), b = m.AppendVertex(new Vector3d(1.3, 0, 0));
            int c = m.AppendVertex(new Vector3d(0.2, 1.1, 0)), c2 = m.AppendVertex(new Vector3d(0.3, 1.0, -1e-6));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(b, a, c2);
            m.AppendTriangle(a, c, c2);
            m.AppendTriangle(c, b, c2);
            var plain = Run(m, 0.05);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, plain.Status);
            Assert.Equal(0, plain.NeedleRuns);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(m.FindEdge(a, b), out _, 1e-9));
            var op = Run(m, 0.05);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
            Assert.Equal(1, op.NeedleRuns);
            Assert.Equal(plain.Error, op.Error);
            Assert.Null(op.Result);
        }

        // a collapse run that fails another way leaves the refusal of the first run, and a cancellation in it is reported as such
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CollapseRunThatFailsAnotherWay(bool cancel)
        {
            var source = new System.Threading.CancellationTokenSource();
            var op = new MeshMiteredOffset {
                Mesh = FoldedNeedleSphere(231), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.03, Cancellation = source.Token
            };
            int calls = 0;
            op.VerifyHook = (result, input, d) => {
                if (++calls == 1) return;
                if (cancel) source.Cancel();
                else result.SetVertex(result.VertexIndices().First(), input.GetVertex(input.VertexIndices().First()));
            };
            Assert.False(op.Compute());
            Assert.Equal(2, calls);
            Assert.Null(op.Result);
            if (cancel) {
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);
            } else {
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
                Assert.Contains("0.1695*d", op.Error);
            }
        }

        [Fact]
        public void CollapseShortEdges_MovesOnlyToAnUnmovedNeighbour()
        {
            // 0 - 1 - 2 are a chain of short edges: 1 moves to 0, 2 stays (its short neighbour has moved)
            var verts = new[] { new Vector3d(0, 0, 0), new Vector3d(0.9, 0, 0), new Vector3d(1.8, 0, 0), new Vector3d(0, 5, 0) };
            var tris = new List<Index3i> { new Index3i(0, 1, 3), new Index3i(1, 2, 3) };
            List<Index3i> collapsed = MeshMiteredOffset.collapse_short_edges(verts, tris, 1.0);
            Assert.Equal(new[] { new Index3i(0, 2, 3) }, collapsed);
            Assert.Null(MeshMiteredOffset.collapse_short_edges(verts, tris, 0.8));
        }
    }
}
