using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4201: the run that collapses sub-resolution edges refused an input itself where the collapse left a short edge (three close points in a row) or flattened a long triangle beside the edge
    public class MeshMiteredOffsetNeedleEndTests
    {
        static void AssertClean(MeshMiteredOffset op, DMesh3 input, double d, string at)
        {
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, at + ": " + op.Status + " " + op.Error);
            Assert.True(op.Result.IsClosed(), at);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            var tree = new DMeshAABBTree3(input, true);
            foreach (int v in op.Result.VertexIndices()) {
                tree.FindNearestTriangle(op.Result.GetVertex(v), out double distSq);
                Assert.True(distSq >= 0.9025 * d * d, at + ": vertex " + v);
            }
        }

        // a cube sphere where an edge is split on its line and the edge at the new vertex flipped, so that a triangle without height lies beside it, and one end of that triangle is
        // doubled 5e-9 away: the triangle has the short edge as its height, and lies flat once its end moves back
        static DMesh3 FlatTriangleBesideANeedle(int seed)
        {
            var rng = new Random(seed);
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 3 }.Generate().MakeDMesh();
            int e = m.EdgeIndices().ElementAt(rng.Next(m.EdgeCount));
            int end = m.GetEdgeV(e).a;
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo middle, 0.2 + 0.6 * rng.NextDouble()));
            Assert.Equal(MeshResult.Ok, m.FlipEdge(middle.eNewCN, out _));
            Assert.Equal(MeshResult.Ok, m.SplitEdge(m.FindEdge(end, middle.vNew), out DMesh3.EdgeSplitInfo needle, 1e-3));
            var dir = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
            m.SetVertex(needle.vNew, m.GetVertex(end) + 5e-9 * dir);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            return m;
        }

        [Theory]
        [InlineData(MeshMiteredOffset.OffsetModes.Inward)]
        [InlineData(MeshMiteredOffset.OffsetModes.DoubleSided)]
        public void FlatTriangleBesideANeedle_KeepsTheOtherEnd(MeshMiteredOffset.OffsetModes mode)
        {
            const double d = 0.05;
            DMesh3 m = FlatTriangleBesideANeedle(240);
            var op = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = d };
            op.Compute();
            AssertClean(op, m, d, mode.ToString());
            Assert.Equal(1, op.NeedleRuns);
            // the offset of the sphere without the needle has the same volume
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 3 }.Generate().MakeDMesh();
            var plain = new MeshMiteredOffset { Mesh = sphere, Mode = mode, Distance = d };
            Assert.True(plain.Compute(), plain.Error);
            double expected = MeshMeasurements.VolumeArea(plain.Result, plain.Result.TriangleIndices(), plain.Result.GetVertex).x;
            double volume = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
            Assert.InRange(volume / expected, 1 - 2e-3, 1 + 2e-3);
            // reuse: the same instance again, then an input without a needle
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            op.Mesh = sphere;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.NeedleRuns);
        }

        [Fact]
        public void FlatTriangleBesideANeedle_Similarities()
        {
            DMesh3 m = FlatTriangleBesideANeedle(240);
            var reference = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05 };
            Assert.True(reference.Compute(), reference.Error);
            int checkedFrames = 0;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 framed = Invariance.Transformed(m, s);
                // (the translated frames round the needle of 5e-9 to their ulp: where that leaves no clean solid there is nothing to offset)
                if (MeshRobustRepair.NotCleanReason(framed) != "") continue;
                checkedFrames++;
                double d = s.ApplyLength(0.05);
                var op = new MeshMiteredOffset { Mesh = framed, Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = d };
                op.Compute();
                AssertClean(op, framed, d, s.Name);
                if (s.IsExact && s.Scale != 1 && !s.IsRotated && s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
            Assert.True(checkedFrames >= Similarity.All().Count() - 3, "frames checked: " + checkedFrames);
        }

        // a turned box of side 2 with three more points in a row beside one end of an edge, each about 5e-9 from the one before
        static DMesh3 RowOfClosePoints(int seed, bool withRow = true)
        {
            var rng = new Random(seed);
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            var axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
            MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(axis, 360 * rng.NextDouble()));
            if (!withRow) return m;
            int e = m.EdgeIndices().ElementAt(rng.Next(m.EdgeCount));
            int last = m.GetEdgeV(e).a, far = m.GetEdgeV(e).b;
            var row = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
            for (int i = 0; i < 3; ++i) {
                Assert.Equal(MeshResult.Ok, m.SplitEdge(m.FindEdge(last, far), out DMesh3.EdgeSplitInfo split, 1e-3));
                var dir = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
                m.SetVertex(split.vNew, m.GetVertex(last) + 5e-9 * (row + 0.4 * dir));
                last = split.vNew;
            }
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            return m;
        }

        [Theory]
        [InlineData(177)]
        [InlineData(884)]
        [InlineData(1089)]
        public void RowOfClosePoints_IsMergedCompletely(int seed)
        {
            DMesh3 m = RowOfClosePoints(seed);
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1 };
            op.Compute();
            AssertClean(op, m, 0.1, "seed " + seed);
            Assert.Equal(1, op.NeedleRuns);
            // the mitered offset of the box is the box of side 2.2
            double volume = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
            Assert.InRange(volume / (2.2 * 2.2 * 2.2), 1 - 1e-6, 1 + 1e-6);
            // reuse: the same instance again, then the box without the row
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            op.Mesh = RowOfClosePoints(seed, withRow: false);
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(0, op.NeedleRuns);
        }

        [Fact]
        public void RowOfClosePoints_Similarities()
        {
            DMesh3 m = RowOfClosePoints(177);
            var reference = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1 };
            Assert.True(reference.Compute(), reference.Error);
            int checkedFrames = 0;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 framed = Invariance.Transformed(m, s);
                if (MeshRobustRepair.NotCleanReason(framed) != "") continue;     // (as above)
                checkedFrames++;
                double d = s.ApplyLength(0.1);
                var op = new MeshMiteredOffset { Mesh = framed, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d };
                op.Compute();
                AssertClean(op, framed, d, s.Name);
                if (s.IsExact && s.Scale != 1 && !s.IsRotated && s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
            }
            Assert.True(checkedFrames >= Similarity.All().Count() - 3, "frames checked: " + checkedFrames);
        }
    }
}
