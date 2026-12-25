using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Xunit;
using Modes = g3.MarchingCubes.RootfindingModes;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4071: MarchingCubes evaluated the field four times per grid point and searched each crossing four times. It keeps the values
    /// of the layers of grid points now; the mesh must not change.
    /// </summary>
    public class MarchingCubesLayerTests
    {
        // two overlapping balls, moved and scaled with s; counts the evaluations
        sealed class Balls : ImplicitFunction3d
        {
            readonly Similarity s;
            readonly Vector3d a, b;
            public long Calls;
            public Balls(Similarity s) { this.s = s; a = s.Apply(new Vector3d(-0.31, 0.11, 0.03)); b = s.Apply(new Vector3d(0.47, -0.07, 0.19)); }
            public double Value(ref Vector3d p)
            {
                Interlocked.Increment(ref Calls);
                return Math.Min(p.Distance(a) - 0.71 * s.Scale, p.Distance(b) - 0.53 * s.Scale);
            }
        }

        static MarchingCubes Mesher(Similarity s, Modes mode, bool parallel)
        {
            Vector3d center = s.Apply(Vector3d.Zero);
            return new MarchingCubes {
                Implicit = new Balls(s), RootMode = mode, ParallelCompute = parallel, CubeSize = 0.125 * s.Scale,
                Bounds = new AxisAlignedBox3d(center - new Vector3d(1.25, 1, 0.9) * s.Scale, center + new Vector3d(1.2, 1, 1) * s.Scale)
            };
        }

        // keptValues: 0 the default, 1 none (each cell evaluates the field, the way it was)
        static DMesh3 Generate(MarchingCubes mc, long keptValues)
        {
            MarchingCubes.MaxKeptValuesForTests = keptValues;
            try { mc.Generate(); } finally { MarchingCubes.MaxKeptValuesForTests = 0; }
            return mc.Mesh;
        }

        static long GridPoints(MarchingCubes mc) => (mc.CellDimensions.x + 1L) * (mc.CellDimensions.y + 1L) * (mc.CellDimensions.z + 1L);

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void EachGridPoint_IsEvaluatedOnce(bool parallel)
        {
            MarchingCubes mc = Mesher(Similarity.Identity, Modes.SingleLerp, parallel);
            mc.Generate();
            Assert.True(mc.Mesh.IsClosed());
            Assert.Equal(GridPoints(mc), ((Balls)mc.Implicit).Calls);
        }

        [Theory]
        [InlineData(Modes.LerpSteps, false)]
        [InlineData(Modes.LerpSteps, true)]
        [InlineData(Modes.Bisection, false)]
        [InlineData(Modes.Bisection, true)]
        public void EachCrossing_IsSearchedOncePerSlab(Modes mode, bool parallel)
        {
            MarchingCubes mc = Mesher(Similarity.Identity, mode, parallel);
            mc.Generate();
            Assert.True(mc.Mesh.IsClosed());
            long search = ((Balls)mc.Implicit).Calls - GridPoints(mc);
            // (an edge between two slabs is searched for both; it was four searches per edge)
            Assert.InRange(search, mc.RootModeSteps * (long)mc.Mesh.VertexCount, mc.RootModeSteps * 2L * mc.Mesh.VertexCount);
        }

        // kept or not, serial or parallel, any number of layers at a time: the same vertices and triangles, ids included; the second run
        // on an instance too. The same bits for 2^k.
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void KeptValues_SameMesh(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (Modes mode in new[] { Modes.SingleLerp, Modes.LerpSteps, Modes.Bisection, Modes.LinearEdges }) {
                DMesh3 expected = Generate(Mesher(s, mode, false), 1);
                Assert.True(expected.TriangleCount > 500);
                Assert.True(expected.IsClosed());
                foreach (bool parallel in new[] { false, true }) {
                    MarchingCubes mc = Mesher(s, mode, parallel);
                    long layer = GridPoints(WithDimensions(mc)) / (mc.CellDimensions.z + 1);
                    foreach (long kept in new[] { 1, 2 * layer, 3 * layer, 0, 0 })
                        Assert.Equal("", Invariance.Difference(expected, Generate(mc, kept)));
                }
                if (s.IsExact) {
                    DMesh3 unit = Generate(Mesher(Similarity.Identity, mode, true), 0);
                    foreach (int vid in unit.VertexIndices())
                        unit.SetVertex(vid, s.Apply(unit.GetVertex(vid)));
                    Assert.Equal("", Invariance.Difference(unit, expected));
                }
            }
        }

        // a surface that leaves the grid on every side, with grid points exactly on the level
        [Fact]
        public void KeptValues_LevelAtGridPoints_OpenAtTheBounds_SameMesh()
        {
            for (int k = 0; k < 16; ++k) {
                var plane = new Plane { N = new Vector3d((k & 1) == 0 ? 1 : -1, (k & 2) == 0 ? 0.5 : -0.5, (k & 4) == 0 ? 1 : -1) };
                var mc = new MarchingCubes { Implicit = plane, ParallelCompute = k >= 8, CubeSize = 0.25, Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1) };
                DMesh3 expected = Generate(mc, 1);
                Assert.True(expected.TriangleCount > 50);
                Assert.False(expected.IsClosed());
                Assert.Equal("", Invariance.Difference(expected, Generate(mc, 0)));
            }
        }

        sealed class Plane : ImplicitFunction3d
        {
            public Vector3d N;
            public double Value(ref Vector3d p) => N.Dot(p);
        }

        static MarchingCubes WithDimensions(MarchingCubes mc)
        {
            mc.Generate();
            return mc;
        }

        // cancelled at any call of CancelF: only triangles of the full mesh, in its order
        [Theory]
        [InlineData(false, 0)]
        [InlineData(true, 0)]
        [InlineData(false, 1)]
        [InlineData(true, 1)]
        public void Cancelled_LeavesTheBeginningOfTheMesh(bool parallel, long keptValues)
        {
            MarchingCubes mc = Mesher(Similarity.Identity, Modes.SingleLerp, parallel);
            var calls = new int[1];
            mc.CancelF = () => { Interlocked.Increment(ref calls[0]); return false; };
            Generate(mc, keptValues);
            int all = calls[0];
            List<Vector3d> full = Corners(mc.Mesh);
            int partial = 0;
            for (int stop = 1; stop <= all; stop += 7) {
                calls[0] = 0;
                // (once only: a run that goes on after it works with values that were never evaluated)
                mc.CancelF = () => Interlocked.Increment(ref calls[0]) == stop;
                Generate(mc, keptValues);
                List<Vector3d> part = Corners(mc.Mesh);
                Assert.True(part.Count < full.Count || stop > all / 2);
                Assert.Equal(full.Take(part.Count), part);
                if (part.Count > 0 && part.Count < full.Count)
                    ++partial;
            }
            Assert.True(partial > 3);
        }

        // several rows fail at once in the parallel evaluation: the exception of the field, not an AggregateException
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void LinearEdges_FieldThrows_ItsException(bool parallel)
        {
            MarchingCubes mc = Mesher(Similarity.Identity, Modes.LinearEdges, parallel);
            for (int run = 0; run < 5; ++run) {
                mc.Implicit = new Throwing { Middle = mc.Bounds.Center.z };
                Assert.Throws<ArgumentException>(() => mc.Generate());
            }
        }

        sealed class Throwing : ImplicitFunction3d
        {
            public double Middle;
            int waiting;
            public double Value(ref Vector3d p)
            {
                if (p.z < Middle)
                    return 1;
                // (two threads throw together; one alone gives up waiting)
                Interlocked.Increment(ref waiting);
                SpinWait.SpinUntil(() => Volatile.Read(ref waiting) > 1, 50);
                throw new ArgumentException("outside the field");
            }
        }

        static List<Vector3d> Corners(DMesh3 mesh) =>
            mesh.TriangleIndices().SelectMany(t => { Index3i v = mesh.GetTriangle(t); return new[] { v.a, v.b, v.c }; }).Select(mesh.GetVertex).ToList();

        // not a number at a grid point outside the ball: the cells at an edge to it searched from opposite ends and did not meet
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void NaNAtAGridPoint_CellsMeet(bool parallel)
        {
            var mc = new MarchingCubes {
                Implicit = new BallWithNaN(), RootMode = Modes.Bisection, ParallelCompute = parallel, CubeSize = 0.25,
                Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.5)
            };
            mc.Generate();
            Assert.True(mc.Mesh.TriangleCount > 100);
            Assert.True(mc.Mesh.IsClosed());
        }

        sealed class BallWithNaN : ImplicitFunction3d
        {
            public double Value(ref Vector3d p) => p == new Vector3d(0, 0, 1) || p == new Vector3d(-1, 0, 0) ? double.NaN : p.Length - 0.9;
        }
    }
}
