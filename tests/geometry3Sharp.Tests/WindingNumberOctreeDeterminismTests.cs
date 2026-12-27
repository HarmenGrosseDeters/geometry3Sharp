using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// WindingNumberOctree with PropagateValues (#1878): a node's value is its own (rounded) winding number or a copy of a
    /// neighbour's, depending on which nodes were evaluated first. A small negative winding number rounded to -0, so the sign
    /// of zero followed the thread schedule. The node values at the corners of every surface cell are compared bit for bit
    /// over the serial path, the loop orders of the schedule adversary and repeated parallel builds.
    /// </summary>
    public class WindingNumberOctreeDeterminismTests
    {
        static readonly int[] Orders = { -1, 1, 2, 3 };

        static T Serial<T>(int order, Func<T> f)
        {
            bool serial = gParallel.SerialOnThisThread;
            int savedOrder = gParallel.SerialOrderOnThisThread;
            gParallel.SerialOnThisThread = true;
            gParallel.SerialOrderOnThisThread = order;
            try { return f(); }
            finally { gParallel.SerialOrderOnThisThread = savedOrder; gParallel.SerialOnThisThread = serial; }
        }

        // the parallel path needs a second core; without one the parallel runs prove nothing, so the test is skipped with a reason
        sealed class NeedsCoresFact : FactAttribute
        {
            public NeedsCoresFact() { if (Environment.ProcessorCount < 2) Skip = "the parallel path needs at least 2 processors"; }
        }

        static DMesh3 BumpySphere()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 12 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, p * (1 + 0.1 * Math.Sin(7 * p.x + 3 * p.y) * Math.Cos(5 * p.z)));
            }
            return m;
        }

        static readonly Vector3i[] Corners = Enumerable.Range(0, 8).Select(c => new Vector3i(c & 1, (c >> 1) & 1, (c >> 2) & 1)).ToArray();

        // the witness of the parallel path: RegionF records the threads that visit nodes. A pool thread joining the loop is a matter of
        // scheduling (a busy pool can leave all of a build to the caller), so the first visit of a child of the root, inside the parallel
        // loop over the root's children, waits until a second thread has visited a node: the loop's helper takes the other children
        // meanwhile. A serial loop has no helper: the wait runs out once (Timeout), and the witness counts one thread
        sealed class Witness
        {
            static readonly TimeSpan Timeout = TimeSpan.FromSeconds(4);
            readonly HashSet<int> threads = new HashSet<int>();
            readonly ManualResetEventSlim second = new ManualResetEventSlim(false);
            int rootSize;
            bool gaveUp;

            public int Threads { get { lock (threads) return threads.Count; } }

            public bool Region(Vector3i min, int size)
            {
                bool wait;
                lock (threads) {
                    threads.Add(Environment.CurrentManagedThreadId);
                    if (threads.Count > 1)
                        second.Set();
                    rootSize = Math.Max(rootSize, size);      // (the root is the first node of every build)
                    wait = !gaveUp && !second.IsSet && size == rootSize / 2;
                }
                if (wait && !second.Wait(Timeout))
                    lock (threads) gaveUp = true;
                return true;
            }
        }

        // the bits of the node values at the corners of every surface cell, and the cells; the parallel builds record their threads
        static (List<Vector3i> cells, List<long> bits) Run(DMesh3[] meshes, Witness witness = null)
        {
            WindingNumberOctree o = meshes.Length == 1
                ? new WindingNumberOctree(meshes[0], new DMeshAABBTree3(meshes[0], true)) { MaxDepth = 5 }
                : new WindingNumberOctree(meshes, meshes.Select(m => new DMeshAABBTree3(m, true)).ToArray(), w => Math.Max(w[0], w[1])) { MaxDepth = 5 };
            if (witness != null)
                o.RegionF = witness.Region;     // (the refinement asks RegionF for every node it visits, on the thread that visits it)
            o.Build();
            var bits = new List<long>();
            foreach (Vector3i c in o.SurfaceCells)
                foreach (Vector3i d in Corners)
                    bits.Add(BitConverter.DoubleToInt64Bits(o.NodeValue(c + d)));
            return (o.SurfaceCells, bits);
        }

        static void AssertSame((List<Vector3i> cells, List<long> bits) expected, (List<Vector3i> cells, List<long> bits) actual, string what)
        {
            Assert.Equal(expected.cells, actual.cells);
            int diff = expected.bits.Zip(actual.bits, (a, b) => a != b ? 1 : 0).Sum();
            int signedZero = expected.bits.Zip(actual.bits, (a, b) => a != b && BitConverter.Int64BitsToDouble(a) == BitConverter.Int64BitsToDouble(b) ? 1 : 0).Sum();
            Assert.True(diff == 0, $"{what}: {diff} node values differ in their bits ({signedZero} only in the sign of zero)");
        }

        static void Check(DMesh3[] meshes)
        {
            var reference = Serial(0, () => Run(meshes));
            Assert.True(reference.cells.Count > 1000, $"{reference.cells.Count} surface cells");
            Assert.Contains(reference.bits, b => b == BitConverter.DoubleToInt64Bits(0.0));        // the case of #1878 is in the input
            foreach (int order in Orders)
                AssertSame(reference, Serial(order, () => Run(meshes)), "loop order " + order);
            var witness = new Witness();
            for (int k = 0; k < 6; ++k)
                AssertSame(reference, Run(meshes, witness), "parallel build " + k);
            Assert.True(witness.Threads > 1, "the parallel path never ran on a second thread");
        }

        [NeedsCoresFact]
        public void OneMesh_SerialOrdersAndParallel_BitIdentical()
        {
            Check(new[] { BumpySphere() });
        }

        [NeedsCoresFact]
        public void TwoMeshesWithCombineF_SerialOrdersAndParallel_BitIdentical()
        {
            DMesh3 b = BumpySphere();
            MeshTransforms.Translate(b, new Vector3d(0.7, 0.2, 0.1));
            Check(new[] { BumpySphere(), b });
        }

        // the loop orders alone (one thread): they need no second core, so they also run where the tests above are skipped
        [Fact]
        public void LoopOrders_BitIdentical()
        {
            var meshes = new[] { BumpySphere() };
            var reference = Serial(0, () => Run(meshes));
            foreach (int order in Orders)
                AssertSame(reference, Serial(order, () => Run(meshes)), "loop order " + order);
        }

        // exact similarities move the grid with the shape: the same bits, signed zeros included
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void NodeValueBits_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (!s.IsExact)
                return;     // (other similarities move the grid relative to the shape: InvarianceTests.WindingOctree_NodeValuesUnderSimilarity)
            var a = Serial(1, () => Run(new[] { BumpySphere() }));
            var b = Serial(2, () => Run(new[] { Invariance.Transformed(BumpySphere(), s) }));
            Assert.Equal(a.bits, b.bits);
        }

        [Fact]
        public void Reuse_BuildTwiceOnOneInstance()
        {
            DMesh3 m = BumpySphere();
            var o = new WindingNumberOctree(m, new DMeshAABBTree3(m, true)) { MaxDepth = 5 };
            var bits = new List<long>[2];
            for (int k = 0; k < 2; ++k) {
                Serial(k + 1, () => { o.Build(); return 0; });
                bits[k] = o.SurfaceCells.SelectMany(c => Corners.Select(d => BitConverter.DoubleToInt64Bits(o.NodeValue(c + d)))).ToList();
            }
            Assert.Equal(bits[0], bits[1]);
        }

        static DMesh3 Cube(double at)
        {
            return new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(at * Vector3d.One, (at + 1) * Vector3d.One)) }.Generate().MakeDMesh();
        }

        // the octree gives the cells and node values that a new one gives after the same build
        static void AssertAsNew(WindingNumberOctree octree, Vector3d origin, double cell, int depth)
        {
            var fresh = new WindingNumberOctree(octree.Meshes, octree.Spatials.Select((t, i) => new DMeshAABBTree3(octree.Meshes[i], true) { FWNBeta = t.FWNBeta }).ToArray(), octree.CombineF);
            fresh.BuildOnGrid(origin, cell, depth);
            Assert.Equal(fresh.SurfaceCells, octree.SurfaceCells);
            for (int i = 0; i < 1 << (3 * depth); ++i) {
                var node = new Vector3i(i & ((1 << depth) - 1), (i >> depth) & ((1 << depth) - 1), i >> (2 * depth));
                Assert.Equal(fresh.NodeValue(node), octree.NodeValue(node));
            }
        }

        [Fact]
        public void ABuildThatFailed_LeavesNoValuesOfAnotherGrid()
        {
            DMesh3 cube = Cube(0);
            var tree = new DMeshAABBTree3(cube, true);
            var octree = new WindingNumberOctree(cube, tree);
            Vector3d inside = 0.25 * Vector3d.One, around = -0.5 * Vector3d.One;
            octree.BuildOnGrid(inside, 0.06, 4);
            Assert.True(octree.NodeValue(Vector3i.Zero) > 0.9 && octree.SurfaceCells.Count > 0);
            cube.AppendVertex(Vector3d.Zero);       // (the tree is out of date)
            Assert.ThrowsAny<Exception>(() => octree.BuildOnGrid(around, 0.13, 4));
            Assert.Empty(octree.SurfaceCells);
            Assert.ThrowsAny<Exception>(() => octree.NodeValue(Vector3i.Zero));
            tree.Build();
            octree.BuildOnGrid(around, 0.13, 4);
            AssertAsNew(octree, around, 0.13, 4);
            // the same grid again, and then Build on its own grid
            cube.AppendVertex(Vector3d.Zero);
            Assert.ThrowsAny<Exception>(() => octree.BuildOnGrid(around, 0.13, 4));
            tree.Build();
            octree.TargetLeafCellSize = 0.13;
            octree.Build();
            AssertAsNew(octree, octree.Origin, octree.LeafCellSize, octree.MaxDepth);
        }

        [Fact]
        public void TheSameGrid_AfterAChangeOfTheMeshesOrOfCombineF_HasNewValues()
        {
            DMesh3 a = Cube(0), b = Cube(0.5);
            var trees = new[] { new DMeshAABBTree3(a, true), new DMeshAABBTree3(b, true) };
            var octree = new WindingNumberOctree(new[] { a, b }, trees, w => Math.Max(w[0], w[1]));
            Vector3d origin = -0.27 * Vector3d.One;
            octree.BuildOnGrid(origin, 0.13, 4);
            AssertAsNew(octree, origin, 0.13, 4);
            int evaluated = octree.WindingEvaluations;
            octree.BuildOnGrid(origin, 0.13, 4);
            Assert.Equal(evaluated, octree.WindingEvaluations);         // (nothing changed: the values are kept)
            octree.CombineF = w => Math.Min(w[0], w[1]);
            octree.BuildOnGrid(origin, 0.13, 4);
            AssertAsNew(octree, origin, 0.13, 4);
            MeshTransforms.Translate(b, 0.2 * Vector3d.One);
            trees[1].Build();
            octree.BuildOnGrid(origin, 0.13, 4);
            AssertAsNew(octree, origin, 0.13, 4);
            // another mesh in its place, with the same number of changes
            octree.Meshes[0] = Cube(-0.6);
            Assert.Equal(a.ShapeTimestamp, octree.Meshes[0].ShapeTimestamp);
            octree.Spatials[0] = new DMeshAABBTree3(octree.Meshes[0], true);
            octree.BuildOnGrid(origin, 0.13, 4);
            AssertAsNew(octree, origin, 0.13, 4);
        }

        [Fact]
        public void BuildOnItsOwnGrid_AfterTheSameGridTwice_HasNewValues()
        {
            DMesh3 cube = Cube(0);
            var octree = new WindingNumberOctree(cube, new DMeshAABBTree3(cube, true)) { TargetLeafCellSize = 0.13 };
            Vector3d inside = 0.25 * Vector3d.One;
            octree.BuildOnGrid(inside, 0.06, 4);
            octree.BuildOnGrid(inside, 0.06, 4);
            octree.Build();
            AssertAsNew(octree, octree.Origin, octree.LeafCellSize, octree.MaxDepth);
        }

        [Fact]
        public void TheSameGrid_AfterAChangeOfTheAccuracyOfAnOpenMesh_HasNewValues()
        {
            DMesh3 open = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            for (int tid = 0; tid < 100; ++tid)
                open.RemoveTriangle(tid);
            var tree = new DMeshAABBTree3(open, true) { FWNBeta = 0.5 };
            var octree = new WindingNumberOctree(open, tree);
            Vector3d origin = -1.5 * Vector3d.One;
            octree.BuildOnGrid(origin, 0.2, 4);
            double before = octree.NodeValue(new Vector3i(3, 3, 3));
            tree.FWNBeta = 8;
            octree.BuildOnGrid(origin, 0.2, 4);
            Assert.NotEqual(before, octree.NodeValue(new Vector3i(3, 3, 3)));
            AssertAsNew(octree, origin, 0.2, 4);
            // a build that throws on the way leaves no cells of the one before
            octree.RegionF = (min, max) => throw new InvalidOperationException();
            Assert.ThrowsAny<Exception>(() => octree.BuildOnGrid(origin, 0.2, 4));
            Assert.Empty(octree.SurfaceCells);
        }

        [Fact]
        public void TheSameGrid_AfterAChangeOfTheApproximationOrder_HasNewValues()
        {
            DMesh3 open = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            for (int tid = 0; tid < 100; ++tid)
                open.RemoveTriangle(tid);
            var tree = new DMeshAABBTree3(open, true) { FWNBeta = 0.5, FWNApproxOrder = 1 };
            var octree = new WindingNumberOctree(open, tree);
            Vector3d origin = -1.5 * Vector3d.One;
            octree.BuildOnGrid(origin, 0.2, 4);
            double before = octree.NodeValue(new Vector3i(3, 3, 3));
            tree.FWNApproxOrder = 2;
            octree.BuildOnGrid(origin, 0.2, 4);
            Assert.NotEqual(before, octree.NodeValue(new Vector3i(3, 3, 3)));
            AssertAsNew(octree, origin, 0.2, 4);
        }

        [Fact]
        public void TheSameGrid_AfterAChangeOfTheAccuracyOfOneOfTwoTrees_HasNewValues()
        {
            DMesh3 open = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            for (int tid = 0; tid < 100; ++tid)
                open.RemoveTriangle(tid);
            foreach (int changed in new[] { 0, 1 }) {
                var meshes = changed == 0 ? new[] { open, Cube(5) } : new[] { Cube(5), open };
                var octree = new WindingNumberOctree(meshes, meshes.Select(m => new DMeshAABBTree3(m, true) { FWNBeta = 0.5 }).ToArray(), w => Math.Max(w[0], w[1]));
                Vector3d origin = -1.5 * Vector3d.One;
                octree.BuildOnGrid(origin, 0.2, 4);
                double before = octree.NodeValue(new Vector3i(3, 3, 3));
                octree.Spatials[changed].FWNBeta = 8;
                octree.BuildOnGrid(origin, 0.2, 4);
                Assert.NotEqual(before, octree.NodeValue(new Vector3i(3, 3, 3)));
                AssertAsNew(octree, origin, 0.2, 4);
            }
        }
    }
}
