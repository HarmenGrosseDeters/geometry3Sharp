using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>Hulls of MeshConvexDecomposition without triangles that have no area (#4451).</summary>
    public class MeshConvexDecompositionFlatHullTests
    {
        // a box with many vertices along its edges, turned: rounded, they are beside the edges, so the exact hull keeps them
        static DMesh3 TurnedGridBox()
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.4)), EdgeVertices = 7, NoSharedVertices = false };
            DMesh3 box = g.Generate().MakeDMesh();
            return Invariance.Transformed(box, Similarity.Rotated);
        }

        static MeshConvexDecomposition Run(DMesh3 mesh)
        {
            var d = new MeshConvexDecomposition(mesh);
            Assert.True(d.Compute(), d.Error);
            return d;
        }

        [Fact]
        public void HullsOfTurnedBoxHaveNoFlatTriangles()
        {
            DMesh3 mesh = TurnedGridBox();
            // the input of the test must have the fault: its exact hull has triangles without area
            Assert.NotEqual(MeshRobustRepair.Defects.None, MeshRobustRepair.FindDefects(ConvexHull3.Compute(mesh)) & MeshRobustRepair.Defects.DegenerateTriangles);

            MeshConvexDecomposition d = Run(mesh);
            ConvexDecompositionPiece piece = Assert.Single(d.Pieces);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(piece.Hull, checkSelfIntersections: true));
            Assert.True(ConvexHull3.IsClosedMeshConvex(piece.Hull));
            // the part is inside of its hull, exactly
            var hull = new ConvexHull3(piece.Hull) { BuildMesh = false };
            Assert.True(hull.Compute(), hull.Error);
            foreach (Vector3d v in mesh.Vertices())
                Assert.True(hull.PointLocation(v) <= 0);
            Assert.InRange(piece.HullVolume, 0.28 * 8 * (1 - 1e-7), 0.28 * 8 * (1 + 1e-7));
        }

        // A vertex farther beside an edge than the smallest step (9e-9 diagonals, on a short edge, so that the triangle has no area):
        // the step follows its distance. The hull is a thin triangle below a square.
        [Fact]
        public void LargerHullTakesInAVertexFartherFromItsEdge()
        {
            var points = new[] {
                new Vector3d(-2.5e-4, 0, 0), new Vector3d(2.5e-4, 0, 0), new Vector3d(0, 2.7e-8, 0),
                new Vector3d(-1, -1, 1), new Vector3d(1, -1, 1), new Vector3d(1, 1, 1), new Vector3d(-1, 1, 1),
            };
            var exact = new ConvexHull3(points) { BuildMesh = true };
            Assert.True(exact.Compute(), exact.Error);
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(exact.Result));
            ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out double moved);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(larger.Result, checkSelfIntersections: true));
            Assert.InRange(moved, 2.7e-8, 1e-7);
        }

        // points along the edges of a turned box, `offset` times (5e5, 5.6e6, 100) from the origin
        static ConvexHull3 EdgePointHull(int seed, double width, double offset)
        {
            var r = new Random(seed);
            var q = new Quaterniond(new Vector3d(r.NextDouble() - .5, r.NextDouble() - .5, r.NextDouble() - .5).Normalized, 360 * r.NextDouble());
            var points = new System.Collections.Generic.List<Vector3d>();
            const int n = 10;
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    for (int k = 0; k <= n; ++k)
                        if ((i == 0 || i == n ? 1 : 0) + (j == 0 || j == n ? 1 : 0) + (k == 0 || k == n ? 1 : 0) >= 2)
                            points.Add(q * new Vector3d((double)i / n, width * j / n, width * k / n) + offset * new Vector3d(5e5, 5.6e6, 100));
            var hull = new ConvexHull3(points) { BuildMesh = true, MergeCoplanarFaces = true };
            Assert.True(hull.Compute(), hull.Error);
            return hull;
        }

        static int Flats(DMesh3 mesh)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (Vector3d v in mesh.Vertices())
                box.Contain(v);
            return mesh.TriangleIndices().Count(t => mesh.GetTriArea(t) < 1e-12 * box.DiagonalLength * box.DiagonalLength);
        }

        // needles need several rounds, and the stated reach counts all of them
        [Fact]
        public void NeedlesTakeSeveralRoundsAndStateTheirWholeReach()
        {
            for (int seed = 0; seed < 8; ++seed) {
                ConvexHull3 exact = EdgePointHull(seed, 1e-3, 0);
                Assert.True(Flats(exact.Result) > 0);
                ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out double moved);
                Assert.Equal(0, Flats(larger.Result));
                var tree = new DMeshAABBTree3(exact.Result, true);
                foreach (Vector3d v in larger.HullVertices) {
                    if (exact.PointLocation(v) <= 0)
                        continue;
                    tree.FindNearestTriangle(v, out double distanceSquared);
                    Assert.True(Math.Sqrt(distanceSquared) <= moved * (1 + 1e-6), $"seed {seed}");
                }
            }
        }

        // far from the origin the moved vertices are rounded: the new hull is used only where it is better, and its reach counts the rounding
        [Fact]
        public void FarFromTheOriginTheHullIsNeverWorse()
        {
            for (int seed = 0; seed < 40; ++seed) {
                ConvexHull3 exact = EdgePointHull(seed, 0.5, seed % 4 == 0 ? 0.3 : seed % 4 == 1 ? 1 : seed % 4 == 2 ? 3 : 10);
                ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out double moved);
                if (larger == exact) {
                    Assert.Equal(0.0, moved);
                    continue;
                }
                Assert.True(Flats(larger.Result) < Flats(exact.Result), $"seed {seed}");
                Assert.True(larger.HullVertices.Length <= exact.HullVertices.Length, $"seed {seed}");
                var tree = new DMeshAABBTree3(exact.Result, true);
                foreach (Vector3d v in larger.HullVertices) {
                    if (exact.PointLocation(v) <= 0)
                        continue;
                    tree.FindNearestTriangle(v, out double distanceSquared);
                    Assert.True(Math.Sqrt(distanceSquared) <= moved * (1 + 1e-6), $"seed {seed}");
                }
            }
        }

        // An extruded shape of 2 to 6 grid cells, faces divided, one row of vertices close to the cell corners and every vertex moved by up
        // to 1.5e-8, turned: its hulls are enlarged and two neighbours then reach into each other.
        static DMesh3 MovedBlocks(int seed)
        {
            var r = new Random(seed);
            double Uniform(double a, double b) => a + (b - a) * r.NextDouble();
            int sub = r.Next(2, 5);
            const int w = 3;
            var cells = new bool[w, w];
            int x = r.Next(w), y = r.Next(w), want = r.Next(2, 7);
            cells[x, y] = true;
            for (int k = 1, tries = 0; k < want && tries < 200; ++tries) {
                int d = r.Next(4);
                x = Math.Max(0, Math.Min(x + (d == 0 ? 1 : d == 1 ? -1 : 0), w - 1));
                y = Math.Max(0, Math.Min(y + (d == 2 ? 1 : d == 3 ? -1 : 0), w - 1));
                if (!cells[x, y]) {
                    cells[x, y] = true;
                    k++;
                }
            }
            double height = Uniform(.2, 1), width = Uniform(.5, 1);
            int n = w * sub;
            bool In(int i, int j, int k) => i >= 0 && j >= 0 && k >= 0 && i < n && j < n && k < sub && cells[i / sub, j / sub];
            var mesh = new DMesh3();
            var ids = new System.Collections.Generic.Dictionary<Index3i, int>();
            int Vertex(int[] c)
            {
                var key = new Index3i(c[0], c[1], c[2]);
                if (!ids.TryGetValue(key, out int v))
                    ids[key] = v = mesh.AppendVertex(new Vector3d(width * c[0] / sub, 1.0 * c[1] / sub, height * c[2] / sub));
                return v;
            }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < sub; ++k)
                        for (int axis = 0; In(i, j, k) && axis < 3; ++axis)
                            for (int side = 0; side < 2; ++side) {
                                var next = new[] { i, j, k };
                                next[axis] += 2 * side - 1;
                                if (In(next[0], next[1], next[2]))
                                    continue;
                                int Corner(int u, int v)
                                {
                                    var c = new[] { i, j, k };
                                    c[axis] += side;
                                    c[(axis + 1) % 3] += u;
                                    c[(axis + 2) % 3] += v;
                                    return Vertex(c);
                                }
                                int a = Corner(0, 0), b = Corner(1, 0), cc = Corner(1, 1), d = Corner(0, 1);
                                mesh.AppendTriangle(a, side == 1 ? b : cc, side == 1 ? cc : b);
                                mesh.AppendTriangle(a, side == 1 ? cc : d, side == 1 ? d : cc);
                            }
            var turn = new Quaterniond(new Vector3d(Uniform(-1, 1), Uniform(-1, 1), Uniform(-1, 1)).Normalized, Uniform(0, 360));
            var cell = new[] { width, 1.0, height };
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                for (int k = 0; k < 3; ++k) {
                    double u = p[k] / cell[k], f = u - Math.Floor(u);
                    if (f > 1e-9 && f < .5 && Math.Abs(f * sub - 1) < 1e-6)
                        p[k] = cell[k] * (Math.Floor(u) + 4e-4);
                    p[k] += 1.5e-8 * Uniform(-1, 1);
                }
                mesh.SetVertex(v, p);
            }
            foreach (int v in mesh.VertexIndices())
                mesh.SetVertex(v, turn * mesh.GetVertex(v));
            return mesh;
        }

        [Fact]
        public void LargerHullsDoNotReachIntoEachOther()
        {
            MeshConvexDecomposition d = Run(MovedBlocks(74));
            var hulls = d.Pieces.Select(p => new ConvexHull3(p.Hull)).ToList();
            Assert.All(hulls, h => Assert.True(h.Compute(), h.Error));
            Assert.True(hulls.Count > 1);
            for (int i = 0; i < hulls.Count; ++i)
                for (int j = i + 1; j < hulls.Count; ++j)
                    Assert.False(MeshConvexDecomposition.HullsOverlapInterior(hulls[i], hulls[j], 1e-8 * d.ReferenceScale, false));
        }

        [Fact]
        public void SameHullsForEveryPowerOfTwoScale()
        {
            DMesh3 mesh = TurnedGridBox();
            DMesh3 hull = Run(mesh).Pieces[0].Hull;
            foreach (Similarity sim in Similarity.All()) {
                MeshConvexDecomposition d = Run(Invariance.Transformed(mesh, sim));
                DMesh3 h = Assert.Single(d.Pieces).Hull;
                Assert.True(ConvexHull3.IsClosedMeshConvex(h));
                // (far from the origin the exact hull can be kept, with its flat triangles)
                if (!sim.IsExact)
                    continue;
                Assert.Equal("", MeshRobustRepair.NotCleanReason(h, checkSelfIntersections: true));
                Assert.Equal(hull.TriangleIndices().Select(t => hull.GetTriangle(t)), h.TriangleIndices().Select(t => h.GetTriangle(t)));
                Assert.Equal(hull.VertexIndices().Select(v => sim.Apply(hull.GetVertex(v))), h.VertexIndices().Select(v => h.GetVertex(v)));
            }
        }

        [Fact]
        public void LargerHullReachesNoFartherThanStated()
        {
            ConvexHull3 exact = new ConvexHull3(TurnedGridBox()) { BuildMesh = true };
            Assert.True(exact.Compute(), exact.Error);
            ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out double moved);
            Assert.NotSame(exact, larger);
            Assert.InRange(moved, 1e-10, 1e-7);
            var tree = new DMeshAABBTree3(exact.Result, true);
            foreach (Vector3d v in larger.HullVertices) {
                if (exact.PointLocation(v) <= 0)
                    continue;
                tree.FindNearestTriangle(v, out double distanceSquared);
                Assert.InRange(distanceSquared, 0, moved * moved * (1 + 1e-6));
            }
            // and the exact hull is inside of it
            var outer = new ConvexHull3(larger.Result) { BuildMesh = false };
            Assert.True(outer.Compute(), outer.Error);
            foreach (Vector3d v in exact.HullVertices)
                Assert.True(outer.PointLocation(v) <= 0);
            // nothing to do: the same object, nothing moved
            ConvexHull3 cube = new ConvexHull3(new TrivialBox3Generator().Generate().MakeDMesh()) { BuildMesh = true };
            Assert.True(cube.Compute(), cube.Error);
            Assert.Same(cube, MeshConvexDecomposition.LeaveOutFlatVertices(cube, 0, out moved));
            Assert.Equal(0.0, moved);
        }

        // A thin plate: the centre lies nearly in the plane of a long edge, so moving the edge's ends away from it does not move the edge
        // out, and a vertex beside the edge stays outside of the larger vertices alone. The new hull must still contain it.
        [Fact]
        public void LargerHullContainsTheExactHullWhereItIsThin()
        {
            var r = new Random(2858);
            double thin = Math.Pow(10, -r.Next(1, 9));
            var points = new System.Collections.Generic.List<Vector3d>();
            for (int i = 0; i < 6; ++i)
                points.Add(new Vector3d(r.NextDouble(), r.NextDouble(), thin * r.NextDouble()));
            points.Add(Vector3d.Zero);
            points.Add(new Vector3d(1, 0, 0));
            double h = Math.Pow(10, -r.Next(8, 11));
            points.Add(new Vector3d(r.NextDouble(), -h * r.NextDouble(), -h * r.NextDouble()));
            var exact = new ConvexHull3(points) { BuildMesh = true };
            Assert.True(exact.Compute(), exact.Error);
            ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out _);
            Assert.NotSame(exact, larger);
            var outer = new ConvexHull3(larger.Result) { BuildMesh = false };
            Assert.True(outer.Compute(), outer.Error);
            foreach (Vector3d v in exact.HullVertices)
                Assert.True(outer.PointLocation(v) <= 0);
        }
    }
}
