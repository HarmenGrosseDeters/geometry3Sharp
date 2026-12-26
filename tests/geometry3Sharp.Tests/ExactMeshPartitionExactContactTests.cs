// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3982: contacts that the exact partition has are valid output (#2205), so a result with them must not count as not clean. Three causes made the audit after
    /// the rounding report such results: a fan of triangles whose neighbours are all shared with other fans was never recognised, a cavity that touches itself along
    /// an edge could not be tested, and a shell whose corners all lie on another one was tested with a point rounded to doubles.
    /// </summary>
    public class ExactMeshPartitionExactContactTests
    {
        static DMesh3 Cube(int x, int y, int z, int size = 1)
        {
            return new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, y, z) + 0.5 * size * Vector3d.One, 0.5 * size * Vector3d.One) }.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        // the cells of an n^3 grid, each with a random material 1..k or none; the number of cells of each input
        static DMesh3[] Cells(int seed, int n, int k, double fill, out int[] count)
        {
            var random = new Random(seed);
            var inputs = Enumerable.Range(0, k).Select(_ => new DMesh3()).ToArray();
            count = new int[k];
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y)
                    for (int z = 0; z < n; ++z) {
                        if (random.NextDouble() > fill) continue;
                        int i = random.Next(k);
                        MeshEditor.Append(inputs[i], Cube(x, y, z));
                        ++count[i];
                    }
            return inputs;
        }

        static DMesh3[] Moved(DMesh3[] inputs, Similarity sim)
        {
            return inputs.Select(m => {
                var r = new DMesh3(m);
                foreach (int v in r.VertexIndices()) r.SetVertex(v, sim.Apply(r.GetVertex(v)));
                return r;
            }).ToArray();
        }

        // by a rotation from whole numbers, so the same on every platform
        static DMesh3[] Turned(DMesh3[] inputs, int seed)
        {
            var random = new Random(~seed);
            var q = new Quaterniond(random.Next(-9, 10), random.Next(-9, 10), random.Next(-9, 10), random.Next(1, 10));
            q.Normalize();
            foreach (DMesh3 m in inputs) MeshTransforms.Rotate(m, Vector3d.Zero, q);
            return inputs;
        }

        static ExactMeshPartition Clean(DMesh3[] inputs)
        {
            var p = new ExactMeshPartition(inputs) { StrictRounding = true };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            return p;
        }

        // every material closed, manifold and of the volume of its cells
        static void Check(ExactMeshPartition p, int[] count, double unit)
        {
            for (int i = 0; i < count.Length; ++i) {
                if (count[i] == 0) continue;
                DMesh3 m = p.ExtractMaterial(i + 1);
                Assert.True(m.IsClosed() && m.CheckValidity(eFailMode: FailMode.ReturnOnly));
                double volume = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), v => m.GetVertex(v) - m.CachedBounds.Center).x;
                Assert.True(Math.Abs(volume / unit - count[i]) < 1e-6 * count[i], $"material {i + 1}: {volume / unit} for {count[i]} cells");
                MaterialVolumeInterval exact = p.ExactMaterialVolumes[i + 1];
                Assert.True(Math.Abs(exact.Mid / unit - count[i]) < 1e-6 * count[i]);
            }
        }

        [Fact]
        public void TwoSolidsThatMeetAlongAnEdgeInsideAThird()
        {
            DMesh3 a = Cube(0, 0, 0), b = Cube(1, 1, 0), block = Cube(-1, -1, -1, 4);
            Check(Clean(new[] { Join(a, b), block }), new[] { 2, 62 }, 1);
            ExactMeshPartition three = Clean(new[] { a, b, block });
            Check(three, new[] { 1, 1, 62 }, 1);
            // the block's mesh has the cavity of both cubes, separated at the edge
            Assert.Equal(6 * 16.0 + 12, MeshMeasurements.VolumeArea(three.ExtractMaterial(3), three.ExtractMaterial(3).TriangleIndices(), three.ExtractMaterial(3).GetVertex).y, 10);
        }

        // on the grid the rounding changes nothing, so a contact is always one of the exact result
        [Theory]
        [InlineData(3, 0.6)]
        [InlineData(4, 1.0)]
        [InlineData(5, 1.0)]
        public void CellsOfAGridAreClean(int n, double fill)
        {
            for (int seed = 0; seed < (n < 5 ? 25 : 5); ++seed)
                Check(Clean(Cells(seed, n, 2 + seed % 2, fill, out int[] count)), count, 1);
        }

        // turned, neighbouring faces are planes that differ by the rounding of the corners: shells that touch at all their corners, with a gap below the rounding
        // between their faces. The middle of a triangle, rounded to doubles, lay on the wrong side of the gap (eg seeds 0, 24, 25)
        [Theory]
        [InlineData(0)]
        [InlineData(8)]
        [InlineData(24)]
        public void TurnedCellsAreClean(int first)
        {
            for (int seed = first; seed < first + 8; ++seed)
                Check(Clean(Turned(Cells(seed, 4, 2, 1.0, out int[] count), seed)), count, 1);
        }

        // a shell inside another one that it touches at all its corners: an octahedron with its corners on the faces of a cube
        [Fact]
        public void OctahedronWithAllCornersOnTheFacesOfACube()
        {
            var octahedron = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.AxisX, -Vector3d.AxisX, Vector3d.AxisY, -Vector3d.AxisY, Vector3d.AxisZ, -Vector3d.AxisZ }) octahedron.AppendVertex(v);
            for (int i = 0; i < 8; ++i) {
                int x = i & 1, y = 2 + (i >> 1 & 1), z = 4 + (i >> 2);
                bool even = ((i & 1) + (i >> 1 & 1) + (i >> 2)) % 2 == 0;
                octahedron.AppendTriangle(x, even ? y : z, even ? z : y);
            }
            ExactMeshPartition p = Clean(new[] { octahedron, Cube(-1, -1, -1, 2) });
            Assert.Equal(1, p.Counts["partition_touching_cavities"]);
            DMesh3 rest = p.ExtractMaterial(2);
            Assert.True(rest.IsClosed());
            Assert.Equal(8 - 4.0 / 3, MeshMeasurements.VolumeArea(rest, rest.TriangleIndices(), rest.GetVertex).x, 12);
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void CleanInEveryFrame(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3[] inputs = Cells(5, 4, 3, 0.8, out int[] count);
            ExactMeshPartition p = Clean(Moved(inputs, sim));
            Check(p, count, sim.Scale * sim.Scale * sim.Scale);
            if (!sim.IsExact) return;
            ExactMeshPartition reference = Clean(inputs);
            Assert.Equal(reference.Complex.TriangleCount, p.Complex.TriangleCount);
            Assert.Equal(reference.InterfaceMaterials, p.InterfaceMaterials);
            foreach (int t in p.Complex.TriangleIndices()) Assert.Equal(reference.Complex.GetTriangle(t), p.Complex.GetTriangle(t));
            foreach (int v in p.Complex.VertexIndices()) Assert.Equal(sim.Scale * reference.Complex.GetVertex(v), p.Complex.GetVertex(v));
        }

        [Fact]
        public void TheSameAfterASecondCompute()
        {
            var p = new ExactMeshPartition(Turned(Cells(3, 4, 2, 1.0, out _), 3));
            Assert.True(p.Compute() && p.RoundingClean);
            Vector3d[] first = p.Complex.VertexIndices().Select(v => p.Complex.GetVertex(v)).ToArray();
            Index2i[] walls = p.InterfaceMaterials;
            Assert.True(p.Compute() && p.RoundingClean);
            Assert.Equal(first, p.Complex.VertexIndices().Select(v => p.Complex.GetVertex(v)));
            Assert.Equal(walls, p.InterfaceMaterials);
        }

        // ---- the recognition of a contact on its own: tetrahedra in octants around the vertex 0, its neighbours +x -x +y -y +z -z are 1 to 6 ----

        static readonly ExactPoint3[] Points = new[] { (0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (1, 0, 0) }
            .Select(p => ExactPoint3.FromInteger(new BigInteger(p.Item1), new BigInteger(p.Item2), new BigInteger(p.Item3))).ToArray();
        // every second octant: each neighbour belongs to two of them, so no fan has one of its own
        static readonly int[][] Octants = { new[] { 1, 3, 5 }, new[] { 1, 4, 6 }, new[] { 2, 3, 6 }, new[] { 2, 4, 5 } };

        static ExactMeshPartition.ExactComplexFans Fans(int[][] octants)
        {
            var tris = new List<Index3i>();
            foreach (int[] o in octants) {
                bool even = ((o[0] == 2 ? 1 : 0) + (o[1] == 4 ? 1 : 0) + (o[2] == 6 ? 1 : 0)) % 2 == 0;
                int b = even ? o[1] : o[2], c = even ? o[2] : o[1];
                tris.Add(new Index3i(0, b, o[0])); tris.Add(new Index3i(0, c, b)); tris.Add(new Index3i(0, o[0], c)); tris.Add(new Index3i(o[0], b, c));
            }
            return new ExactMeshPartition.ExactComplexFans(Points, tris, new int[tris.Count], new List<Index2i> { new Index2i(1, 0) });
        }

        static List<int[]> Rounded(params int[][] fans) => fans.ToList();

        [Fact]
        public void FansWithoutANeighbourOfTheirOwnAreRecognised()
        {
            Assert.True(Fans(Octants).IsExactPinch(1, 0, Rounded(Octants)));
            Assert.True(Fans(Octants).IsExactPinch(1, 0, Rounded(Octants[2], Octants[0])));
        }

        [Fact]
        public void OtherFansAreNot()
        {
            // the other four octants: the same neighbours, other fans
            Assert.False(Fans(Octants).IsExactPinch(1, 0, Rounded(new[] { 2, 4, 6 }, new[] { 2, 3, 5 }, new[] { 1, 4, 5 }, new[] { 1, 3, 6 })));
            // one of them, with a neighbour less or more
            Assert.False(Fans(Octants).IsExactPinch(1, 0, Rounded(Octants[0], new[] { 1, 4 })));
            Assert.False(Fans(Octants).IsExactPinch(1, 0, Rounded(Octants[0], new[] { 1, 4, 5, 6 })));
            // two rounded fans from one exact fan
            Assert.False(Fans(Octants).IsExactPinch(1, 0, Rounded(Octants[0], Octants[0])));
        }

        [Fact]
        public void MergedNeighboursCountAsTheirSurvivor()
        {
            // the neighbour 1 was merged into 7
            var merged = new List<int>[Points.Length];
            merged[7] = new List<int> { 1 };
            ExactMeshPartition.ExactComplexFans fans = Fans(Octants);
            List<int[]> rounded = Rounded(new[] { 3, 5, 7 }, new[] { 4, 6, 7 }, Octants[2], Octants[3]);
            Assert.False(fans.IsExactPinch(1, 0, rounded));
            fans.Merged = merged;
            Assert.True(fans.IsExactPinch(1, 0, rounded));
        }
    }
}
