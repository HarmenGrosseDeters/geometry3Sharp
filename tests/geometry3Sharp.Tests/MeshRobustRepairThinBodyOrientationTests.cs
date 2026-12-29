using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.OrientedByReference with bodies thinner than the distance of its samples: they stay as they are where the file has them solid </summary>
    public class MeshRobustRepairThinBodyOrientationTests
    {
        // the box with cells squares along x and y on its top or its bottom, two triangles on every other side
        static DMesh3 Box(Vector3d min, Vector3d max, int top, int bottom)
        {
            var m = new DMesh3();
            var ids = new Dictionary<Vector3d, int>();
            int At(double x, double y, double z)
            {
                var p = new Vector3d(x, y, z);
                // (the same corner computed in two ways is off by a rounding)
                var key = new Vector3d(Math.Round(x, 9), Math.Round(y, 9), z);
                if (ids.TryGetValue(key, out int id) == false)
                    ids[key] = id = m.AppendVertex(p);
                return id;
            }
            double X(int i, int n) { return i == n ? max.x : min.x + (max.x - min.x) * i / n; }
            double Y(int i, int n) { return i == n ? max.y : min.y + (max.y - min.y) * i / n; }
            void Face(double z, int n, bool up)
            {
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < n; ++j) {
                        int a = At(X(i, n), Y(j, n), z), b = At(X(i + 1, n), Y(j, n), z), c = At(X(i + 1, n), Y(j + 1, n), z), d = At(X(i, n), Y(j + 1, n), z);
                        m.AppendTriangle(a, up ? b : c, up ? c : b);
                        m.AppendTriangle(a, up ? c : d, up ? d : c);
                    }
            }
            Face(max.z, top, true);
            Face(min.z, bottom, false);
            // (each side: a fan from the lower corner over the upper points, then one over the lower points from the last upper one)
            void Side(Func<double, Vector2d> along)
            {
                var upper = Enumerable.Range(0, top + 1).Select(i => along((double)i / top)).ToList();
                var lower = Enumerable.Range(0, bottom + 1).Select(i => along((double)i / bottom)).ToList();
                for (int i = 0; i < top; ++i)
                    m.AppendTriangle(At(lower[0].x, lower[0].y, min.z), At(upper[i + 1].x, upper[i + 1].y, max.z), At(upper[i].x, upper[i].y, max.z));
                for (int i = 0; i < bottom; ++i)
                    m.AppendTriangle(At(lower[i].x, lower[i].y, min.z), At(lower[i + 1].x, lower[i + 1].y, min.z), At(upper[top].x, upper[top].y, max.z));
            }
            double Px(double t) { return t == 1 ? max.x : min.x + (max.x - min.x) * t; }
            double Py(double t) { return t == 1 ? max.y : min.y + (max.y - min.y) * t; }
            Side(t => new Vector2d(Px(t), min.y));
            Side(t => new Vector2d(max.x, Py(t)));
            Side(t => new Vector2d(Px(1 - t), max.y));
            Side(t => new Vector2d(min.x, Py(1 - t)));
            Assert.True(m.IsClosed());
            Assert.True(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x > 0);
            return m;
        }

        static double Volume(DMesh3 m) { return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x; }

        static double[] PartVolumes(DMesh3 m)
        {
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            return parts.Components.Select(c => MeshMeasurements.VolumeArea(m, c.Indices, m.GetVertex).x).ToArray();
        }

        const double Thin = 0.0004;

        // a thin plate on a block, a rounding apart. Its side at the block has large triangles: from there a sample 1 % of their size inside is beyond the plate, and one outside is in the block.
        // Not all of the triangles are asked: which ones depends on their order, and where more of that side are, the plate looked inside out
        static DMesh3 PlateOnABlock(double gap = 1e-7)
        {
            DMesh3 m = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 0.3), 1, 1);
            MeshEditor.Append(m, Box(new Vector3d(0.1, 0.1, 0.3 + gap), new Vector3d(0.9, 0.9, 0.3 + gap + Thin), 30, 6));
            return m;
        }

        // a block with a thin gap inside; wall: how the wall of the gap runs
        static DMesh3 BlockWithAGap(bool inward)
        {
            DMesh3 wall = Box(new Vector3d(0.1, 0.1, 0.15), new Vector3d(0.9, 0.9, 0.15 + Thin), 30, 6);
            if (inward)
                wall.ReverseOrientation();
            DMesh3 m = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 0.3), 1, 1);
            MeshEditor.Append(m, wall);
            return m;
        }

        static DMesh3 InOrder(DMesh3 m, int seed)
        {
            var rnd = new Random(seed);
            var copy = new DMesh3();
            foreach (int v in m.VertexIndices())
                copy.AppendVertex(m.GetVertex(v));
            foreach (int t in m.TriangleIndices().OrderBy(_ => rnd.Next()).ToArray())
                copy.AppendTriangle(m.GetTriangle(t));
            return copy;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void APlateOnABlock_StaysSolid(string frame)
        {
            for (int seed = 0; seed < 10; ++seed) {
                DMesh3 m = Invariance.Transformed(InOrder(PlateOnABlock(), seed), Similarity.ByName(frame));
                double[] volumes = PartVolumes(MeshRobustRepair.OrientedByReference(m, m));
                Assert.Equal(2, volumes.Length);
                Assert.All(volumes, v => Assert.True(v > 0, "order " + seed));
            }
        }

        // the other way round: the file has a hollow space there
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AThinGapInABlock_StaysOpen(bool inward)
        {
            for (int seed = 0; seed < 10; ++seed) {
                DMesh3 file = InOrder(BlockWithAGap(true), seed), m = InOrder(BlockWithAGap(inward), seed);
                Assert.Equal(0.3 - 0.64 * Thin, Volume(MeshRobustRepair.OrientedByReference(m, file)), 9);
            }
        }

        // the file is solid all around the thin wall and has none there: it is asked as far away as for other walls, and the wall is no hollow space
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AThinWallInTheSolidOfTheFile_IsNoHollowSpace(bool inward)
        {
            DMesh3 file = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 0.3), 1, 1);
            Assert.Equal(0.3 + 0.64 * Thin, Volume(MeshRobustRepair.OrientedByReference(BlockWithAGap(inward), file)), 9);
        }

        // the wall of the plate is no wall of the file: nothing there says which way it runs, and it stays outward
        [Fact]
        public void APlateThatTheFileDoesNotHave_StaysOutward()
        {
            DMesh3 m = PlateOnABlock(0.05);
            Assert.All(PartVolumes(MeshRobustRepair.OrientedByReference(m, Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 0.3), 1, 1))), v => Assert.True(v > 0));
        }
    }
}
