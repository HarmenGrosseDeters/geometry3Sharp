using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Bug hunt wave R3: MeshSpatialSort on meshes with gaps in their ids and on crossing meshes, MeshLocalParam's uv and MaxUVDistance where a radius stops the run,
    /// after Reset() and on tilted planes, and MeshICP.Error.
    /// </summary>
    public class SpatialSortParamIcpFaultTests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i)
                m.AppendVertex(new Vector3d((i & 1) == 0 ? lo.x : hi.x, (i & 2) == 0 ? lo.y : hi.y, (i & 4) == 0 ? lo.z : hi.z));
            int[] t = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 7, 3, 2, 6, 7, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
            for (int i = 0; i < 36; i += 3)
                m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            return m;
        }

        // a prism along z over a polygon (x, y), its caps triangulated as stated
        static DMesh3 Prism(double[] xy, int[] caps, double z0, double z1)
        {
            var m = new DMesh3();
            int n = xy.Length / 2;
            for (int k = 0; k < 2; ++k)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(xy[2 * i], xy[2 * i + 1], k == 0 ? z0 : z1));
            for (int i = 0; i < caps.Length; i += 3) {
                m.AppendTriangle(caps[i], caps[i + 2], caps[i + 1]);
                m.AppendTriangle(n + caps[i], n + caps[i + 1], n + caps[i + 2]);
            }
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j);
                m.AppendTriangle(i, n + j, n + i);
            }
            return m;
        }

        // a U: the gap is 1 < x < 2, y > 1
        static DMesh3 U() => Prism(new double[] { 0, 0, 3, 0, 3, 3, 2, 3, 2, 1, 1, 1, 1, 3, 0, 3 }, new[] { 0, 1, 4, 1, 2, 4, 2, 3, 4, 0, 4, 5, 0, 5, 7, 5, 6, 7 }, 0, 1);

        // a square with a thin notch from above that reaches down to (5, 5)
        static DMesh3 Notched() => Prism(new double[] { 0, 0, 10, 0, 10, 10, 5.2, 10, 5, 5, 4.8, 10, 0, 10 }, new[] { 0, 1, 4, 1, 2, 4, 2, 3, 4, 0, 4, 6, 4, 5, 6 }, 0, 10);

        // the cube [0, 10]^3 with a thin pyramid pit in its top face, down to (5, 5, 5)
        static DMesh3 Pitted()
        {
            var m = new DMesh3();
            foreach (double z in new double[] { 0, 10 })
                foreach (Vector2d v in new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10) })
                    m.AppendVertex(new Vector3d(v.x, v.y, z));
            foreach (Vector2d v in new[] { new Vector2d(4.8, 4.8), new Vector2d(5.2, 4.8), new Vector2d(5.2, 5.2), new Vector2d(4.8, 5.2) })
                m.AppendVertex(new Vector3d(v.x, v.y, 10));
            m.AppendVertex(new Vector3d(5, 5, 5));
            int[] t = { 0, 2, 1, 0, 3, 2 };
            for (int i = 0; i < 6; i += 3)
                m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(i, j, 4 + j);
                m.AppendTriangle(i, 4 + j, 4 + i);
                m.AppendTriangle(4 + i, 4 + j, 8 + j);      // the top face round the pit
                m.AppendTriangle(4 + i, 8 + j, 8 + i);
                m.AppendTriangle(8 + i, 8 + j, 12);
            }
            return m;
        }

        static DMesh3 Moved(DMesh3 m, Similarity s)
        {
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices())
                r.SetVertex(v, s.Apply(r.GetVertex(v)));
            return r;
        }

        static int InsideOfCount(DMesh3 outer, DMesh3 inner)
        {
            var sort = new MeshSpatialSort();
            sort.AddMesh(outer, "outer");
            sort.AddMesh(inner, "inner");
            sort.Sort();
            int count = sort.Components[1].InsideOf.Count;
            sort.Sort();
            Assert.Equal(count, sort.Components[1].InsideOf.Count);
            Assert.Equal(2 - count, sort.Solids.Count);
            return count;
        }

        // the mesh of kept, in a DMesh3 whose first ids are those of removed vertices
        static DMesh3 AfterRemoving(DMesh3 removed, DMesh3 kept)
        {
            var m = new DMesh3(removed);
            MeshEditor.Append(m, kept);
            foreach (int t in removed.TriangleIndices())
                m.RemoveTriangle(t);
            return m;
        }

        // the surface of unit cubes on the given cells of the plane, 0 <= z <= 1
        static DMesh3 Cells(params (int x, int y)[] cells)
        {
            var m = new DMesh3();
            var ids = new Dictionary<(int, int, int), int>();
            var filled = new HashSet<(int, int, int)>(cells.Select(c => (c.x, c.y, 0)));
            int Id((int x, int y, int z) p)
            {
                if (!ids.TryGetValue(p, out int id))
                    ids[p] = id = m.AppendVertex(new Vector3d(p.x, p.y, p.z));
                return id;
            }
            int[][] faces = {
                new[] { -1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 0, 1, 0 }, new[] { 1, 0, 0, 1, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0, 1 },
                new[] { 0, -1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1 }, new[] { 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1, 0 },
                new[] { 0, 0, -1, 0, 0, 0, 0, 1, 0, 1, 1, 0, 1, 0, 0 }, new[] { 0, 0, 1, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0, 1, 1 } };
            foreach (var (x, y, z) in filled)
                foreach (var f in faces) {
                    if (filled.Contains((x + f[0], y + f[1], z + f[2])))
                        continue;
                    var q = new int[4];
                    for (int i = 0; i < 4; ++i)
                        q[i] = Id((x + f[3 + 3 * i], y + f[4 + 3 * i], z + f[5 + 3 * i]));
                    m.AppendTriangle(q[0], q[1], q[2]);
                    m.AppendTriangle(q[0], q[2], q[3]);
                }
            return m;
        }

        // every triangle split into four at its edge midpoints
        static DMesh3 Subdivided(DMesh3 m)
        {
            var r = new DMesh3();
            var ids = new Dictionary<Vector3d, int>();
            int Id(Vector3d v)
            {
                if (!ids.TryGetValue(v, out int id))
                    ids[v] = id = r.AppendVertex(v);
                return id;
            }
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                int i = Id(a), j = Id(b), k = Id(c), ij = Id((a + b) * 0.5), jk = Id((b + c) * 0.5), ki = Id((c + a) * 0.5);
                r.AppendTriangle(i, ij, ki);
                r.AppendTriangle(ij, j, jk);
                r.AppendTriangle(ki, jk, k);
                r.AppendTriangle(ij, jk, ki);
            }
            return r;
        }

        // as a file would store it: 0 as computed, 1 in floats, 2 with six decimals, 3 with three
        static DMesh3 Stored(DMesh3 m, int format)
        {
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) {
                Vector3d p = r.GetVertex(v);
                if (format == 1)
                    p = new Vector3d((float)p.x, (float)p.y, (float)p.z);
                else if (format >= 2) {
                    int digits = format == 2 ? 6 : 3;
                    p = new Vector3d(Math.Round(p.x, digits), Math.Round(p.y, digits), Math.Round(p.z, digits));
                }
                r.SetVertex(v, p);
            }
            return r;
        }

        // a box that lies flush on the floor of the gap of a U still is inside it after both are turned, moved and stored: rounding alone moves the
        // touching vertices across the faces
        [Theory]
        [InlineData(0.5, 0.25, 0.25, 2.5, 1, 0.75, 0, 0, 0)]
        [InlineData(0.25, 0.5, 0.1, 2.75, 1, 0.9, 0, 0, 0)]
        [InlineData(0.3, 0.3, 0.1, 2.7, 1, 0.9, 2, 0, 0)]
        [InlineData(0.5, 0.25, 0.25, 2.5, 1, 0.75, 0, 1, 0)]
        [InlineData(0.3, 0.3, 0.1, 2.7, 1, 0.9, 2, 1, 0)]
        [InlineData(0.5, 0.25, 0.25, 2.5, 1, 0.75, 0, 2, 0)]
        [InlineData(0.3, 0.3, 0.1, 2.7, 1, 0.9, 2, 2, 0)]
        [InlineData(0.5, 0.25, 0.25, 2.5, 1, 0.75, 0, 3, 0)]           // three decimals
        [InlineData(0.3, 0.3, 0.1, 2.7, 1, 0.9, 0, 1, 3e4)]            // floats 1e4 sizes away from the origin
        [InlineData(0.5, 0.25, 0.25, 2.5, 1, 0.75, 0, 0, 1e14)]        // the last place of the coordinates is far above any share of the size
        public void Sort_TouchingMeshes_AreStillContained_WhenTurned(double x0, double y0, double z0, double x1, double y1, double z1, int subdivisions, int format, double shift)
        {
            DMesh3 u = Cells((0, 0), (1, 0), (2, 0), (0, 1), (2, 1));
            for (int i = 0; i < subdivisions; ++i)
                u = Subdivided(u);
            DMesh3 box = Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));
            Assert.Equal(1, InsideOfCount(u, box));
            var random = new Random(5);
            double Next() => 2 * random.NextDouble() - 1;
            for (int trial = 0; trial < 100; ++trial) {
                var turn = new Quaterniond(new Vector3d(Next(), Next(), Next()).Normalized, 180 * Next());
                var move = 3 * new Vector3d(Next(), Next(), Next()) + new Vector3d(shift, shift, shift);
                var frame = new Similarity("turned", 1, turn.ToRotationMatrix(), move);
                Assert.True(InsideOfCount(Stored(Moved(u, frame), format), Stored(Moved(box, frame), format)) == 1, "trial " + trial);
            }
        }

        // the tolerance follows the size of the inner mesh, not the distance from the origin, and holds at large scales
        [Theory]
        [InlineData(1, 1e12)]
        [InlineData(2.037035976334486e90, 0)]         // 2^300: squared lengths of cross products would overflow without normalization
        public void Sort_ABarAcrossTheGap_IsNotContained_FarAwayAndAtLargeScales(double scale, double shift)
        {
            var frame = new Similarity("far", scale, Matrix3d.Identity, new Vector3d(shift, shift, shift));
            Assert.Equal(0, InsideOfCount(Moved(U(), frame), Moved(Box(new Vector3d(0.5, 2, 0.3), new Vector3d(2.5, 2.5, 0.7)), frame)));
        }

        // the tip of the notch reaches 5e-4 into a box of size 0.3: above the tolerance of the box, below one taken from the square or from a coarser share
        [Fact]
        public void Sort_AShallowCrossing_IsSeen_ForASmallMeshInALargeContainer()
        {
            Assert.Equal(0, InsideOfCount(Notched(), Box(new Vector3d(4.9, 4.9, 5), new Vector3d(5.1, 5 + 5e-4, 5.2))));
            Assert.Equal(1, InsideOfCount(Notched(), Box(new Vector3d(4.9, 4.9, 5), new Vector3d(5.1, 5 - 5e-4, 5.2))));
        }

        // the radius stops the run before the seeds: they have uv all the same, and MaxUVDistance covers them
        [Fact]
        public void LocalParam_MaxUVDistance_CoversTheSeeds_WhenTheRadiusStopsBeforeThem()
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendVertex(new Vector3d(0, 2, 0));
            mesh.AppendVertex(new Vector3d(-3, -3, 0));
            mesh.AppendTriangle(0, 1, 2);
            var param = new MeshLocalParam(mesh.MaxVertexID, mesh.GetVertexf, v => Vector3f.AxisZ, mesh.VtxVerticesItr);
            param.ComputeToMaxDistance(new Frame3f(Vector3d.Zero, Vector3d.AxisZ), mesh.GetTriangle(0), 0.5f);
            float largest = 0;
            for (int v = 0; v < 3; ++v) {
                Assert.NotEqual(MeshLocalParam.InvalidUV, param.GetUV(v));
                largest = Math.Max(largest, param.GetUV(v).Length);
            }
            Assert.Equal(largest, param.MaxUVDistance);
        }

        [Fact]
        public void Sort_ReadsTheLiveVertices_OfAMeshWithGapsInItsIds()
        {
            Vector3d one = Vector3d.One;
            // the removed corners at +-9 are outside; the removed small box is inside the U
            DMesh3 inside = AfterRemoving(Box(-9 * one, 9 * one), Box(-0.5 * one, 0.5 * one));
            DMesh3 outside = AfterRemoving(Box(new Vector3d(0.2, 0.2, 0.2), new Vector3d(0.4, 0.4, 0.4)), Box(new Vector3d(1.2, 2, 0.2), new Vector3d(1.8, 2.5, 0.8)));
            Assert.Equal(1, InsideOfCount(Box(-one, one), inside));
            Assert.Equal(0, InsideOfCount(U(), outside));
        }

        [Fact]
        public void Sort_CrossingMeshes_AreNotContained_NestedOnesStayContained()
        {
            foreach (Similarity s in Similarity.All()) {
                // a bar with all its vertices in the arms of the U, across the gap
                Assert.Equal(0, InsideOfCount(Moved(U(), s), Moved(Box(new Vector3d(0.5, 2, 0.3), new Vector3d(2.5, 2.5, 0.7)), s)));
                // a box with all its vertices in the square, around the tip of the notch
                Assert.Equal(0, InsideOfCount(Moved(Notched(), s), Moved(Box(new Vector3d(3, 2, 2), new Vector3d(7, 8, 8)), s)));
                // a box round the tip of a pit: only edges of the pit pass through its top face
                Assert.Equal(0, InsideOfCount(Moved(Pitted(), s), Moved(Box(new Vector3d(3, 3.5, 2), new Vector3d(7, 7, 7)), s)));
                Assert.Equal(1, InsideOfCount(Moved(Pitted(), s), Moved(Box(new Vector3d(3, 3.5, 1), new Vector3d(7, 7, 4)), s)));
                // a thin bar across the gap that no edge of the U passes through: only its own edges cross the walls
                Assert.Equal(0, InsideOfCount(Moved(U(), s), Moved(Box(new Vector3d(0.5, 2.6, 0.4), new Vector3d(2.5, 2.7, 0.45)), s)));
                // touching is no crossing: the top face of this box goes through the tip of the notch (scales by 2^k keep that exact)
                if (s.IsExact)
                    Assert.Equal(1, InsideOfCount(Moved(Notched(), s), Moved(Box(new Vector3d(3, 2, 2), new Vector3d(7, 5, 8)), s)));
                // and nested without crossing
                Assert.Equal(1, InsideOfCount(Moved(U(), s), Moved(Box(new Vector3d(0.2, 0.2, 0.2), new Vector3d(2.8, 0.8, 0.8)), s)));
                Assert.Equal(1, InsideOfCount(Moved(Notched(), s), Moved(Box(new Vector3d(1, 1, 1), new Vector3d(9, 4, 9)), s)));
            }
        }

        // ---------------------------------------------------------------- MeshLocalParam

        static DMesh3 Grid(int cells, Vector3d x, Vector3d y)
        {
            var m = new DMesh3();
            for (int j = 0; j <= cells; ++j)
                for (int i = 0; i <= cells; ++i)
                    m.AppendVertex(i * x + j * y);
            for (int j = 0; j < cells; ++j)
                for (int i = 0; i < cells; ++i) {
                    int a = j * (cells + 1) + i;
                    m.AppendTriangle(a, a + 1, a + cells + 2);
                    m.AppendTriangle(a, a + cells + 2, a + cells + 1);
                }
            return m;
        }

        static MeshLocalParam Param(DMesh3 m, Vector3f normal) =>
            new MeshLocalParam(m.MaxVertexID, v => (Vector3f)m.GetVertex(v), v => normal, v => m.VtxVerticesItr(v));

        static float Largest(MeshLocalParam p)
        {
            float largest = 0;
            p.ApplyUVs((v, uv) => largest = Math.Max(largest, uv.Length));
            return largest;
        }

        [Fact]
        public void ARunStoppedByTheRadius_HasNoUVBeyondIt_AndItsLargestUVLength()
        {
            foreach (double h in new[] { 1.0 / 1024, 0.125, 1, 1024 }) {
                DMesh3 m = Grid(10, h * Vector3d.AxisX, h * Vector3d.AxisY);
                MeshLocalParam p = Param(m, Vector3f.AxisZ);
                p.ComputeToMaxDistance(new Frame3f(Vector3f.Zero, Vector3f.AxisZ), m.GetTriangle(0), (float)(3.5 * h));
                Assert.Equal(Largest(p), p.MaxUVDistance);
                Assert.InRange(p.MaxUVDistance / h, 3.1622, 3.1624);
                Assert.Equal(MeshLocalParam.InvalidUV, p.GetUV(4));          // next to the radius: queued, not computed
                Assert.Equal(MeshLocalParam.InvalidUV, p.GetUV(10));         // never seen
                Assert.NotEqual(MeshLocalParam.InvalidUV, p.GetUV(3));
                int computed = 0;
                p.ApplyUVs((v, uv) => { computed++; Assert.Equal(uv, p.GetUV(v)); });
                Assert.Equal(computed, m.VertexIndices().Count(v => p.GetUV(v) != MeshLocalParam.InvalidUV));
            }
        }

        [Fact]
        public void MaxUVDistance_AfterReset_IsThatOfTheNewRun()
        {
            DMesh3 m = Grid(10, 0.05 * Vector3d.AxisX, 0.05 * Vector3d.AxisY);
            MeshLocalParam p = Param(m, Vector3f.AxisZ);
            var corner = new Frame3f(Vector3f.Zero, Vector3f.AxisZ);
            p.ComputeToMaxDistance(corner, m.GetTriangle(0), 1000);
            float first = p.MaxUVDistance;
            var firstUVs = m.VertexIndices().Select(v => p.GetUV(v)).ToArray();
            for (int i = 0; i < 2; ++i) {
                p.Reset();
                p.ComputeToMaxDistance(corner, m.GetTriangle(0), 1000);
                Assert.Equal(first, p.MaxUVDistance);
                Assert.Equal(firstUVs, m.VertexIndices().Select(v => p.GetUV(v)).ToArray());
            }
            p.Reset();
            int center = 5 * 11 + 5;
            p.ComputeToMaxDistance(new Frame3f(new Vector3f(0.25f, 0.25f, 0), Vector3f.AxisZ), new Index3i(center, center + 1, center + 12), 1000);
            Assert.InRange(p.MaxUVDistance, 0.3535f, 0.3536f);
        }

        [Theory]
        [InlineData(MeshLocalParam.UVModes.ExponentialMap)]
        [InlineData(MeshLocalParam.UVModes.ExponentialMap_UpwindAvg)]
        public void ExponentialMap_OfATiltedPlane_IsThePlane(MeshLocalParam.UVModes mode)
        {
            for (int k = 1; k <= 8; ++k) {
                var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 10 * k);
                var n = (Vector3f)(q * Vector3d.AxisZ);
                var frame = new Frame3f(Vector3f.Zero, n);
                Vector3d x = ((Vector3d)frame.X).Normalized, y = ((Vector3d)frame.Y).Normalized;
                DMesh3 m = Grid(20, 0.1 * x, 0.1 * y);
                MeshLocalParam p = Param(m, n);
                p.UVMode = mode;
                p.ComputeToMaxDistance(frame, m.GetTriangle(0), 1000);
                foreach (int v in m.VertexIndices())
                    Assert.True(((Vector2d)p.GetUV(v)).Distance(new Vector2d(0.1 * (v % 21), 0.1 * (v / 21))) < 2e-5,
                        "turned by " + 10 * k + ", vertex " + v + ": " + p.GetUV(v));
            }
        }

        // ---------------------------------------------------------------- MeshICP

        [Fact]
        public void ICPError_IsTheMeanDistanceOfTheReturnedAlignment_AlsoWhereTheLastStepsAreBelowTheTolerance()
        {
            var plate = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(1024, 0, 0), new Vector3d(1024, 1024, 0), new Vector3d(0, 1024, 0) })
                plate.AppendVertex(v);
            plate.AppendTriangle(0, 1, 2);
            plate.AppendTriangle(0, 2, 3);
            var points = new DMesh3();
            foreach (Vector2d v in new[] { new Vector2d(256, 256), new Vector2d(768, 256), new Vector2d(768, 768), new Vector2d(256, 768) })
                points.AppendVertex(new Vector3d(v.x, v.y, 0.0078125 * 0.75));

            var icp = new MeshICP(points, new DMeshAABBTree3(plate, true));
            var printed = new List<string>();
            icp.VerboseF = printed.Add;
            for (int run = 0; run < 2; ++run) {
                icp.Solve();
                Assert.True(icp.Converged);
                var aligned = new DMesh3(points);
                icp.UpdateVertices(aligned);
                double mean = aligned.VertexIndices().Average(v => Math.Abs(aligned.GetVertex(v).z));
                Assert.InRange(icp.Error, mean - 1e-9, mean + 1e-9);
            }
            Assert.EndsWith("error 0", printed[printed.Count - 1]);
        }
    }
}
