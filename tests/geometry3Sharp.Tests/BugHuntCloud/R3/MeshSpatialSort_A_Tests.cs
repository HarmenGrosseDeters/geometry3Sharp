using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshSpatialSort_A_Tests
    {
        static DMesh3 Cells(Func<int, int, int, bool> solid, int nx, int ny, int nz, Vector3d origin, Vector3d size)
        {
            var m = new DMesh3();
            var ids = new Dictionary<Vector3i, int>();
            Func<int, int, int, bool> s = (x, y, z) => x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz && solid(x, y, z);
            Func<Vector3i, int> id = (v) => {
                int r;
                if (!ids.TryGetValue(v, out r))
                    ids[v] = r = m.AppendVertex(origin + new Vector3d(v.x * size.x, v.y * size.y, v.z * size.z));
                return r;
            };
            for (int x = 0; x < nx; ++x) for (int y = 0; y < ny; ++y) for (int z = 0; z < nz; ++z) {
                if (!s(x, y, z)) continue;
                for (int d = 0; d < 3; ++d) for (int side = 0; side < 2; ++side) {
                    var c = new Vector3i(x, y, z);
                    var n = c; n[d] += side == 1 ? 1 : -1;
                    if (s(n.x, n.y, n.z)) continue;
                    int u = (d + 1) % 3, w = (d + 2) % 3;
                    var a = c; a[d] += side;
                    var b = a; b[u] += 1;
                    var e = b; e[w] += 1;
                    var f = a; f[w] += 1;
                    int ia = id(a), ib = id(b), ie = id(e), ig = id(f);
                    if (side == 1) { m.AppendTriangle(ia, ib, ie); m.AppendTriangle(ia, ie, ig); }
                    else { m.AppendTriangle(ia, ie, ib); m.AppendTriangle(ia, ig, ie); }
                }
            }
            return m;
        }
        static DMesh3 Box(Vector3d a, Vector3d b) { return Cells((x, y, z) => true, 1, 1, 1, a, b - a); }
        static DMesh3 U() { return Cells((x, y, z) => y == 0 || x != 1, 3, 3, 1, Vector3d.Zero, Vector3d.One); }
        static DMesh3 BoxAfterDeletedBox(DMesh3 deleted, DMesh3 kept)
        {
            var m = new DMesh3(deleted);
            MeshEditor.Append(m, kept);
            foreach (int t in deleted.TriangleIndices())
                m.RemoveTriangle(t);
            return m;
        }
        static int InsideOfCount(DMesh3 outer, DMesh3 inner)
        {
            var sort = new MeshSpatialSort();
            sort.AddMesh(outer, "outer");
            sort.AddMesh(inner, "inner");
            sort.Sort();
            return sort.Components[1].InsideOf.Count;
        }

        [Fact]
        public void Sort_MeshWithDeletedVertices_SameContainmentAsItsCompactCopy()
        {
            Vector3d one = Vector3d.One;
            DMesh3 outer = Box(-one, one), inside = BoxAfterDeletedBox(Box(-9 * one, 9 * one), Box(-0.5 * one, 0.5 * one));
            DMesh3 outside = BoxAfterDeletedBox(Box(0.2 * one, 0.4 * one), Box(new Vector3d(1.2, 2, 0.2), new Vector3d(1.8, 2.5, 0.8)));
            Assert.Equal(new[] { 1, 0 }, new[] { InsideOfCount(outer, new DMesh3(inside, true)), InsideOfCount(U(), new DMesh3(outside, true)) });
            Assert.Equal(new[] { 1, 0 }, new[] { InsideOfCount(outer, inside), InsideOfCount(U(), outside) });
        }

        [Fact]
        public void Sort_BarAcrossTheGapOfAU_IsNotInsideOfIt()
        {
            Assert.Equal(0, InsideOfCount(U(), Box(new Vector3d(0.5, 2, 0.3), new Vector3d(2.5, 2.5, 0.7))));
        }

        [Fact]
        public void Sort_FastWindingIso_IsTheLimitOfTheContainment()
        {
            DMesh3 open = Box(-Vector3d.One, Vector3d.One);
            foreach (int t in open.TriangleIndices().ToArray())
                if (open.GetTriCentroid(t).z > 0.9)
                    open.RemoveTriangle(t);
            Assert.Equal(10, open.TriangleCount);
            var sort = new MeshSpatialSort() { AllowOpenContainers = true, FastWindingIso = 0.9 };
            sort.AddMesh(open, "outer");
            sort.AddMesh(Box(-0.01 * Vector3d.One, 0.01 * Vector3d.One), "inner");
            sort.Sort();
            Assert.Empty(sort.Components[1].InsideOf);
        }
    }
}
