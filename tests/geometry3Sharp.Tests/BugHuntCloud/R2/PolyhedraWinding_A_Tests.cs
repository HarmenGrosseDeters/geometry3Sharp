using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class PolyhedraWinding_A_Tests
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

        [Fact]
        public void Contains_FlatClosedPart_NotBesideItInItsPlane()
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 1);
            Assert.True(m.IsClosed());
            Assert.False(new PolyhedraWinding(m).Contains(new Vector3d(0.9, 0.9, 0)));
        }

        [Fact]
        public void Contains_NotchOfASmallLFarFromTheOrigin_IsOutside()
        {
            const double cell = 0.0078125;
            foreach (double x0 in new[] { 0.0, 1e7 }) {
                var winding = new PolyhedraWinding(Cells((x, y, z) => x == 0 || y == 0, 2, 2, 1, new Vector3d(x0, 0, 0), cell * Vector3d.One));
                Assert.True(winding.Contains(new Vector3d(x0 + 0.5 * cell, 1.5 * cell, 0.5 * cell)));
                Assert.False(winding.Contains(new Vector3d(x0 + 1.5 * cell, 1.5 * cell, 0.5 * cell)), "x0 = " + x0);
            }
        }
    }
}
