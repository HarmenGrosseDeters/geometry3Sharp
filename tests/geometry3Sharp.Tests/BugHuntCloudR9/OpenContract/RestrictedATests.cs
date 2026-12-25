using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.RestrictedA
{
    [Trait("BugHunt", "OpenContract")]
    public class RestrictedATests
    {
        // the unit cube: 8 vertices, 12 triangles, outward
        static DMesh3 UnitCube()
        {
            var m = new DMesh3();
            double[,] p = { { 0, 0, 0 }, { 0, 1, 0 }, { 1, 1, 0 }, { 1, 0, 0 }, { 0, 0, 1 }, { 1, 0, 1 }, { 1, 1, 1 }, { 0, 1, 1 } };
            int[,] t = { { 0, 1, 2 }, { 0, 2, 3 }, { 4, 5, 6 }, { 4, 6, 7 }, { 0, 4, 7 }, { 0, 7, 1 }, { 3, 2, 6 }, { 3, 6, 5 },
                         { 0, 3, 5 }, { 0, 5, 4 }, { 1, 7, 6 }, { 1, 6, 2 } };
            for (int i = 0; i < 8; ++i) m.AppendVertex(new Vector3d(p[i, 0], p[i, 1], p[i, 2]));
            for (int i = 0; i < 12; ++i) m.AppendTriangle(t[i, 0], t[i, 1], t[i, 2]);
            return m;
        }

        // a turn about axis 0, 1 or 2 with cosine c and sine s
        static Vector3d Turn(Vector3d p, int axis, double c, double s)
        {
            if (axis == 0) return new Vector3d(p.x, c * p.y - s * p.z, s * p.y + c * p.z);
            if (axis == 1) return new Vector3d(s * p.z + c * p.x, p.y, c * p.z - s * p.x);
            return new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z);
        }

        // the distance of p to the surface of the cube [0, 1]^3
        static double DistanceToUnitCube(Vector3d p)
        {
            double out2 = 0, inside = double.MaxValue;
            for (int k = 0; k < 3; ++k) {
                double o = Math.Max(0, Math.Max(-p[k], p[k] - 1));
                out2 += o * o;
                inside = Math.Min(inside, Math.Min(p[k], 1 - p[k]));
            }
            return out2 > 0 ? Math.Sqrt(out2) : inside;
        }

        // the unit cube with n x n squares on each side
        static DMesh3 GridCube(int n)
        {
            var m = new DMesh3();
            var ids = new Dictionary<int, int>();
            Func<int, int, int, int> id = (i, j, k) => {
                int key = i + (n + 1) * (j + (n + 1) * k), v;
                if (!ids.TryGetValue(key, out v)) { v = m.AppendVertex(new Vector3d(i / (double)n, j / (double)n, k / (double)n)); ids[key] = v; }
                return v;
            };
            Action<int, int, int, int> quad = (a, b, c, d) => { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); };
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    quad(id(i, j, 0), id(i, j + 1, 0), id(i + 1, j + 1, 0), id(i + 1, j, 0));
                    quad(id(i, j, n), id(i + 1, j, n), id(i + 1, j + 1, n), id(i, j + 1, n));
                    quad(id(0, i, j), id(0, i, j + 1), id(0, i + 1, j + 1), id(0, i + 1, j));
                    quad(id(n, i, j), id(n, i + 1, j), id(n, i + 1, j + 1), id(n, i, j + 1));
                    quad(id(i, 0, j), id(i + 1, 0, j), id(i + 1, 0, j + 1), id(i, 0, j + 1));
                    quad(id(i, n, j), id(i, n, j + 1), id(i + 1, n, j + 1), id(i + 1, n, j));
                }
            return m;
        }

        // CertifiedRemesher.cs:71: "no sample is inserted closer than this to another one". The initial samples are held
        // 4 MaxBallRadius apart only: here grid points 0.5 apart
        [Fact]
        public void MinSeparation_HoldsForTheInitialSamplesToo()
        {
            var op = new CertifiedRemesher { MaxBallRadius = 0.1, MinSeparation = 0.6 };
            op.Compute(GridCube(4));
            Assert.NotEqual(CertifiedRemesher.ResultStatus.InvalidInput, op.Status);
            var p = new List<Vector3d>();
            foreach (int v in op.Result.VertexIndices()) p.Add(op.Result.GetVertex(v));
            double closest = double.MaxValue;
            for (int i = 0; i < p.Count; ++i)
                for (int j = i + 1; j < p.Count; ++j) closest = Math.Min(closest, p[i].Distance(p[j]));
            Assert.True(closest >= 0.6 - 1e-9, "two of the " + p.Count + " samples are " + closest + " apart, MinSeparation 0.6");
        }
    }
}
