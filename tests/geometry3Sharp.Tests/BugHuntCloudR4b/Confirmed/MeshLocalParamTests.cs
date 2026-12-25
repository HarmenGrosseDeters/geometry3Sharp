using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
{
    static class Frame3fB_Grid
    {
        // an N x N unit grid with 4 neighbours, as the callbacks of MeshLocalParam
        public static IEnumerable<int> Neighbours(int id, int n, Func<int, bool> allowed)
        {
            int i = id % n, j = id / n;
            if (i > 0 && allowed(id - 1)) yield return id - 1;
            if (i < n - 1 && allowed(id + 1)) yield return id + 1;
            if (j > 0 && allowed(id - n)) yield return id - n;
            if (j < n - 1 && allowed(id + n)) yield return id + n;
        }
    }

    public class Frame3fB_07_ExpMapOfTiltedPlane
    {
        // MeshLocalParam: "Local parameterization of a mesh around a seed (exponential map)". The exponential map of a plane is
        // the plane itself, so the UV of the point origin + i X + j Y of the seed frame is (i, j).
        // Input: a strip of 41 x 2 points with unit spacing in planes of several normals, seed at the first point.
        // Exact: UV (40, 0) at the end of the strip, rounding below 2e-5 there. The code gets sin(theta) as
        // sqrt(1 - cos^2): cos = 1 - 6e-8 gives sin = 3.45e-4 instead of 0, at every step; for the normal (1,2,3) the end
        // is 1.4e-2 off.
        [Fact]
        public void FlatStripKeepsItsCoordinates()
        {
            Vector3f[] normals = new Vector3f[] {
                new Vector3f(1.0f, 2.0f, 3.0f), new Vector3f(3.0f, 4.0f, 12.0f), new Vector3f(2.0f, 3.0f, 6.0f), new Vector3f(1.0f, 4.0f, 8.0f),
                new Vector3f(2.0f, 1.0f, 3.0f), new Vector3f(1.0f, 3.0f, 5.0f), new Vector3f(-2.0f, 5.0f, 4.0f), new Vector3f(3.0f, -1.0f, 2.0f)
            };
            const int nx = 41;
            double worst = 0;
            string text = "";
            foreach (Vector3f dir in normals) {
                Vector3f normal = dir.Normalized;
                Frame3f seed = new Frame3f(Vector3f.Zero, normal);
                Func<int, Vector3f> pos = (id) => (float)(id % nx) * seed.X + (float)(id / nx) * seed.Y;
                MeshLocalParam param = new MeshLocalParam(2 * nx, pos, (id) => normal, (id) => StripNeighbours(id, nx));
                param.UVMode = MeshLocalParam.UVModes.ExponentialMap;
                param.ComputeToMaxDistance(seed, new Index3i(0, 1, nx), 1000.0f);
                for (int id = 0; id < 2 * nx; ++id) {
                    Vector2f uv = param.GetUV(id);
                    double du = uv.x - (id % nx), dv = uv.y - (id / nx);
                    double err = Math.Sqrt(du * du + dv * dv);
                    if (err > worst) {
                        worst = err;
                        text = "normal " + dir + ": expected UV (" + (id % nx) + "," + (id / nx) + "), got " + uv.x + "," + uv.y;
                    }
                }
            }
            Assert.True(worst < 1e-3, text + ", off by " + worst);
        }

        static IEnumerable<int> StripNeighbours(int id, int nx)
        {
            int i = id % nx;
            if (i > 0) yield return id - 1;
            if (i < nx - 1) yield return id + 1;
            yield return (id < nx) ? id + nx : id - nx;
        }
    }

    public class Frame3fB_08_MaxUVDistanceIsSquared
    {
        // MeshLocalParam: "Get the maximum distance encountered during the Compute()" (MaxGraphDistance, MaxUVDistance).
        // Input: flat 11 x 11 unit grid, seed in the middle, fMaxGraphDistance = 3.5, so that the run ends early.
        // Exact: the points within graph distance 3 get a UV, the farthest is (3,0): distance 3. The early return skips the
        // square root at the end of the method, the code gives 9.
        [Fact]
        public void EarlyEnd()
        {
            const int n = 11;
            int mid = 5 * n + 5;
            MeshLocalParam param = new MeshLocalParam(n * n, (id) => new Vector3f((float)(id % n - 5), (float)(id / n - 5), 0.0f),
                (id) => Vector3f.AxisZ, (id) => Frame3fB_Grid.Neighbours(id, n, (k) => true));
            param.UVMode = MeshLocalParam.UVModes.ExponentialMap;
            param.ComputeToMaxDistance(Frame3f.Identity, new Index3i(mid, mid + 1, mid + n), 3.5f);
            double want = 0;
            param.ApplyUVs((id, uv) => { want = Math.Max(want, uv.Length); });
            Assert.True(Math.Abs(want - 3) < 1e-5, "setup: the largest UV length is " + want);
            Assert.True(Math.Abs(param.MaxUVDistance - 3) < 1e-4, "expected MaxUVDistance = 3, got " + param.MaxUVDistance);
        }
    }

    public class Frame3fB_09_MaxUVDistanceAfterReset
    {
        // Reset() on MeshLocalParam, then a second Compute: MaxUVDistance is "the maximum distance encountered during the Compute()".
        // Input: flat 11 x 11 unit grid, seed in the middle, the whole grid first; then Reset and only the 3 x 3 points around the seed.
        // Exact: sqrt(50) = 7.071, then sqrt(2) = 1.414. Reset leaves the old 7.071, which is then compared with squared
        // distances: the code gives sqrt(7.071) = 2.659.
        [Fact]
        public void SecondRun()
        {
            const int n = 11;
            int mid = 5 * n + 5;
            int range = 5;
            Func<int, bool> allowed = (k) => Math.Abs(k % n - 5) <= range && Math.Abs(k / n - 5) <= range;
            MeshLocalParam param = new MeshLocalParam(n * n, (id) => new Vector3f((float)(id % n - 5), (float)(id / n - 5), 0.0f),
                (id) => Vector3f.AxisZ, (id) => Frame3fB_Grid.Neighbours(id, n, allowed));
            param.UVMode = MeshLocalParam.UVModes.ExponentialMap;
            param.ComputeToMaxDistance(Frame3f.Identity, new Index3i(mid, mid + 1, mid + n), 1000.0f);
            Assert.True(Math.Abs(param.MaxUVDistance - Math.Sqrt(50)) < 1e-4, "setup: first run " + param.MaxUVDistance);
            param.Reset();
            range = 1;
            param.ComputeToMaxDistance(Frame3f.Identity, new Index3i(mid, mid + 1, mid + n), 1000.0f);
            Assert.True(Math.Abs(param.MaxUVDistance - Math.Sqrt(2)) < 1e-4, "expected MaxUVDistance = " + Math.Sqrt(2) + ", got " + param.MaxUVDistance);
        }
    }
}
