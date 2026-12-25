using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    public class Frame3fB_01_VertexFrameNotAlongEdge
    {
        // DMesh3.GetVertexFrame: "one axis of the frame will be computed from projection of outgoing edge",
        // "by default, frame.Z is normal, and .X points along mesh edge", "if bFrameNormalY, then frame.Y is normal (X still ...)".
        // Input: tetrahedron O, X, Y, Z; vertex O with its outward normal n = -(1,1,1)/sqrt(3).
        // Exact: X = e - (e.n) n normalized for the edge e that was used, eg (1,0,0) -> (2,-1,-1)/sqrt(6) = (0.8165,-0.4082,-0.4082).
        // The code hands columns of length sin(phi) = 0.816 to Matrix3f.ToQuaternion: X is 1.3, 8.9 or 4.8 degrees off
        // (for the edges to X, Y, Z), eg (-0.5123, 0.8067, -0.2944) for the edge (0,1,0).
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void XAxisIsProjectedEdge(bool normalY)
        {
            DMesh3 mesh = new DMesh3();
            int o = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int a = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int c = mesh.AppendVertex(new Vector3d(0, 0, 1));
            mesh.AppendTriangle(o, b, a);
            mesh.AppendTriangle(o, a, c);
            mesh.AppendTriangle(o, c, b);
            mesh.AppendTriangle(a, b, c);
            mesh.EnableVertexNormals(Vector3f.AxisZ);
            Vector3d n = new Vector3d(-1, -1, -1) / Math.Sqrt(3);
            mesh.SetVertexNormal(o, (Vector3f)n);

            Frame3f f = mesh.GetVertexFrame(o, normalY);
            Vector3d x = f.X;
            double best = double.MaxValue;
            Vector3d want = Vector3d.Zero;
            foreach (int v in mesh.VtxVerticesItr(o)) {
                Vector3d e = mesh.GetVertex(v);
                Vector3d p = e - e.Dot(n) * n;
                p = p / Math.Sqrt(p.Dot(p));
                double angle = Math.Atan2(x.Cross(p).Length, x.Dot(p)) * 180.0 / Math.PI;
                if (angle < best) {
                    best = angle;
                    want = p;
                }
            }
            Assert.True(best < 0.01, "X should be the projected edge " + want + ", got " + x + ", " + best + " degrees off the nearest edge");
        }
    }


    public class Frame3fB_02_EpsilonEqualSign
    {
        // Name EpsilonEqual on a frame (origin and orientation); Quaternionf.SetToSlerp: "q and -q are the same rotation".
        // Input: the identity turned by 180 degrees about its Z axis twice, compared with the identity.
        // Exact: a turn by 360 degrees, all axes equal (rounding 2e-7), so equal at 1e-3. The rotation is stored as (0,0,0,-1),
        // the code compares w = -1 with w = 1 and returns false.
        [Fact]
        public void FullTurnIsEqual()
        {
            Frame3f f = Frame3f.Identity;
            Frame3f g = f.Rotated(180.0f, 2).Rotated(180.0f, 2);
            Assert.True(g.X.EpsilonEqual(f.X, 1e-5f) && g.Y.EpsilonEqual(f.Y, 1e-5f) && g.Z.EpsilonEqual(f.Z, 1e-5f), "setup: the axes agree");
            Assert.True(g.EpsilonEqual(f, 1e-3f), "expected EpsilonEqual = true for frames with the same origin and axes, got false: " + g + " and " + f);
        }

        // The same with one rotation each: -90 and 270 degrees about Z.
        [Fact]
        public void Minus90Is270()
        {
            Frame3f f = new Frame3f(Vector3f.Zero, Quaternionf.AxisAngleD(Vector3f.AxisZ, -90.0f));
            Frame3f g = new Frame3f(Vector3f.Zero, Quaternionf.AxisAngleD(Vector3f.AxisZ, 270.0f));
            Assert.True(g.EpsilonEqual(f, 1e-3f), "expected EpsilonEqual = true, got false: " + g + " and " + f);
        }
    }


    public class Frame3fB_03_RayPlaneShortDirection
    {
        // "If the ray is parallel to the plane, no intersection can be found, and we return Vector3f.Invalid".
        // Input: plane z = 0, ray from (0,0,5) along (8,0,-1) * 2^-20 (length 7.7e-6, 7.1 degrees to the plane, not parallel).
        // Exact: t = 5 * 2^20, hit (40, 0, 0); all steps are exact in float. The code compares |direction.N| = 9.5e-7
        // with 1e-6 whatever the length of the direction and returns Invalid.
        [Fact]
        public void DirectionLengthDoesNotMatter()
        {
            Frame3f plane = Frame3f.Identity;
            Vector3f origin = new Vector3f(0.0f, 0.0f, 5.0f);
            Vector3f dir = new Vector3f(8.0f, 0.0f, -1.0f);
            float s = 1.0f / 1048576.0f;
            Vector3f unscaled = plane.RayPlaneIntersection(origin, dir, 2);
            Vector3f scaled = plane.RayPlaneIntersection(origin, s * dir, 2);
            Assert.True(unscaled.EpsilonEqual(new Vector3f(40.0f, 0.0f, 0.0f), 1e-4f), "setup: hit of the long direction " + unscaled);
            Assert.True(scaled.EpsilonEqual(new Vector3f(40.0f, 0.0f, 0.0f), 1e-3f), "expected the hit (40,0,0), got " + scaled);
        }
    }


    public class Frame3fB_04_PlaneBehindRay
    {
        // "Compute intersection of ray with plane"; a ray has t >= 0 (Ray3f: "a ray, not a line: points behind the origin are
        // closest to the origin").
        // Input: plane z = 0, ray from (0,0,5) along (0,0,1): z only grows, there is no intersection.
        // The code takes t = -5 and returns (0,0,0), a point behind the ray.
        [Fact]
        public void FrameRayPlaneIntersection()
        {
            Vector3f hit = Frame3f.Identity.RayPlaneIntersection(new Vector3f(0.0f, 0.0f, 5.0f), new Vector3f(0.0f, 0.0f, 1.0f), 2);
            Assert.True(hit == Vector3f.Invalid, "expected Vector3f.Invalid (plane behind the ray), got " + hit);
        }

        // PlaneIntersectionTarget: "Compute ray-intersection with plane", same input. The code returns true with (0,0,0).
        [Fact]
        public void PlaneTarget()
        {
            PlaneIntersectionTarget target = new PlaneIntersectionTarget() { PlaneFrame = Frame3f.Identity, NormalAxis = 2 };
            Vector3d hit, normal;
            bool found = target.RayIntersect(new Ray3d(new Vector3d(0, 0, 5), new Vector3d(0, 0, 1)), out hit, out normal);
            Assert.False(found, "expected no hit (plane behind the ray), got " + hit);
        }
    }


    public class Frame3fB_05_ConstrainedAlignLongAxis
    {
        // Name ConstrainedAlignAxis: turn the frame about vAround so that its axis nAxis points to vTo. (No comment on the
        // length of vAround; AlignAxis takes vectors of any length.)
        // Input: identity, axis X, vTo = (0,1,0), vAround = (0,0,2).
        // Exact: 90 degrees about +Z, X = (0,1,0). The code builds the quaternion (0,0,2 sin45,cos45), which is not unit:
        // X = (1 - 2*2, 2*sqrt2*sqrt(1/2), 0) = (-3, 2, 0), no unit vector.
        [Fact]
        public void AroundAxisOfLength2()
        {
            Frame3f f = Frame3f.Identity;
            f.ConstrainedAlignAxis(0, new Vector3f(0.0f, 1.0f, 0.0f), new Vector3f(0.0f, 0.0f, 2.0f));
            Assert.True(f.X.EpsilonEqual(new Vector3f(0.0f, 1.0f, 0.0f), 1e-4f), "expected X = (0,1,0), got " + f.X + " of length " + f.X.Length);
        }
    }


    public class Frame3fB_06_ConstrainedAlignSmallAngle
    {
        // Name ConstrainedAlignAxis: the axis is aligned with vTo.
        // Input: identity, axis X, vTo = (cos a, sin a, 0) with a = 0.05 degrees = 8.727e-4 rad, about Z.
        // Exact: X = vTo, X.y = 8.727e-4. The code takes angles below 0.057 degrees as 0 and leaves X = (1,0,0).
        // AlignAxis on the same input is right to 1e-7.
        [Fact]
        public void ConstrainedAlignAxis()
        {
            double a = 0.05 * Math.PI / 180.0;
            Vector3f to = new Vector3f(Math.Cos(a), Math.Sin(a), 0.0);
            Frame3f free = Frame3f.Identity;
            free.AlignAxis(0, to);
            Assert.True(Math.Abs(free.X.y - Math.Sin(a)) < 1e-6, "setup: AlignAxis gives X.y = " + free.X.y);
            Frame3f f = Frame3f.Identity;
            f.ConstrainedAlignAxis(0, to, Vector3f.AxisZ);
            Assert.True(Math.Abs(f.X.y - Math.Sin(a)) < 5e-5, "expected X.y = " + Math.Sin(a) + ", got " + f.X.y);
        }

        // SolveMinRotation: "finds minimal rotation that aligns source frame with axes of target frame".
        // Input: source identity, target the identity turned by 0.05 degrees about Z. Exact: the result has the axes of the
        // target, X.targetY = 0. The code returns the source, X.targetY = -sin(0.05 degrees) = -8.727e-4.
        [Fact]
        public void SolveMinRotation()
        {
            Frame3f target = Frame3f.Identity.Rotated(0.05f, 2);
            Frame3f r = Frame3f.SolveMinRotation(Frame3f.Identity, target);
            float off = r.X.Dot(target.Y);
            Assert.True(Math.Abs(off) < 5e-5, "expected X aligned with the target (X.targetY = 0), got " + off);
        }
    }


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


    public class Frame3fB_10_SculptMoveEdgeLengths
    {
        // SculptCurveMove.Apply: "returns max edge length of moved vertices, after deformation".
        // Input: open curve (0,0,0),(1,0,0),(2,0,0), brush radius 100 with weight 1 everywhere, moved by (0,3,0): a rigid move.
        // Exact: both edges keep length 1, min = max = 1 (squared). The code measures from the moved vertex to the old position
        // of its neighbour: 1 + 9 = 10 for both.
        [Fact]
        public void RigidMoveKeepsEdgeLengths()
        {
            DCurve3 curve = new DCurve3();
            curve.AppendVertex(new Vector3d(0, 0, 0));
            curve.AppendVertex(new Vector3d(1, 0, 0));
            curve.AppendVertex(new Vector3d(2, 0, 0));
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 100, WeightFunc = (d, r) => 1.0 };
            op.BeginDeformation(new Frame3f(new Vector3f(1.0f, 0.0f, 0.0f)));
            SculptCurveDeformation.DeformInfo info = op.UpdateDeformation(new Frame3f(new Vector3f(1.0f, 3.0f, 0.0f)));
            for (int i = 0; i < 3; ++i)
                Assert.True((curve[i] - new Vector3d(i, 3, 0)).Length < 1e-6, "setup: vertex " + i + " is at " + curve[i]);
            Assert.True(Math.Abs(info.maxEdgeLenSqr - 1) < 1e-5 && Math.Abs(info.minEdgeLenSqr - 1) < 1e-5,
                "expected min = max = 1, got min = " + info.minEdgeLenSqr + ", max = " + info.maxEdgeLenSqr);
        }
    }


    public class Frame3fB_11_SculptMoveSlowBrush
    {
        // SculptCurveMove.Apply: "if we did not move brush far enough, don't do anything". The brush has moved far enough once
        // the small steps add up.
        // Input: the curve of test 10, 100 steps of 5e-5 along Y (5e-3 in all, 50 times the threshold of 1e-4).
        // Exact: the curve follows to y = 5e-3 (up to the threshold of 1e-4). UpdateDeformation sets the previous position also
        // when nothing was done, so every step is dropped: y = 0.
        [Fact]
        public void SmallStepsAddUp()
        {
            DCurve3 curve = new DCurve3();
            curve.AppendVertex(new Vector3d(0, 0, 0));
            curve.AppendVertex(new Vector3d(1, 0, 0));
            curve.AppendVertex(new Vector3d(2, 0, 0));
            SculptCurveMove op = new SculptCurveMove() { Curve = curve, Radius = 100, WeightFunc = (d, r) => 1.0 };
            op.BeginDeformation(new Frame3f(new Vector3f(1.0f, 0.0f, 0.0f)));
            for (int k = 1; k <= 100; ++k)
                op.UpdateDeformation(new Frame3f(new Vector3f(1.0, k * 5e-5, 0.0)));
            Assert.True(Math.Abs(curve[1].y - 5e-3) < 2e-4, "expected y = 0.005 (within 1e-4), got " + curve[1].y);
        }
    }
}
