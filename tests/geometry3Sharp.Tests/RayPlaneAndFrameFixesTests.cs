using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Bug hunt wave R4b (#3930): planes behind a ray, short directions, and frames whose quaternions differ in sign only
    public class RayPlaneAndFrameFixesTests
    {
        [Theory]
        [InlineData(5, 1, false)]       // pointing away
        [InlineData(5, -1, true)]
        [InlineData(-5, 1, true)]
        [InlineData(-5, -1, false)]
        [InlineData(0, 1, true)]        // the origin lies on the plane
        [InlineData(0, -1, true)]
        public void PlaneBehindTheRay_IsNoHit(double z, double dz, bool hits)
        {
            for (int axis = 0; axis < 3; ++axis) {
                Vector3f origin = new Vector3f(1, 2, 3), from = origin, direction = Vector3f.Zero;
                from[axis] += (float)z;
                from[(axis + 1) % 3] += 7;
                direction[axis] = (float)dz;
                var frame = new Frame3f(origin);
                Vector3f expected = from;
                expected[axis] = origin[axis];

                Vector3f hit = frame.RayPlaneIntersection(from, direction, axis);
                Assert.Equal(hits ? expected : Vector3f.Invalid, hit);

                var target = new PlaneIntersectionTarget() { PlaneFrame = frame, NormalAxis = axis };
                Assert.Equal(hits, target.RayIntersect(new Ray3d(from, direction), out Vector3d hitD, out Vector3d normal));
                Assert.Equal((Vector3d)(hits ? expected : Vector3f.Invalid), hitD);
                Assert.Equal(1.0, normal[axis]);
            }
        }

        // the hit does not depend on the length of the direction; a parallel or a zero direction has none
        [Fact]
        public void RayPlaneIntersection_WithDirectionsOfAnyLength()
        {
            var frame = new Frame3f(new Vector3f(0, 0, 1));
            foreach (float length in new[] { 1e-30f, 1e-10f, 1e-6f, 1e-3f, 1f, 1e3f, 1e6f }) {
                Vector3f hit = frame.RayPlaneIntersection(new Vector3f(1, 1, 5), length * new Vector3f(3, 0, -4), 2);
                Assert.True(hit.EpsilonEqual(new Vector3f(4, 1, 1), 1e-5f), "length " + length + ": " + hit);
                Assert.Equal(Vector3f.Invalid, frame.RayPlaneIntersection(new Vector3f(1, 1, 5), length * Vector3f.AxisX, 2));
                if (length <= 1)
                    Assert.Equal(Vector3f.Invalid, frame.RayPlaneIntersection(new Vector3f(1, 1, 5), length * new Vector3f(1, 0, -1e-7f), 2));
            }
            Assert.Equal(Vector3f.Invalid, frame.RayPlaneIntersection(new Vector3f(1, 1, 5), Vector3f.Zero, 2));
        }

        // a long direction at a small angle was accepted before and still is
        [Fact]
        public void RayPlaneIntersection_LongDirectionAtASmallAngle()
        {
            Vector3f hit = Frame3f.Identity.RayPlaneIntersection(new Vector3f(0, 0, 1), new Vector3f(1000, 0, -1e-4f), 2);
            Assert.True(Math.Abs(hit.x - 1e7f) <= 10 && Math.Abs(hit.z) <= 1e-6f, hit.ToString());
        }

        [Fact]
        public void FrameEpsilonEqual_IgnoresTheSignOfTheQuaternion()
        {
            Frame3f turned = Frame3f.Identity;
            for (int i = 0; i < 4; ++i)
                turned.Rotate(Quaternionf.AxisAngleD(Vector3f.AxisZ, 90.0f));
            Assert.True(turned.Rotation.w < 0);
            Assert.True(turned.EpsilonEqual(Frame3f.Identity, 1e-4f));
            Assert.True(Frame3f.Identity.EpsilonEqual(turned, 1e-4f));

            var random = new Random(39311);
            float next() { return (float)(2 * random.NextDouble() - 1); }
            for (int k = 0; k < 500; ++k) {
                Quaternionf q = Quaternionf.AxisAngleD(new Vector3f(next(), next(), next()).Normalized, 180 * next());
                Vector3f p = new Vector3f(next(), next(), next());
                var f = new Frame3f(p, q);
                Assert.True(f.EpsilonEqual(new Frame3f(p, new Quaternionf(-q.x, -q.y, -q.z, -q.w)), 0));
                Assert.True(f.EpsilonEqual(new Frame3f(p, f.X, f.Y, f.Z), 1e-5f));
                Assert.False(f.EpsilonEqual(new Frame3f(p + new Vector3f(0, 0.01f, 0), q), 1e-3f));
                Frame3f other = f;
                other.Rotate(Quaternionf.AxisAngleD(new Vector3f(next(), next(), next()).Normalized, 5 + 350 * (float)random.NextDouble()));
                Assert.False(f.EpsilonEqual(other, 1e-3f));
                // one sign alone is another rotation
                if (Math.Abs(q.x) > 0.01 && Math.Abs(q.y) > 0.01)
                    Assert.False(f.EpsilonEqual(new Frame3f(p, new Quaternionf(-q.x, q.y, q.z, q.w)), 1e-3f));
            }
        }
    }
}
