using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class RevolveGeneratorTests
    {
        static MeshGenerator Revolve(Vector3d[] profile, bool curveAxis, bool capped, bool shared = true, int slices = 8)
        {
            MeshGenerator gen = curveAxis
                ? (MeshGenerator)new Curve3Curve3RevolveGenerator() { Curve = profile, Axis = new[] { Vector3d.Zero, new Vector3d(0, 5, 0) },
                    Capped = capped, NoSharedVertices = !shared, Slices = slices }
                : new Curve3Axis3RevolveGenerator() { Curve = profile, Capped = capped, NoSharedVertices = !shared, Slices = slices };
            return gen.Generate();
        }

        static double Volume(MeshGenerator gen) => gen.triangles.AsIndex3i().Sum(t =>
            gen.vertices[t.a].Dot(gen.vertices[t.b].Cross(gen.vertices[t.c])) / 6);

        static readonly Vector3d[] Dome = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1.2, 1, 0),
            new Vector3d(0.7, 2, 0), new Vector3d(0, 2.4, 0) };

        // every vertex normal looks to the side its triangles face: a dome with both ends on the axis, a waist, both
        // directions of the profile and of the winding
        [Theory]
        [InlineData(false, false, false)]
        [InlineData(false, true, false)]
        [InlineData(true, false, false)]
        [InlineData(true, true, false)]
        [InlineData(false, true, true)]
        public void NormalsAgreeWithTheTriangles_AndTheSolidFacesOutward(bool curveAxis, bool descending, bool clockwise)
        {
            Vector3d[] profile = descending ? Enumerable.Reverse(Dome).ToArray() : Dome;
            MeshGenerator gen = curveAxis
                ? (MeshGenerator)new Curve3Curve3RevolveGenerator() { Curve = profile, Axis = new[] { Vector3d.Zero, new Vector3d(0, 5, 0) },
                    Capped = false, NoSharedVertices = false, Clockwise = clockwise }
                : new Curve3Axis3RevolveGenerator() { Curve = profile, Capped = false, NoSharedVertices = false, Clockwise = clockwise };
            gen.Generate();
            double sign = clockwise ? -1 : 1;
            Assert.True(sign * Volume(gen) > 5);
            foreach (Index3i t in gen.triangles.AsIndex3i()) {
                Vector3d face = (gen.vertices[t.b] - gen.vertices[t.a]).Cross(gen.vertices[t.c] - gen.vertices[t.a]);
                if (face.Length < 1e-6)     // the second triangle of a quad at a pole
                    continue;
                for (int k = 0; k < 3; ++k)
                    Assert.True(sign * face.Normalized.Dot((Vector3d)gen.normals[t[k]]) > 0.4);
            }
            // the first ring is a pole: the flat bottom, or the slope of the tip
            if (descending)
                Assert.True(gen.normals[0].y > 0.8f);
            else
                Assert.Equal(-1.0f, gen.normals[0].y, 2);
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(true, false)]
        [InlineData(false, true)]
        [InlineData(true, true)]
        public void Caps_FaceOutwardForEitherDirection(bool curveAxis, bool shared)
        {
            var profile = new[] { new Vector3d(1, 2, 0), new Vector3d(1, 0, 0) };
            MeshGenerator gen = Revolve(profile, curveAxis, true, shared);
            Assert.True(Volume(gen) > 5);
            foreach (Index3i t in gen.triangles.AsIndex3i()) {
                Vector3d face = (gen.vertices[t.b] - gen.vertices[t.a]).Cross(gen.vertices[t.c] - gen.vertices[t.a]).Normalized;
                for (int k = 0; k < 3; ++k) {
                    // with shared vertices a ring belongs to the side and to a cap
                    if (shared == false || Math.Abs(face.y) < 0.5)
                        Assert.True(face.Dot((Vector3d)gen.normals[t[k]]) > 0.9);
                }
            }
        }

        // a point on the axis far from the origin is off it by rounding only: its normal is that of the tip, not of the noise
        [Fact]
        public void Poles_FarFromTheOrigin_KeepTheirNormals()
        {
            var random = new Random(3898);
            var plain = new Curve3Axis3RevolveGenerator() { Curve = Dome, Capped = false, Slices = 8 };
            plain.Generate();
            for (int round = 0; round < 100; ++round) {
                var frame = new Frame3f(new Vector3f(3000, -2000, 1000), Quaternionf.AxisAngleD((Vector3f)new Vector3d(random.NextDouble() - 0.5,
                    random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized, (float)(360 * random.NextDouble())));
                var gen = new Curve3Axis3RevolveGenerator() { Curve = Dome.Select(p => frame.FromFrameP(p)).ToArray(), Axis = frame,
                    Capped = false, Slices = 8 };
                gen.Generate();
                for (int k = 0; k < gen.vertices.Count; ++k)
                    Assert.True(((Vector3d)(frame.Rotation * plain.normals[k])).Dot((Vector3d)gen.normals[k]) > 0.999, "round " + round + " vertex " + k);
            }
        }

        // a closed profile: the normals at the seam of the loop are those of the loop, not of an open end
        [Fact]
        public void Torus_NormalsAtTheSeamOfTheProfile()
        {
            var profile = Enumerable.Range(0, 13).Select(i => new Vector3d(3 + Math.Cos(Math.PI * i / 6), Math.Sin(Math.PI * i / 6), 0)).ToArray();
            profile[12] = profile[0];
            MeshGenerator gen = Revolve(profile, false, false, false);
            for (int k = 0; k < gen.vertices.Count; ++k) {
                Vector3d v = gen.vertices[k];
                Vector3d center = 3 * new Vector3d(v.x, 0, v.z).Normalized;
                Assert.True((v - center).Normalized.Dot((Vector3d)gen.normals[k]) > 0.999);
            }
        }

        // a flat ring has no volume: it keeps the orientation of its profile's direction, also in a turned frame far
        // from the origin, where the rounding leaves a little of either sign
        [Fact]
        public void FlatRing_IsNotTurnedByRounding()
        {
            var random = new Random(3898);
            for (int round = 0; round < 200; ++round) {
                var frame = new Frame3f(new Vector3f(30, -20, 10), (Vector3f)new Vector3d(random.NextDouble() - 0.5,
                    random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized);
                Vector3d axis = frame.Z, out_ = frame.X, height = (Vector3d)frame.Origin + 0.3 * axis;
                var gen = new Curve3Axis3RevolveGenerator() { Curve = new[] { height + out_, height + 2 * out_ }, Axis = frame,
                    RevolveAxis = 2, Capped = false, Slices = 7 };
                gen.Generate();
                // the profile runs away from the axis, at the angle 0: that way round, the triangles face against the axis
                Assert.All(gen.normals.AsVector3f(), n => Assert.True(((Vector3d)n).Dot(axis) < -0.99, "round " + round));
            }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void RevolveAxis_AnyOfTheThree_GivesAnOutwardCylinder(int axis)
        {
            Vector3d along = Vector3d.Zero, out_ = Vector3d.Zero;
            along[axis] = 3;
            out_[(axis + 1) % 3] = 2;
            var gen = new Curve3Axis3RevolveGenerator() { Curve = new[] { out_, out_ + along }, RevolveAxis = axis };
            gen.Generate();
            Assert.True(Volume(gen) > 30);
            Vector3f cap = gen.normals[gen.endCapCenterIndex];
            Assert.Equal(1.0f, cap[axis], 5);
            Assert.Throws<ArgumentOutOfRangeException>(() => new Curve3Axis3RevolveGenerator() { Curve = gen.Curve, RevolveAxis = 3 }.Generate());
        }

        // powers of two give the same mesh and normals, and a second run on one generator too
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ScaledAndRepeated_SameResult(bool curveAxis)
        {
            MeshGenerator plain = Revolve(Dome, curveAxis, true);
            Vector3f[] normals = plain.normals.AsVector3f().ToArray();
            Index3i[] triangles = plain.triangles.AsIndex3i().ToArray();
            plain.Generate();
            Assert.Equal(normals, plain.normals.AsVector3f());
            Assert.Equal(triangles, plain.triangles.AsIndex3i());
            foreach (double scale in new[] { 1.0 / 1024, 1024.0 }) {
                Vector3d[] profile = Dome.Select(p => scale * p).ToArray();
                MeshGenerator scaled = curveAxis
                    ? (MeshGenerator)new Curve3Curve3RevolveGenerator() { Curve = profile, Axis = new[] { Vector3d.Zero, new Vector3d(0, 5 * scale, 0) }, Slices = 8, NoSharedVertices = false }
                    : new Curve3Axis3RevolveGenerator() { Curve = profile, Slices = 8, NoSharedVertices = false };
                scaled.Generate();
                Assert.Equal(triangles, scaled.triangles.AsIndex3i());
                Assert.Equal(normals, scaled.normals.AsVector3f());
            }
        }
    }
}
