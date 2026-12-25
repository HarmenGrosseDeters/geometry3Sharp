using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3930: GridBox3Generator and Sphere3Generator_NormalizedCube on turned, shifted and flat boxes.
    /// </summary>
    public class GridBoxGeneratorTests
    {
        static double SignedVolume(DMesh3 m, Vector3d about)
        {
            double vol = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a) - about, b = m.GetVertex(t.b) - about, c = m.GetVertex(t.c) - about;
                vol += a.Dot(b.Cross(c)) / 6;
            }
            return vol;
        }

        static Box3d Turned(Matrix3d r, Vector3d center, Vector3d extent)
        {
            return new Box3d(center, r * Vector3d.AxisX, r * Vector3d.AxisY, r * Vector3d.AxisZ, extent);
        }

        static Matrix3d RandomRotation(Random rng)
        {
            Func<double> angle = () => rng.NextDouble() * 360;
            return Matrix3d.AxisAngleD(Vector3d.AxisZ, angle()) * Matrix3d.AxisAngleD(Vector3d.AxisY, angle())
                * Matrix3d.AxisAngleD(Vector3d.AxisX, angle());
        }

        static void CheckBox(Box3d box, int edgeVertices)
        {
            var gen = new GridBox3Generator { Box = box, EdgeVertices = edgeVertices };
            DMesh3 m = gen.Generate().MakeDMesh();
            int q = edgeVertices - 1;
            Assert.Equal(8 + 12 * (q - 1) + 6 * (q - 1) * (q - 1), m.VertexCount);
            Assert.Equal(12 * q * q, m.TriangleCount);
            Assert.True(m.IsClosed());
            double volume = 8 * box.Extent.x * box.Extent.y * box.Extent.z;
            Assert.InRange(SignedVolume(m, box.Center), volume - 1e-9, volume + 1e-9);
            foreach (int vid in m.VertexIndices()) {
                Vector3d d = m.GetVertex(vid) - box.Center;
                Assert.InRange(Math.Abs(d.Dot(box.AxisX)), 0, box.Extent.x + 1e-9);
                Assert.InRange(Math.Abs(d.Dot(box.AxisY)), 0, box.Extent.y + 1e-9);
                Assert.InRange(Math.Abs(d.Dot(box.AxisZ)), 0, box.Extent.z + 1e-9);
                Assert.True(d.Dot((Vector3d)gen.normals[vid]) >= 0, "normal of vertex " + vid + " points into the box");
            }
        }

        [Theory]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(5)]
        public void TurnedBoxes_KeepAllCorners(int edgeVertices)
        {
            var rng = new Random(3930);
            for (int i = 0; i < 100; ++i)
                CheckBox(Turned(RandomRotation(rng), i % 2 == 0 ? Vector3d.Zero : new Vector3d(10, -7, 3), new Vector3d(1, 2, 3)), edgeVertices);
            // about one axis, by the 3-4-5 angle
            CheckBox(new Box3d(Vector3d.Zero, new Vector3d(0.8, 0.6, 0), new Vector3d(-0.6, 0.8, 0), Vector3d.AxisZ,
                new Vector3d(2, 0.5, 1)), edgeVertices);
        }

        // an upright box away from the origin: the shared normals are measured from the center of the box
        [Fact]
        public void ShiftedBox_SharedNormalsPointAwayFromTheCenter()
        {
            var c = new Vector3d(10, 0, 0);
            var gen = new GridBox3Generator { Box = new Box3d(c, Vector3d.One), EdgeVertices = 3 };
            gen.Generate();
            int onEdges = 0;
            for (int i = 0; i < gen.vertices.Count; ++i) {
                Vector3d d = gen.vertices[i] - c;
                if (Math.Abs(d.x) + Math.Abs(d.y) + Math.Abs(d.z) < 1.5)
                    continue;       // (the middle of a face has the face normal)
                ++onEdges;
                Assert.InRange(((Vector3d)gen.normals[i]).Distance(d.Normalized), 0, 1e-6);
            }
            Assert.Equal(20, onEdges);
            CheckBox(gen.Box, 4);
        }

        [Theory]
        [InlineData(100)]
        [InlineData(0)]
        public void FlatBox_HasOnlyVerticesOfItsOwn(double x)
        {
            var box = new Box3d(new Vector3d(x, 0, 0), new Vector3d(1, 1, 0));
            CheckBox(box, 4);
            var gen = new GridBox3Generator { Box = box, EdgeVertices = 4 };
            DMesh3 m = gen.Generate().MakeDMesh();
            Assert.All(m.VertexIndices(), vid => Assert.True(m.VtxVerticesItr(vid).Any(), "unused vertex " + vid));
        }

        static void CheckSphere(Box3d box, Vector3d center, double radius)
        {
            var gen = new Sphere3Generator_NormalizedCube { Box = box, Radius = radius, EdgeVertices = 6 };
            DMesh3 m = gen.Generate().MakeDMesh();
            Assert.Equal(box.Center, gen.Box.Center);
            Assert.Equal(box.Extent, gen.Box.Extent);       // the input box is not changed
            Assert.Equal(12 * 25, m.TriangleCount);
            Assert.True(m.IsClosed());
            foreach (int vid in m.VertexIndices())
                Assert.InRange(m.GetVertex(vid).Distance(center), radius * (1 - 1e-6), radius * (1 + 1e-6));
            // the same grid on a sphere as from the default box, in the frame of the box
            var reference = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 6 };
            reference.Generate();
            for (int i = 0; i < gen.vertices.Count; ++i) {
                Vector3d r = reference.vertices[i];
                Vector3d expected = center + r.x * box.AxisX + r.y * box.AxisY + r.z * box.AxisZ;
                Assert.InRange(gen.vertices[i].Distance(expected), 0, radius * 1e-6);
            }
        }

        [Fact]
        public void Sphere_OfTurnedAndFlatBoxes_IsTheWholeSphere()
        {
            var rng = new Random(3930);
            for (int i = 0; i < 50; ++i)
                CheckSphere(Turned(RandomRotation(rng), new Vector3d(1, 2, 3), new Vector3d(1, 2, 3)), new Vector3d(1, 2, 3), 2);
            CheckSphere(new Box3d(new Vector3d(1, 2, 3)), new Vector3d(1, 2, 3), 2);     // given by its center only
            CheckSphere(new Box3d(Vector3d.Zero), Vector3d.Zero, 2);
            CheckSphere(new Box3d(new Vector3d(1, 2, 3), new Vector3d(1, 0, 1)), new Vector3d(1, 2, 3), 0.5);
            CheckSphere(new Box3d(new Vector3d(1e9, 0, 0), new Vector3d(1e-9, 1e-9, 1e-9)), new Vector3d(1e9, 0, 0), 2);
            CheckSphere(new Box3d(Vector3d.Zero, 1e-200 * Vector3d.One), Vector3d.Zero, 2);
            CheckSphere(new Box3d(new Vector3d(1e17, 0, 0)), new Vector3d(1e17, 0, 0), 1e12);       // the spacing of doubles is 16 there
        }

        // the box moved with the similarity gives the moved mesh (2^k scales bit for bit)
        [Fact]
        public void TurnedBox_Invariance()
        {
            var turn = Matrix3d.AxisAngleD(Vector3d.AxisZ, 37) * Matrix3d.AxisAngleD(Vector3d.AxisY, 52);
            var center = new Vector3d(0.25, -0.5, 0.75);
            var reference = new GridBox3Generator { Box = Turned(turn, center, new Vector3d(1, 2, 3)), EdgeVertices = 4 };
            reference.Generate();
            foreach (var sim in Similarity.All()) {
                var gen = new GridBox3Generator {
                    Box = Turned(sim.Rotation * turn, sim.Apply(center), sim.ApplyLength(1) * new Vector3d(1, 2, 3)),
                    EdgeVertices = 4
                };
                gen.Generate();
                Assert.Equal(reference.triangles.Count, gen.triangles.Count);
                for (int i = 0; i < reference.triangles.Count; ++i)
                    Assert.Equal(reference.triangles[i], gen.triangles[i]);
                Assert.Equal(reference.vertices.Count, gen.vertices.Count);
                for (int i = 0; i < reference.vertices.Count; ++i) {
                    Vector3d back = sim.Inverse(gen.vertices[i]);
                    if (sim.IsExact)
                        Assert.Equal(reference.vertices[i], back);
                    else
                        Assert.InRange(back.Distance(reference.vertices[i]), 0, 1e-9 + 100 * sim.Resolution(4));
                }
            }
        }
    }
}
