using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // two parts that meet in a rim which each has with corners of its own (#4679)
    public class MeshAutoRepairRimsTests
    {
        static int[] Ring(DMesh3 m, double r, double z, int n, double phase = 0)
        {
            var v = new int[n];
            for (int i = 0; i < n; ++i) {
                double t = 2 * Math.PI * (i + phase) / n;
                v[i] = m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), z));
            }
            return v;
        }

        static void Band(DMesh3 m, int[] p, int[] q, bool flip = false)
        {
            void Tri(int a, int b, int c) => m.AppendTriangle(a, flip ? c : b, flip ? b : c);
            for (int i = 0, j = 0; i < p.Length || j < q.Length;) {
                if (j >= q.Length || (i < p.Length && (i + 1.0) / p.Length <= (j + 1.0) / q.Length)) {
                    Tri(p[i % p.Length], p[(i + 1) % p.Length], q[j % q.Length]);
                    ++i;
                } else {
                    Tri(p[i % p.Length], q[(j + 1) % q.Length], q[j % q.Length]);
                    ++j;
                }
            }
        }

        static void Disc(DMesh3 m, int[] p, double z, bool up, bool flip = false)
        {
            int c = m.AppendVertex(new Vector3d(0, 0, z));
            for (int i = 0; i < p.Length; ++i) {
                int a = p[i], b = p[(i + 1) % p.Length];
                if (up != flip)
                    m.AppendTriangle(c, a, b);
                else
                    m.AppendTriangle(c, b, a);
            }
        }

        // A tube with a pocket (radius 1, from z = 1 to the mouth) in three open parts: body, the ring at the mouth, and the lining. The ring has its own
        // corners on both rims. boxLength: a closed box beside it
        static DMesh3 Pocket(int coarse, int fine, double boxLength = 0, bool flipLining = false)
        {
            var m = new DMesh3();
            int[] b0 = Ring(m, 1.25, 0, coarse), b1 = Ring(m, 1.25, 5, coarse);
            Disc(m, b0, 0, false);
            Band(m, b0, b1);
            int[] e1 = Ring(m, 1.25, 5, fine), et = Ring(m, 1.3, 6, fine), e0 = Ring(m, 1, 5.4, fine);
            Band(m, e1, et);
            Band(m, et, e0);
            int[] l1 = Ring(m, 1, 5.4, coarse), l0 = Ring(m, 1, 1, coarse);
            Band(m, l1, l0, flipLining);
            Disc(m, l0, 1, true, flipLining);
            if (boxLength > 0) {
                var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(5 + boxLength / 2, 0, 2.5), new Vector3d(boxLength / 2, 1, 1)) };
                box.Generate();
                MeshEditor.Append(m, box.MakeDMesh());
            }
            return m;
        }

        static readonly Vector3d InPocket = new Vector3d(0.1, 0.2, 3), InWall = new Vector3d(1.12, 0.05, 3);

        static void AssertPocketOpen(DMesh3 result, int solids = 1)
        {
            Assert.True(result.IsClosed());
            Assert.Equal(solids, Components(result));
            var tree = new DMeshAABBTree3(result, true);
            Assert.False(tree.IsInside(InPocket), "the pocket is filled");
            Assert.True(tree.IsInside(InWall));
        }

        static int Components(DMesh3 m)
        {
            var c = new MeshConnectedComponents(m);
            c.FindConnectedT();
            return c.Count;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        [Theory]
        [InlineData(35, 147, false)]
        [InlineData(20, 120, false)]
        [InlineData(147, 35, false)]      // (the finer rims on body and lining)
        [InlineData(35, 147, true)]       // (the lining runs the other way round than the parts beside it)
        public void RimsWithOwnCorners_AreJoined_PocketStaysOpen(int coarse, int fine, bool flipLining)
        {
            var repair = new MeshAutoRepair(Pocket(coarse, fine, 0, flipLining));
            Assert.True(repair.Apply());
            AssertPocketOpen(repair.Mesh);
            // (the same model with one set of corners on each rim, which has no crack)
            var whole = new MeshAutoRepair(Pocket(147, 147));
            Assert.True(whole.Apply());
            Assert.InRange(Volume(repair.Mesh) / Volume(whole.Mesh), 0.97, 1.01);
        }

        // on master the pocket is filled from a box of this length on, and stays open beside a short one
        [Theory]
        [InlineData(0)]
        [InlineData(600)]
        [InlineData(3000)]
        public void RobustRepair_PocketStaysOpen_WhateverTheRestOfTheModel(double boxLength)
        {
            var repair = new MeshRobustRepair(Pocket(35, 147, boxLength));
            Assert.True(repair.Apply(), repair.ResultReason);
            AssertPocketOpen(repair.Mesh, boxLength > 0 ? 2 : 1);
        }

        [Fact]
        public void EqualInputs_GiveEqualResults_InEveryFrame()
        {
            DMesh3 input = Pocket(35, 147);
            var reference = new MeshAutoRepair(new DMesh3(input));
            Assert.True(reference.Apply());
            var again = new MeshAutoRepair(new DMesh3(input));
            Assert.True(again.Apply());
            AssertSame(reference.Mesh, again.Mesh);
            foreach (Similarity s in Similarity.All()) {
                var repair = new MeshAutoRepair(Invariance.Transformed(input, s));
                Assert.True(repair.Apply(), s.Name);
                DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    AssertSame(reference.Mesh, back);
                AssertPocketOpen(back);
                Assert.InRange(Volume(back) / Volume(reference.Mesh), 0.999, 1.001);
            }
        }

        static void AssertSame(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.Vertices().ToArray(), b.Vertices().ToArray());
            Assert.Equal(a.Triangles().ToArray(), b.Triangles().ToArray());
        }

        // two tubes, each closed at one end, mouth to mouth at a distance
        static DMesh3 TwoCups(int coarse, int fine, double apart, double phase = 0)
        {
            var m = new DMesh3();
            int[] a0 = Ring(m, 1, 0, coarse), a1 = Ring(m, 1, 2, coarse);
            Disc(m, a0, 0, false);
            Band(m, a0, a1);
            int[] b0 = Ring(m, 1, 2 + apart, fine, phase), b1 = Ring(m, 1, 4, fine, phase);
            Band(m, b0, b1);
            Disc(m, b1, 4, true);
            return m;
        }

        [Theory]
        [InlineData(12, 12, 0, 0.5, 1)]     // (the same count, turned by half a step: a gap of 3.4 % of the radius, within a tenth of an edge but more than a hundredth of the size)
        [InlineData(40, 150, 0.01, 0, 1)]
        [InlineData(40, 150, 0.2, 0, 2)]    // (farther apart than a tenth of an edge: two bodies, each closed by itself)
        [InlineData(40, 150, 0.022, 0, 2)]  // (within a hundredth of the size, but more than a tenth of an edge)
        [InlineData(12, 60, 0, 0, 2)]       // (chords too long to tell them from an opening)
        public void RimsAreJoinedOnlyWhereTheyRunAlongEachOther(int coarse, int fine, double apart, double phase, int bodies)
        {
            var repair = new MeshAutoRepair(TwoCups(coarse, fine, apart, phase));
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.Equal(coarse == 12 && fine == 12 ? 2 : bodies, Components(repair.Mesh));
        }

        // the strip joins neighbours only, also where a rim begins just before the first corner of the other one: a place taken at the wrong end of the rim
        // would make a fan across the whole ring
        [Theory]
        [InlineData(40, 150, -0.3)]
        [InlineData(40, 150, 0.3)]
        [InlineData(150, 40, -0.3)]
        [InlineData(150, 40, 0.3)]
        public void TheStripRunsBesideBothRims(int coarse, int fine, double phase)
        {
            var repair = new MeshAutoRepair(TwoCups(coarse, fine, 0.01, phase));
            Assert.True(repair.Apply());
            DMesh3 m = repair.Mesh;
            double longest = 1.1 * 2 * Math.Sin(Math.PI / Math.Min(coarse, fine));
            int strip = 0;
            foreach (Index3i t in m.Triangles()) {
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                double low = Math.Min(a.z, Math.Min(b.z, c.z)), high = Math.Max(a.z, Math.Max(b.z, c.z));
                if (low < 2 || high > 2.011 || high - low < 0.009)
                    continue;
                ++strip;
                Assert.InRange(Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a))), 0, longest);
            }
            Assert.Equal(coarse + fine, strip);
        }

        // a surface stored twice has each rim twice with the same corners: one rim, not two with corners of their own. A strip between them has no area, and
        // on a web model it made a later step drop a wall
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RimsOfASurfaceStoredTwice_AreNotPaired(bool turned)
        {
            DMesh3 m = TwoCups(40, 150, 5), copy = new DMesh3(m);
            if (turned)
                copy.ReverseOrientation();
            MeshEditor.Append(m, copy);
            var repair = new MeshAutoRepair(m);
            int joins = 0;
            repair.OnStage = (name, mesh) => joins += name == "join_matching_rims" ? 1 : 0;
            repair.Apply();
            Assert.Equal(0, joins);
        }

        [Fact]
        public void ThreeRimsAtOnePlace_AreNotPaired()
        {
            DMesh3 m = TwoCups(40, 150, 0);
            int[] c0 = Ring(m, 1, 2, 90), c1 = Ring(m, 1.5, 2, 90);
            Band(m, c1, c0);
            var repair = new MeshAutoRepair(m);
            int joins = 0;
            repair.OnStage = (name, mesh) => joins += name == "join_matching_rims" ? 1 : 0;
            Assert.True(repair.Apply());
            Assert.Equal(0, joins);
        }
    }
}
