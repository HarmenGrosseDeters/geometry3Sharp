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
        [InlineData(40, 150, 75.3)]     // (the second rim starts half way round)
        [InlineData(150, 40, 20.3)]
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

        // the cross-section of a thin curved slot: a rim that passes close to itself
        static int[] Slot(DMesh3 m, double width, double z, int n, double phase)
        {
            var v = new int[n];
            for (int i = 0; i < n; ++i) {
                double u = 2 * ((i + phase) % n) / n;      // 0..1 along the outer arc, 1..2 back along the inner one
                double t = 1.8 * Math.PI * (u < 1 ? u : 2 - u), r = u < 1 ? 1 + width : 1;
                v[i] = m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), z));
            }
            return v;
        }

        // the nearest point of such a rim can lie on its other side, and a strip made by that place would be a fan across the whole curve: no join
        [Theory]
        [InlineData(40, 150, 0.004)]
        [InlineData(64, 150, 0.002)]
        [InlineData(40, 230, 0.008)]
        public void ARimThatPassesCloseToItself_GetsNoFan(int coarse, int fine, double width)
        {
            var m = new DMesh3();
            int[] a0 = Slot(m, width, 0, coarse, 0), a1 = Slot(m, width, 2, coarse, 0);
            Band(m, a0, a1);
            int[] b0 = Slot(m, width, 2.005, fine, 0), b1 = Slot(m, width, 4, fine, 0);
            Band(m, b0, b1);
            var repair = new MeshAutoRepair(m);
            int joins = 0;
            repair.OnStage = (name, mesh) => joins += name == "join_matching_rims" ? 1 : 0;
            repair.Apply();
            Assert.Equal(0, joins);
        }

        // a unit cube with a square pocket whose walls stand `gap` inside the rim of its opening, and no floor: both rims have 4 corners (#1786)
        static DMesh3 SquarePocket(double depth, double gap)
        {
            var m = new DMesh3();
            int V(double x, double y, double z) => m.AppendVertex(new Vector3d(x, y, z));
            void Quad(int a, int b, int c, int d)
            {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            int[] low = { V(0, 0, 0), V(1, 0, 0), V(1, 1, 0), V(0, 1, 0) }, up = { V(0, 0, 1), V(1, 0, 1), V(1, 1, 1), V(0, 1, 1) };
            Quad(low[0], low[3], low[2], low[1]);
            for (int i = 0; i < 4; ++i)
                Quad(low[i], low[(i + 1) % 4], up[(i + 1) % 4], up[i]);
            double x0 = 0.31, y0 = 0.27, x1 = x0 + depth, y1 = y0 + depth;
            int[] hole = { V(x0 - gap, y0 - gap, 1), V(x1 + gap, y0 - gap, 1), V(x1 + gap, y1 + gap, 1), V(x0 - gap, y1 + gap, 1) };
            for (int i = 0; i < 4; ++i)
                Quad(up[i], up[(i + 1) % 4], hole[(i + 1) % 4], hole[i]);
            int[] top = { V(x0, y0, 1), V(x1, y0, 1), V(x1, y1, 1), V(x0, y1, 1) },
                bottom = { V(x0, y0, 1 - depth), V(x1, y0, 1 - depth), V(x1, y1, 1 - depth), V(x0, y1, 1 - depth) };
            for (int i = 0; i < 4; ++i)
                Quad(bottom[i], top[i], top[(i + 1) % 4], bottom[(i + 1) % 4]);
            return m;
        }

        static Vector3d InSquarePocket(double depth) => new Vector3d(0.31 + 0.5 * depth, 0.27 + 0.5 * depth, 1 - 0.5 * depth);

        [Theory]
        [InlineData(0.15)]
        [InlineData(0.2)]
        public void ASquarePocketWithRimsOfFourCorners_StaysOpen(double depth)
        {
            var box = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-0.4, -0.4, -0.4), new Vector3d(0.2, 0.21, 0.22))) }.Generate().MakeDMesh();
            foreach (var op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference }) {
                var p = new SolidBooleanPipeline(SquarePocket(depth, 0.001), box, op);
                Assert.True(p.Compute());
                Assert.False(new DMeshAABBTree3(p.Result, true).IsInside(InSquarePocket(depth)), op + ": the pocket is filled");
            }
        }

        // the same in other places and sizes; the 2^k frames bit for bit
        [Fact]
        public void ASquarePocket_StaysOpen_InEveryFrame()
        {
            DMesh3 input = SquarePocket(0.2, 0.001);
            var reference = new MeshRobustRepair(new DMesh3(input));
            Assert.True(reference.Apply(), reference.ResultReason);
            foreach (Similarity s in Similarity.All()) {
                var repair = new MeshRobustRepair(Invariance.Transformed(input, s));
                Assert.True(repair.Apply(), s.Name);
                DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    AssertSame(reference.Mesh, back);
                Assert.True(back.IsClosed());
                Assert.False(new DMeshAABBTree3(back, true).IsInside(InSquarePocket(0.2)), s.Name);
            }
        }

        // a prism with a pocket of 4 to 8 corners whose walls stand a little inside the rim of its opening, and no floor
        [Theory]
        [InlineData(4)]
        [InlineData(5)]
        [InlineData(6)]
        [InlineData(7)]
        [InlineData(8)]
        public void APocketWithFewCorners_StaysOpen(int n)
        {
            var m = new DMesh3();
            int[] o0 = Ring(m, 2, 0, n), o1 = Ring(m, 2, 1, n), rim = Ring(m, 1.003, 1, n), w1 = Ring(m, 1, 1, n), w0 = Ring(m, 1, 0.5, n);
            Disc(m, o0, 0, false);
            Band(m, o0, o1);
            Band(m, o1, rim);
            Band(m, w1, w0);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            var tree = new DMeshAABBTree3(repair.Mesh, true);
            Assert.False(tree.IsInside(new Vector3d(0.05, 0.03, 0.75)), "the pocket is filled");
            // (open to the outside, not a closed space under two lids)
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestHitTriangle(new Ray3d(new Vector3d(0.05, 0.03, 0.75), new Vector3d(0.01, 0.02, 1).Normalized)));
            Assert.True(tree.IsInside(new Vector3d(0.05, 0.03, 0.25)));
        }

        // the absolute tolerances are those of 1.0.324, which joins no rims
        [Fact]
        public void WithAbsoluteTolerances_NoRimsAreJoined()
        {
            var repair = new MeshAutoRepair(Pocket(35, 147)) { ToleranceMode = MeshAutoRepair.ToleranceModes.Absolute };
            int joins = 0;
            repair.OnStage = (name, mesh) => joins += name == "join_matching_rims" ? 1 : 0;
            repair.Apply();
            Assert.Equal(0, joins);
        }

        // an edge from one rim to the other has its two triangles already, so the strip cannot be completed: what was added of it is taken out again
        [Fact]
        public void AStripThatCannotBeCompleted_LeavesNothingBehind()
        {
            DMesh3 m = TwoCups(40, 40, 0.01);
            var rims = new MeshBoundaryLoops(m).Loops;
            Assert.Equal(2, rims.Count);
            int a = rims[0].Vertices.First(v => Math.Abs(m.GetVertex(v).y) < 1e-9 && m.GetVertex(v).x < 0);
            int b = rims[1].Vertices.First(v => Math.Abs(m.GetVertex(v).y) < 1e-9 && m.GetVertex(v).x < 0);
            int p = m.AppendVertex(new Vector3d(-1.5, 0.2, 2)), q = m.AppendVertex(new Vector3d(-1.5, -0.2, 2));
            foreach (Index3i t in new[] { new Index3i(a, b, p), new Index3i(b, a, q), new Index3i(a, p, q), new Index3i(b, q, p) })
                Assert.True(m.AppendTriangle(t.a, t.b, t.c) >= 0);
            int before = m.TriangleCount, after = -1;
            var repair = new MeshAutoRepair(m);
            repair.OnStage = (name, mesh) => {
                Assert.NotEqual("join_matching_rims", name);
                if (name == "split_cracks_alike" || name == "fill_trivial_holes")
                    after = after < 0 ? mesh.TriangleCount : after;
            };
            repair.Apply();
            Assert.InRange(after, 0, before + 2);
        }

        // a cup stored twice, and the copy has other corners on its rim, or lies a little apart: joined, the two copies would be a shell without volume and the solid is lost
        [Theory]
        [InlineData("split", 40)]
        [InlineData("moved", 40)]
        [InlineData("own corners", 40)]
        [InlineData("split", 4)]
        [InlineData("moved", 4)]
        [InlineData("own corners", 4)]
        public void ACopyWithOtherCorners_IsNotJoined_TheSolidStays(string kind, int n)
        {
            DMesh3 Cup(int corners)
            {
                var c = new DMesh3();
                int[] a = Ring(c, 1, 0, corners), b = Ring(c, 1, 2, corners);
                Disc(c, a, 0, false);
                Band(c, a, b);
                return c;
            }
            DMesh3 m = Cup(n), copy = Cup(kind == "own corners" ? 3 * n + 1 : n);
            if (kind == "split")
                copy.SplitEdge(copy.BoundaryEdgeIndices().First(), out _);
            if (kind == "moved")
                MeshTransforms.Translate(copy, 1e-4, 0, 0);
            MeshEditor.Append(m, copy);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            // (two whole bodies at one place, or one: the point is inside either way)
            Assert.True(new DMeshAABBTree3(repair.Mesh, true).WindingNumber(new Vector3d(0.1, 0.2, 1)) > 0.9, "the solid is lost");
        }

        // the same with a copy that runs the other way round, closer than any wall is thin
        [Fact]
        public void ATurnedCopyAHairApart_IsNotJoined_TheSolidStays()
        {
            var m = new DMesh3();
            int[] a = Ring(m, 1, 0, 40), b = Ring(m, 1, 2, 40);
            Disc(m, a, 0, false);
            Band(m, a, b);
            var copy = new DMesh3(m);
            copy.ReverseOrientation();
            MeshTransforms.Translate(copy, 1e-5, 0, 0);
            MeshEditor.Append(m, copy);
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.InRange(Volume(repair.Mesh) / (2 * Math.PI), 0.97, 1.01);
        }

        // a cup with a thin double wall, open between the walls at the mouth: the walls face opposite ways, so neither is a copy of the other, and the two rims are joined
        [Fact]
        public void TheTwoRimsOfAThinDoubleWall_AreJoined_TheWallStays()
        {
            var m = new DMesh3();
            int[] a = Ring(m, 1, 0, 40), b = Ring(m, 1, 2, 40);
            Disc(m, a, 0, false);
            Band(m, a, b);
            int[] c = Ring(m, 0.992, 0.008, 150), d = Ring(m, 0.992, 2, 150);
            Disc(m, c, 0.008, false, true);
            Band(m, c, d, true);
            var repair = new MeshAutoRepair(m);
            int joins = 0;
            repair.OnStage = (name, mesh) => joins += name == "join_matching_rims" ? 1 : 0;
            Assert.True(repair.Apply());
            Assert.Equal(1, joins);
            Assert.True(repair.Mesh.IsClosed());
            // (the side 0.076 and the bottom 0.025)
            Assert.InRange(Volume(repair.Mesh), 0.08, 0.12);
        }

        // the side wall of a thin plate without its two faces: its two rims run along each other, but between them is the wall itself
        [Theory]
        [InlineData(40)]
        [InlineData(4)]
        public void TheTwoRimsOfANarrowBand_AreNotJoined(int n)
        {
            var m = new DMesh3();
            int[] a = Ring(m, 1, 0, n), b = Ring(m, 1, 0.005, n), c = Ring(m, 1, 0.01, n);
            Band(m, a, b);
            Band(m, b, c);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.InRange(Volume(repair.Mesh) / (0.01 * 0.5 * n * Math.Sin(2 * Math.PI / n)), 0.97, 1.01);
        }

        // a thin box of two halves along x, corners welded, the side walls in two rows; keep(side, half) says which quad stays: 0 bottom, 1 top, 2 front, 3 back, 4 the end at x = 0, 5 the end at x = 2
        static void Board(DMesh3 m, double z, double thickness, Func<int, int, bool> keep)
        {
            var id = new int[3, 2, 3];
            for (int x = 0; x < 3; ++x)
                for (int y = 0; y < 2; ++y)
                    for (int k = 0; k < 3; ++k)
                        id[x, y, k] = m.AppendVertex(new Vector3d(x, y, z + 0.5 * k * thickness));
            void Quad(int side, int half, int a, int b, int c, int d)
            {
                if (keep(side, half) == false)
                    return;
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            for (int x = 0; x < 2; ++x) {
                Quad(0, x, id[x, 0, 0], id[x, 1, 0], id[x + 1, 1, 0], id[x + 1, 0, 0]);
                Quad(1, x, id[x, 0, 2], id[x + 1, 0, 2], id[x + 1, 1, 2], id[x, 1, 2]);
                for (int k = 0; k < 2; ++k) {
                    Quad(2, x, id[x, 0, k], id[x + 1, 0, k], id[x + 1, 0, k + 1], id[x, 0, k + 1]);
                    Quad(3, x, id[x, 1, k], id[x, 1, k + 1], id[x + 1, 1, k + 1], id[x + 1, 1, k]);
                }
            }
            for (int k = 0; k < 2; ++k) {
                Quad(4, 0, id[0, 0, k], id[0, 0, k + 1], id[0, 1, k + 1], id[0, 1, k]);
                Quad(5, 0, id[2, 0, k], id[2, 1, k], id[2, 1, k + 1], id[2, 0, k + 1]);
            }
        }

        // each rim edge with a corner more in its middle: rims of 8 corners
        static void SplitRims(DMesh3 m)
        {
            foreach (int eid in m.BoundaryEdgeIndices().ToList())
                Assert.Equal(MeshResult.Ok, m.SplitEdge(eid, out _));
        }

        // a thin board that lacks a quad at one end, above and below: the side wall of two rows still runs from one rim to the other, so the strip would double that wall and half of the board is lost
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AThinBoardWithAQuadMissingOnBothSides_KeepsItsEnd(bool split)
        {
            var m = new DMesh3();
            Board(m, 0, 0.001, (side, half) => side > 1 || half == 1);
            if (split)
                SplitRims(m);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh) / 0.002, 0.999, 1.001);
        }

        // two thin boards, one above the other, both without their broad faces: the two rims of one board are a pair, and none of them is joined to the other board
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TwoBoardsWithoutTheirBroadFaces_StayTwo(bool split)
        {
            var m = new DMesh3();
            Board(m, 0, 0.001, (side, half) => side > 1);
            Board(m, 0.015, 0.001, (side, half) => side > 1);
            if (split)
                SplitRims(m);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh) / 0.004, 0.999, 1.001);
        }

        // the same single triangle missing above and below: damage, not an opening
        [Fact]
        public void ATriangleMissingOnBothSidesOfAThinBoard_IsFilled()
        {
            var m = new DMesh3();
            Board(m, 0, 0.001, (side, half) => side > 1 || half == 1);
            foreach (double z in new[] { 0, 0.001 }) {
                int V(double x, double y) => m.VertexIndices().First(v => m.GetVertex(v).Distance(new Vector3d(x, y, z)) < 1e-9);
                int a = V(0, 0), b = V(1, 0), c = V(1, 1), d = V(0, 1), i = m.AppendVertex(new Vector3d(0.3, 0.3, z)), j = m.AppendVertex(new Vector3d(0.7, 0.3, z)), k = m.AppendVertex(new Vector3d(0.7, 0.7, z));
                foreach (var t in new[] { new Index3i(a, b, j), new Index3i(a, j, i), new Index3i(b, c, k), new Index3i(b, k, j), new Index3i(c, d, k), new Index3i(d, i, k), new Index3i(d, a, i) })
                    Assert.True(m.AppendTriangle(z > 0 ? t : new Index3i(t.a, t.c, t.b)) >= 0);
            }
            Assert.Equal(6, m.BoundaryEdgeIndices().Count());
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.InRange(Volume(repair.Mesh) / 0.002, 0.999, 1.001);
        }

        // two loose flat discs of n corners inside a box, whole or torn: a strip between their rims would make a plate whose volume is counted a second time
        [Theory]
        [InlineData(4, false)]
        [InlineData(4, true)]
        [InlineData(8, false)]
        [InlineData(8, true)]
        public void LooseSheetsInsideASolid_AreNotJoined(int n, bool torn)
        {
            var m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One * 5) }.Generate().MakeDMesh();
            if (torn)
                m.RemoveTriangle(m.TriangleIndices().First());
            foreach ((double z, double turn, bool up) in new[] { (0.0, 0.0, false), (0.01, 0.01, true) }) {
                int c = m.AppendVertex(new Vector3d(0, 0, z));
                int[] ids = Enumerable.Range(0, n).Select(i => m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * (i + turn) / n), Math.Sin(2 * Math.PI * (i + turn) / n), z))).ToArray();
                for (int i = 0; i < n; ++i)
                    Assert.True(m.AppendTriangle(c, ids[up ? i : (i + 1) % n], ids[up ? (i + 1) % n : i]) >= 0);
            }
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh), 999.999, 1000.001);
        }

        // two thin boards close above each other, each without one quad of its back wall: the two slits are much narrower than they are apart. Joined, both boards are lost
        [Fact]
        public void TwoSlitsSideBySide_AreNotJoined()
        {
            var m = new DMesh3();
            SlitBoard(m, 0, 2);
            SlitBoard(m, 0.0026, 1);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh) / 0.0008, 0.999, 1.001);
        }

        // a board [0,4]x[0,1], 0.0001 thick, its back wall in three rows; the quad of the back wall from x = 2 to 3 in that row is missing
        static void SlitBoard(DMesh3 m, double z, int row)
        {
            var ids = new Dictionary<(int, int, int), int>();
            int V(int x, int y, int k)
            {
                if (ids.TryGetValue((x, y, k), out int v) == false)
                    ids[(x, y, k)] = v = m.AppendVertex(new Vector3d(x, y, z + 0.0001 * k / 3));
                return v;
            }
            void Quad(int a, int b, int c, int d)
            {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            for (int x = 0; x < 4; ++x) {
                Quad(V(x, 0, 0), V(x, 1, 0), V(x + 1, 1, 0), V(x + 1, 0, 0));
                Quad(V(x, 0, 3), V(x + 1, 0, 3), V(x + 1, 1, 3), V(x, 1, 3));
            }
            for (int x = 0; x < 4; ++x) {
                for (int k = 0; k < 3; ++k) {
                    Quad(V(x, 0, k), V(x + 1, 0, k), V(x + 1, 0, k + 1), V(x, 0, k + 1));
                    if (k != row || x != 2)
                        Quad(V(x, 1, k), V(x, 1, k + 1), V(x + 1, 1, k + 1), V(x + 1, 1, k));
                }
            }
            for (int k = 0; k < 3; ++k) {
                Quad(V(0, 0, k), V(0, 0, k + 1), V(0, 1, k + 1), V(0, 1, k));
                Quad(V(4, 0, k), V(4, 1, k), V(4, 1, k + 1), V(4, 0, k + 1));
            }
        }

        // a thin plate that lacks the same patch above and below, in its middle or at its edge: two flat openings one behind the other are filled each, no window is left
        [Theory]
        [InlineData(1, false)]
        [InlineData(1, true)]
        [InlineData(0, false)]
        [InlineData(0, true)]
        public void TheSamePatchMissingOnBothSidesOfAThinPlate_IsFilled(int cell, bool split)
        {
            var m = new DMesh3();
            var id = new int[4, 4, 2];
            for (int x = 0; x < 4; ++x)
                for (int y = 0; y < 4; ++y)
                    for (int k = 0; k < 2; ++k)
                        id[x, y, k] = m.AppendVertex(new Vector3d(x, y, 0.001 * k));
            void Quad(int a, int b, int c, int d)
            {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            for (int x = 0; x < 3; ++x) {
                for (int y = 0; y < 3; ++y) {
                    if (x == cell && y == 1)
                        continue;
                    Quad(id[x, y, 0], id[x, y + 1, 0], id[x + 1, y + 1, 0], id[x + 1, y, 0]);
                    Quad(id[x, y, 1], id[x + 1, y, 1], id[x + 1, y + 1, 1], id[x, y + 1, 1]);
                }
                Quad(id[x, 0, 0], id[x + 1, 0, 0], id[x + 1, 0, 1], id[x, 0, 1]);
                Quad(id[x, 3, 0], id[x, 3, 1], id[x + 1, 3, 1], id[x + 1, 3, 0]);
                Quad(id[0, x, 0], id[0, x, 1], id[0, x + 1, 1], id[0, x + 1, 0]);
                Quad(id[3, x, 0], id[3, x + 1, 0], id[3, x + 1, 1], id[3, x, 1]);
            }
            if (split)
                SplitRims(m);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh) / 0.009, 0.999, 1.001);
        }

        // a thin shell between two bent sheets of 6 x 6 cells with closed sides: at bend 0 flat, else a part of a tube; miss leaves a patch out of both sheets
        static DMesh3 BentPlate(double bend, double thickness, bool sides, Func<int, int, bool> miss)
        {
            var m = new DMesh3();
            var id = new int[7, 7, 2];
            for (int x = 0; x < 7; ++x)
                for (int y = 0; y < 7; ++y)
                    for (int k = 0; k < 2; ++k) {
                        double a = bend * (x - 3) / 6.0, r = bend > 0 ? 6 / bend + k * thickness : 0;
                        id[x, y, k] = m.AppendVertex(bend > 0 ? new Vector3d(r * Math.Sin(a), y, r * Math.Cos(a) - 6 / bend) : new Vector3d(x - 3, y, k * thickness));
                    }
            void Quad(int a, int b, int c, int d)
            {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            for (int x = 0; x < 6; ++x) {
                for (int y = 0; y < 6; ++y) {
                    if (miss(x, y))
                        continue;
                    Quad(id[x, y, 0], id[x, y + 1, 0], id[x + 1, y + 1, 0], id[x + 1, y, 0]);
                    Quad(id[x, y, 1], id[x + 1, y, 1], id[x + 1, y + 1, 1], id[x, y + 1, 1]);
                }
                if (sides == false)
                    continue;
                Quad(id[x, 0, 0], id[x + 1, 0, 0], id[x + 1, 0, 1], id[x, 0, 1]);
                Quad(id[x, 6, 0], id[x, 6, 1], id[x + 1, 6, 1], id[x + 1, 6, 0]);
                Quad(id[0, x, 0], id[0, x, 1], id[0, x + 1, 1], id[0, x + 1, 0]);
                Quad(id[6, x, 0], id[6, x + 1, 0], id[6, x + 1, 1], id[6, x, 1]);
            }
            return m;
        }

        // the same patch missing on both sides of a bent thin shell is filled too, as in a flat plate
        [Theory]
        [InlineData(0.05)]
        [InlineData(0.5)]
        [InlineData(2)]
        public void TheSamePatchMissingOnBothSidesOfABentShell_IsFilled(double bend)
        {
            double whole = Volume(BentPlate(bend, 0.01, true, (x, y) => false));
            DMesh3 m = BentPlate(bend, 0.01, true, (x, y) => x >= 2 && x < 4 && y >= 2 && y < 4);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            // (an opening would lack a ninth)
            Assert.InRange(Volume(repair.Mesh) / whole, 0.97, 1.03);
        }

        // the two patches need not match: the one above shifted along the plate, farther than the plate is thick
        [Theory]
        [InlineData(0.01)]
        [InlineData(-0.01)]
        public void PatchesThatFaceEachOtherOnlyPartly_AreFilled(double shift)
        {
            DMesh3 m = BentPlate(0, 0.0001, true, (x, y) => x >= 2 && x < 4 && y >= 2 && y < 4);
            foreach (int v in m.BoundaryEdgeIndices().SelectMany(e => new[] { m.GetEdgeV(e).a, m.GetEdgeV(e).b }).Distinct().ToList()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.00005)
                    m.SetVertex(v, p + new Vector3d(shift, 0.3 * shift, 0));
            }
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            // (an opening would lack a ninth)
            Assert.InRange(Volume(repair.Mesh) / 0.0036, 0.97, 1.03);
        }

        static DMesh3 HollowBall(double thickness, int nu, int nv, int cu, int cv, int ru, int rv)
        {
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k) {
                double r = k == 0 ? 1 - thickness : 1;
                var id = new int[nu, nv + 1];
                int south = m.AppendVertex(new Vector3d(0, 0, -r)), north = m.AppendVertex(new Vector3d(0, 0, r));
                for (int i = 0; i < nu; ++i)
                    for (int j = 0; j <= nv; ++j) {
                        double u = 2 * Math.PI * i / nu, v = Math.PI * j / nv - Math.PI / 2;
                        id[i, j] = j == 0 ? south : j == nv ? north : m.AppendVertex(new Vector3d(r * Math.Cos(v) * Math.Cos(u), r * Math.Cos(v) * Math.Sin(u), r * Math.Sin(v)));
                    }
                for (int i = 0; i < nu; ++i)
                    for (int j = 0; j < nv; ++j) {
                        if ((i - cu + nu) % nu < ru && j >= cv && j < cv + rv)
                            continue;
                        int a = id[i, j], b = id[(i + 1) % nu, j], c = id[(i + 1) % nu, j + 1], d = id[i, j + 1];
                        void Tri(int x, int y, int z)
                        {
                            if (x != y && y != z && x != z)
                                m.AppendTriangle(x, k == 1 ? y : z, k == 1 ? z : y);
                        }
                        Tri(a, b, c);
                        Tri(a, c, d);
                    }
            }
            return m;
        }

        // the same on a hollow ball, where the patch is long and narrow and the surface curves away from it
        [Theory]
        [InlineData(0.0017, 13, 16, 7, 10, 2, 1)]
        [InlineData(0.00047, 19, 19, 15, 8, 4, 1)]
        public void TheSamePatchMissingOnBothSidesOfAHollowBall_IsFilled(double thickness, int nu, int nv, int cu, int cv, int ru, int rv)
        {
            double whole = Volume(HollowBall(thickness, nu, nv, cu, cv, 0, 0));
            var repair = new MeshAutoRepair(HollowBall(thickness, nu, nv, cu, cv, ru, rv));
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh) / whole, 0.997, 1.003);
        }

        // an opening so large that lids cannot close it: joining the two rims would give a window without a mark
        [Fact]
        public void AVeryLargePatchMissingOnBothSidesOfAHollowBall_IsNotReturnedAsClean()
        {
            var repair = new MeshRobustRepair(HollowBall(0.005833395581098974, 42, 11, 24, 3, 18, 5));
            bool ok = repair.Apply();
            Assert.False(ok && repair.ResultLosses == MeshRobustRepair.Losses.None);
        }

        // a thin plate in zigzag folds along x (flat with fold = 0), and a narrow slit across some of the folds is missing on both sides
        static DMesh3 SlitPlate(double fold, double width, bool slit)
        {
            const int n = 24;
            double thickness = 0.04 * width;
            var m = new DMesh3();
            double[] rows = { 0, 0.5, 0.5 + width, 1 };
            var id = new int[n + 1, 4, 2];
            for (int x = 0; x <= n; ++x)
                for (int y = 0; y < 4; ++y)
                    for (int k = 0; k < 2; ++k)
                        id[x, y, k] = m.AppendVertex(new Vector3d(x / 24.0, rows[y], (x % 4 < 2 ? x % 4 : 4 - x % 4) * fold + k * thickness));
            void Quad(int a, int b, int c, int d)
            {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            for (int x = 0; x < n; ++x) {
                for (int y = 0; y < 3; ++y) {
                    if (slit && y == 1 && x >= 4 && x < 16)
                        continue;
                    Quad(id[x, y, 0], id[x, y + 1, 0], id[x + 1, y + 1, 0], id[x + 1, y, 0]);
                    Quad(id[x, y, 1], id[x + 1, y, 1], id[x + 1, y + 1, 1], id[x, y + 1, 1]);
                }
                Quad(id[x, 0, 0], id[x + 1, 0, 0], id[x + 1, 0, 1], id[x, 0, 1]);
                Quad(id[x, 3, 0], id[x, 3, 1], id[x + 1, 3, 1], id[x + 1, 3, 0]);
            }
            for (int y = 0; y < 3; ++y) {
                Quad(id[0, y, 0], id[0, y, 1], id[0, y + 1, 1], id[0, y + 1, 0]);
                Quad(id[n, y, 0], id[n, y + 1, 0], id[n, y + 1, 1], id[n, y, 1]);
            }
            return m;
        }

        // beside a long slit the surface leads away from the other side of the slit, not from the middle of it, and across steep folds it has no one direction
        [Theory]
        [InlineData(0, 0.01)]
        [InlineData(0.1, 0.01)]
        [InlineData(0.08, 0.01)]
        public void TheSameSlitMissingOnBothSides_IsNoWindow(double fold, double width)
        {
            double whole = Volume(SlitPlate(fold, width, false));
            var repair = new MeshAutoRepair(SlitPlate(fold, width, true));
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            // (a window would lack half of the width of the slit)
            Assert.InRange(Volume(repair.Mesh) / whole, 1 - 0.1 * width, 1 + 0.1 * width);
        }

        // a slit round a part of a thin pipe wall: the nearest point of the rim, without the way along the rim to it, is the next edge of the same side
        [Theory]
        [InlineData(22, 0.026)]
        [InlineData(22, 0.05)]
        [InlineData(30, 0.05)]
        public void ASlitRoundAThinPipeWall_IsNoWindow(int around, double width)
        {
            const int n = 40;
            const double radius = 0.35, thickness = 0.0012;
            double[] rows = { 0, 0.5, 0.5 + width, 1 };
            DMesh3 pipe(bool open)
            {
                var m = new DMesh3();
                var id = new int[n, 4, 2];
                for (int x = 0; x < n; ++x)
                    for (int y = 0; y < 4; ++y)
                        for (int k = 0; k < 2; ++k) {
                            double t = 2 * Math.PI * x / n, r = radius + k * thickness;
                            id[x, y, k] = m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), rows[y]));
                        }
                void Quad(int a, int b, int c, int d)
                {
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
                for (int x = 0; x < n; ++x) {
                    int w = (x + 1) % n;
                    for (int y = 0; y < 3; ++y) {
                        if (open && y == 1 && x < around)
                            continue;
                        Quad(id[x, y, 0], id[x, y + 1, 0], id[w, y + 1, 0], id[w, y, 0]);
                        Quad(id[x, y, 1], id[w, y, 1], id[w, y + 1, 1], id[x, y + 1, 1]);
                    }
                    Quad(id[x, 0, 0], id[w, 0, 0], id[w, 0, 1], id[x, 0, 1]);
                    Quad(id[x, 3, 0], id[x, 3, 1], id[w, 3, 1], id[w, 3, 0]);
                }
                return m;
            }
            var repair = new MeshAutoRepair(pipe(true));
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            // (a pipe without a hole in its wall)
            Assert.Equal(0, repair.Mesh.VertexCount - repair.Mesh.EdgeCount + repair.Mesh.TriangleCount);
            Assert.InRange(Volume(repair.Mesh) / Volume(pipe(false)), 0.99, 1.01);
        }

        // an opening on a slope of a thin wavy plate: the surface goes on the same way beside only a part of its rim
        [Theory]
        [InlineData(0.1, 2, 7, 2)]
        [InlineData(0.1, 2, 9, 2)]
        [InlineData(0.31, 0.3, 7, 1)]
        public void TheSameOpeningMissingInAWave_IsNoWindow(double depth, double height, int from, int wide)
        {
            const int n = 24;
            const double thickness = 0.0004;
            DMesh3 plate(bool open)
            {
                var m = new DMesh3();
                var id = new int[n + 1, 4, 2];
                for (int x = 0; x <= n; ++x) {
                    double t = 2 * Math.PI * 4 * x / n;
                    var p = new Vector3d(x / (double)n, 0, depth * Math.Sin(t));
                    Vector3d up = new Vector3d(-depth * 8 * Math.PI * Math.Cos(t), 0, 1).Normalized;
                    for (int y = 0; y < 4; ++y)
                        for (int k = 0; k < 2; ++k)
                            id[x, y, k] = m.AppendVertex(p + new Vector3d(0, height * y / 3, 0) + k * thickness * up);
                }
                void Quad(int a, int b, int c, int d)
                {
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
                for (int x = 0; x < n; ++x) {
                    for (int y = 0; y < 3; ++y) {
                        if (open && y == 1 && x >= from && x < from + wide)
                            continue;
                        Quad(id[x, y, 0], id[x, y + 1, 0], id[x + 1, y + 1, 0], id[x + 1, y, 0]);
                        Quad(id[x, y, 1], id[x + 1, y, 1], id[x + 1, y + 1, 1], id[x, y + 1, 1]);
                    }
                    Quad(id[x, 0, 0], id[x + 1, 0, 0], id[x + 1, 0, 1], id[x, 0, 1]);
                    Quad(id[x, 3, 0], id[x, 3, 1], id[x + 1, 3, 1], id[x + 1, 3, 0]);
                }
                for (int y = 0; y < 3; ++y) {
                    Quad(id[0, y, 0], id[0, y, 1], id[0, y + 1, 1], id[0, y + 1, 0]);
                    Quad(id[n, y, 0], id[n, y + 1, 0], id[n, y + 1, 1], id[n, y, 1]);
                }
                return m;
            }
            var repair = new MeshAutoRepair(plate(true));
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.Equal(2, repair.Mesh.VertexCount - repair.Mesh.EdgeCount + repair.Mesh.TriangleCount);
            Assert.InRange(Volume(repair.Mesh) / Volume(plate(false)), 0.9, 1.1);
        }

        // a thin plate bent sharply over one line, with the same opening missing on both sides across the bend: seen from one flank, the nearest point across the opening lies on the other
        // flank, below the surface
        [Theory]
        [InlineData(120)]
        [InlineData(160)]
        [InlineData(168)]
        public void TheSameOpeningMissingAcrossASharpFold_IsNoWindow(double degrees)
        {
            const int n = 6;
            const double thickness = 0.002;
            double bend = degrees * Math.PI / 180;
            DMesh3 plate(bool open)
            {
                var m = new DMesh3();
                var id = new int[n + 1, 4, 2];
                var flank = new Vector3d(Math.Cos(bend), 0, -Math.Sin(bend));
                Vector3d n0 = Vector3d.AxisZ, n1 = new Vector3d(Math.Sin(bend), 0, Math.Cos(bend));
                for (int x = 0; x <= n; ++x) {
                    double s = x / (double)n - 0.5;
                    Vector3d p = s < 0 ? new Vector3d(s, 0, 0) : s * flank, up = x == n / 2 ? (n0 + n1).Normalized : s < 0 ? n0 : n1;
                    for (int y = 0; y < 4; ++y)
                        for (int k = 0; k < 2; ++k)
                            id[x, y, k] = m.AppendVertex(p + new Vector3d(0, y / 3.0, 0) - (1 - k) * thickness * up);
                }
                void Quad(int a, int b, int c, int d)
                {
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
                for (int x = 0; x < n; ++x) {
                    for (int y = 0; y < 3; ++y) {
                        if (open && y == 1 && x >= 1 && x < n - 1)
                            continue;
                        Quad(id[x, y, 0], id[x, y + 1, 0], id[x + 1, y + 1, 0], id[x + 1, y, 0]);
                        Quad(id[x, y, 1], id[x + 1, y, 1], id[x + 1, y + 1, 1], id[x, y + 1, 1]);
                    }
                    Quad(id[x, 0, 0], id[x + 1, 0, 0], id[x + 1, 0, 1], id[x, 0, 1]);
                    Quad(id[x, 3, 0], id[x, 3, 1], id[x + 1, 3, 1], id[x + 1, 3, 0]);
                }
                for (int y = 0; y < 3; ++y) {
                    Quad(id[0, y, 0], id[0, y, 1], id[0, y + 1, 1], id[0, y + 1, 0]);
                    Quad(id[n, y, 0], id[n, y + 1, 0], id[n, y + 1, 1], id[n, y, 1]);
                }
                return m;
            }
            var repair = new MeshAutoRepair(plate(true));
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            // (one body without a hole through it)
            Assert.Equal(2, repair.Mesh.VertexCount - repair.Mesh.EdgeCount + repair.Mesh.TriangleCount);
            Assert.InRange(Volume(repair.Mesh) / Volume(plate(false)), 0.9, 1.1);
        }

        // a pocket that leans: at its low side the walls leave the rim partly the way the top does, but it is a pocket
        [Theory]
        [InlineData(0.3)]
        [InlineData(0.6)]
        public void ALeaningPocket_StaysOpen(double lean)
        {
            const int n = 8;
            var m = new DMesh3();
            int[] o0 = Ring(m, 2, 0, n), o1 = Ring(m, 2, 2, n), rim = Ring(m, 1.2, 2, n), w1 = Ring(m, 1.19, 2, n), w0 = Ring(m, 1.19, 0.8, n);
            foreach (int v in w0)
                m.SetVertex(v, m.GetVertex(v) + new Vector3d(-lean, 0, 0));
            Disc(m, o0, 0, false);
            Band(m, o0, o1);
            Band(m, o1, rim);
            Band(m, w1, w0);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            var tree = new DMeshAABBTree3(repair.Mesh, true);
            var middle = new Vector3d(-0.5 * lean + 0.03, 0.05, 1.4);
            Assert.False(tree.IsInside(middle), "the pocket is filled");
            // (open to the outside, not a closed space under two lids)
            Assert.Equal(DMesh3.InvalidID, tree.FindNearestHitTriangle(new Ray3d(middle, new Vector3d(0.01, 0.02, 1).Normalized)));
        }

        // a crack all round one arm of a ring: the two rims belong to one part, but no narrow wall runs between them
        [Fact]
        public void ACrackRoundARing_IsJoined()
        {
            const int turns = 24, coarse = 20, fine = 60;
            var m = new DMesh3();
            int[] Section(double t, int n)
            {
                double a = 2 * Math.PI * t;
                return Enumerable.Range(0, n).Select(i => {
                    double b = 2 * Math.PI * i / n, r = 4 + Math.Cos(b);
                    return m.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), Math.Sin(b)));
                }).ToArray();
            }
            int[] last = Section(0.0005, coarse);
            for (int k = 1; k <= turns; ++k) {
                int[] next = Section(k == turns ? 1 : (double)k / turns, k == turns ? fine : coarse);
                Band(m, next, last);
                last = next;
            }
            Assert.Equal(2, new MeshBoundaryLoops(m).Loops.Count);
            var repair = new MeshAutoRepair(m);
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            // (a ring, and not a bent bar with two ends)
            Assert.Equal(0, repair.Mesh.VertexCount - repair.Mesh.EdgeCount + repair.Mesh.TriangleCount);
        }

        // two loose sheets back to back are the two faces of a thin plate: their rims are the outer edges of the sheets, not holes in them
        [Theory]
        [InlineData(0)]
        [InlineData(0.5)]
        public void TwoSheetsBackToBack_BecomeOnePlate(double bend)
        {
            double whole = Volume(BentPlate(bend, 0.01, true, (x, y) => false));
            var repair = new MeshAutoRepair(BentPlate(bend, 0.01, false, (x, y) => false));
            Assert.True(repair.Apply());
            Assert.True(repair.Mesh.IsClosed());
            Assert.InRange(Volume(repair.Mesh) / whole, 0.999, 1.001);
        }
    }
}
