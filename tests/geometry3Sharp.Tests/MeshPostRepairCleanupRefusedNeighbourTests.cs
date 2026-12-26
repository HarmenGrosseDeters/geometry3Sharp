using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshPostRepairCleanup, a needle whose collapse is refused because it would change the volume: the triangle beside it keeps its own turn (#3930, finding F01).
    /// It was marked as refused too, so a triangle without area beside a needle stayed although a flip removes it without changing the shape.
    /// </summary>
    public class MeshPostRepairCleanupRefusedNeighbourTests
    {
        const double H = 1.0 / 8192;

        // a unit cube whose top carries a small slanted patch: three points in a row (a, b, c), the triangle a b c between them has no area,
        // the two triangles on the other side of ab and bc are needles whose collapse changes the volume by more than the limit
        static DMesh3 CubeWithFlatTriangleBetweenNeedles(bool flatFirst)
        {
            var m = new DMesh3();
            var v = new int[8];
            for (int z = 0; z < 2; ++z) {
                v[4 * z] = m.AppendVertex(new Vector3d(0, 0, z));
                v[4 * z + 1] = m.AppendVertex(new Vector3d(1, 0, z));
                v[4 * z + 2] = m.AppendVertex(new Vector3d(1, 1, z));
                v[4 * z + 3] = m.AppendVertex(new Vector3d(0, 1, z));
            }
            int a = m.AppendVertex(new Vector3d(0.5, 0.5, 1 + H)), b = m.AppendVertex(new Vector3d(0.5 + H, 0.5, 1));
            int c = m.AppendVertex(new Vector3d(0.5 + 2 * H, 0.5, 1 - H)), d = m.AppendVertex(new Vector3d(0.5 + H, 0.5 + 2 * H, 1));
            if (flatFirst)
                m.AppendTriangle(a, b, c);
            m.AppendTriangle(v[0], v[2], v[1]); m.AppendTriangle(v[0], v[3], v[2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(v[i], v[j], v[j + 4]); m.AppendTriangle(v[i], v[j + 4], v[i + 4]);
            }
            m.AppendTriangle(v[4], b, a);
            m.AppendTriangle(v[4], v[5], b);
            m.AppendTriangle(v[5], c, b);
            m.AppendTriangle(v[5], v[6], c);
            m.AppendTriangle(v[6], d, c);
            m.AppendTriangle(v[6], v[7], d);
            m.AppendTriangle(v[7], a, d);
            m.AppendTriangle(v[7], v[4], a);
            m.AppendTriangle(a, c, d);
            if (!flatFirst)
                m.AppendTriangle(a, b, c);
            return m;
        }

        static int WithoutArea(DMesh3 m, double scale) => m.TriangleIndices().Count(t => m.GetTriArea(t) < 1e-12 * scale * scale);

        public static TheoryData<string, bool> Cases()
        {
            var data = new TheoryData<string, bool>();
            foreach (Similarity s in Similarity.All())
                if (s != Similarity.RotatedUtmMillimetre) {     // (the patch is smaller than the rounding there)
                    data.Add(s.Name, false);
                    data.Add(s.Name, true);
                }
            return data;
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void FlatTriangleBesideARefusedNeedle_IsFlippedAway(string similarity, bool flatFirst)
        {
            Similarity s = Similarity.ByName(similarity);
            DMesh3 m = Invariance.Transformed(CubeWithFlatTriangleBetweenNeedles(flatFirst), s);
            double before = Invariance.Volume(m);
            int triangles = m.TriangleCount;
            Assert.Equal(1, WithoutArea(m, s.Scale));

            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();

            Assert.Equal(0, WithoutArea(m, s.Scale));
            Assert.Equal(1, cleanup.FixedDegenerate);
            Assert.Equal(2, cleanup.RefusedVolumeCollapses);        // the two needles, each once
            Assert.Equal(triangles, m.TriangleCount);
            Assert.True(Math.Abs(Invariance.Volume(m) - before) < 1e-6 * Math.Abs(before));
            ResultChecks.AssertClean(m);
            if (s.IsExact) {                                        // bit for bit the unscaled result
                DMesh3 plain = CubeWithFlatTriangleBetweenNeedles(flatFirst);
                new MeshPostRepairCleanup(plain).Apply();
                Assert.True(Invariance.MappedBack(m, s).IsSameMesh(plain, true));
            }
        }

        [Fact]
        public void SecondRun_ChangesNothing()
        {
            DMesh3 m = CubeWithFlatTriangleBetweenNeedles(false);
            new MeshPostRepairCleanup(m).Apply();
            var first = new DMesh3(m);
            var again = new MeshPostRepairCleanup(m);
            again.Apply();
            Assert.Equal(0, again.FixedDegenerate);
            Assert.True(m.IsSameMesh(first, true));
        }

        // both triangles at the refused edge are needles: both stay, also the one with another short edge that could be collapsed
        [Theory]
        [InlineData(0.41, 0.00012, 0.0001, 2.28, 0.00014)]
        [InlineData(-0.3, 0.00012, 0.00015, 1.18, 0.00026)]
        [InlineData(0.59, 0.00014, 0.00009, 2.05, 0.00015)]
        public void NeedleBesideARefusedNeedle_StaysToo(double xy, double height, double distance, double angle, double distance2)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            var m = new DMesh3(box, true);
            var tip = new Vector3d(xy, xy, 1 + height);
            PokeTop(m, tip);
            PokeTop(m, new Vector3d(tip.x + distance * Math.Cos(angle), tip.y + distance * Math.Sin(angle), 1));
            PokeTop(m, tip + distance2 * new Vector3d(Math.Cos(angle + 0.4), Math.Sin(angle + 0.4), 0));
            Assert.Equal(18, m.TriangleCount);
            ResultChecks.AssertClean(m);

            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();
            Assert.Equal(2, cleanup.RefusedVolumeCollapses);
            Assert.Equal(16, m.TriangleCount);
            ResultChecks.AssertClean(m);
        }

        // a cube whose top carries a small patch: the points of the patch in units of 1e-5 from the middle of the top, all triangles as the ids of their corners (0..7: the cube)
        static DMesh3 CubeWithPatch(double[,] patch, string triangles)
        {
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i)
                m.AppendVertex(new Vector3d(i % 4 == 1 || i % 4 == 2 ? 1 : 0, i % 4 >= 2 ? 1 : 0, i / 4));
            for (int i = 0; i < patch.GetLength(0); ++i)
                m.AppendVertex(new Vector3d(0.5 + patch[i, 0] * 1e-5, 0.5 + patch[i, 1] * 1e-5, 1 + patch[i, 2] * 1e-5));
            foreach (string t in triangles.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries)) {
                int[] v = t.Split(',').Select(int.Parse).ToArray();
                Assert.True(m.AppendTriangle(v[0], v[1], v[2]) >= 0, t);
            }
            Assert.True(m.IsClosed());
            return m;
        }

        // a flat triangle beside a refused needle whose flip would add a crossing
        static DMesh3 FlipCrosses() => CubeWithPatch(new double[,] {
                { -25.811783191, 7.937160641, 20.501126315 }, { 13.262007007, -9.902736236, -8.980991011 }, { 13.179007586, -9.769547687, -9.466252623 },
                { 11.158199575, -6.526772229, -21.281040446 }, { 3.818538813, 5.251126344, -64.192853007 }
            },
                "0,2,1 0,3,2 0,1,5 0,5,4 1,2,6 1,6,5 2,3,7 2,7,6 3,0,4 3,4,7 4,5,9 5,10,9 5,11,10 5,6,11 6,12,11 6,7,12 " +
                "7,8,12 7,9,8 7,4,9 9,10,11 9,11,12 9,12,8 ");

        // a file that crosses itself, and that the cleanup makes clean if the flat triangle beside the refused needle waits until all else is done
        static DMesh3 CleanOnlyInTurn() => CubeWithPatch(new double[,] {
                { 4.134995156, 1.132374853, -4.724185674 }, { 4.134995156, 1.132374853, -4.724231055 }, { -1.766200454, 1.156937579, 14.16707993 },
                { -2.710523884, 0.89552449, 8.899844377 }, { -3.715427978, 0.61734111, 3.294624637 }, { -4.3269359, 0.44805994, -0.116263534 },
                { -3.444448278, -0.356724717, 3.649474393 }, { -3.408934697, -0.38911133, 3.801017413 }, { -2.677130722, -1.056480024, 6.923760345 },
                { -2.584795612, -1.140685034, 7.317771338 }, { -2.308814157, -1.392366344, 8.495435257 }, { 0.896559848, -0.854601398, 1.322981159 },
                { 4.771293921, -0.20453805, -7.347255835 }, { 4.771293921, -0.20453805, -7.347255835 }, { 4.552278569, 0.255630139, -6.444389657 },
                { 4.391387612, 0.59367448, -5.781134764 }
            },
                "1,6,5 7,18,17 21,12,13 5,6,9 0,5,4 7,13,12 7,17,16 21,17,18 7,4,19 7,10,9 21,19,20 1,2,6 21,13,14 5,8,23 21,14,15 21,23,8 " +
                "5,21,20 7,19,18 21,11,12 21,15,16 7,14,13 7,12,11 21,9,10 21,10,11 21,16,17 5,20,19 7,11,10 0,1,5 5,9,8 21,18,19 0,2,1 0,3,2 " +
                "4,5,19 7,16,15 6,7,9 3,4,7 5,23,22 21,8,9 7,15,14 5,22,21 3,0,4 2,7,6 21,22,23 2,3,7 ");

        public static TheoryData<string> Frames()
        {
            var data = new TheoryData<string>();
            foreach (Similarity s in Similarity.All())
                if (s != Similarity.RotatedUtmMillimetre)       // (the patch is smaller than the rounding there)
                    data.Add(s.Name);
            return data;
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void FlipThatWouldCross_IsLeft(string similarity)
        {
            Similarity s = Similarity.ByName(similarity);
            DMesh3 m = Invariance.Transformed(FlipCrosses(), s);
            int before = MeshRepairMetrics.SelfIntersections(m);
            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();
            Assert.True(cleanup.RefusedVolumeCollapses > 0);
            int after = MeshRepairMetrics.SelfIntersections(m);
            Assert.True(after <= before, before + " before, " + after + " after");
            Assert.True(m.IsClosed());
            if (s.IsExact) {
                DMesh3 plain = FlipCrosses();
                new MeshPostRepairCleanup(plain).Apply();
                Assert.True(Invariance.MappedBack(m, s).IsSameMesh(plain, true));
            }
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void WhatTheCleanupMadeClean_StaysClean(string similarity)
        {
            Similarity s = Similarity.ByName(similarity);
            DMesh3 m = Invariance.Transformed(CleanOnlyInTurn(), s);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
            Assert.True(new MeshAutoRepair(m) { PostRepairCleanup = true }.Apply());
            ResultChecks.AssertClean(m);
            if (s.IsExact) {
                DMesh3 plain = CleanOnlyInTurn();
                new MeshAutoRepair(plain) { PostRepairCleanup = true }.Apply();
                Assert.True(Invariance.MappedBack(m, s).IsSameMesh(plain, true));
            }
        }

        // two flat triangles in a row: the flip of one lets the other one go
        static DMesh3 TwoRounds() => CubeWithPatch(new double[,] {
                { -19.829222902, -24.939725336, 141.128872511 }, { 19.257868683, -5.245353634, 40.614065171 }, { 34.301452749, 2.334487289, 1.928583778 },
                { 39.551596061, 4.979817746, -11.572475575 }, { 39.551596061, 4.979817746, -11.572475575 }, { 11.398828932, 28.220673576, 70.386621945 },
                { 4.069718257, 15.744120467, 86.989571965 }, { -15.772778275, -18.034324523, 131.93963382 }
            },
                "4,8,15 6,7,14 7,4,15 3,0,4 5,12,11 6,13,12 6,14,13 8,14,15 2,7,6 8,11,12 4,5,8 8,10,11 0,5,4 8,12,13 5,6,12 8,9,10 " +
                "5,11,10 2,3,7 3,4,7 5,10,9 5,9,8 0,3,2 7,15,14 1,2,6 0,1,5 1,6,5 8,13,14 0,2,1 ");

        [Theory]
        [MemberData(nameof(Frames))]
        public void FlatTrianglesInARow_AllGo(string similarity)
        {
            Similarity s = Similarity.ByName(similarity);
            DMesh3 m = Invariance.Transformed(TwoRounds(), s);
            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();
            Assert.True(cleanup.RefusedVolumeCollapses > 0);
            Assert.Equal(0, WithoutArea(m, s.Scale));
            ResultChecks.AssertClean(m);
            if (s.IsExact) {
                DMesh3 plain = TwoRounds();
                new MeshPostRepairCleanup(plain).Apply();
                Assert.True(Invariance.MappedBack(m, s).IsSameMesh(plain, true));
            }
        }

        // splits the nearest triangle of the top of the box into three at p
        static void PokeTop(DMesh3 m, Vector3d p)
        {
            int nearest = m.TriangleIndices().Where(t => m.GetTriNormal(t).z > 0.9).OrderBy(t => {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                return new DistPoint3Triangle3(p, new Triangle3d(a, b, c)).GetSquared();
            }).First();
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(nearest, out DMesh3.PokeTriangleInfo poke));
            m.SetVertex(poke.new_vid, p);
        }
    }
}
