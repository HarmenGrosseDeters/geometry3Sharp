// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> the search behind MeshRobustRepair.LostSolidLength (#4098): which samples of a file count, and the limits of the mark </summary>
    public class MeshRobustRepairLostSolidSearchTests
    {
        static DMesh3 Box(Vector3d center, Vector3d extents, double turn = 0)
        {
            var q = new Quaterniond(new Vector3d(1, 2, 3).Normalized, turn);
            return new TrivialBox3Generator() { Box = new Box3d(center, q * Vector3d.AxisX, q * Vector3d.AxisY, q * Vector3d.AxisZ, extents) }.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static readonly DMesh3 Cube = Box(Vector3d.Zero, Vector3d.One), Elsewhere = Box(new Vector3d(5, 0, 0), Vector3d.One);

        static MeshRobustRepairLostSolid Look(DMesh3 file, DMesh3 result, bool parallel = true)
        {
            var places = new MeshRobustRepairLostSolid(file, 0.1);
            Assert.True(places.Look(result, () => false, parallel));
            return places;
        }

        static string Marks(MeshRobustRepairLostSolid places, DMesh3 result)
        {
            return places.Largest(result, new DMeshAABBTree3(result, true), out _, out _) ? "lost" : "";
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void WhatCounts(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            Func<DMesh3, DMesh3, string> marks = (file, result) => {
                file = Invariance.Transformed(file, f);
                result = Invariance.Transformed(result, f);
                var places = new MeshRobustRepairLostSolid(file, 0.1 * f.Scale);
                Assert.True(places.Look(result, () => false));
                return Marks(places, result);
            };
            // cells of 0.1; the result is the cube
            Assert.Equal("", marks(Cube, Cube));
            Assert.Equal("lost", marks(Join(Cube, Box(new Vector3d(1.2, 0, 0), new Vector3d(0.3, 0.02, 0.02))), Cube));
            // (less than a quarter of a cell from the result)
            Assert.Equal("", marks(Join(Cube, Box(new Vector3d(1, 0, 0), new Vector3d(0.02, 0.2, 0.2))), Cube));
            // (inside a solid of the file: no bound of it)
            Assert.Equal("", marks(Join(Cube, Box(Vector3d.Zero, new Vector3d(0.3, 0.3, 0.3))), Cube));
            // (a hollow space that is filled now is another matter; one that is there is kept)
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.3, 0.3, 0.3));
            hollow.ReverseOrientation();
            Assert.Equal("", marks(Join(Cube, hollow), Cube));
            Assert.Equal("", marks(Join(Cube, hollow), Join(Cube, hollow)));
            // (a body that is inside out)
            DMesh3 reversed = Box(new Vector3d(1.5, 0, 0), new Vector3d(0.2, 0.2, 0.2));
            reversed.ReverseOrientation();
            Assert.Equal("lost", marks(Join(Cube, reversed), Cube));
            // (nor does one inside another one that is inside out; the result is such a body too, so that the inner one counts as lost if it counts)
            DMesh3 around = Box(new Vector3d(1.5, 0, 0), new Vector3d(0.45, 0.45, 0.45));
            around.ReverseOrientation();
            Assert.Equal("", marks(Join(reversed, around), around));
            // (an open sheet bounds no solid)
            var sheet = new DMesh3(Cube);
            int a = sheet.AppendVertex(new Vector3d(1.5, 0, 0)), b = sheet.AppendVertex(new Vector3d(2, 0, 0)), c = sheet.AppendVertex(new Vector3d(2, 0.5, 0));
            sheet.AppendTriangle(a, b, c);
            Assert.Equal("", marks(sheet, Cube));
        }

        // Look asks every fourth sample first where the surface runs inside the solid: a plate through a small hollow space in the middle of it bounds the solid for a cell and a half only
        [Fact]
        public void AShortPieceBetweenTheSamplesThatAreAskedFirst()
        {
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.08, 0.08, 0.08));
            hollow.ReverseOrientation();
            MeshRobustRepairLostSolid places = Look(Join(Cube, hollow, Box(Vector3d.Zero, new Vector3d(0.8, 0.8, 0.03))), Elsewhere);
            // (cells of 0.1, so samples about every 0.025 on both faces of the plate)
            List<Vector3d> ofPlate = places.Points.Where(p => Math.Abs(Math.Abs(p.z) - 0.03) < 1e-9).ToList();
            Assert.InRange(ofPlate.Count(p => Math.Abs(p.x) < 0.079 && Math.Abs(p.y) < 0.079), 66, 78);
            Assert.DoesNotContain(ofPlate, p => p.MaxAbs > 0.0801 && p.MaxAbs < 0.999);
        }

        // the sides of a spike are long triangles that are thinner than the distance of the rows of samples: they reach its tip too
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheTipOfAThinSpike_IsLost(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            // cells of 0.1: 20 cells long, 1/2 to 2 cells wide, and the result lacks the last 3
            foreach (double radius in new[] { 0.025, 0.05, 0.1 }) {
                DMesh3 file = Invariance.Transformed(Spike(radius, 2, 2), f), result = Invariance.Transformed(Spike(radius, 2, 1.7), f);
                var places = new MeshRobustRepairLostSolid(file, 0.1 * f.Scale);
                Assert.True(places.Look(result, () => false));
                Assert.True(places.Largest(result, new DMeshAABBTree3(result, true), out double depth, out _));
                Assert.InRange(depth / f.Scale, 0.25, 0.3001);
            }
        }

        // a cone of 16 sides on z = 0, cut off at a height
        static DMesh3 Spike(double radius, double height, double cut)
        {
            const int n = 16;
            var m = new DMesh3();
            Func<double, int> ring = z => {
                int first = m.VertexCount;
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(radius * (1 - z / height) * Math.Cos(2 * Math.PI * i / n), radius * (1 - z / height) * Math.Sin(2 * Math.PI * i / n), z));
                return first;
            };
            int low = ring(0), bottom = m.AppendVertex(Vector3d.Zero), high = cut < height ? ring(cut) : -1, top = m.AppendVertex(new Vector3d(0, 0, cut));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(low + j, low + i, bottom);
                if (high < 0) {
                    m.AppendTriangle(low + i, low + j, top);
                    continue;
                }
                m.AppendTriangle(low + i, low + j, high + j);
                m.AppendTriangle(low + i, high + j, high + i);
                m.AppendTriangle(high + i, high + j, top);
            }
            return m;
        }

        // a mark asks for a cell of depth or length
        [Fact]
        public void TheLimitsOfTheMark()
        {
            // bars beside the cube, cells of 0.1
            Func<double, double, DMesh3> bar = (length, away) => Join(Cube, Box(new Vector3d(1 + away, 0, 0), new Vector3d(0.004, length / 2, 0.004)));
            Assert.Equal("", Marks(Look(bar(0.09, 0.035), Cube), Cube));
            Assert.Equal("lost", Marks(Look(bar(0.16, 0.035), Cube), Cube));
            Assert.Equal("lost", Marks(Look(bar(0.02, 0.11), Cube), Cube));
            Assert.Equal("", Marks(Look(bar(0.02, 0.09), Cube), Cube));
            // two short ones that are more than a cell apart are no long one
            Assert.Equal("", Marks(Look(Join(Cube, Box(new Vector3d(1.035, -0.09, 0), new Vector3d(0.004, 0.03, 0.004)), Box(new Vector3d(1.035, 0.09, 0), new Vector3d(0.004, 0.03, 0.004))), Cube), Cube));
        }

        [Fact]
        public void ParallelEqualsSerial()
        {
            DMesh3 file = Join(Cube, Box(new Vector3d(1.5, 0.1, 0.2), new Vector3d(0.3, 0.05, 0.05), 0.4), Box(new Vector3d(-1.5, 0.1, 0.2), new Vector3d(0.2, 0.3, 0.05), 0.7));
            MeshEditor.RemoveTriangles(file, new[] { 1 });
            // (a sheet before the hole)
            Vector3d n = Cube.GetTriNormal(1);
            file.AppendTriangle(file.AppendVertex(Cube.GetTriVertex(1, 0) + 0.05 * n), file.AppendVertex(Cube.GetTriVertex(1, 1) + 0.05 * n), file.AppendVertex(Cube.GetTriVertex(1, 2) + 0.05 * n));
            var tree = new DMeshAABBTree3(Cube, true);
            Func<bool, (List<Vector3d>, bool, double, double, bool, double, double)> all = parallel => {
                MeshRobustRepairLostSolid places = Look(file, Cube, parallel);
                bool before = places.Largest(Cube, tree, out double depth, out double length);
                Assert.True(places.LeaveOutSheets(() => false, parallel));
                bool after = places.Largest(Cube, tree, out double depthAfter, out double lengthAfter);
                return (places.Points, before, depth, length, after, depthAfter, lengthAfter);
            };
            var serial = all(false);
            Assert.True(serial.Item1.Count > 1000);
            // (the sheet is the longest piece, then the bar)
            Assert.InRange(serial.Item4, 2.6, 2 * Math.Sqrt(2));
            Assert.InRange(serial.Item7, 0.4, 0.9);
            for (int k = 0; k < 3; ++k) {
                var again = all(true);
                Assert.Equal(serial.Item1, again.Item1);
                Assert.Equal((serial.Item2, serial.Item3, serial.Item4, serial.Item5, serial.Item6, serial.Item7), (again.Item2, again.Item3, again.Item4, again.Item5, again.Item6, again.Item7));
            }
        }
    }
}
