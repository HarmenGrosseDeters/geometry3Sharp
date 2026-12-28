// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using static geometry3Sharp.Tests.ExactMeshPartitionTinySpotsTests;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3982: the steps of the partition's last step (ExactMeshPartition.TinySpots) that come after the ones that draw places together, on small complexes made by
    /// hand. Whole scenes are in ExactMeshPartitionFlatLayerTests.
    /// </summary>
    public class ExactMeshPartitionMoreStepsTests
    {
        // as in the run with all steps
        static ExactMeshPartition.SpotCollapse Collapse(ExactMeshPartition.TinySpots s)
        {
            s.Fans.AllSteps = true;
            return ExactMeshPartitionTinySpotsTests.Collapse(s);
        }

        static ExactMeshPartition.TinySpots Marked(Complex c, Complex exact = null, Dictionary<int, int> merged = null, Vector3d[] exactPos = null)
        {
            Assert.False(c.Spots(exact, merged, exactPos).TryClean());
            return c.Spots(exact, merged, exactPos, more: true);
        }

        // the boundary of every material runs along each side as often as back
        static void AssertClosed(ExactMeshPartition.TinySpots s) => AssertClosed(s.Tris, s.Sheets, s.SheetKeys);

        static void AssertClosed(Index3i[] tris, int[] sheets, List<Index2i> keys)
        {
            var runs = new Dictionary<(int, int, int), int>();
            for (int i = 0; i < tris.Length; ++i) {
                Index2i key = keys[sheets[i]];
                for (int k = 0; k < 3; ++k) {
                    int a = tris[i][k], b = tris[i][(k + 1) % 3], run = a < b ? 1 : -1;
                    foreach (var (m, sign) in new[] { (key.a, run), (key.b, -run) }) {
                        var side = (m, Math.Min(a, b), Math.Max(a, b));
                        runs[side] = runs.TryGetValue(side, out int n) ? n + sign : sign;
                    }
                }
            }
            Assert.All(runs, r => Assert.Equal(0, r.Value));
        }

        static double Volume(int m, IReadOnlyList<Index3i> tris, IReadOnlyList<int> sheets, IReadOnlyList<Index2i> keys, IReadOnlyList<Vector3d> pos)
        {
            double sum = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Index2i key = keys[sheets[i]];
                if (key.a != m && key.b != m) continue;
                sum += (key.a == m ? 1 : -1) * pos[tris[i].a].Dot(pos[tris[i].b].Cross(pos[tris[i].c])) / 6;
            }
            return sum;
        }

        // clean, closed, every vertex within the bound, every triangle on the face that it comes from, and the volumes of the materials as before
        static ExactMeshPartition.TinySpots Clean(Complex c, ExactMeshPartition.TinySpots s, Vector3d[] exactPos = null)
        {
            Assert.True(s.TryClean());
            AssertClosed(s);
            for (int v = 0; v < s.Pos.Length; ++v) Assert.True(s.Pos[v].Distance(s.OrigPos[v]) <= Bound);
            for (int i = 0; i < s.Tris.Length; ++i) {
                DMesh3 from = s.Owner.Inputs[s.Prov[i].MeshIndex];
                Vector3d normal = from.GetTriNormal(s.Prov[i].SourceTriangle), corner = from.GetVertex(from.GetTriangle(s.Prov[i].SourceTriangle).a);
                for (int k = 0; k < 3; ++k) Assert.True(Math.Abs(normal.Dot(s.Pos[s.Tris[i][k]] - corner)) <= Bound);
            }
            foreach (int m in c.Keys.SelectMany(k => new[] { k.a, k.b }).Distinct().Where(m => m > 0))
                Assert.Equal(Volume(m, c.Tris, c.Sheets, c.Keys, exactPos ?? c.Pos.ToArray()), Volume(m, s.Tris, s.Sheets, s.SheetKeys, s.Pos), 3);
            return s;
        }

        // each vertex knows its triangles, after a step as after one that was taken back
        static void AssertLists(ExactMeshPartition.SpotCollapse spots)
        {
            spots.Compact(out Index3i[] tris, out _, out _);
            var number = new int[spots.Pos.Length];
            foreach (Index3i t in tris) for (int k = 0; k < 3; ++k) ++number[t[k]];
            Assert.Equal(number, spots.vertTris.Take(number.Length).Select(l => l?.Count ?? 0));
        }

        // a tetrahedron with corners on its side 0-1 that only one of the two faces there has: the other one ends at the side as a whole, and triangles without area
        // lie between the two
        static Complex Caps(params Vector3d[] on)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(4, 0, 0); c.Add(0, 4, 0); c.Add(0, 0, 4);
            var row = new List<int> { 0 };
            foreach (Vector3d p in on) row.Add(c.Add(p.x, p.y, p.z));
            row.Add(1);
            c.Wall(0, 1, 3, 1, 0); c.Wall(1, 2, 3, 1, 0); c.Wall(2, 0, 3, 1, 0);
            for (int i = 0; i + 1 < row.Count; ++i) c.Wall(row[i + 1], row[i], 2, 1, 0);
            // (0, 1 and the corners on it: a fan around 0)
            for (int i = 1; i + 1 < row.Count; ++i) c.Wall(0, row[i], row[i + 1], 1, 0);
            return c;
        }

        [Fact]
        public void ACapGoes_ItsLongSideIsFlipped()
        {
            Complex c = Caps(new Vector3d(1, 0, 0));
            ExactMeshPartition.TinySpots s = Marked(c);
            Assert.Single(s.Degenerate);
            Clean(c, s);
            Assert.Equal((1, c.Tris.Count), (s.Steps, s.Tris.Length));
            Assert.Equal(c.Pos, s.Pos);
            Assert.Contains((1, 3, 4, 1, 0), Walls(s));
            Assert.Contains((0, 4, 3, 1, 0), Walls(s));
        }

        [Fact]
        public void ARowOfCapsGoes()
        {
            Complex c = Caps(new Vector3d(1, 0, 0), new Vector3d(1.5, 0, 0), new Vector3d(3, 0, 0));
            ExactMeshPartition.TinySpots s = Marked(c);
            Assert.Equal(3, s.Degenerate.Count);
            Clean(c, s);
            Assert.Equal(c.Tris.Count, s.Tris.Length);
        }

        // Two bodies with a side in one plane, a polygon with five corners, one body below and one above it: a pyramid each. The polygon is cut into triangles
        // from another corner in each of them. lift: how far one of the corners is above the plane
        static Complex TwoWays(int from, double lift)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(4, 0, 0); c.Add(5, 3, lift); c.Add(2, 5, 0); c.Add(-1, 3, 0);
            int low = c.Add(2, 2, -3), high = c.Add(2, 2, 3);
            for (int i = 1; i < 4; ++i) {
                c.Wall(0, i, i + 1, 1, 0);
                c.Wall(from, (from + i + 1) % 5, (from + i) % 5, 2, 0);
            }
            for (int i = 0; i < 5; ++i) {
                c.Wall((i + 1) % 5, i, low, 1, 0);
                c.Wall(i, (i + 1) % 5, high, 2, 0);
            }
            return c;
        }

        [Theory]
        [InlineData(1, 0.0)]
        [InlineData(2, 0.0)]
        [InlineData(3, 0.0)]
        [InlineData(4, 0.0)]
        [InlineData(1, 0.4)]
        [InlineData(1, -0.4)]
        public void TwoLayersWithOtherTriangles_GetTheSameOnes(int from, double lift)
        {
            Complex c = TwoWays(from, lift * Bound);
            ExactMeshPartition.TinySpots s = Marked(c);
            Assert.NotEmpty(s.Crossing);
            Clean(c, s);
            Assert.Equal(c.Pos, s.Pos);
            // two walls with the same corners are one wall between the materials, at once after the flip that made them
            if (lift == 0) Assert.Equal(2, s.Steps);
            if (lift == 0) Assert.Equal(3, s.Tris.Select((t, i) => s.SheetKeys[s.Sheets[i]]).Count(k => k.Equals(new Index2i(2, 1))));
        }

        [Fact]
        public void ASideBetweenTwoMaterials_IsNotFlipped()
        {
            // as above, and the lower body is of two materials, with the side 0-2 between them: only the triangles of the upper one can be flipped there
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(4, 0, 0); c.Add(5, 3, 0); c.Add(2, 5, 0); c.Add(-1, 3, 0);
            int low = c.Add(2, 2, -3), high = c.Add(2, 2, 3);
            for (int i = 1; i < 4; ++i) {
                c.Wall(0, i, i + 1, i == 1 ? 1 : 3, 0);
                c.Wall(1, (i + 2) % 5, (i + 1) % 5, 2, 0);
            }
            for (int i = 0; i < 5; ++i) {
                c.Wall((i + 1) % 5, i, low, i < 2 ? 1 : 3, 0);
                c.Wall(i, (i + 1) % 5, high, 2, 0);
            }
            c.Wall(0, 2, low, 1, 3);
            AssertClosed(c.Spots());
            ExactMeshPartition.TinySpots s = Marked(c);
            Clean(c, s);
            Assert.Equal(c.Pos, s.Pos);
            Assert.Equal(1, s.Tris.Select((t, i) => s.SheetKeys[s.Sheets[i]]).Count(k => k.Equals(new Index2i(2, 1))));
        }

        [Fact]
        public void TwoCopiesOfAVertex_JoinedByTheRepair_AreOneAgain()
        {
            // a tetrahedron whose corner 0 has a copy (4): the two triangles at the edge between them go, and the rest is closed
            var sheet = new DMesh3();
            foreach (Vector3d p in new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, Vector3d.Zero }) sheet.AppendVertex(p);
            foreach (Index3i t in new[] { new Index3i(1, 2, 3), new Index3i(0, 2, 1), new Index3i(4, 3, 2), new Index3i(4, 1, 3), new Index3i(0, 4, 2), new Index3i(4, 0, 1) })
                Assert.True(sheet.AppendTriangle(t) >= 0);
            Assert.True(sheet.IsClosed());
            TriangleProvenance[] prov = Enumerable.Range(0, 6).Select(i => new TriangleProvenance { SourceTriangle = i }).ToArray();
            var tris = new List<Index3i>();
            var sheets = new List<int>();
            var provs = new List<TriangleProvenance>();
            ExactMeshPartition.add_sheet(sheet, new[] { 10, 11, 12, 13, 10 }, 7, prov, tris, sheets, provs);
            Assert.Equal(new[] { new Index3i(11, 12, 13), new Index3i(10, 12, 11), new Index3i(10, 13, 12), new Index3i(10, 11, 13) }, tris);
            Assert.Equal(new[] { 7, 7, 7, 7 }, sheets);
            Assert.Equal(new[] { 0, 1, 2, 3 }, provs.Select(p => p.SourceTriangle));
        }

        [Fact]
        public void LayersThatWentTheirWayBefore_AreNotFlippedAnyFarther()
        {
            // a flip moves the walls by the distance of the two diagonals
            foreach (double way in new[] { 0.5, 0.95 }) {
                Complex c = TwoWays(1, 0.4 * Bound);
                ExactMeshPartition.TinySpots s = c.Spots();
                ExactMeshPartition.SpotCollapse spots = Collapse(s);
                for (int v = 0; v < 5; ++v) spots.Shift[v] = way * Bound;
                foreach (Index2i p in s.Crossing) spots.TryFlip(c.Tris[p.a], c.Tris[p.b]);
                Assert.True(spots.Shift.Max() <= Bound);
                // (half of the bound is enough for all flips)
                Assert.Equal(way < 0.6, spots.Shift.Max() > (way + 0.05) * Bound);
            }
        }

        // a large tetrahedron with the upper side z = 0, and one of another material that stands on it with its corner, this far below that side, over (x, y)
        static Complex Standing(double x, double y, double depth)
        {
            var c = new Complex();
            c.Add(-2, -2, 0); c.Add(4, -2, 0); c.Add(-2, 4, 0); c.Add(0, 0, -4);
            c.Add(x, y, -depth); c.Add(x + 1, y, 2); c.Add(x, y + 1, 2); c.Add(x - 1, y - 1, 2);
            c.Tetrahedron(0, 2, 1, 3, 1);
            c.Tetrahedron(4, 5, 7, 6, 2);
            return c;
        }

        [Theory]
        // over the inside of the side, or over its edge from (-2, -2) to (4, -2)
        [InlineData(0.25, 0.0)]
        [InlineData(0.25, -2.0)]
        public void ACornerThatWentThroughAWall_IsJoinedToIt(double x, double y)
        {
            Complex c = Standing(x, y, 0.3 * Bound);
            ExactMeshPartition.TinySpots s = Marked(c);
            Assert.NotEmpty(s.Crossing);
            Clean(c, s);
            Assert.Equal(c.Pos, s.Pos);
            // the wall goes through the corner now
            Assert.Contains(Walls(s), w => w.Item4 == 1 && (w.Item1 == 4 || w.Item2 == 4 || w.Item3 == 4));

            c = Standing(x, y, 1.1 * Bound);
            Assert.False(Marked(c).TryClean());
        }

        [Fact]
        public void WhereTheWallsLieOnEachOther_OneWallIsLeft()
        {
            // body 2 stands on a part of a side of body 1, with a corner on the edge 0-1. Led through that corner, the edge gives body 1 a triangle with the same corners
            Complex c = new Complex();
            c.Add(0, 0, 0); c.Add(4, 0, 0); c.Add(0, 4, 0); c.Add(0, 0, -4); c.Add(1, 0, 0); c.Add(2, 1, 4);
            c.Tetrahedron(0, 1, 2, 3, 1);
            c.Tetrahedron(4, 1, 2, 5, 2);
            ExactMeshPartition.TinySpots s = Marked(c);
            Assert.NotEmpty(s.Crossing);
            Clean(c, s);
            Assert.Equal((1, 9), (s.Steps, s.Tris.Length));
            Assert.Equal(1, Walls(s).Count(w => w.Item5 == 1));
        }

        [Fact]
        public void AWallThatWentItsWayBefore_IsNotLedAnyFarther()
        {
            Complex c = Standing(0.25, 0, 0.3 * Bound);
            foreach (int v in new[] { 0, 4 })
                foreach (double way in new[] { 0.6, 0.8 }) {
                    ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots());
                    spots.Shift[v] = way * Bound;
                    Index2i pair = c.Spots().Crossing[0];
                    // (the corner 4 says how far its own walls went; the wall that is led through it goes the way of its corners and 0.3 bounds)
                    Assert.Equal(way < 0.7 || v == 4, spots.TryJoin(c.Tris[pair.a], c.Tris[pair.b]));
                    Assert.Equal(way * Bound, spots.Shift[v]);
                    if (v == 0) Assert.Equal((way < 0.7 ? way + 0.3 : 0) * Bound, spots.Shift[4], 12);

                    // nor one with a corner that is not at its exact place any more
                    Vector3d[] exactPos = c.Pos.ToArray();
                    exactPos[v].z -= way * Bound;
                    spots = Collapse(c.Spots(exactPos: exactPos));
                    Assert.Equal(way < 0.7 || v == 4, spots.TryJoin(c.Tris[pair.a], c.Tris[pair.b]));
                }
        }

        // A cell of its own that the repair turned over: its corner 3 is this far below the base, where it was above it in the exact complex
        static Complex TurnedCell(double below, double above, out Vector3d[] exactPos)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(0, 1, 0); c.Add(0.25, 0.25, -below);
            c.Add(2, 2, 2); c.Add(4, 2, 2); c.Add(2, 4, 2); c.Add(2, 2, 4);
            // (outside is the side that the exact corner is not on)
            c.Wall(0, 2, 1, 2, 0); c.Wall(0, 1, 3, 2, 0); c.Wall(1, 2, 3, 2, 0); c.Wall(2, 0, 3, 2, 0);
            c.Tetrahedron(4, 5, 6, 7, 2);
            exactPos = c.Pos.ToArray();
            exactPos[3].z = above;
            return c;
        }

        [Theory]
        [InlineData(0.2, 0.3)]
        // its exact place, rounded, has no volume
        [InlineData(0.2, 0.0)]
        public void ACellTurnedOver_IsTurnedBack(double below, double above)
        {
            Complex c = TurnedCell(below * Bound, above * Bound, out Vector3d[] exactPos);
            Complex exact = TurnedCell(below * Bound, above * Bound, out _);
            // (exactly it lies above the base also where its rounded place is on it)
            exact.Points[3] = Moved(exactPos[3], 0, 0, 1, 70);
            ExactMeshPartition.TinySpots s = Marked(c, exact, null, exactPos);
            Assert.True(Assert.Single(s.Places).Shell);
            Clean(c, s, exactPos);
            Assert.Equal(c.Tris.Count, s.Tris.Length);
            Assert.True((s.Pos[1] - s.Pos[0]).Cross(s.Pos[2] - s.Pos[0]).Dot(s.Pos[3] - s.Pos[0]) > 0);
            if (above > 0) Assert.Equal(exactPos[3], s.Pos[3]);
            Assert.Single(Enumerable.Range(0, 8), v => s.Pos[v] != c.Pos[v]);
        }

        [Fact]
        public void ACellTurnedOverTooFar_Stays()
        {
            Complex c = TurnedCell(0.9 * Bound, 0, out Vector3d[] exactPos);
            exactPos[3].z = -1.1 * Bound;
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(exactPos: exactPos));
            // (its corner would be more than the bound from its exact place on the other side of the base; the other corners have a face too far off)
            Assert.False(spots.TryTurn(new[] { 0, 1, 2, 3 }));
            Assert.Equal(c.Pos, spots.Pos);
        }

        [Theory]
        [InlineData(10.0)]
        [InlineData(0.1)]
        public void AStepIntoAPart_IsShortAgainstThePart(double size)
        {
            // else the part could be turned over or go through itself
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(size * Bound, 0, 0); c.Add(0, 3 * size * Bound, 0); c.Add(0, 0, 2 * size * Bound); c.Add(1, 1, 1);
            c.Tetrahedron(0, 1, 2, 3, 1);
            List<Vector3d> places = Collapse(c.Spots()).places_beside(0, new List<int> { 0, 1, 2, 3 }.Where(t => c.Tris[t].array.Contains(0)).ToList());
            Assert.NotEmpty(places);
            Assert.All(places, p => Assert.InRange(p.Length, 1e-9 * Bound, Math.Min(1.0, 0.25 * size) * Bound));
        }

        [Fact]
        public void ATriangleOfAStep_GetsTheClosestFace_IfItsOwnIsTooFar()
        {
            // the walls 1 to 4: turned over in its place, one above it, one half a bound above it, the same again
            var c = new Complex();
            foreach (double z in new[] { 0.0, 1.0, 0.5 * Bound }) { c.Add(0, 0, z); c.Add(1, 0, z); c.Add(0, 1, z); }
            c.Wall(0, 1, 2, 1, 0); c.Wall(0, 2, 1, 1, 0); c.Wall(3, 4, 5, 1, 0); c.Wall(6, 7, 8, 1, 0); c.Wall(1, 2, 0, 1, 0);
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots());
            TriangleProvenance Face(int i) => new TriangleProvenance { MeshIndex = 0, SourceTriangle = i };
            TriangleProvenance After(int now)
            {
                spots.Prov[0] = Face(now);
                spots.oldProv = new[] { 2, 3, 1, 4 }.Select(Face).ToList();
                spots.renew_source(0);
                return spots.Prov[0];
            }
            Assert.Equal((1, true), (After(2).SourceTriangle, After(2).Reversed));
            Assert.Equal((3, false), (After(3).SourceTriangle, After(3).Reversed));
        }

        [Fact]
        public void AVertexThatStandsForOthers_DoesNotGoBack()
        {
            // its exact place is only one of those that it must stay close to
            Complex c = TurnedCell(0.2 * Bound, 0.3 * Bound, out Vector3d[] exactPos);
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(exactPos: exactPos));
            spots.Merged[3] = new List<int> { 1 };
            Assert.False(spots.TryRestore(new[] { 0, 1, 2, 3 }));
            spots.Merged[3] = null;
            spots.Shift[3] = 0.1 * Bound;
            Assert.False(spots.TryRestore(new[] { 0, 1, 2, 3 }));
            spots.Shift[3] = 0;
            Assert.True(spots.TryRestore(new[] { 0, 1, 2, 3 }));
        }

        [Theory]
        [InlineData(0.0, 0)]
        [InlineData(-0.5, 4)]
        [InlineData(-0.95, 8)]
        public void ACellTurnedOver_GoesLessFar(double at, int power)
        {
            // the corner is 0.9 bounds below the base and may be a bound away from its exact place
            Complex c = TurnedCell(0.9 * Bound, 0, out Vector3d[] exactPos);
            exactPos[3].z = at * Bound;
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(exactPos: exactPos));
            Assert.True(spots.TryTurn(new[] { 0, 1, 2, 3 }));
            Assert.Equal(-c.Pos[3].z / (1 << power), spots.Pos[3].z, 1e-3 * Bound / (1 << power));
        }

        [Fact]
        public void TheCellsThatStandInTheWay_AreNamed()
        {
            // for the certified absorption. A cell that stays turned over: what lies on both sides of its walls, in its box
            Complex c = TurnedCell(0.9 * Bound, 0, out Vector3d[] exactPos);
            exactPos[3].z = -1.1 * Bound;
            ExactMeshPartition.TinySpots s = Marked(c, exactPos: exactPos);
            Assert.True(Assert.Single(s.Places).Shell);
            Assert.False(s.TryClean());
            Assert.Equal(new[] { 0, 2 }, s.Lost.Materials.OrderBy(m => m));
            var box = new AxisAlignedBox3d(exactPos[3], new Vector3d(1, 1, 0));
            box.Contain(Vector3d.Zero);
            Assert.All(s.Lost.Boxes, b => Assert.Equal((box.Min, box.Max), (b.Min, b.Max)));

            // two cells that cross in one place: drawn together one of them would be lost
            c = new Complex();
            foreach (var (x, y, z) in new[] { (0.0, 0.0, 0.0), (0.2, 0, 0), (0, 0.2, 0), (0, 0, 0.2), (0.05, 0.05, -0.05), (0.25, 0.05, -0.05), (0.05, 0.25, -0.05), (0.05, 0.05, 0.15) })
                c.Add(x * Bound, y * Bound, z * Bound);
            c.Tetrahedron(0, 1, 2, 3, 2); c.Tetrahedron(4, 5, 6, 7, 2);
            s = Marked(c);
            Assert.False(s.TryClean());
            Assert.All(s.Lost.Materials, m => Assert.Equal(2, m));
            Assert.Contains(s.Lost.Boxes, b => b.Min == c.Pos[0] && b.Max == new Vector3d(0.2, 0.2, 0.2) * Bound);
        }

        [Fact]
        public void ACellThatAStepWasRefusedFor_IsNamed()
        {
            Complex c = TurnedCell(0.2 * Bound, 0.3 * Bound, out Vector3d[] exactPos);
            ExactMeshPartition.TinySpots s = c.Spots(exactPos: exactPos);
            ExactMeshPartition.SpotCollapse spots = Collapse(s);
            s.Places = new List<(int[], bool)>();
            // the cell with the corners 0 to 3, not the other one
            spots.Kept.Add(new Index2i(2, 0));
            s.add_lost(spots);
            Assert.Equal(new[] { 2 }, s.Lost.Materials);
            AxisAlignedBox3d box = Assert.Single(s.Lost.Boxes);
            Assert.Equal((new Vector3d(0, 0, 0), new Vector3d(1, 1, 0.3 * Bound)), (box.Min, box.Max));
        }

        [Theory]
        [InlineData(-0.1)]
        [InlineData(0.0)]
        public void ACellTurnedOver_StaysWhereItsExactPlacesDoNotTurnIt(double at)
        {
            Complex c = TurnedCell(0.2 * Bound, at * Bound, out Vector3d[] exactPos);
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(exactPos: exactPos));
            Assert.False(spots.TryRestore(new[] { 0, 1, 2, 3 }));
            Assert.Equal(c.Pos, spots.Pos);
        }

        [Fact]
        public void AContactThatTheRoundingMade_IsTakenApart()
        {
            // two thick parts that touch at the vertex 0, which one fan goes round in the exact complex
            Complex c = Hanging(0.5);
            ExactMeshPartition.TinySpots s = Marked(c, OneFan());
            Assert.False(Assert.Single(s.Places).Shell);
            Clean(c, s);
            Assert.Equal((1, 8, c.Pos.Count + 1), (s.Steps, s.Tris.Length, s.Pos.Length));
            int copy = c.Pos.Count;
            Assert.Equal((s.Pos.Length, s.Pos.Length, s.Pos.Length, s.Pos.Length), (s.OrigPos.Length, s.VComp.Length, s.Shift.Length, s.Fans.Merged.Length));
            Assert.Equal(c.Pos[0], s.OrigPos[copy]);
            Assert.NotEqual(c.Pos[0], s.Pos[copy]);
            Assert.Equal(0, s.Fans.CopyOf[copy]);
            // one part has the old vertex, the other one the new one
            Assert.Equal((3, 3), (s.Tris.Count(t => t.a == 0 || t.b == 0 || t.c == 0), s.Tris.Count(t => t.a == copy || t.b == copy || t.c == copy)));

            // a vertex that a part got is not taken apart again
            ExactMeshPartition.SpotCollapse spots = Collapse(Marked(c, OneFan()));
            spots.Fans.CopyOf = new Dictionary<int, int> { { 0, 1 } };
            Assert.False(spots.TryPart(0));
            spots.Fans.CopyOf = null;
            Assert.True(spots.TryPart(0));
            AssertLists(spots);

            // a contact of the exact complex stays
            s = c.Spots(more: true);
            Assert.Empty(s.Places);
        }

        [Fact]
        public void APartGoesToTheExactPlaceOfTheVertexThatItLost()
        {
            Complex c = Hanging(0.5), exact = new Complex();
            c.Add(0, 0, -0.1 * Bound);
            exact.Pos.AddRange(c.Pos);
            exact.Tetrahedron(0, 1, 2, 3, 1);
            exact.Tetrahedron(7, 4, 5, 6, 1);
            ExactMeshPartition.TinySpots s = Marked(c, exact, new Dictionary<int, int> { [7] = 0 });
            Clean(c, s);
            Assert.Equal(c.Pos[7], s.Pos[8]);
            Assert.Equal(new[] { 0, 7 }, s.Fans.Merged[8].OrderBy(v => v));
        }

        [Fact]
        public void WithThreeParts_OneGoesAtATime()
        {
            Complex c = Hanging(0.5);
            int n = c.Pos.Count;
            c.Add(-2, 0, 2); c.Add(-2, 1, 2); c.Add(-1, 1, 2);
            c.Tetrahedron(n, n + 1, n + 2, 0, 1);
            ExactMeshPartition.TinySpots s = Marked(c, OneFan(n + 3));
            Clean(c, s);
            Assert.Equal((2, 12, n + 5), (s.Steps, s.Tris.Length, s.Pos.Length));
        }

        // both parts at the vertex 0 stand on a body of another material below them, with which they have two sides in common
        static Complex OnBodies()
        {
            Complex c = Hanging(0.5);
            // (a tetrahedron with this side, and the side gone)
            void On(int a, int b, int deep, int m)
            {
                int side = c.Tris.FindIndex(t => new[] { t.a, t.b, t.c }.OrderBy(v => v).SequenceEqual(new[] { 0, a, b }));
                Index3i t = c.Tris[side];
                c.Tris.RemoveAt(side); c.Sheets.RemoveAt(side);
                c.Wall(t.a, t.b, t.c, 1, m);
                for (int k = 0; k < 3; ++k) c.Wall(t[k], t[(k + 1) % 3], deep, m, 0);
            }
            On(1, 2, c.Add(0.5, 0.5, -2), 2);
            On(4, 5, c.Add(-0.5, -0.5, -2), 3);
            return c;
        }

        [Fact]
        public void APartThatHasSidesWithOtherWalls_LeavesNoGap()
        {
            Complex c = OnBodies();
            AssertClosed(c.Spots());
            ExactMeshPartition.TinySpots s = Marked(c, OneFan(c.Pos.Count));
            Assert.Contains(s.Places, p => !p.Shell && p.Vertices[0] == 0);
            Clean(c, s);
            // small triangles between the two vertices close the gaps beside the sides
            int copy = c.Pos.Count, gaps = 0;
            for (int i = 0; i < s.Tris.Length; ++i) {
                var t = new[] { s.Tris[i].a, s.Tris[i].b, s.Tris[i].c };
                if (!t.Contains(0) || !t.Any(v => v >= copy)) continue;
                ++gaps;
                Assert.Contains(s.SheetKeys[s.Sheets[i]], c.Keys);
            }
            Assert.True(gaps >= 2);
        }

        [Fact]
        public void AStepThatHelpsNothing_LeavesNoTrace()
        {
            // a body with its corner at the vertex 0 on each side of the way out, so that every place of the new vertex crosses it
            Complex c = OnBodies();
            Vector3d[] exactPos = c.Pos.ToArray();
            ExactMeshPartition.TinySpots start = c.Spots(OneFan(c.Pos.Count));
            ExactMeshPartition.SpotCollapse spots = Collapse(start);
            // (no way is left for any vertex)
            for (int v = 0; v < spots.Shift.Length; ++v) spots.Shift[v] = Bound;
            Assert.False(spots.TryPart(0));
            Assert.False(spots.TryPart(1));
            Assert.Equal(exactPos, spots.Pos);
            Assert.Equal(c.Pos.Count, spots.Merged.Length);
            Assert.True(spots.Fans.CopyOf == null || spots.Fans.CopyOf.Count == 0);
            AssertLists(spots);
            spots.Compact(out Index3i[] tris, out int[] sheets, out _);
            Assert.Equal(c.Tris, tris);
            Assert.Equal(c.Sheets, sheets);
        }

        [Fact]
        public void EveryTry_LeavesTheBodiesAsTheyWere()
        {
            // closed, with their volumes, and each vertex knows its triangles
            var scenes = new List<Complex> {
                Caps(new Vector3d(1, 0, 0), new Vector3d(1.5, 0, 0), new Vector3d(3, 0, 0)), TwoWays(1, 0.4), TwoWays(2, 0), OnBodies(), Hanging(0.5), Standing(0.25, 0, 1),
                Standing(0.25, 0, 0.3 * Bound), Standing(3, -2, 0.5)
            };
            int tries = 0, steps = 0;
            foreach (Complex c in scenes) {
                ExactMeshPartition.TinySpots s = c.Spots(OneFan(c.Pos.Count));
                ExactMeshPartition.SpotCollapse spots = Collapse(s);
                Index3i[] tris = s.Tris.ToArray();
                int[] materials = c.Keys.SelectMany(k => new[] { k.a, k.b }).Where(m => m > 0).Distinct().ToArray();
                void Try(bool done)
                {
                    ++tries;
                    AssertLists(spots);
                    if (!done) return;
                    ++steps;
                    spots.Compact(out Index3i[] now, out int[] sheets, out _);
                    AssertClosed(now, sheets, spots.SheetKeys);
                    foreach (int m in materials) Assert.Equal(Volume(m, c.Tris, c.Sheets, c.Keys, c.Pos), Volume(m, now, sheets, spots.SheetKeys, spots.Pos), 2);
                }
                foreach (Index3i t in tris) {
                    Try(spots.TrySplit(t));
                    foreach (Index3i u in tris) { Try(spots.TryJoin(t, u)); Try(spots.TryFlip(t, u)); }
                }
                for (int v = 0; v < s.Pos.Length; ++v) Try(spots.TryPart(v));
            }
            Assert.True(steps >= 5 && tries > steps, $"{steps} of {tries}");
        }

        [Fact]
        public void AContactOfTheExactComplex_NeedsNoStep()
        {
            // two bodies of one material with the edge 0-3 in common. At 0 the walls of the first one had the corners 1 and 2 there, and have two others of its corners
            // now, a little beside them: the fan is known by its body (ExactComplexFans.fan_of_cell)
            Complex c = new Complex(), exact = new Complex();
            c.Add(0, 0, 0); c.Add(2, 0, 0); c.Add(2, 2, 0); c.Add(0, 0, 2); c.Add(2 + 0.1 * Bound, 0, 0); c.Add(2 + 0.1 * Bound, 2, 0); c.Add(-2, 0, 0); c.Add(-2, -2, 0);
            exact.Pos.AddRange(c.Pos);
            exact.Wall(0, 1, 3, 1, 0); exact.Wall(2, 0, 3, 1, 0); exact.Wall(0, 2, 1, 1, 0);
            exact.Wall(1, 4, 3, 1, 0); exact.Wall(4, 5, 3, 1, 0); exact.Wall(5, 2, 3, 1, 0); exact.Wall(1, 2, 5, 1, 0); exact.Wall(1, 5, 4, 1, 0);
            exact.Tetrahedron(0, 3, 6, 7, 1);
            c.Tetrahedron(0, 4, 5, 3, 1);
            c.Tetrahedron(0, 3, 6, 7, 1);
            ExactMeshPartition.TinySpots s = Marked(c, exact);
            Assert.Equal(0, Assert.Single(s.Places).Vertices[0]);
            Clean(c, s);
            Assert.Equal((0, 0), (s.Steps, s.FilledPieces));
            Assert.Equal(c.Tris, s.Tris);
        }

        [Fact]
        public void AllSteps_BeginFromTheComplexGiven()
        {
            // two places. The steps that draw places together cure the first one alone, a corner on a side close to its end: it goes to that end. For the contact at
            // the vertex 0 they have no cure. With all steps the side is flipped, and nothing of the way before is left
            Complex c = Hanging(0.5);
            int n = c.Add(3, 3, 0);
            c.Add(4, 3, 0); c.Add(3, 4, 0); c.Add(3, 3, 1);
            int near = c.Add(3 + 0.1 * Bound, 3, 0);
            c.Wall(n, n + 1, n + 3, 1, 0); c.Wall(n + 1, n + 2, n + 3, 1, 0); c.Wall(n + 2, n, n + 3, 1, 0);
            c.Wall(near, n, n + 2, 1, 0); c.Wall(n + 1, near, n + 2, 1, 0); c.Wall(n, near, n + 1, 1, 0);
            ExactMeshPartition.TinySpots s = Marked(c, OneFan());
            Assert.Equal((1, 1), (s.Degenerate.Count, s.Places.Count));
            Clean(c, s);
            Assert.Equal(c.Pos, s.Pos.Take(c.Pos.Count));
            Assert.Equal((2, 0, c.Tris.Count), (s.Steps, s.FilledPieces, s.Tris.Length));
            Assert.All(s.Fans.Merged.Take(c.Pos.Count), Assert.Null);
        }

        [Fact]
        public void TheStepsThatDrawPlacesTogether_ComeFirst()
        {
            // what they can do alone has the same result with all steps
            foreach (Func<ExactMeshPartition.TinySpots> alone in new Func<ExactMeshPartition.TinySpots>[] { () => Hanging(Thin).Spots(OneFan()) }) {
                ExactMeshPartition.TinySpots a = alone(), b = alone();
                b.WithoutMoreStepsForTest = false;
                Assert.True(a.TryClean() && b.TryClean());
                Assert.Equal(a.Tris, b.Tris);
                Assert.Equal(a.Pos, b.Pos);
                Assert.Equal((a.Steps, a.FilledPieces, a.Pairs), (b.Steps, b.FilledPieces, b.Pairs));
            }
        }

        // two bodies of one material with the side 0-1 in common. In the exact complex the second one has two corners of its own there (6 and 7), so far away; the
        // rounding merged them into 0 and 1. around: another material around the second one's corner 5
        static Complex AtASide(double apart, out Complex exact)
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(2, 0, 0); c.Add(1, 2, 1); c.Add(1, 2, -1); c.Add(1, -2, 1); c.Add(1, -2, -1);
            c.Add(0, -apart, 0); c.Add(2, -apart, 0);
            exact = new Complex();
            exact.Pos.AddRange(c.Pos);
            exact.Tetrahedron(0, 1, 2, 3, 1);
            exact.Tetrahedron(6, 7, 4, 5, 1);
            c.Tetrahedron(0, 1, 2, 3, 1);
            c.Tetrahedron(0, 1, 4, 5, 1);
            return c;
        }

        static readonly Dictionary<int, int> SideMerged = new Dictionary<int, int> { [6] = 0, [7] = 1 };

        static int[] SidesOf(ExactMeshPartition.TinySpots s, int m, int triangles) => SideCounts(s.Tris, s.Sheets, s.SheetKeys, m).Where(n => n > triangles).ToArray();

        static IEnumerable<int> SideCounts(Index3i[] tris, int[] sheets, List<Index2i> keys, int m) =>
            Enumerable.Range(0, tris.Length).Where(i => keys[sheets[i]].a == m || keys[sheets[i]].b == m)
                .SelectMany(i => Enumerable.Range(0, 3).Select(k => (Math.Min(tris[i][k], tris[i][(k + 1) % 3]), Math.Max(tris[i][k], tris[i][(k + 1) % 3]))))
                .GroupBy(side => side).Select(g => g.Count());

        [Fact]
        public void AContactAlongASide_IsTakenApart()
        {
            Complex c = AtASide(0.1 * Bound, out Complex exact);
            ExactMeshPartition.TinySpots s = Marked(c, exact, SideMerged);
            ExactMeshPartition.SpotCollapse spots = Collapse(s);
            Assert.True(spots.TryPartSide(0, 1));
            Assert.Equal((1, c.Pos.Count + 1), (spots.Steps, spots.Pos.Length));
            AssertLists(spots);
            spots.Compact(out Index3i[] tris, out int[] sheets, out _);
            AssertClosed(tris, sheets, spots.SheetKeys);
            Assert.All(SideCounts(tris, sheets, spots.SheetKeys, 1), n => Assert.Equal(2, n));
            // the new corner is in the middle of the side, a small way off, and what that is counts for the wall
            Vector3d middle = (c.Pos[0] + c.Pos[1]) * 0.5;
            Assert.Equal(middle, spots.OrigPos.Last());
            double way = spots.Pos.Last().Distance(middle);
            Assert.True(way > 0 && way <= Bound / 16 && spots.Shift.Last() >= way);
            // it is done
            Assert.False(spots.TryPartSide(0, 1));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AContactAlongASide_WithWallsToAnotherMaterial_StaysClosed(bool onBothSides)
        {
            // a third body, of material 2, stands on the first one's face 0-1-3: only two walls of one sheet can part, else a boundary is left open. With a fourth
            // one, of material 3, on the face 0-1-2 only the second body's own two walls are of one sheet, and the new corner has to go into that body
            Complex c = new Complex(), exact;
            Complex two = AtASide(0.1 * Bound, out exact);
            c.Pos.AddRange(two.Pos);
            int top = c.Add(1, 1, -3);
            exact.Pos.Add(c.Pos[top]);
            foreach (Complex of in new[] { c, exact }) {
                int a = of == c ? 0 : 6, b = of == c ? 1 : 7;
                of.Tris.Clear(); of.Sheets.Clear();
                of.Wall(0, 1, 3, 2, 1);
                if (onBothSides) {
                    int far = of == c ? c.Add(1, 1, 3) : exact.Add(1, 1, 3);
                    of.Wall(0, 1, 2, 1, 3);
                    of.Wall(0, 1, far, 3, 0); of.Wall(1, 2, far, 3, 0); of.Wall(2, 0, far, 3, 0);
                }
                else of.Wall(0, 1, 2, 1, 0);
                of.Wall(2, 1, 3, 1, 0); of.Wall(0, 2, 3, 1, 0);
                of.Wall(1, 0, top, 2, 0); of.Wall(3, 1, top, 2, 0); of.Wall(0, 3, top, 2, 0);
                of.Tetrahedron(a, b, 4, 5, 1);
            }
            foreach (Complex of in new[] { c, exact }) AssertClosed(of.Tris.ToArray(), of.Sheets.ToArray(), of.Keys);
            ExactMeshPartition.SpotCollapse spots = Collapse(Marked(c, exact, SideMerged));
            Assert.True(spots.TryPartSide(0, 1));
            spots.Compact(out Index3i[] tris, out int[] sheets, out _);
            AssertClosed(tris, sheets, spots.SheetKeys);
            Assert.Contains(spots.SheetKeys, k => k.a == 2 && k.b == 1);
        }

        [Fact]
        public void TheNewCornerOfASide_CountsFromTheExactSide()
        {
            Complex c = AtASide(0.1 * Bound, out Complex exact);
            Vector3d[] places = c.Pos.ToArray();
            places[0] += 0.25 * Bound * Vector3d.AxisX;
            ExactMeshPartition.SpotCollapse spots = Collapse(Marked(c, exact, SideMerged, places));
            Assert.True(spots.TryPartSide(0, 1));
            Assert.Equal((places[0] + places[1]) * 0.5, spots.OrigPos.Last());

            // and the way that the walls went at either end counts
            foreach (int end in new[] { 0, 1 }) {
                spots = Collapse(Marked(c, exact, SideMerged));
                spots.Shift[end] = 0.4 * Bound;
                Assert.True(spots.TryPartSide(0, 1));
                Assert.InRange(spots.Shift.Last(), 0.4 * Bound, 0.5 * Bound);
            }
        }

        [Fact]
        public void AContactAlongASide_BesideOtherWalls_IsTakenApartBeforeThem()
        {
            // needles of material 2 point at the side from all four directions, each a little beside it so that it meets one wall only: a corner farther away than their
            // tips would lead a wall through one of them, which makes a few defects more
            double tip = Bound / 40;
            Complex c = AtASide(0.1 * Bound, out Complex exact);
            foreach (Complex of in new[] { c, exact })
                foreach (var (y, z, around) in new[] { (1, 0, 1), (-1, 0, 1), (0, 1, 0), (0, -1, 0) }) {
                    var way = new Vector3d(0, y, z);
                    var across = new Vector3d(0, z, y) * (0.2 * tip);
                    Vector3d at = new Vector3d(0.7, 0, 0) + across * 2, wide = Vector3d.AxisX * (0.2 * tip), end = at + way * (0.5 * Bound);
                    int first = of.Pos.Count;
                    of.Pos.AddRange(new[] { at + way * tip, end + wide, end - wide + across, end - wide - across });
                    of.Tetrahedron(first, first + 1, first + 2, first + 3, 2, around);
                }
            ExactMeshPartition.SpotCollapse spots = Collapse(Marked(c, exact, SideMerged));
            Assert.True(spots.TryPartSide(0, 1));
            Assert.InRange(spots.Pos.Last().Distance(new Vector3d(1, 0, 0)), 1e-3 * tip, tip);
        }

        [Fact]
        public void TheWayOfAWall_InTheFirstRun_IsTheSumAsBefore()
        {
            // the vertex went 1 from its exact place and goes 2 more, its walls went 4
            var pos = new[] { new Vector3d(1, 0, 0) };
            var exact = new[] { Vector3d.Zero };
            double[] shift = { 4 };
            var to = new Vector3d(3, 0, 0);
            Assert.Equal(7, ExactMeshPartition.way(0, to, pos, exact, new List<int>[1], shift, false));
            Assert.Equal(6, ExactMeshPartition.way(0, to, pos, exact, new List<int>[1], shift, true));
            Assert.Equal(3, ExactMeshPartition.way(0, to, pos, exact, new List<int>[1], new double[1], true));
        }

        [Fact]
        public void AContactAlongASide_IsADefectIfTheExactComplexHasNone()
        {
            Complex c = AtASide(0.1 * Bound, out Complex exact);
            bool Made(Complex of, Dictionary<int, int> merged, bool all = true)
            {
                ExactMeshPartition.TinySpots s = c.Spots(of, merged);
                s.Fans.AllSteps = all;
                s.Audit();
                return s.Places.Any(p => !p.Shell && p.Vertices.Length == 2 && p.Vertices.OrderBy(v => v).SequenceEqual(new[] { 0, 1 }));
            }
            Assert.True(Made(exact, SideMerged));
            // the exact complex has it itself, or at the corners that were merged
            Assert.False(Made(null, null));
            var there = new Complex();
            there.Pos.AddRange(c.Pos);
            there.Tetrahedron(6, 7, 2, 3, 1);
            there.Tetrahedron(6, 7, 4, 5, 1);
            Assert.False(Made(there, SideMerged));
            Assert.True(Made(there, new Dictionary<int, int> { [6] = 0 }));
            // only the second run looks for it
            Assert.False(Made(exact, SideMerged, false));

            // more triangles than the exact complex has there
            ExactMeshPartition.ExactComplexFans fans = c.Spots().Fans;
            Assert.True(fans.HasSide(1, 0, 1, 4) && fans.HasSide(1, 1, 0, 3));
            Assert.False(fans.HasSide(1, 0, 1, 5) || fans.HasSide(1, 0, 2, 3) || fans.HasSide(2, 0, 1, 1));

            // a wall that fell onto another one is no contact, but three walls there are
            var walls = new List<Index3i> { new Index3i(0, 1, 9), new Index3i(1, 0, 9), new Index3i(0, 1, 8), new Index3i(1, 0, 10) };
            Assert.Empty(fans.SidesMade(1, walls));
            Assert.Empty(fans.SidesMade(1, walls.Select(t => new Index3i(t.a + 20, t.b + 20, t.c)).ToList()));
            walls.Add(new Index3i(1, 0, 11)); walls.Add(new Index3i(12, 0, 1));
            Assert.Empty(fans.SidesMade(1, walls));
            walls.Add(new Index3i(1, 0, 13));
            Assert.Equal(new Index2i(0, 1), Assert.Single(fans.SidesMade(1, walls)));

            // a third wall is one too many already
            Assert.Equal(new Index2i(20, 21), Assert.Single(fans.SidesMade(1, new List<Index3i> { new Index3i(20, 21, 9), new Index3i(21, 20, 10), new Index3i(20, 21, 11) })));
        }

        [Fact]
        public void AContactAlongASide_WithoutAWayOut_LeavesNoTrace()
        {
            Complex c = AtASide(0.1 * Bound, out Complex exact);
            foreach (bool cancelled in new[] { false, true }) {
                ExactMeshPartition.SpotCollapse spots = Collapse(Marked(c, exact, SideMerged));
                using (var stop = new System.Threading.CancellationTokenSource()) {
                    if (cancelled) { stop.Cancel(); spots.Owner.Cancellation = stop.Token; }
                    else for (int v = 0; v < spots.Shift.Length; ++v) spots.Shift[v] = Bound;
                    Assert.False(spots.TryPartSide(0, 1));
                }
                Assert.Equal(c.Pos, spots.Pos);
                Assert.Equal((c.Pos.Count, 0), (spots.Merged.Length, spots.Steps));
                AssertLists(spots);
            }
        }

        [Fact]
        public void AWallThatAStepLaidAnew_HasTheWayOfItsCorners()
        {
            // (corner 4 is led into a wall whose corners went 0.65 bounds: by steps, or from their exact places)
            Complex c = Standing(0.25, 0, 0.3 * Bound);
            Index2i pair = c.Spots().Crossing[0];
            foreach (bool moved in new[] { false, true }) {
                Vector3d[] exactPos = c.Pos.ToArray();
                if (moved) foreach (int v in new[] { 0, 1, 2 }) exactPos[v].z -= 0.65 * Bound;
                ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(exactPos: exactPos));
                if (!moved) foreach (int v in new[] { 0, 1, 2 }) spots.Shift[v] = 0.65 * Bound;
                Assert.True(spots.TryJoin(c.Tris[pair.a], c.Tris[pair.b]));
                Assert.InRange(spots.Shift[4], 0.949 * Bound, 0.951 * Bound);
            }

            // each corner of the triangle counts, and each end of the side
            foreach (var (y, wall) in new[] { (0.0, new[] { 0, 1, 2 }), (-2.0, new[] { 0, 1 }) }) {
                c = Standing(0.25, y, 0.3 * Bound);
                ExactMeshPartition.TinySpots s = c.Spots();
                foreach (int v in wall) {
                    ExactMeshPartition.SpotCollapse spots = Collapse(s);
                    spots.Shift[v] = 0.65 * Bound;
                    Assert.Contains(s.Crossing, p => spots.TryJoin(c.Tris[p.a], c.Tris[p.b]));
                    Assert.InRange(spots.Shift[4], 0.949 * Bound, 0.951 * Bound);
                }
            }

            // a flip: one of the four corners went before
            int ofOld = 0;
            foreach (bool moved in new[] { false, true }) {
                c = TwoWays(1, 0.2 * Bound);
                for (int before = 0; before < 5; ++before) {
                    Vector3d[] exactPos = c.Pos.ToArray();
                    if (moved) exactPos[before].z -= 0.5 * Bound;
                    ExactMeshPartition.TinySpots s = c.Spots(exactPos: exactPos);
                    ExactMeshPartition.SpotCollapse spots = Collapse(s);
                    if (!moved) spots.Shift[before] = 0.5 * Bound;
                    double[] start = spots.Shift.ToArray();
                    if (!s.Crossing.Any(p => spots.TryFlip(c.Tris[p.a], c.Tris[p.b]))) continue;
                    // the ends of the new side stand for the wall that the ends of the old one had: a side that is gone, and one that is new
                    spots.Compact(out Index3i[] now, out _, out _);
                    HashSet<(int, int)> Sides(IEnumerable<Index3i> tris) => new HashSet<(int, int)>(tris.SelectMany(t => Enumerable.Range(0, 3).Select(k => (Math.Min(t[k], t[(k + 1) % 3]), Math.Max(t[k], t[(k + 1) % 3])))));
                    int[] raised = Enumerable.Range(0, spots.Shift.Length).Where(v => spots.Shift[v] > start[v]).ToArray();
                    Assert.InRange(raised.Length, 1, 2);
                    (int, int) old = Sides(c.Tris).Except(Sides(now)).DefaultIfEmpty((-1, -1)).Single();
                    bool went = old.Item1 == before || old.Item2 == before;
                    if (went) ++ofOld;
                    Assert.All(raised, v => Assert.InRange(spots.Shift[v], went ? 0.5 * Bound : 0, (went ? 0.7001 : 0.2001) * Bound));
                }
            }
            Assert.True(ofOld > 1);

            // (the way of a corner is what it says, or its own from its exact place)
            var shift = new[] { 0.1, 0.3, 0.7 };
            Vector3d[] at = { new Vector3d(0, 0, 0.5), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0) }, from = { Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(2, 0, 0) };
            ExactMeshPartition.carry(shift, new List<int> { 0, 1 }, 0.25, at, from, new List<int>[3]);
            Assert.Equal(new[] { 0.75, 0.75, 0.7 }, shift);
        }

        [Fact]
        public void AVertexThatMoves_TakesItsWallsAlong()
        {
            // the cell is turned back by moving its corner by twice its depth. Its walls went a way before
            Vector3d[] exactPos;
            foreach (double before in new[] { 0.3, 0.85 }) {
                Complex c = TurnedCell(0.2 * Bound, -0.2 * Bound, out exactPos);
                ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(exactPos: exactPos));
                for (int v = 0; v < 4; ++v) spots.Shift[v] = before * Bound;
                Assert.Equal(before < 0.5, spots.TryTurn(new[] { 3, 0, 1, 2 }));
                Assert.Equal((before < 0.5 ? before + 0.4 : before) * Bound, spots.Shift[3], 12);
            }
            // the exact place is closer, but the walls go the way there
            {
                Complex c = TurnedCell(0.2 * Bound, 0.2 * Bound, out exactPos);
                ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots(exactPos: exactPos));
                for (int v = 0; v < 4; ++v) spots.Shift[v] = 0.85 * Bound;
                Assert.False(spots.TryTurn(new[] { 3, 0, 1, 2 }));
                for (int v = 0; v < 4; ++v) spots.Shift[v] = 0.5 * Bound;
                Assert.True(spots.TryTurn(new[] { 3, 0, 1, 2 }));
            }

            // a part that gets a vertex of its own
            Complex hanging = Hanging(0.5);
            foreach (double before in new[] { 0.0, 0.5, 0.99 }) {
                ExactMeshPartition.SpotCollapse spots = Collapse(Marked(hanging, OneFan()));
                spots.Shift[0] = before * Bound;
                Assert.True(spots.TryPart(0));
                double way = spots.Pos.Last().Distance(hanging.Pos[0]);
                Assert.True(way > 0);
                Assert.Equal(before > 0 ? before * Bound + way : 0, spots.Shift.Last());
                Assert.True(spots.Shift.Last() <= Bound);
            }

            // vertices drawn together
            foreach (bool all in new[] { true, false }) {
                Complex c = Caps(new Vector3d(0.25 * Bound, 0, 0));
                ExactMeshPartition.TinySpots s = c.Spots();
                ExactMeshPartition.SpotCollapse spots = Collapse(s);
                s.Fans.AllSteps = all;
                spots.Shift[4] = 0.5 * Bound;
                Assert.True(spots.TryDraw(new[] { 0, 4, 1 }, false));
                Assert.Equal((all ? 0.75 : 0.5) * Bound, spots.Shift.Max(), 12);
            }
        }

        [Fact]
        public void AFlatPiece_GoesTheWayOfItsCorners()
        {
            // the piece at the vertex 0 goes to its neighbour. With all steps the way of its corners counts for the walls that it leaves
            foreach (bool all in new[] { false, true })
                foreach (double way in new[] { 0.5, 1.0 }) {
                    Complex c = Layer(new double[] { -2, -2 }, 0, Thin, out int apex);
                    Vector3d[] exactPos = c.Pos.ToArray();
                    for (int v = 0; v < exactPos.Length; ++v) exactPos[v].z += way * Bound;
                    ExactMeshPartition.TinySpots s = c.Spots(OneFan(apex), exactPos: exactPos);
                    ExactMeshPartition.SpotCollapse spots = Collapse(s);
                    s.Fans.AllSteps = all;
                    if (!spots.TryCut(0)) { Assert.Equal(1.0, way); continue; }
                    Assert.Equal(0.5, way);
                    Assert.Equal(all ? 0.5 * Bound : 0, spots.Shift.Max(), 9);
                }

            // a piece that is cut off by itself, next to a cap that only the run with all steps cures
            Complex both = Hanging(Thin), caps = Caps(new Vector3d(1, 0, 0));
            int first = both.Pos.Count;
            both.Pos.AddRange(caps.Pos.Select(p => p + new Vector3d(-1, -1, -4.5)));
            for (int i = 0; i < caps.Tris.Count; ++i)
                both.Wall(first + caps.Tris[i].a, first + caps.Tris[i].b, first + caps.Tris[i].c, caps.Keys[caps.Sheets[i]].a, caps.Keys[caps.Sheets[i]].b);
            Vector3d[] exact = both.Pos.Select(p => p + 0.5 * Bound * Vector3d.AxisZ).ToArray();
            ExactMeshPartition.TinySpots marked = Marked(both, OneFan(), null, exact);
            Clean(both, marked, exact);
            Assert.Equal((1, 1), (marked.FilledPieces, marked.Steps));
            Assert.Equal(0.5 * Bound, marked.Shift[6], 12);
        }

        // cones of one material around the z-axis, thin tetrahedra, whose tips the rounding merged into the vertex 0
        static Complex Cones(int n, out Complex exact, out Dictionary<int, int> merged)
        {
            var c = new Complex();
            exact = new Complex();
            merged = new Dictionary<int, int>();
            c.Add(0, 0, 0);
            var tips = new List<int>();
            for (int i = 0; i < n; ++i) {
                double angle = 2 * Math.PI * i / n;
                double x = 2 * Math.Cos(angle), y = 2 * Math.Sin(angle);
                int first = c.Add(x, y, 0);
                c.Add(x - 0.1 * y, y + 0.1 * x, 0); c.Add(x, y, 0.2);
                c.Tetrahedron(0, first, first + 1, first + 2, 1);
            }
            for (int i = 1; i < n; ++i) { tips.Add(c.Pos.Count); merged[c.Pos.Count] = 0; c.Add(0, 0, 0); }
            exact.Pos.AddRange(c.Pos);
            for (int i = 0; i < n; ++i) exact.Tetrahedron(i == 0 ? 0 : tips[i - 1], 3 * i + 1, 3 * i + 2, 3 * i + 3, 1);
            return c;
        }

        [Fact]
        public void AContactOfManyParts_IsLeftAlone()
        {
            // one part goes in each round, and there are eight of them
            foreach (int n in new[] { 9, 10 }) {
                Complex c = Cones(n, out Complex exact, out Dictionary<int, int> merged);
                ExactMeshPartition.SpotCollapse spots = Collapse(Marked(c, exact, merged));
                Assert.Equal(n == 9, spots.TryPart(0));
                Assert.Equal(n == 9, spots.Pairs > 0);
            }
            Complex most = Cones(9, out Complex of, out Dictionary<int, int> into);
            ExactMeshPartition.TinySpots s = Marked(most, of, into);
            Clean(most, s);
            Assert.Equal(8, s.Steps);
        }

        [Fact]
        public void TheSearchForAPlace_EndsAtTheLimitOfPairs_AndWhenCancelled()
        {
            // (the exact places are where the tip is: the first tries do not help)
            Complex c = Cones(5, out Complex exact, out Dictionary<int, int> merged);
            ExactMeshPartition.SpotCollapse Spots() => Collapse(Marked(c, exact, merged));
            ExactMeshPartition.SpotCollapse all = Spots(), few = Spots(), stopped = Spots();
            Assert.True(all.TryPart(0));
            few.MaxPairs = all.Pairs / 4;
            Assert.False(few.TryPart(0));
            Assert.InRange(few.Pairs, few.MaxPairs, all.Pairs / 2);
            using (var stop = new System.Threading.CancellationTokenSource()) {
                stop.Cancel();
                stopped.Owner.Cancellation = stop.Token;
                Assert.False(stopped.TryPart(0));
                Assert.Equal(0, stopped.Pairs);
            }
            foreach (ExactMeshPartition.SpotCollapse left in new[] { few, stopped }) {
                Assert.Equal(c.Pos, left.Pos);
                Assert.True(left.Fans.CopyOf == null || left.Fans.CopyOf.Count == 0);
                AssertLists(left);
            }

            // the last step as a whole
            ExactMeshPartition.TinySpots s = Marked(c, exact, merged);
            s.MaxPairs = few.MaxPairs;
            Assert.False(s.TryClean());
            Assert.True(s.Pairs < all.Pairs);
        }

        [Fact]
        public void TheSearchForAPlaceOfACorner_EndsAtTheLimitOfPairs_AndWhenCancelled()
        {
            // the tip of a cone, where no other place is better
            const int n = 12;
            var c = new Complex();
            c.Add(0, 0, 1); c.Add(0, 0, 0);
            for (int i = 0; i < n; ++i) c.Add(2 * Math.Cos(2 * Math.PI * i / n), 2 * Math.Sin(2 * Math.PI * i / n), 0);
            for (int i = 0; i < n; ++i) {
                int a = 2 + i, b = 2 + (i + 1) % n;
                c.Wall(0, a, b, 1, 0); c.Wall(1, b, a, 1, 0);
            }
            ExactMeshPartition.SpotCollapse all = Collapse(c.Spots()), few = Collapse(c.Spots()), stopped = Collapse(c.Spots());
            Assert.False(all.try_move_off(2, 2 + n / 2, 0));
            few.MaxPairs = all.Pairs / 4;
            Assert.False(few.try_move_off(2, 2 + n / 2, 0));
            Assert.InRange(few.Pairs, few.MaxPairs, all.Pairs / 3);
            using (var stop = new System.Threading.CancellationTokenSource()) {
                stop.Cancel();
                stopped.Owner.Cancellation = stop.Token;
                Assert.False(stopped.try_move_off(2, 2 + n / 2, 0));
                Assert.Equal(0, stopped.Pairs);
            }
            foreach (ExactMeshPartition.SpotCollapse left in new[] { all, few, stopped }) {
                Assert.Equal(c.Pos, left.Pos);
                AssertLists(left);
            }
        }

        [Fact]
        public void AFaceAsThinAsTheRounding_SaysNothingOfItsPlane()
        {
            var c = new Complex();
            c.Add(0, 0, 0); c.Add(1, 0, 0); c.Add(0, 1, 0);
            c.Add(1.0 / 3, 1.0 / 3, 0); c.Add(4.0 / 3, 1.0 / 3, 0); c.Add(1, 1.0 / 3 + 1e-15, 1e-15);
            c.Add(0, 0, 0.5 * Bound); c.Add(1, 0, 0.5 * Bound); c.Add(0, 1, 0.5 * Bound);
            c.Wall(0, 1, 2, 1, 0); c.Wall(3, 4, 5, 1, 0); c.Wall(6, 7, 8, 1, 0);
            ExactMeshPartition.SpotCollapse spots = Collapse(c.Spots());
            var thin = new TriangleProvenance { MeshIndex = 0, SourceTriangle = 1 };
            double d = spots.distance_to_source(thin, spots.Tris[0], out _, out double noise);
            Assert.True(d > Bound && noise > d, $"{d}, {noise}");
            spots.Prov[0] = thin;
            spots.oldProv = new List<TriangleProvenance> { new TriangleProvenance { MeshIndex = 0, SourceTriangle = 2 } };
            spots.renew_source(0);
            Assert.Equal(1, spots.Prov[0].SourceTriangle);
            // nor is it a closer one: this triangle has a face that is farther away, by less than what is uncertain
            c.Add(0, 0, d + 0.5 * noise); c.Add(1, 0, d + 0.5 * noise); c.Add(0, 1, d + 0.5 * noise);
            c.Wall(9, 10, 11, 1, 0);
            spots = Collapse(c.Spots());
            spots.Prov[0] = new TriangleProvenance { MeshIndex = 0, SourceTriangle = 3 };
            spots.oldProv = new List<TriangleProvenance> { thin };
            spots.renew_source(0);
            Assert.Equal(3, spots.Prov[0].SourceTriangle);
            // (a face of some width has a certain one)
            Assert.True(spots.distance_to_source(spots.Prov[2], spots.Tris[0], out _, out noise) > 1e6 * noise);
        }
    }
}
