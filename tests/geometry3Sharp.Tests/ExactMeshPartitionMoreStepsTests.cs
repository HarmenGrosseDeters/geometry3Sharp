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
                    Assert.Equal(way < 0.7, spots.TryJoin(c.Tris[pair.a], c.Tris[pair.b]));
                    if (way < 0.7) Assert.Equal((way + 0.3) * Bound, spots.Shift[v], 12);
                    else Assert.Equal(way * Bound, spots.Shift[v]);

                    // nor one with a corner that is not at its exact place any more
                    Vector3d[] exactPos = c.Pos.ToArray();
                    exactPos[v].z -= way * Bound;
                    spots = Collapse(c.Spots(exactPos: exactPos));
                    Assert.Equal(way < 0.7, spots.TryJoin(c.Tris[pair.a], c.Tris[pair.b]));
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
    }
}
