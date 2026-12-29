using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The arrangement without the covered parts of the cut lines (docs/internal/design/MITERED_COVERED_CUT_LINES.md, #2363): the union of polyhedra and the mitered
    /// offset have the same vertices, bit for bit, as with the complete arrangement, from fewer pieces.
    /// </summary>
    public class CoveredCutLinesTests
    {
        // ---------------------------------------------------------------- polyhedra

        static void AppendBox(DMesh3 m, Vector3d min, Vector3d max, Quaterniond q, bool otherDiagonals = false)
        {
            int first = m.MaxVertexID;
            for (int i = 0; i < 8; ++i)
                m.AppendVertex(q * new Vector3d((i & 1) != 0 != otherDiagonals ? max.x : min.x, (i & 2) != 0 ? max.y : min.y, (i & 4) != 0 ? max.z : min.z));
            int[] t = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
            for (int i = 0; i < t.Length; i += 3)
                m.AppendTriangle(first + t[i], first + t[otherDiagonals ? i + 2 : i + 1], first + t[otherDiagonals ? i + 1 : i + 2]);
        }

        // an octahedron over the rectangle x0 .. x1, y0 .. y1 at height z: its faces end on the plane of the rectangle, on both sides of it
        static void AppendOctahedron(DMesh3 m, Vector3d min, Vector3d max, double z)
        {
            int first = m.MaxVertexID;
            foreach (var v in new[] { new Vector3d(min.x, min.y, z), new Vector3d(max.x, min.y, z), new Vector3d(max.x, max.y, z), new Vector3d(min.x, max.y, z), min, max })
                m.AppendVertex(v);
            for (int k = 0; k < 4; ++k) {
                m.AppendTriangle(first + (k + 1) % 4, first + k, first + 4);
                m.AppendTriangle(first + k, first + (k + 1) % 4, first + 5);
            }
        }

        // kind 0: boxes with small integer corners (faces in one plane, edges and corners that touch); 1: the same turned together (planes that are equal only up
        // to rounding); 2: boxes turned at random; 3: a stack of boxes with one top plane; 4: as 0, with octahedra and with the other diagonals in some boxes
        static DMesh3 Boxes(int kind, int seed, int count, int spread = 5)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            var turned = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37.0);
            for (int i = 0; i < count; ++i) {
                var min = new Vector3d(rnd.Next(spread), rnd.Next(spread), kind == 3 ? 0 : rnd.Next(spread));
                var size = new Vector3d(1 + rnd.Next(4), 1 + rnd.Next(4), kind == 3 ? 3 : 1 + rnd.Next(4));
                if (kind == 4) {
                    int form = rnd.Next(3);
                    if (form == 0)
                        AppendOctahedron(m, min, min + size + Vector3d.AxisZ, min.z + rnd.Next(1, (int)size.z + 1));
                    else
                        AppendBox(m, min, min + size, Quaterniond.Identity, form == 1);
                    continue;
                }
                Quaterniond q = kind == 0 || kind == 3 ? Quaterniond.Identity : kind == 1 ? turned
                    : new Quaterniond(new Vector3d(rnd.NextDouble() + 0.1, rnd.NextDouble(), rnd.NextDouble()).Normalized, 360 * rnd.NextDouble());
                AppendBox(m, min, min + size, q);
            }
            return m;
        }

        static ExactMeshBoolean Union(DMesh3 m, bool covers, bool noFilters = false, bool mayBeNegative = false, bool facets = true, int cells = 8)
        {
            var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverFacets = facets, CoverCellDepth = cells, CoverMesh = covers ? m : null, CoversMayBeNegative = mayBeNegative, DisableFilters = noFilters, RefuseInsideOutInputs = false };
            Assert.True(op.Compute(), op.Error);
            return op;
        }

        static string[] Vertices(DMesh3 m)
        {
            return m.VertexIndices().Select(v => m.GetVertex(v)).Select(v => $"{v.x:R} {v.y:R} {v.z:R}").OrderBy(s => s, StringComparer.Ordinal).ToArray();
        }

        static void AssertSame(DMesh3 expected, DMesh3 actual, string what)
        {
            Assert.True(MeshRobustRepair.NotCleanReason(actual) == MeshRobustRepair.NotCleanReason(expected), what);
            Assert.True(expected.TriangleCount == actual.TriangleCount, what);
            Assert.True(Vertices(expected).SequenceEqual(Vertices(actual)), what);
            Assert.True(Math.Abs(Invariance.Volume(expected) - Invariance.Volume(actual)) <= 1e-12 * Invariance.Volume(expected), what);
        }

        // the same solid, both clean; a line that was left out in a flat face can leave out or keep a vertex there
        internal static void AssertSameSolid(DMesh3 expected, DMesh3 actual, string what, double tolerance = 1e-12)
        {
            Assert.True(MeshRobustRepair.NotCleanReason(actual) == MeshRobustRepair.NotCleanReason(expected), what + ": " + MeshRobustRepair.NotCleanReason(actual));
            Assert.True(Math.Abs(Invariance.Volume(expected) - Invariance.Volume(actual)) <= tolerance * Invariance.Volume(expected), what);
            foreach (var (from, to) in new[] { (expected, actual), (actual, expected) })
                foreach (Vector3d v in from.Vertices())
                    Assert.True(to.TriangleIndices().Min(t => MeshQueries.TriangleDistance(to, t, v).TriangleClosest.Distance(v)) < 1e-9, $"{what}: vertex {v}");
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void Union_OfOverlappingBoxes_SameSolidAsTheCompleteArrangement(int kind)
        {
            long all = 0, left = 0;
            for (int seed = 0; seed < 12; ++seed) {     // (kind 0 seed 6, kind 3 seed 8: the centre of a piece is on an edge that was left out)
                DMesh3 m = Boxes(kind, seed, 4 + seed);
                ExactMeshBoolean complete = Union(m, false), covered = Union(m, true);
                if (kind == 2) AssertSame(complete.Result, covered.Result, $"kind {kind} seed {seed}");
                else AssertSameSolid(complete.Result, covered.Result, $"kind {kind} seed {seed}");
                all += complete.Counts["pieces"];
                left += covered.Counts["pieces"];
            }
            Assert.True(left < 0.95 * all, $"{left} of {all} pieces");
        }

        // the diagonal of the first box's right wall runs through the third box, and the centre of a piece of that wall is the corner of the second box, whose edges
        // there are inside the third box and left out: the piece is not on the result
        [Fact]
        public void Union_PieceCentreOnALeftOutEdge_IsNotInTheResult()
        {
            var m = new DMesh3();
            AppendBox(m, new Vector3d(2, 1, 2), new Vector3d(3, 4, 5), Quaterniond.Identity);
            AppendBox(m, new Vector3d(3, 0, 1), new Vector3d(4, 2, 4), Quaterniond.Identity);
            AppendBox(m, new Vector3d(2, 0, 3), new Vector3d(4, 3, 6), Quaterniond.Identity);
            DMesh3 r = Union(m, true).Result;
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r));
            Assert.Equal(27.0, Invariance.Volume(r), 12);
        }

        // many small sets on a small integer grid: faces in one plane, equal faces, edges and corners that touch in every way
        [Theory]
        [InlineData(0, 72150)]
        [InlineData(3, 64762)]
        [InlineData(4, 64848)]
        public void Union_ManySmallSetsOfBoxes_SameVolume_Clean(int kind, long expectedPieces)
        {
            long pieces = 0;
            var wrong = new List<string>();
            for (int seed = 100; seed < 500; ++seed) {
                DMesh3 m = Boxes(kind, seed, 3 + seed % 4, spread: 3);
                DMesh3 complete = Union(m, false).Result, covered;
                try {
                    ExactMeshBoolean op = Union(m, true);
                    covered = op.Result;
                    pieces += op.Counts["pieces"];
                } catch (InvalidOperationException e) { wrong.Add(seed + ": " + e.Message); continue; }
                if (Math.Abs(Invariance.Volume(complete) - Invariance.Volume(covered)) > 1e-12 * Invariance.Volume(complete)
                    || MeshRobustRepair.NotCleanReason(covered) != MeshRobustRepair.NotCleanReason(complete))
                    wrong.Add(seed + ": " + MeshRobustRepair.NotCleanReason(covered));
            }
            Assert.True(wrong.Count == 0, $"{wrong.Count} sets, seeds {string.Join("; ", wrong.Take(5))}");
            // (exact arithmetic: the same number everywhere. More pieces: lines stay that need not)
            Assert.Equal(expectedPieces, pieces);
        }

        static void AppendPrism(DMesh3 m, double z0, double z1, params Vector2d[] polygon)
        {
            int first = m.MaxVertexID, n = polygon.Length;
            foreach (double z in new[] { z0, z1 })
                foreach (Vector2d v in polygon)
                    m.AppendVertex(new Vector3d(v.x, v.y, z));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(first + i, first + j, first + n + j);
                m.AppendTriangle(first + i, first + n + j, first + n + i);
                if (i >= 2) {
                    m.AppendTriangle(first, first + i, first + i - 1);
                    m.AppendTriangle(first + n, first + n + i - 1, first + n + i);
                }
            }
        }

        // Inward: the polyhedra are taken from a solid that has triangles of its own in their outer planes, some of them equal to theirs
        [Theory]
        [InlineData(0, 77664)]
        [InlineData(3, 69915)]
        [InlineData(4, 71445)]
        public void Difference_SolidWithTheTrianglesOfTheCovers_SameSolid_OuterPlanesUsed(int kind, long expectedPieces)
        {
            long pieces = 0, all = 0;
            var wrong = new List<string>();
            for (int seed = 0; seed < 150; ++seed) {
                DMesh3 covers = Boxes(kind, 1000 + seed, 4 + seed % 5, spread: 3), solid = Boxes(kind, 1000 + seed, 2, spread: 3);
                AppendBox(solid, new Vector3d(1, 1, 0), new Vector3d(5, 6, 4), Quaterniond.Identity);
                var complete = new ExactMeshBoolean(solid, covers, ExactMeshBoolean.Operations.Difference);
                var op = new ExactMeshBoolean(solid, covers, ExactMeshBoolean.Operations.Difference) { CoverMesh = covers };
                Assert.True(complete.Compute(), complete.Error);
                if (op.Compute() == false || op.Arrangement.UsedCoverFacets == false
                    || MeshRobustRepair.NotCleanReason(op.Result) != MeshRobustRepair.NotCleanReason(complete.Result)
                    || Math.Abs(Invariance.Volume(complete.Result) - Invariance.Volume(op.Result)) > 1e-12 * 80)
                    wrong.Add($"{seed}: {op.Error} facets {op.Arrangement.UsedCoverFacets} clean '{MeshRobustRepair.NotCleanReason(op.Result)}' / '{MeshRobustRepair.NotCleanReason(complete.Result)}' volume {Invariance.Volume(op.Result)} / {Invariance.Volume(complete.Result)}");
                pieces += op.Counts["pieces"];
                all += complete.Counts["pieces"];
            }
            Assert.True(wrong.Count == 0, $"{wrong.Count} sets, seeds {string.Join("; ", wrong.Take(5))}");
            Assert.True(pieces < all, "fewer pieces");
            Assert.Equal(expectedPieces, pieces);
        }

        // Inward, reduced: a piece whose centroid is on the corner of a left-out face, between the face's two triangles; and a face whose inner diagonal ends on a line of the solid
        // where the face's outline was left out
        [Theory]
        [InlineData(new[] { 2, 3, 0, 4, 5, 1 }, new[] { 1, 2, 0, 3, 5, 2 })]
        [InlineData(new[] { 1, 2, 0, 3, 5, 3 }, new[] { 1, 3, 2, 2, 4, 3 })]
        public void Difference_TwoCovers_Closed(int[] first, int[] second)
        {
            DMesh3 solid = new DMesh3(), covers = new DMesh3();
            AppendBox(solid, new Vector3d(1, 1, 1), new Vector3d(4, 4, 4), Quaterniond.Identity);
            foreach (int[] b in new[] { first, second })
                AppendBox(covers, new Vector3d(b[0], b[1], b[2]), new Vector3d(b[3], b[4], b[5]), Quaterniond.Identity);
            var complete = new ExactMeshBoolean(solid, covers, ExactMeshBoolean.Operations.Difference);
            var op = new ExactMeshBoolean(solid, covers, ExactMeshBoolean.Operations.Difference) { CoverMesh = covers };
            Assert.True(complete.Compute() && op.Compute());
            Assert.True(op.Arrangement.UsedCoverFacets);
            AssertSameSolid(complete.Result, op.Result, "two boxes");
        }

        // a polyhedron that is not convex: a point in front of one of its planes can still be on its top. The box in the L's leg has its top in the L's top, whose outline is left out there
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Union_BoxInTheLegOfAnL_TheTopIsStillOneFace(bool noFilters)
        {
            var m = new DMesh3();
            AppendPrism(m, 0, 2, new Vector2d(1, 1), new Vector2d(1, 4), new Vector2d(0, 4), new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 1));
            AppendBox(m, new Vector3d(2, 0.25, 1), new Vector3d(3, 0.75, 2), Quaterniond.Identity);
            ExactMeshBoolean complete = Union(m, false, noFilters), covered = Union(m, true, noFilters);
            AssertSameSolid(complete.Result, covered.Result, "L");
            Assert.Equal(36, covered.Counts["pieces"]);
        }

        // the double words of an integer: the bound of the bits that are left out, and with it the sign of a plane at a point that is next to it
        [Fact]
        public void FourWords_TheErrorIsBelowTheBound_TheSignIsExact()
        {
            var rnd = new Random(5);
            System.Numerics.BigInteger Number(int bits)
            {
                var b = new byte[bits / 8 + 2];
                rnd.NextBytes(b);
                b[b.Length - 1] = 0;
                return (new System.Numerics.BigInteger(b) >> 8) * (rnd.Next(2) == 0 ? 1 : -1);
            }
            int inexact = 0;
            for (int i = 0; i < 3000; ++i) {
                System.Numerics.BigInteger v = Number(8 + rnd.Next(500));
                DoubleWord w = ExactMeshArrangement.FourWords.Word(v, 0);
                // (Hi and Lo are integers here; Err is 2^-104 of Hi or 0)
                System.Numerics.BigInteger rest = System.Numerics.BigInteger.Abs(v - new System.Numerics.BigInteger(w.Hi) - new System.Numerics.BigInteger(w.Lo));
                Assert.True(rest <= new System.Numerics.BigInteger(w.Err), $"{v}");
                if (rest.IsZero == false) ++inexact;

                System.Numerics.BigInteger a = Number(200), b = Number(200), c = Number(200), x = Number(200), y = Number(200), z = Number(200);
                int side = rnd.Next(-1, 2);
                var plane = new ExactMeshArrangement.FourWords(a, b, c, a * x + b * y + c * z - side);
                var point = new ExactMeshArrangement.FourWords(x, y, z, System.Numerics.BigInteger.One);
                Assert.Equal(side, ExactMeshArrangement.FourWords.Side(plane, point, true));
                Assert.Equal(side, ExactMeshArrangement.FourWords.Side(plane, point, false));
            }
            Assert.True(inexact > 1000, $"{inexact}");
        }

        // the number of pieces too: it depended on whether another thread had stored a point before (7 runs with that fault gave 5 different numbers on this sheet; a sheet with n = 6 does not show it)
        [Fact]
        public void Offset_WaveSheet_Repeated_SamePiecesAndMesh()
        {
            const int n = 8;
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) {
                    double x = 2.0 * i / n - 1, y = 2.0 * j / n - 1;
                    m.AppendVertex(new Vector3d(x, y, 0.25 * PortableMath.Sin(Math.PI * x) * PortableMath.Cos(Math.PI * y)));
                }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int v = i * (n + 1) + j;
                    m.AppendTriangle(v, v + n + 1, v + n + 2);
                    m.AppendTriangle(v, v + n + 2, v + 1);
                }
            MeshMiteredOffset first = null;
            for (int run = 0; run < 3; ++run) {
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.05, MinBoxOverlaps = 0, MinCrossings = 0 };
                Assert.True(op.Compute(), op.Error);
                first = first ?? op;
                Assert.Equal(first.BooleanPieces, op.BooleanPieces);
                Assert.Equal("", Invariance.Difference(first.Result, op.Result));
            }
        }

        // the centroid of the top of a prism is on the edges of two others that stand on it, inside two boxes that overlap (no triangle is inside one of them, so none is left out as a whole): the winding number changes across these edges, and the side
        // with the two is a sector of only 0.4 degrees next to the direction in which the ray starts
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Union_CentroidOnLeftOutEdges_TheRayStartsInTheNarrowSector(bool noFilters)
        {
            var m = new DMesh3();
            AppendPrism(m, 0, 3, new Vector2d(300, 1), new Vector2d(-150, 200), new Vector2d(-150, -201));
            foreach (double r in new[] { 500.0, 400.0 })
                AppendPrism(m, 3, 6, new Vector2d(-r, -r / 100), new Vector2d(-r, -r), new Vector2d(r, -r), new Vector2d(r, r / 100));
            AppendBox(m, new Vector3d(-600, -600, -5), new Vector3d(10, 600, 11), Quaterniond.Identity);
            AppendBox(m, new Vector3d(-10, -600, -5), new Vector3d(600, 600, 11), Quaterniond.Identity);
            ExactMeshBoolean op = Union(m, true, noFilters);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.Equal(1200.0 * 1200 * 16, Invariance.Volume(op.Result), 6);
        }

        // a long box that meets 40 small ones, which do not meet each other: many overlaps, but no place where many overlap
        [Fact]
        public void BoxOverlaps_CountWherePolyhedraMeetEachOther()
        {
            var m = new DMesh3();
            AppendBox(m, Vector3d.Zero, new Vector3d(100, 1, 1), Quaterniond.Identity);
            for (int i = 0; i < 40; ++i)
                AppendBox(m, new Vector3d(2 * i + 0.5, 0.5, 0.5), new Vector3d(2 * i + 1.5, 2, 2), Quaterniond.Identity);
            Assert.Equal(1, MeshMiteredOffset.box_overlaps_cubed(m, out _));
            var all = new DMesh3();
            for (int i = 0; i < 10; ++i)
                AppendBox(all, new Vector3d(i, 0, 0), new Vector3d(i + 20, 1, 1), Quaterniond.Identity);
            Assert.Equal(9 * 9 * 9, MeshMiteredOffset.box_overlaps_cubed(all, out _));
        }

        // lines in the outer plane of a box are left out too: many boxes with one top and one bottom plane; and the open cells drop only pairs that give nothing
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(3)]
        public void Union_OuterPlanesAndOpenCells_FewerPieces_SameSolid(int kind)
        {
            long facetPieces = 0, pieces = 0, dropped = 0;
            for (int seed = 30; seed < 36; ++seed) {
                DMesh3 m = Boxes(kind, seed, 14);
                ExactMeshBoolean covered = Union(m, true), noFacets = Union(m, true, facets: false), noCells = Union(m, true, cells: 0);
                Assert.True(covered.Arrangement.UsedCoverFacets && noFacets.Arrangement.UsedCoverFacets == false, "outer planes");
                AssertSameSolid(noFacets.Result, covered.Result, $"kind {kind} seed {seed}, outer planes");
                AssertSameSolid(noCells.Result, covered.Result, $"kind {kind} seed {seed}, cells");
                Assert.True(covered.Counts["pieces"] <= noCells.Counts["pieces"], "cells add pieces");
                Assert.Equal(0, noCells.Arrangement.CoverCells);
                facetPieces += covered.Counts["pieces"];
                pieces += noFacets.Counts["pieces"];
                dropped += covered.Arrangement.CoverCellPairsDropped;
            }
            Assert.True(facetPieces < (kind == 3 ? 0.6 : 1.0) * pieces, $"{facetPieces} of {pieces} pieces");
            Assert.True(dropped > 0, "no pair dropped by the cells");
        }

        // one reversed box (winding number -1 inside): where it overlaps one other box the sum is 0, although that box covers; only boxes away from it may cover
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Union_WithANegativeComponent_CoversOnlyAwayFromIt(int kind)
        {
            int used = 0, near = 0;
            for (int seed = 0; seed < 12; ++seed) {
                DMesh3 m = Boxes(kind, seed, 12, spread: 9), reversed = Boxes(kind, 100 + seed, 1, spread: 9);
                reversed.ReverseOrientation();
                MeshEditor.Append(m, reversed);
                ExactMeshBoolean complete = Union(m, false), covered = Union(m, true, mayBeNegative: true);
                if (kind == 2) AssertSame(complete.Result, covered.Result, $"kind {kind} seed {seed}");
                else AssertSameSolid(complete.Result, covered.Result, $"kind {kind} seed {seed}");
                Assert.Equal(1, covered.Arrangement.CoversNotPositive);
                Assert.Equal(13, covered.Arrangement.CoverComponents + 1 + covered.Arrangement.CoversNearNegative);
                used += covered.Arrangement.CoverComponents;
                near += covered.Arrangement.CoversNearNegative;
            }
            Assert.True(used > 0 && near > 0, $"{used} covers, {near} near the reversed box");
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Union_WithoutFilters_SameMesh(int kind)
        {
            for (int seed = 20; seed < 24; ++seed) {
                DMesh3 m = Boxes(kind, seed, 7);
                Assert.Equal("", Invariance.Difference(Union(m, true).Result, Union(m, true, noFilters: true).Result));
            }
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Union_AnyLoopOrder_BitIdentical(int kind)
        {
            DMesh3 m = Boxes(kind, 3, 9);
            DMesh3 parallel = Union(m, true).Result;
            bool serial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 1, 2, 3 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    Assert.Equal("", Invariance.Difference(parallel, Union(m, true).Result));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = serial;
            }
            for (int run = 0; run < 3; ++run)
                Assert.Equal("", Invariance.Difference(parallel, Union(m, true).Result));
        }

        // ---------------------------------------------------------------- the offset

        // a solid of revolution about z: a profile (radius, height) that begins and ends on the axis
        internal static DMesh3 Revolved(int n, params (double r, double z)[] profile)
        {
            var m = new DMesh3();
            var ring = new int[profile.Length][];
            for (int k = 0; k < profile.Length; ++k) {
                ring[k] = new int[n];
                for (int i = 0; i < n; ++i)
                    ring[k][i] = profile[k].r == 0 && i > 0 ? ring[k][0] : m.AppendVertex(new Vector3d(profile[k].r * Math.Cos(2 * Math.PI * i / n), profile[k].r * Math.Sin(2 * Math.PI * i / n), profile[k].z));
            }
            for (int k = 0; k + 1 < profile.Length; ++k)
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n, a = ring[k][i], b = ring[k][j], c = ring[k + 1][j], d = ring[k + 1][i];
                    if (a != b) m.AppendTriangle(a, b, c);
                    if (c != d) m.AppendTriangle(a, c, d);
                }
            return m;
        }

        // a thin pin on a plate (Inward: the pin is thinner than the distance) and a blind bore (Outward: it closes)
        internal static DMesh3 Part(string name)
        {
            DMesh3 m = name.StartsWith("pinSmall")
                ? Revolved(5, (0, -0.15), (0.3, -0.15), (0.3, 0), (0.02, 0), (0.02, 0.5), (0, 0.5))
                : name.StartsWith("pin")
                ? Revolved(7, (0, -0.4), (1, -0.4), (1, 0), (0.02, 0), (0.02, 1.5), (0, 1.5))
                : Revolved(8, (0, -0.5), (0.6, -0.5), (0.6, 0.5), (0.1, 0.5), (0.12, 0.2), (0.09, 0.1), (0, 0));
            if (name.EndsWith("Turned"))
                MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37.0));
            return m;
        }

        static MeshMiteredOffset Offset(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, bool covers)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = d, LeaveOutCoveredLines = covers, MinBoxOverlaps = 0, MinCrossings = 0 };
            op.Compute();
            return op;
        }

        [Theory]
        [InlineData("pin", MeshMiteredOffset.OffsetModes.Inward, 0.05, 1.5)]
        [InlineData("pinTurned", MeshMiteredOffset.OffsetModes.Inward, 0.05, 4)]
        [InlineData("bore", MeshMiteredOffset.OffsetModes.Outward, 0.15, 3)]
        [InlineData("boreTurned", MeshMiteredOffset.OffsetModes.Outward, 0.15, 4)]
        public void Offset_OfAFeatureThinnerThanTheDistance_SameVertices_FewerPieces(string part, MeshMiteredOffset.OffsetModes mode, double d, double gain)
        {
            MeshMiteredOffset complete = Offset(Part(part), mode, d, false), covered = Offset(Part(part), mode, d, true);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, complete.Status);
            Assert.True(covered.Status == MeshMiteredOffset.OffsetStatus.Success, covered.Error);
            AssertSame(complete.Result, covered.Result, part);
            Assert.True(covered.BooleanPieces * gain < complete.BooleanPieces, $"{covered.BooleanPieces} of {complete.BooleanPieces} pieces");
        }

        [Theory]
        [InlineData("pin", MeshMiteredOffset.OffsetModes.Inward, 0.05)]
        [InlineData("bore", MeshMiteredOffset.OffsetModes.Outward, 0.15)]
        public void Offset_EveryFrame_Clean_Pow2FramesBitForBit(string part, MeshMiteredOffset.OffsetModes mode, double d)
        {
            DMesh3 input = Part(part);
            MeshMiteredOffset reference = Offset(input, mode, d, true);
            double volume = Invariance.Volume(reference.Result);
            int exact = 0;
            foreach (Similarity s in Similarity.All()) {
                MeshMiteredOffset op = Offset(Invariance.Transformed(input, s), mode, s.ApplyLength(d), true);
                Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, s.Name + ": " + op.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
                if (s.IsExact && s.Scale != 1 && s.IsRotated == false && s.Translation == Vector3d.Zero) {
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(op.Result, s)));
                    Assert.Equal(reference.Crossings, op.Crossings);
                    ++exact;
                } else
                    Assert.InRange(Invariance.Volume(Invariance.MappedBack(op.Result, s)), volume * (1 - 1e-4), volume * (1 + 1e-4));
            }
            Assert.Equal(2, exact);
        }

        // a smooth sphere cut by a box, on both sides of the surface: the cells of the smooth faces (bisector caps) are built from parts with their own vertices,
        // so by vertex ids they are open components, which must not cover
        [Fact]
        public void Offset_DoubleSided_WithCellsBuiltFromParts_SameSolid()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.95, 0, 0), new Vector3d(0.25, 0.25, 0.25)) }.Generate().MakeDMesh();
            var union = new ExactMeshBoolean(sphere, box, ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute(), union.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, Offset(union.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, true).Status);
            // compared before the repair for the rounding, which moves other vertices (by up to 1e-7) in the mesh of either path
            var results = new List<DMesh3>();
            foreach (bool covers in new[] { false, true }) {
                var op = new MeshMiteredOffset { Mesh = union.Result, Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = 0.02, SafeRounding = false, LeaveOutCoveredLines = covers, MinBoxOverlaps = 0, MinCrossings = 0 };
                Assert.True(op.Compute(), op.Error);
                Assert.True(op.BisectorCapVertexCount > 0);
                results.Add(op.Result);
            }
            AssertSameSolid(results[0], results[1], "sphere and box");
        }

        // a plate with a hole, thicker offset than the hole is wide: the prisms and wedges around the hole overlap in the two outer planes, n deep
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Offset_OfAPlateWithAHole_PiecesGrowWithTheSlices_NotTheirCube(bool turned)
        {
            var pieces = new List<long>();
            foreach (int n in new[] { 8, 16 }) {
                DMesh3 m = Revolved(n, (0.1, 0), (0.1, -0.2), (1, -0.2), (1, 0), (0.1, 0));
                if (turned)
                    MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37.0));
                Assert.True(new MergeCoincidentEdges(m).Apply() && m.IsClosed());       // (the profile is closed: its first and last ring are one)
                MeshMiteredOffset covered = Offset(m, MeshMiteredOffset.OffsetModes.Outward, 0.15, true);
                Assert.True(covered.Status == MeshMiteredOffset.OffsetStatus.Success, covered.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(covered.Result));
                if (n == 8)
                    AssertSameSolid(Offset(m, MeshMiteredOffset.OffsetModes.Outward, 0.15, false).Result, covered.Result, "plate");
                pieces.Add(covered.BooleanPieces);
            }
            Assert.True(pieces[1] < 4 * pieces[0], $"{pieces[0]} and {pieces[1]} pieces");
        }

        // where few polyhedra overlap the covers cost more than they save: the old path, bit for bit
        [Fact]
        public void Offset_CoversOnlyWhereManyPolyhedraOverlap()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 }.Generate().MakeDMesh();
            var op = new MeshMiteredOffset { Mesh = sphere, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.02 };
            Assert.True(op.Compute(), op.Error);
            Assert.False(op.UsedCoveredLines);
            Assert.InRange(op.BoxOverlapsCubed, 1, 25 * 25 * 25 - 1);
            Assert.Equal("", Invariance.Difference(Offset(sphere, MeshMiteredOffset.OffsetModes.Outward, 0.02, false).Result, op.Result));
            op = new MeshMiteredOffset { Mesh = Part("bore"), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.15 };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCoveredLines, $"{op.BoxOverlapsCubed}, {op.Crossings}");
        }

        // narrow triangles around an axis: many pairs whose boxes overlap, but few of their lines cross. All lines are cut then, from the same pairs
        [Fact]
        public void Offset_CoversOnlyWhereTheLinesCrossOften()
        {
            DMesh3 cone = Revolved(20, (0, -0.4), (1.4, -0.4), (1.4, 0), (1, 0), (0.05, 2), (0, 2));
            MeshMiteredOffset complete = Offset(cone, MeshMiteredOffset.OffsetModes.Outward, 0.1, false), covered = Offset(cone, MeshMiteredOffset.OffsetModes.Outward, 0.1, true);
            Assert.True(covered.UsedCoveredLines);
            Assert.True(covered.BooleanPieces < complete.BooleanPieces);
            var op = new MeshMiteredOffset { Mesh = cone, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MinBoxOverlaps = 0 };
            for (int run = 0; run < 2; ++run) {
                Assert.True(op.Compute(), op.Error);
                Assert.InRange(op.Crossings, 3.4, 3.8);
                Assert.False(op.UsedCoveredLines);
                Assert.Equal(complete.BooleanPieces, op.BooleanPieces);
                Assert.Equal("", Invariance.Difference(complete.Result, op.Result));
            }
        }

        // one deep place in a large input: the means are low, the sums over the deep places decide
        [Fact]
        public void Offset_TheSumsOfTheDeepPlacesDecideToo()
        {
            DMesh3 cone = Revolved(10, (0, -0.4), (1.4, -0.4), (1.4, 0), (1, 0), (0.05, 2), (0, 2));
            foreach ((double overlaps, double crossings) in new[] { (1e8, 1e7), (0.0, 1e7), (1e8, 0.0), (0.0, 0.0) }) {
                var op = new MeshMiteredOffset { Mesh = cone, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1, MaxDeepOverlaps = overlaps, MaxCrossings = crossings };
                Assert.True(op.Compute(), op.Error);
                Assert.InRange(op.BoxOverlapsCubed, 1, 25 * 25 * 25 - 1);
                Assert.Equal(overlaps == 0 && crossings == 0, op.UsedCoveredLines);
            }
        }

        // boxes, each shifted a little, through one plate
        static DMesh3 BoxesThroughAPlate(int count)
        {
            var m = new DMesh3();
            AppendBox(m, new Vector3d(-10, -10, -0.5), new Vector3d(10, 10, 0.5), Quaterniond.Identity);
            for (int i = 0; i < count; ++i)
                AppendBox(m, new Vector3d(-1 + 0.03 * i, -1 - 0.02 * i, -2 + 0.01 * i), new Vector3d(1 + 0.03 * i, 1 - 0.02 * i, 2 + 0.01 * i), Quaterniond.Identity);
            return m;
        }

        // 60 boxes through a plate, and 300 that touch nothing
        [Fact]
        public void BoxOverlaps_TheDeepSumCountsOnlyTheDeepPlace()
        {
            DMesh3 m = BoxesThroughAPlate(60);
            double alone = MeshMiteredOffset.box_overlaps_cubed(m, out double deepAlone);
            Assert.Equal(60.0 * 60 * 60 * 61, deepAlone);
            Assert.Equal(60.0 * 60 * 60, alone);
            for (int i = 0; i < 300; ++i)
                AppendBox(m, new Vector3d(20 + 3 * i, 0, 0), new Vector3d(22 + 3 * i, 1, 1), Quaterniond.Identity);
            Assert.InRange(MeshMiteredOffset.box_overlaps_cubed(m, out double deep), 1, alone / 5);
            Assert.Equal(deepAlone, deep);
        }

        // a few boxes through the plate are no deep place, twenty are; the triangles of two crossing boxes beside it are in a few pairs only and add nothing
        [Fact]
        public void Union_DeepSums_CountOnlyTheDeepPlace()
        {
            double deep = 0;
            DMesh3 m = null;
            foreach (int boxes in new[] { 6, 20, 20 }) {
                m = BoxesThroughAPlate(boxes);
                if (deep > 0)
                    for (int i = 0; i < 4; ++i) {
                        AppendBox(m, new Vector3d(-20 - 3 * i, 0, 0), new Vector3d(-18 - 3 * i, 1, 1), Quaterniond.Identity);
                        AppendBox(m, new Vector3d(-19.5 - 3 * i, 0.25, -1), new Vector3d(-18.5 - 3 * i, 0.75, 2), Quaterniond.Identity);
                    }
                double crossings = Union(m, true).CoverDeepCrossings;
                Assert.Equal(boxes == 20, crossings > 0);
                Assert.True(deep == 0 || deep == crossings, $"{deep} {crossings}");
                deep = crossings;
            }
            var results = new List<DMesh3>();
            foreach (double max in new[] { double.MaxValue, 1e3 }) {
                var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = m, CoverMinCrossings = double.MaxValue, CoverMaxCrossings = max };
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(deep, op.CoverDeepCrossings);
                Assert.Equal(max == 1e3, op.UsedCovers);
                results.Add(op.Result);
                op.CoverMaxCrossings = 1e3;     // (the restart without covers gives them back)
                Assert.True(op.Compute(), op.Error);
                Assert.True(op.UsedCovers);
                if (max == 1e3)
                    Assert.Equal("", Invariance.Difference(results[results.Count - 1], op.Result));
                op.CoverMesh = null;            // (and nothing of the last run stays)
                Assert.True(op.Compute(), op.Error);
                Assert.False(op.UsedCovers);
                Assert.Equal(0, op.CoverCrossings + op.CoverDeepCrossings);
            }
            AssertSameSolid(results[0], results[1], "deep place");
        }

        // a value that is too small for the range of DoubleWord is not certified: neither 0 nor the sign of what is left of it
        [Theory]
        [InlineData(-300)]
        [InlineData(-1100)]
        public void FourWords_AValueBelowTheRange_IsNotCertified(int scale)
        {
            Assert.False(ExactMeshArrangement.FourWords.Word(new System.Numerics.BigInteger(3), scale).IsValid);
            Assert.True(ExactMeshArrangement.FourWords.Word(new System.Numerics.BigInteger(3), -100).IsValid);
            Assert.True(ExactMeshArrangement.FourWords.Word(System.Numerics.BigInteger.Zero, scale).IsValid);
        }

        // the ray along the surface (far_point_beside_edges) meets many triangles and is only for the pieces that need it: as the ray of every second attempt it made the
        // classification of a real part 300 times as slow
        [Fact]
        public void Offset_TheRaysMeetNoMoreTrianglesThanWithAllLines()
        {
            var sides = new long[2];
            for (int k = 0; k < 2; ++k) {
                ExactMeshBoolean last = null;
                var op = new MeshMiteredOffset { Mesh = Part("pin"), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, LeaveOutCoveredLines = k == 1, MinBoxOverlaps = 0, MinCrossings = 0,
                    CellGraphMinMeshes = int.MaxValue, BooleanCreatedHook = b => last = b };
                Assert.True(op.Compute(), op.Error);
                sides[k] = last.Counts["winding_plane_sides"] / Math.Max(1, last.Patches);
            }
            Assert.True(sides[1] <= 2 * sides[0], $"{sides[1]} triangles per patch, {sides[0]} with all lines");
        }

        [Fact]
        public void Offset_ComputeTwice_AndWithTheOtherSetting_OnOneInstance()
        {
            var op = new MeshMiteredOffset { Mesh = Part("pin"), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, LeaveOutCoveredLines = true, MinBoxOverlaps = 0, MinCrossings = 0 };
            Assert.True(op.Compute(), op.Error);
            var first = new DMesh3(op.Result);
            long pieces = op.BooleanPieces;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            op.LeaveOutCoveredLines = false;
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.BooleanPieces > pieces);
            op.LeaveOutCoveredLines = true;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }

        // The cells of the input inside the offset polyhedra are not all built, so the input is checked alone: a reversed box that sticks out of a box
        // (winding number -1) is refused, and two boxes that overlap (winding number 2) are united first, as with the complete arrangement
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void Offset_Inward_OfAnInputWithOtherWindingNumbers_AsTheCompleteArrangement(bool reversed)
        {
            var m = new DMesh3();
            AppendBox(m, Vector3d.Zero, new Vector3d(2, 2, 2), Quaterniond.Identity);
            var second = new DMesh3();
            AppendBox(second, new Vector3d(1.95, 0.5, 0.5), new Vector3d(2.05, 1.5, 1.5), Quaterniond.Identity);
            if (reversed)
                second.ReverseOrientation();
            MeshEditor.Append(m, second);
            MeshMiteredOffset complete = Offset(m, MeshMiteredOffset.OffsetModes.Inward, 0.1, false), covered = Offset(m, MeshMiteredOffset.OffsetModes.Inward, 0.1, true);
            Assert.Equal(reversed ? MeshMiteredOffset.OffsetStatus.InsideOut : MeshMiteredOffset.OffsetStatus.Success, complete.Status);
            Assert.Equal(complete.Status, covered.Status);
            if (reversed == false)
                AssertSame(complete.Result, covered.Result, "overlapping boxes");
        }
    }
}
