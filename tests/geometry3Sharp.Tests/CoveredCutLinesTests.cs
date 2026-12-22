using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The arrangement without the covered parts of the cut lines (docs/design/MITERED_COVERED_CUT_LINES.md, #2363): the union of polyhedra and the mitered
    /// offset have the same vertices, bit for bit, as with the complete arrangement, from fewer pieces.
    /// </summary>
    public class CoveredCutLinesTests
    {
        // ---------------------------------------------------------------- polyhedra

        static void AppendBox(DMesh3 m, Vector3d min, Vector3d max, Quaterniond q)
        {
            int first = m.MaxVertexID;
            for (int i = 0; i < 8; ++i)
                m.AppendVertex(q * new Vector3d((i & 1) != 0 ? max.x : min.x, (i & 2) != 0 ? max.y : min.y, (i & 4) != 0 ? max.z : min.z));
            int[] t = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
            for (int i = 0; i < t.Length; i += 3)
                m.AppendTriangle(first + t[i], first + t[i + 1], first + t[i + 2]);
        }

        // kind 0: boxes with small integer corners (faces in one plane, edges and corners that touch); 1: the same turned together (planes that are equal only up
        // to rounding); 2: boxes turned at random; 3: a stack of boxes with one top plane
        static DMesh3 Boxes(int kind, int seed, int count, int spread = 5)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            var turned = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37.0);
            for (int i = 0; i < count; ++i) {
                var min = new Vector3d(rnd.Next(spread), rnd.Next(spread), kind == 3 ? 0 : rnd.Next(spread));
                var size = new Vector3d(1 + rnd.Next(4), 1 + rnd.Next(4), kind == 3 ? 3 : 1 + rnd.Next(4));
                Quaterniond q = kind == 0 || kind == 3 ? Quaterniond.Identity : kind == 1 ? turned
                    : new Quaterniond(new Vector3d(rnd.NextDouble() + 0.1, rnd.NextDouble(), rnd.NextDouble()).Normalized, 360 * rnd.NextDouble());
                AppendBox(m, min, min + size, q);
            }
            return m;
        }

        static ExactMeshBoolean Union(DMesh3 m, bool covers, bool noFilters = false, bool mayBeNegative = false)
        {
            var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = covers ? m : null, CoversMayBeNegative = mayBeNegative, DisableFilters = noFilters };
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
                AssertSame(complete.Result, covered.Result, $"kind {kind} seed {seed}");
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
                AssertSame(complete.Result, covered.Result, $"kind {kind} seed {seed}");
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
        static DMesh3 Revolved(int n, params (double r, double z)[] profile)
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
        static DMesh3 Part(string name)
        {
            DMesh3 m = name.StartsWith("pin")
                ? Revolved(7, (0, -0.4), (1, -0.4), (1, 0), (0.02, 0), (0.02, 1.5), (0, 1.5))
                : Revolved(8, (0, -0.5), (0.6, -0.5), (0.6, 0.5), (0.1, 0.5), (0.12, 0.2), (0.09, 0.1), (0, 0));
            if (name.EndsWith("Turned"))
                MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37.0));
            return m;
        }

        static MeshMiteredOffset Offset(DMesh3 m, MeshMiteredOffset.OffsetModes mode, double d, bool covers)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = d, LeaveOutCoveredLines = covers };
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
                    ++exact;
                } else
                    Assert.InRange(Invariance.Volume(Invariance.MappedBack(op.Result, s)), volume * (1 - 1e-4), volume * (1 + 1e-4));
            }
            Assert.Equal(2, exact);
        }

        // a smooth sphere cut by a box, on both sides of the surface: the cells of the smooth faces (bisector caps) are built from parts with their own vertices,
        // so by vertex ids they are open components, which must not cover
        [Fact]
        public void Offset_DoubleSided_WithCellsBuiltFromParts_SameVertices()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.95, 0, 0), new Vector3d(0.25, 0.25, 0.25)) }.Generate().MakeDMesh();
            var union = new ExactMeshBoolean(sphere, box, ExactMeshBoolean.Operations.Union);
            Assert.True(union.Compute(), union.Error);
            MeshMiteredOffset complete = Offset(union.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, false), covered = Offset(union.Result, MeshMiteredOffset.OffsetModes.DoubleSided, 0.02, true);
            Assert.True(covered.BisectorCapVertexCount > 0);
            Assert.True(covered.Status == MeshMiteredOffset.OffsetStatus.Success, covered.Error);
            AssertSame(complete.Result, covered.Result, "sphere and box");
        }

        [Fact]
        public void Offset_ComputeTwice_AndWithTheOtherSetting_OnOneInstance()
        {
            var op = new MeshMiteredOffset { Mesh = Part("pin"), Mode = MeshMiteredOffset.OffsetModes.Inward, Distance = 0.05, LeaveOutCoveredLines = true };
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
