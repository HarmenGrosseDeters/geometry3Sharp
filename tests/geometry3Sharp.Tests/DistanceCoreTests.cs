// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Modes = gs.MeshMiteredOffset.OffsetModes;
using Status = gs.MeshMiteredOffset.OffsetStatus;

namespace geometry3Sharp.Tests
{
    /// <summary> #2363: what lies nearer to the input than about the distance is left out of the arrangement of a mitered offset (DistanceCore, docs/design/MITERED_COVERED_CUT_LINES.md section 7a) </summary>
    public class DistanceCoreTests
    {
        static MeshMiteredOffset Offset(DMesh3 m, Modes mode, double d, double fraction, Action<MeshMiteredOffset> setup = null)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MinBoxOverlaps = 0, MinCrossings = 0, CoreFraction = fraction, CoreNodesPerPair = double.MaxValue };
            setup?.Invoke(op);
            op.Compute();
            return op;
        }

        const double Default = 0.992;

        [Theory]
        [InlineData("pin", Modes.Inward, 0.05)]
        [InlineData("pinTurned", Modes.Inward, 0.05)]
        [InlineData("bore", Modes.Outward, 0.15)]
        [InlineData("boreTurned", Modes.Outward, 0.15)]
        [InlineData("bore", Modes.DoubleSided, 0.03)]
        public void Offset_SameMesh_FewerPieces(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            var booleans = new List<ExactMeshBoolean>();
            MeshMiteredOffset without = Offset(m, mode, d, 0, o => o.BooleanCreatedHook = booleans.Add), with = Offset(m, mode, d, Default, o => o.BooleanCreatedHook = booleans.Add);
            Assert.True(without.Status == Status.Success, without.Error);
            long[] pairs = booleans.Where(b => b.UsedCovers).Select(b => b.Counts["candidate_pairs"]).ToArray();
            Assert.True(pairs.Length == 2 && pairs[1] < pairs[0], string.Join(" ", pairs));
            Assert.True(with.Status == Status.Success, with.Error);
            Assert.True(with.CoreCulled > 0 && with.CoreFellBack == false);
            Assert.Equal(0, without.CoreCulled);
            Assert.Equal("", Invariance.Difference(without.Result, with.Result));
            Assert.True(with.BooleanPieces < without.BooleanPieces, $"{with.BooleanPieces} of {without.BooleanPieces} pieces");
        }

        // the cavity closes: its polyhedra reach across it, and nothing of them is in the result. The crossings are counted after the core took the faces, so few are left; that must not
        // send the boolean back to the path that cuts every line
        [Fact]
        public void Offset_ClosedCavity_WithTheUsualLimits_StaysOnTheFastPath()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            Assert.True(new MergeCoincidentEdges(m).Apply());
            DMesh3 cavity = new Sphere3Generator_NormalizedCube { Radius = 0.06, EdgeVertices = 4 }.Generate().MakeDMesh();
            cavity.ReverseOrientation();
            MeshEditor.Append(m, cavity);
            var op = new MeshMiteredOffset { Mesh = m, Mode = Modes.Outward, Distance = 0.12, MaxPieces = 2000 };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCoveredLines);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.InRange(Invariance.Volume(op.Result), 1.24 * 1.24 * 1.24 * (1 - 1e-9), 1.24 * 1.24 * 1.24 * (1 + 1e-9));
        }

        // a core that reaches beyond the offset takes parts of its boundary, or all of it: the result is open or empty, and the boolean runs again without the core
        [Theory]
        [InlineData("pin", Modes.Inward, 0.05)]
        [InlineData("boreTurned", Modes.Outward, 0.15)]
        [InlineData("bore", Modes.DoubleSided, 0.03)]
        public void Offset_ACoreThatIsTooLarge_IsNoticed(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            MeshMiteredOffset without = Offset(m, mode, d, 0);
            int fellBack = 0;
            foreach (double fraction in new[] { 1.1, 1.3, 4 }) {
                MeshMiteredOffset with = Offset(m, mode, d, fraction);
                Assert.True(with.Status == Status.Success, fraction + ": " + with.Error);
                Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                fellBack += with.CoreFellBack ? 1 : 0;
            }
            Assert.True(fellBack >= 2, $"{fellBack}");
        }

        static Action<MeshMiteredOffset> Without(Func<DMesh3, int[][], IEnumerable<int[]>> choose)
        {
            return op => op.PolyhedraHook = combined => {
                var components = new MeshConnectedComponents(combined);
                components.FindConnectedT();
                foreach (int[] part in choose(combined, components.Components.Select(c => c.Indices).OrderBy(c => c.Min()).ToArray()).ToList())
                    foreach (int t in part)
                        combined.RemoveTriangle(t, true, false);
            };
        }

        // one polyhedron after the other is taken away: the offset has a notch or a void there. The outcome is the one without the core,
        // or the void lies in the core as a whole and is filled, and then the result is the offset with every polyhedron
        [Theory]
        [InlineData("pin", Modes.Inward, 0.05, 6)]
        [InlineData("bore", Modes.Outward, 0.15, 20)]
        public void Offset_WithAPolyhedronMissing_TheSameOutcome_OrTheVoidIsFilled(string part, Modes mode, double d, int runs)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            DMesh3 complete = Offset(m, mode, d, 0).Result;
            int refused = 0, noticed = 0, filled = 0;
            for (int k = 0; k < runs; ++k) {
                int skip = 7 * k;
                Action<MeshMiteredOffset> setup = Without((c, parts) => new[] { parts[skip % parts.Length] });
                MeshMiteredOffset without = Offset(m, mode, d, 0, setup), with = Offset(m, mode, d, Default, setup);
                if (without.Status != Status.Success && with.Status == Status.Success) {
                    CoveredCutLinesTests.AssertSameSolid(complete, with.Result, "missing " + skip);
                    ++filled;
                } else {
                    Assert.Equal(without.Status, with.Status);
                    if (with.Status == Status.Success)
                        Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                }
                refused += without.Status == Status.Success ? 0 : 1;
                noticed += with.CorePolyhedronMissing ? 1 : 0;
            }
            Assert.True(refused > 0 && noticed > 0 && filled < refused, $"{refused} refused, {noticed} noticed, {filled} filled");
        }

        // a shell of the input without any polyhedron: with the core it would be in no result vertex, and nothing after the boolean would miss it
        [Theory]
        [InlineData(false, Modes.Outward)]
        [InlineData(false, Modes.Inward)]
        [InlineData(false, Modes.DoubleSided)]
        [InlineData(true, Modes.Outward)]
        [InlineData(true, Modes.Inward)]
        [InlineData(true, Modes.DoubleSided)]
        public void Offset_AShellWithoutPolyhedra_NoCore(bool cavity, Modes mode)
        {
            DMesh3 box(Vector3d center, double half) => new TrivialBox3Generator { Box = new Box3d(center, half * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 m = box(Vector3d.Zero, 1), second = box(cavity ? Vector3d.Zero : new Vector3d(3, 0, 0), 0.5);
            if (cavity)
                second.ReverseOrientation();
            MeshEditor.Append(m, second);
            Assert.True(new MergeCoincidentEdges(m).Apply());
            Action<MeshMiteredOffset> setup = Without((c, parts) => {
                double scale = c.CachedBounds.Max.x / (cavity ? 1 : 3.5);
                return parts.Where(q => { Vector3d g = q.Aggregate(Vector3d.Zero, (s, t) => s + c.GetTriCentroid(t)) / (q.Length * scale); return cavity ? g.Abs.Max < 0.7 : g.x > 2; });
            });
            MeshMiteredOffset without = Offset(m, mode, 0.1, 0, setup), with = Offset(m, mode, 0.1, Default, setup), whole = Offset(m, mode, 0.1, Default);
            // (Outward: the boxes and their prisms only touch, so there are no pairs, and no core for them)
            Assert.True((with.CorePolyhedronMissing || mode == Modes.Outward) && with.CoreCulled == 0, $"{with.Status} {with.Error} {with.CoreCulled} {with.UsedCoveredLines}");
            Assert.Equal(without.Status, with.Status);
            Assert.True(whole.Status == Status.Success && (whole.CoreCulled > 0 || mode == Modes.Outward) && whole.CorePolyhedronMissing == false, whole.Error);
        }

        // every point next to the box is behind the plane of one large triangle, and in its box: that covers nothing. A closed box around all of them does, two that share them do not
        [Fact]
        public void CoveredNextToEveryFeature_OnlyClosedPolyhedraCover()
        {
            DMesh3 box(double half) => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, half * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 input = box(1);
            Assert.True(new MergeCoincidentEdges(input).Apply());
            var triangle = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(60, -20, -20), new Vector3d(-20, 60, -20), new Vector3d(-20, -20, 60) })
                triangle.AppendVertex(v);
            triangle.AppendTriangle(0, 1, 2);
            DMesh3 around = box(1.2), low = box(1.2);
            Assert.True(new MergeCoincidentEdges(around).Apply() && new MergeCoincidentEdges(low).Apply());
            MeshTransforms.Translate(low, new Vector3d(0, 0, -0.5));
            foreach (Modes mode in new[] { Modes.Outward, Modes.DoubleSided }) {
                Assert.False(MeshMiteredOffset.covered_next_to_every_feature(input, triangle, 0.1, 0.0992, mode));
                Assert.True(MeshMiteredOffset.covered_next_to_every_feature(input, around, 0.1, 0.0992, mode));
                Assert.False(MeshMiteredOffset.covered_next_to_every_feature(input, low, 0.1, 0.0992, mode));
            }
            // slabs over the faces, and a second box inside: the points next to that one are in the input, which only Outward counts
            var slabs = new DMesh3();
            for (int k = 0; k < 6; ++k) {
                Vector3d center = Vector3d.Zero, half = 1.2 * Vector3d.One;
                center[k / 2] = k % 2 == 0 ? 1.05 : -1.05;
                half[k / 2] = 0.15;
                DMesh3 slab = new TrivialBox3Generator { Box = new Box3d(center, half) }.Generate().MakeDMesh();
                Assert.True(new MergeCoincidentEdges(slab).Apply());
                MeshEditor.Append(slabs, slab);
            }
            var nested = new DMesh3(input);
            MeshEditor.Append(nested, box(0.5));
            Assert.True(new MergeCoincidentEdges(nested).Apply());
            Assert.True(MeshMiteredOffset.covered_next_to_every_feature(input, slabs, 0.1, 0.0992, Modes.DoubleSided));
            Assert.True(MeshMiteredOffset.covered_next_to_every_feature(nested, slabs, 0.1, 0.0992, Modes.Outward));
            Assert.False(MeshMiteredOffset.covered_next_to_every_feature(nested, slabs, 0.1, 0.0992, Modes.DoubleSided));
            // (Inward the points above the low box are in the input and in no polyhedron)
            Assert.False(MeshMiteredOffset.covered_next_to_every_feature(input, low, 0.1, 0.0992, Modes.Inward));
            Assert.True(MeshMiteredOffset.covered_next_to_every_feature(input, around, 0.1, 0.0992, Modes.Inward));
        }

        static DMesh3 Slab(Vector3d min, Vector3d max)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
            Assert.True(new MergeCoincidentEdges(m).Apply());
            return m;
        }

        // cells over the faces (kind 1), edges (2) and vertices (3) of the box from -1 to 1, of the kinds in the digits of the given number, from and to these distances
        static void AppendAround(DMesh3 to, double low, double high, int kinds)
        {
            for (int i = 0; i < 27; ++i) {
                var cell = new Index3i(i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1);
                int kind = Math.Abs(cell.a) + Math.Abs(cell.b) + Math.Abs(cell.c);
                if (kind == 0 || kinds.ToString().Contains(kind.ToString()) == false)
                    continue;
                Vector3d min = -Vector3d.One, max = Vector3d.One;
                for (int k = 0; k < 3; ++k)
                    if (cell[k] != 0) {
                        min[k] = cell[k] > 0 ? 1 + low : -1 - high;
                        max[k] = cell[k] > 0 ? 1 + high : -1 - low;
                    }
                MeshEditor.Append(to, Slab(min, max));
            }
        }

        // the points over the edges and the vertices, and both distances (0.05 and 0.0992), are needed: each of these leaves only one of them open
        [Fact]
        public void CoveredNextToEveryFeature_EdgesVerticesAndBothDistances()
        {
            // (turned: the boxes of the polyhedra are larger than they are then, so the planes decide)
            DMesh3 turned(DMesh3 m)
            {
                MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
                return m;
            }
            DMesh3 input = turned(Slab(-Vector3d.One, Vector3d.One));
            bool covered(params (double low, double high, int kinds)[] parts)
            {
                var m = new DMesh3();
                foreach (var part in parts)
                    AppendAround(m, part.low, part.high, part.kinds);
                return MeshMiteredOffset.covered_next_to_every_feature(input, turned(m), 0.1, 0.0992, Modes.Outward);
            }
            Assert.True(covered((-0.02, 0.12, 123)));
            Assert.False(covered((-0.02, 0.12, 23)));
            Assert.False(covered((-0.02, 0.12, 13)));
            Assert.False(covered((-0.02, 0.12, 12)));
            // over the faces a hollow at 0.05, and an end at 0.095
            Assert.False(covered((-0.02, 0.12, 23), (-0.02, 0.04, 1), (0.06, 0.12, 1)));
            Assert.False(covered((-0.02, 0.12, 23), (-0.02, 0.095, 1)));
            Assert.True(covered((-0.02, 0.12, 23), (-0.02, 0.06, 1), (0.09, 0.12, 1)));
        }

        // an outer shell and a cavity just inside it. Only the polyhedra of the outer shell are there: they cover every point at half the distance next to the cavity too, and what they leave
        // open there lies in the core as a whole. Without the points at the core's end the cavity was filled, with Success (found by the exact review)
        [Theory]
        [InlineData(6, 0.45)]
        [InlineData(4, 0.45)]
        [InlineData(6, 0.02)]
        public void Offset_AShellWithoutPolyhedra_BesideAnother_NoCore(int n, double gap)
        {
            DMesh3 ball(double radius)
            {
                DMesh3 b = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
                Assert.True(new MergeCoincidentEdges(b).Apply());
                return b;
            }
            const double d = 0.1;
            DMesh3 outer = ball(0.9 + gap * d), both = new DMesh3(outer), cavity = ball(0.9);
            cavity.ReverseOrientation();
            MeshEditor.Append(both, cavity);
            DMesh3 polyhedra = null;
            Offset(outer, Modes.DoubleSided, d, 0, o => { o.BisectorCapsEnabled = false; o.PolyhedraHook = c => polyhedra = polyhedra ?? new DMesh3(c); });
            // (the same bounds, so the same frame)
            Action<MeshMiteredOffset> setup = o => { o.BisectorCapsEnabled = false; o.PolyhedraHook = c => c.Copy(polyhedra); };
            MeshMiteredOffset without = Offset(both, Modes.DoubleSided, d, 0, setup), with = Offset(both, Modes.DoubleSided, d, Default, setup);
            Assert.True(with.CorePolyhedronMissing && with.CoreCulled == 0, $"{with.Status} {with.Error} {with.CoreCulled}");
            Assert.Equal(without.Status, with.Status);
        }

        [Fact]
        public void Create_AndTheCheck_Cancelled()
        {
            DMesh3 input = Slab(-Vector3d.One, Vector3d.One), around = Slab(-1.2 * Vector3d.One, 1.2 * Vector3d.One);
            using (var cancel = new System.Threading.CancellationTokenSource()) {
                Assert.NotNull(DistanceCore.Create(input, 0.1, 0.02, 0.03, double.MaxValue, cancel.Token));
                Assert.True(MeshMiteredOffset.covered_next_to_every_feature(input, around, 0.1, 0.0992, Modes.Outward, cancel.Token));
                cancel.Cancel();
                Assert.Null(DistanceCore.Create(input, 0.1, 0.02, 0.03, double.MaxValue, cancel.Token));
                Assert.False(MeshMiteredOffset.covered_next_to_every_feature(input, around, 0.1, 0.0992, Modes.Outward, cancel.Token));
            }
            Assert.Null(DistanceCore.Create(input, double.PositiveInfinity, 0.02, 0.03, double.MaxValue));
        }

        // a wire far thinner than the distance: the surface at the distance is a tube, which the area of the wire says nothing about. Its cells need more memory than everything else
        [Theory]
        [InlineData(100, true)]
        [InlineData(10000, false)]
        [InlineData(90000, false)]
        public void Create_AThinWire_CountsTheTubeAroundIt(double length, bool core)
        {
            DMesh3 wire = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(length / 2, 1e-3, 1e-3)) }.Generate().MakeDMesh();
            Assert.Equal(core, DistanceCore.Create(wire, 1, 1.0 / 8, 1.0 / 3, double.MaxValue) != null);
        }

        // null, and found without the memory that the limit is there for: a plate by its area, wires while the levels are built
        [Theory]
        [InlineData(1000, 1000, 1, 10)]
        [InlineData(90000, 1e-3, 6, 400)]
        public void Create_TooLarge_FoundWithLittleMemory(double length, double width, int count, int megabytes)
        {
            var m = new DMesh3();
            for (int i = 0; i < count; ++i)
                MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 20 * i), new Vector3d(length / 2, width / 2, 1e-3)) }.Generate().MakeDMesh());
            long before = GC.GetAllocatedBytesForCurrentThread();
            Assert.Null(DistanceCore.Create(m, 1, 1.0 / 8, 1.0 / 3, double.MaxValue));
            Assert.InRange((GC.GetAllocatedBytesForCurrentThread() - before) / 1048576.0, 0, megabytes);
        }

        [Fact]
        public void Create_AReachTooSmallForTheMesh_Null()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 1e-9, 1e-9)) }.Generate().MakeDMesh();
            Assert.NotNull(DistanceCore.Create(m, 1e-3, 1e-3 / 4, 1e-3, double.MaxValue));
            Assert.Null(DistanceCore.Create(m, 0.99 * DistanceCore.MinRelativeReach, 1, 1, double.MaxValue));
        }

        [Fact]
        public void Offset_CancelledInTheCore_StopsSoon()
        {
            DMesh3 m = CoveredCutLinesTests.Part("bore");
            using (var cancel = new System.Threading.CancellationTokenSource()) {
                int asked = 0;
                var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = m, Cancellation = cancel.Token };
                op.CoverCore = pairs => (min, max) => { System.Threading.Interlocked.Increment(ref asked); cancel.Cancel(); return 0; };
                bool serial = gParallel.SerialOnThisThread;
                try {
                    gParallel.SerialOnThisThread = true;
                    Assert.False(op.Compute());
                } finally {
                    gParallel.SerialOnThisThread = serial;
                }
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, op.Status);
                // (one triangle: at most 2^9 parts)
                Assert.InRange(asked, 1, 600);
            }
        }

        // at its rim a sheet ends flat, so points beyond the rim are nearer than the distance and outside
        // (n = 6: the rim is flat, only the middle is not, so the points next to the edges and vertices do not show it)
        [Theory]
        [InlineData(1, 0.3)]
        [InlineData(6, 0.1)]
        public void Offset_OpenSheet_WithoutTheCore(int n, double z)
        {
            DMesh3 m = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    m.AppendVertex(new Vector3d((double)i / n, (double)j / n, n == 1 ? z * i * j : i == n / 2 && j == n / 2 ? z : 0));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int v = i * (n + 1) + j;
                    m.AppendTriangle(v, v + n + 1, v + n + 2);
                    m.AppendTriangle(v, v + n + 2, v + 1);
                }
            var booleans = new List<ExactMeshBoolean>();
            MeshMiteredOffset op = Offset(m, Modes.DoubleSided, 0.1, Default, o => o.BooleanCreatedHook = booleans.Add);
            Assert.True(op.Status == Status.Success, op.Error);
            Assert.True(booleans.Count > 0 && booleans.All(b => b.UsedCore == false && b.CoreFellBack == false));
            Assert.True(op.UsedCoveredLines);
            Assert.True(op.CoreCulled == 0 && op.CoreFellBack == false);
        }

        [Theory]
        [InlineData("pinTurned", Modes.Inward, 0.05)]
        [InlineData("bore", Modes.Outward, 0.15)]
        public void Offset_AnyLoopOrder_Repeated_Reused_BitIdentical(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            MeshMiteredOffset first = Offset(m, mode, d, Default);
            Assert.True(first.CoreCulled > 0);
            Action<MeshMiteredOffset> same = op => {
                Assert.Equal("", Invariance.Difference(first.Result, op.Result));
                Assert.Equal(first.BooleanPieces, op.BooleanPieces);
                Assert.Equal(first.CoreCulled, op.CoreCulled);
            };
            bool serial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 1, 2 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    same(Offset(m, mode, d, Default));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = 0;
                gParallel.SerialOnThisThread = serial;
            }
            same(Offset(m, mode, d, Default));
            // one instance: a core that is too large, none, and the usual one again
            foreach (double fraction in new[] { 1.3, 0, Default }) {
                first.CoreFraction = fraction;
                Assert.True(first.Compute(), first.Error);
            }
            same(Offset(m, mode, d, Default));
        }

        [Theory]
        [InlineData("pin", Modes.Inward, 0.05)]
        [InlineData("bore", Modes.Outward, 0.15)]
        public void Offset_EveryFrame_AsWithoutTheCore_Pow2FramesBitForBit(string part, Modes mode, double d)
        {
            DMesh3 m = CoveredCutLinesTests.Part(part);
            MeshMiteredOffset reference = Offset(m, mode, d, Default);
            int exact = 0;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(m, s);
                MeshMiteredOffset without = Offset(moved, mode, s.ApplyLength(d), 0), with = Offset(moved, mode, s.ApplyLength(d), Default);
                Assert.True(with.Status == Status.Success, s.Name + ": " + with.Error);
                Assert.True(with.CoreCulled > 0 && with.CoreFellBack == false, s.Name);
                Assert.Equal("", Invariance.Difference(without.Result, with.Result));
                if (s.IsExact && s.Scale != 1 && s.IsRotated == false && s.Translation == Vector3d.Zero) {
                    Assert.Equal("", Invariance.Difference(reference.Result, Invariance.MappedBack(with.Result, s)));
                    Assert.Equal(reference.BooleanPieces, with.BooleanPieces);
                    ++exact;
                }
            }
            Assert.Equal(2, exact);
        }

        // random boxes against the distances of points in them: inside only if every point is nearer, outside never where a cell with room around it is
        [Fact]
        public void Ask_AgreesWithTheDistancesOfPoints()
        {
            DMesh3 m = CoveredCutLinesTests.Part("boreTurned");
            const double reach = 0.13;
            Func<Vector3d, Vector3d, int> ask = DistanceCore.Create(m, reach, reach / 8, reach / 8, double.MaxValue);
            var tree = new DMeshAABBTree3(m, true);
            var rnd = new Random(5);
            Func<double> u = rnd.NextDouble;
            var count = new int[3];
            for (int i = 0; i < 4000; ++i) {
                var c = new Vector3d(2 * u() - 1, 2 * u() - 1, 2 * u() - 1);
                var h = 0.06 * new Vector3d(u(), u(), u());
                int state = ask(c - h, c + h);
                ++count[state + 1];
                double nearest = double.MaxValue, farthest = 0;
                for (int k = 0; k < 9; ++k) {
                    Vector3d p = k == 8 ? c : c + new Vector3d((k & 1) != 0 ? h.x : -h.x, (k & 2) != 0 ? h.y : -h.y, (k & 4) != 0 ? h.z : -h.z);
                    double dist = Math.Sqrt(MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(p), p).DistanceSquared);
                    nearest = Math.Min(nearest, dist); farthest = Math.Max(farthest, dist);
                }
                if (state == 1) Assert.True(farthest < reach, $"{c} {h}: {farthest}");
                if (state == -1) Assert.True(nearest > reach - 2 * Math.Sqrt(3) * reach / 8, $"{c} {h}: {nearest}");
                if (farthest + h.Length < reach - 2 * Math.Sqrt(3) * reach / 8) Assert.Equal(1, state);
            }
            Assert.True(count.All(n => n > 200), string.Join(" ", count));
            Assert.Equal(-1, ask(new Vector3d(50, 0, 0), new Vector3d(51, 1, 1)));
        }

        // the questions must cost less than the pairs that they can save: larger cells for few nodes, none where they would be too large
        [Fact]
        public void Create_CellSize_FromTheNodes()
        {
            DMesh3 m = CoveredCutLinesTests.Part("bore");
            const double reach = 0.13;
            Assert.Null(DistanceCore.Create(m, reach, reach / 8, reach / 3, 0));
            Assert.Null(DistanceCore.Create(m, reach, reach / 8, reach / 3, 5000));
            // the share of small boxes that are known to be inside, with cells of reach / 4 and of reach / 8
            int inside(double nodes)
            {
                Func<Vector3d, Vector3d, int> ask = DistanceCore.Create(m, reach, reach / 8, reach / 3, nodes);
                Assert.NotNull(ask);
                var rnd = new Random(1);
                int n = 0;
                for (int i = 0; i < 4000; ++i) {
                    var c = new Vector3d(1.6 * rnd.NextDouble() - 0.8, 1.6 * rnd.NextDouble() - 0.8, 1.4 * rnd.NextDouble() - 0.7);
                    n += ask(c, c) == 1 ? 1 : 0;
                }
                return n;
            }
            int coarse = inside(200000), fine = inside(2e6);
            Assert.True(coarse > 200 && fine > 1.05 * coarse, $"{coarse} {fine}");
        }

        [Fact]
        public void CoreFraction_LeavesRoomForTheErrorOfADistance() => Assert.InRange(new MeshMiteredOffset().CoreFraction, 0.9, 0.995);

        // a cone with a large surface, a small distance and few pairs: without the core, bit for bit; fans of narrow triangles: all lines are cut, as without the core
        [Theory]
        [InlineData(true, Modes.Inward, 0.03)]
        [InlineData(false, Modes.Outward, 0.1)]
        public void Offset_WhereItDoesNotPay_NoCore(bool needle, Modes mode, double d)
        {
            DMesh3 m = needle ? CoveredCutLinesTests.Revolved(32, (0, 0), (1, 0), (0.01, 3), (0, 3)) : CoveredCutLinesTests.Revolved(40, (0, -0.4), (1.4, -0.4), (1.4, 0), (1, 0), (0.05, 2), (0, 2));
            var ops = new List<MeshMiteredOffset>();
            foreach (double fraction in new[] { 0, Default }) {
                ops.Add(new MeshMiteredOffset { Mesh = m, Mode = mode, Distance = d, CoreFraction = fraction, ConvexInsetEnabled = false });
                Assert.True(ops[ops.Count - 1].Compute(), ops[ops.Count - 1].Error);
            }
            Assert.Equal(needle, ops[1].UsedCoveredLines);
            Assert.Equal(0, ops[1].CoreCulled);
            Assert.Equal(ops[0].BooleanPieces, ops[1].BooleanPieces);
            Assert.Equal("", Invariance.Difference(ops[0].Result, ops[1].Result));
        }

        // one boolean, used again: a core that takes everything is given up each time, and stays set for the next call; without a mesh as output nothing could show a gap
        [Fact]
        public void Boolean_ACoreThatTakesEverything_GivenUpEachTime()
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 0.5, 0.25), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh());
            Assert.True(new MergeCoincidentEdges(m).Apply());
            var plain = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = m };
            Assert.True(plain.Compute(), plain.Error);
            var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = m, CoverCore = pairs => (min, max) => 1 };
            for (int run = 0; run < 2; ++run) {
                Assert.True(op.Compute(), op.Error);
                Assert.True(op.CoreFellBack && op.UsedCore == false && op.CoreCulled == 0);
                Assert.Equal("", Invariance.Difference(plain.Result, op.Result));
            }
            op.CoverCore = pairs => (min, max) => -1;
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCore && op.CoreFellBack == false);
            Assert.Equal("", Invariance.Difference(plain.Result, op.Result));
            op.CoverCore = null;
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.UsedCore == false && op.CoreFellBack == false);
            op.CoverCore = pairs => (min, max) => 1;
            op.RetainClassification = op.SkipMeshOutput = true;
            Assert.True(op.Compute(), op.Error);
            Assert.False(op.UsedCore);
        }

        // what the core saves and what it costs, as counts: the questions about boxes, the open cells and the pairs they drop
        [Fact]
        public void Offset_TheQuestionsAndTheOpenCells_Counted()
        {
            ExactMeshBoolean boolean = null;
            int asked = 0;
            Offset(CoveredCutLinesTests.Part("bore"), Modes.Outward, 0.15, Default, o => {
                o.BooleanCreatedHook = b => boolean = b;
                o.PiecesStageHook = (work, polyhedra) => {
                    Func<int, Func<Vector3d, Vector3d, int>> create = boolean.CoverCore;
                    boolean.CoverCore = pairs => {
                        Func<Vector3d, Vector3d, int> core = create(pairs);
                        return (min, max) => { System.Threading.Interlocked.Increment(ref asked); return core(min, max); };
                    };
                };
            });
            Assert.True(boolean.UsedCore);
            Assert.InRange(asked, 4000, 4450);
            Assert.InRange(boolean.Arrangement.CoverCells, 440, 485);
            Assert.InRange(boolean.Arrangement.CoverCellPairsDropped, 2750, 3000);
        }

        // two boxes that overlap, and the only cover far away: what of their faces lies in the core is not open, though no cover is near them
        [Fact]
        public void Boolean_OpenCellsFromTheCoreAlone()
        {
            DMesh3 box(Vector3d min, Vector3d max)
            {
                DMesh3 b = new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
                Assert.True(new MergeCoincidentEdges(b).Apply());
                return b;
            }
            DMesh3 m = box(Vector3d.Zero, new Vector3d(4, 4, 4)), far = box(new Vector3d(20, 0, 0), new Vector3d(21, 1, 1));
            MeshEditor.Append(m, box(new Vector3d(1, 1, 1), new Vector3d(7, 3, 3)));
            MeshEditor.Append(m, far);
            Func<Vector3d, Vector3d, int> inside = (min, max) => min.x > 0.1 && min.y > 0.1 && min.z > 0.1 && max.x < 3.9 && max.y < 3.9 && max.z < 3.9 ? 1
                : max.x < 0.1 || min.x > 3.9 || max.y < 0.1 || min.y > 3.9 || max.z < 0.1 || min.z > 3.9 ? -1 : 0;
            var plain = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = far };
            var op = new ExactMeshBoolean(m, new DMesh3(), ExactMeshBoolean.Operations.Union) { CoverMesh = far, CoverCore = pairs => inside };
            Assert.True(plain.Compute() && op.Compute(), op.Error);
            Assert.True(op.UsedCore && op.CoreFellBack == false && op.CoreCulled == 2, $"{op.CoreCulled}");
            Assert.Equal(0, plain.Arrangement.CoverCells);
            Assert.InRange(op.Arrangement.CoverCells, 8, 2000);
            Assert.Equal("", Invariance.Difference(plain.Result, op.Result));
        }

        // a refusal by the rounding is no gap: no second run
        [Fact]
        public void Offset_RefusedByTheRounding_NotRepeated()
        {
            int runs = 0;
            MeshMiteredOffset op = Offset(CoveredCutLinesTests.Part("pinTurned"), Modes.Inward, 0.05, Default, o => o.BooleanCreatedHook = b => { b.FirstRepairMaxPassesForTests = 0; ++runs; });
            Assert.True(op.Status != Status.Success, op.Status.ToString());
            Assert.Contains("rounding", op.Error);
            Assert.True(op.CoreCulled > 0 && op.CoreFellBack == false && runs > 0);
        }
    }
}
