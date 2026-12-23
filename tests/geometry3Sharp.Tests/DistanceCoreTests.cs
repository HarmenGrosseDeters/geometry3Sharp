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
                noticed += with.CoreFellBack ? 1 : 0;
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
            Assert.True((with.CoreFellBack || mode == Modes.Outward) && with.CoreCulled == 0, $"{with.Status} {with.Error} {with.CoreCulled} {with.UsedCoveredLines}");
            Assert.Equal(without.Status, with.Status);
            Assert.True(whole.Status == Status.Success && (whole.CoreCulled > 0 || mode == Modes.Outward) && whole.CoreFellBack == false, whole.Error);
        }

        static DMesh3 Slab(Vector3d min, Vector3d max)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
            Assert.True(new MergeCoincidentEdges(m).Apply());
            return m;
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
            Assert.True(with.CoreFellBack && with.CoreCulled == 0, $"{with.Status} {with.Error} {with.CoreCulled}");
            Assert.Equal(without.Status, with.Status);
        }

        // a hollow bar, wall 0.15 d, and only the polyhedra of its outer shell. The cavity is 2.4 d wide, so they leave a void along its middle: what bounds the void is in the core, but the
        // void reaches beyond it, into a thin tube around the axis. The cavity was filled, with Success (found by the exact review; no point near a face, edge or vertex shows it)
        [Theory]
        [InlineData(0.2, 0.15)]
        [InlineData(0.05, 0.2)]
        public void Offset_ABarWithoutThePolyhedraOfItsCavity_NotFilled(double x, double gap)
        {
            const double d = 0.1;
            DMesh3 boxes(params (Vector3d center, Vector3d half, bool reverse)[] parts)
            {
                var m = new DMesh3();
                foreach (var (center, half, reverse) in parts) {
                    DMesh3 box = Slab(center - half, center + half);
                    if (reverse)
                        box.ReverseOrientation();
                    MeshEditor.Append(m, box);
                }
                MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 20));
                return m;
            }
            // (two small boxes far out keep the bounds, and so the frame)
            Vector3d hi = (1 + x) * d * new Vector3d(1, 1, 6), ho = (1 + x + gap) * d * new Vector3d(1, 1, 6), far = Vector3d.One, small = 0.01 * Vector3d.One;
            DMesh3 both = boxes((far, small, false), (-far, small, false), (Vector3d.Zero, ho, false), (Vector3d.Zero, hi, true));
            DMesh3 outer = boxes((far, small, false), (-far, small, false), (Vector3d.Zero, ho, false));
            DMesh3 polyhedra = null;
            Offset(outer, Modes.DoubleSided, d, 0, o => { o.BisectorCapsEnabled = false; o.PolyhedraHook = c => polyhedra = polyhedra ?? new DMesh3(c); });
            Action<MeshMiteredOffset> setup = o => { o.BisectorCapsEnabled = false; o.PolyhedraHook = c => c.Copy(polyhedra); };
            MeshMiteredOffset without = Offset(both, Modes.DoubleSided, d, 0, setup), with = Offset(both, Modes.DoubleSided, d, Default, setup);
            Assert.Equal(Status.Failed, without.Status);
            Assert.True(with.Status == Status.Failed && with.CoreFellBack && with.CoreCulled == 0, $"{with.Status} {with.Error} {with.CoreCulled}");
            MeshMiteredOffset whole = Offset(both, Modes.DoubleSided, d, Default, o => o.BisectorCapsEnabled = false);
            Assert.True(whole.Status == Status.Success && whole.CoreCulled > 0 && whole.CoreFellBack == false, whole.Error);
        }

        // the core of a cube from -1 to 1 is the layer from 0.75 to 1.25; inside it is a pocket, and the rest around it
        [Fact]
        public void Agrees_OnlyTheRightSolid()
        {
            DMesh3 turned(DMesh3 m)
            {
                MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
                return m;
            }
            DMesh3 cube(double half) => turned(Slab(-half * Vector3d.One, half * Vector3d.One));
            DMesh3 layer(double low, double high)
            {
                DMesh3 m = cube(high), hole = cube(low);
                hole.ReverseOrientation();
                MeshEditor.Append(m, hole);
                return m;
            }
            DMesh3 input = cube(1), far = Slab(new Vector3d(8, 8, 8), new Vector3d(9, 9, 9));
            bool agrees(DMesh3 result, bool inside, Func<Vector3d, bool> solid) => DistanceCore.Create(input, 0.25, 0.25 / 8, 0.25 / 3, double.MaxValue).Agrees(result, inside, p => null, solid);
            Func<Vector3d, bool> none = p => false, within = p => p.Length < 1.4;
            Assert.True(agrees(layer(0.7, 1.3), true, none));
            Assert.True(agrees(cube(1.3), true, within));
            Assert.True(agrees(far, false, none));
            // the pocket is empty, or a corner of it is, but the result fills it; or the other way round
            Assert.False(agrees(cube(1.3), true, none));
            // (beside the core, where such a gap would begin and the cells are small)
            Vector3d beside = 0.7 * (new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37) * Vector3d.AxisX);
            Assert.False(agrees(cube(1.3), true, p => within(p) && (p - beside).Length > 0.1));
            Assert.False(agrees(far, false, p => (p - beside).Length < 0.1));
            // what the mesh decides alone counts for the pocket as a whole
            bool byMesh(DMesh3 result, bool inPocket) => DistanceCore.Create(input, 0.25, 0.25 / 8, 0.25 / 3, double.MaxValue)
                .Agrees(result, true, p => p.Length < 1.4 ? inPocket : (bool?)null, p => throw new InvalidOperationException());
            Assert.True(byMesh(cube(1.3), true) && byMesh(layer(0.7, 1.3), false));
            Assert.False(byMesh(cube(1.3), false));
            // a face in the core
            Assert.False(agrees(cube(1.2), true, within));
            Assert.False(agrees(layer(0.8, 1.3), true, none));
            // the core on the wrong side
            Assert.False(agrees(far, true, none));
            Assert.False(agrees(cube(1.3), false, within));
            // two parts of the core, only one of them on the right side
            DMesh3 two = new DMesh3(input);
            MeshEditor.Append(two, Slab(new Vector3d(4, 4, 4), new Vector3d(5, 5, 5)));
            DistanceCore cores = DistanceCore.Create(two, 0.25, 0.25 / 8, 0.25 / 3, double.MaxValue);
            Assert.False(cores.Agrees(cube(1.3), true, p => null, within));
            Assert.False(cores.Agrees(Slab(new Vector3d(3.7, 3.7, 3.7), new Vector3d(5.3, 5.3, 5.3)), true, p => null, none));
        }

        [Fact]
        public void Create_AndAgrees_Cancelled()
        {
            DMesh3 input = Slab(-Vector3d.One, Vector3d.One);
            using (var cancel = new System.Threading.CancellationTokenSource()) {
                DistanceCore core = DistanceCore.Create(input, 0.1, 0.02, 0.03, double.MaxValue, cancel.Token);
                Assert.False(core.Agrees(input, true, p => null, p => throw new InvalidOperationException(), cancel.Token));
                cancel.Cancel();
                Assert.Null(DistanceCore.Create(input, 0.1, 0.02, 0.03, double.MaxValue, cancel.Token));
                // (the caller ends as cancelled, whatever the answer; no second run)
                Assert.True(core.Agrees(input, true, p => null, p => throw new InvalidOperationException(), cancel.Token));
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
            DistanceCore ask = DistanceCore.Create(m, reach, reach / 8, reach / 8, double.MaxValue);
            var tree = new DMeshAABBTree3(m, true);
            var rnd = new Random(5);
            Func<double> u = rnd.NextDouble;
            var count = new int[3];
            for (int i = 0; i < 4000; ++i) {
                var c = new Vector3d(2 * u() - 1, 2 * u() - 1, 2 * u() - 1);
                var h = 0.06 * new Vector3d(u(), u(), u());
                int state = ask.Ask(c - h, c + h);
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
            Assert.Equal(-1, ask.Ask(new Vector3d(50, 0, 0), new Vector3d(51, 1, 1)));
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
                DistanceCore ask = DistanceCore.Create(m, reach, reach / 8, reach / 3, nodes);
                Assert.NotNull(ask);
                var rnd = new Random(1);
                int n = 0;
                for (int i = 0; i < 4000; ++i) {
                    var c = new Vector3d(1.6 * rnd.NextDouble() - 0.8, 1.6 * rnd.NextDouble() - 0.8, 1.4 * rnd.NextDouble() - 0.7);
                    n += ask.Ask(c, c) == 1 ? 1 : 0;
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
