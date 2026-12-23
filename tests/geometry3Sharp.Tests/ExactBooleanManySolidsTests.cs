using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshBoolean on two to five solids at once and in random chains, against ConvexCellOracle (rational numbers, nothing
    /// of the library's arrangement or classification). ExactBooleanFuzzTests compares the operations of two solids with each
    /// other; here the true boundary of the result is known, for any number of solids and any rule.
    /// Per case: Union, Intersection, Difference, a random rule and "in at least k"; the exact result equals the oracle's, and
    /// the default (rounded) one is closed, clean where it says so, has the exact volume within the rounding's bound, is right
    /// inside or outside at points near the contacts and is the same bit for bit at 2^10 and 2^-12.
    /// Other seeds: MANY_SOLIDS_FROM=5000 MANY_SOLIDS_COUNT=2000 dotnet test ... --filter "FullyQualifiedName~ExactBooleanManySolidsTests.Campaign".
    /// </summary>
    public class ExactBooleanManySolidsTests
    {
        readonly ITestOutputHelper output;
        public ExactBooleanManySolidsTests(ITestOutputHelper output) { this.output = output; }

        // ---- running and checking one Boolean

        static bool Has(int set, int solid) => (set >> solid & 1) != 0;
        static int Count(int set) { int n = 0; for (; set != 0; set &= set - 1) ++n; return n; }

        // (the library decides with its cell graph from this number of patches on: 1 for every second seed, so that both ways are judged)
        int cellGraphFrom = 64;

        ExactMeshBoolean Run(IEnumerable<DMesh3> solids, Func<int, bool> rule, Ops? op, bool exact)
        {
            List<DMesh3> copies = solids.Select(m => new DMesh3(m)).ToList();
            ExactMeshBoolean b = op != null ? new ExactMeshBoolean(copies, op.Value) : new ExactMeshBoolean(copies, w => rule(SetOf(w)));
            b.CellGraphMinPatches = cellGraphFrom;
            if (exact) { b.SafeRounding = false; b.ComputeExactVertices = true; }
            Assert.True(b.Compute(), b.Status + " " + b.Error);
            return b;
        }

        static int SetOf(int[] winding)
        {
            int s = 0;
            for (int i = 0; i < winding.Length; ++i) if (winding[i] > 0) s |= 1 << i;
            return s;
        }

        // (two parts that touch and are both kept whole have the same fingerprint as their union: the check of the rounded result sees that)
        static string ExactFault(ExactMeshBoolean b, SurfaceFingerprint truth)
        {
            string closed = Closed(b.Result);
            return closed != "" ? closed : SurfaceFingerprint.Difference(SurfaceFingerprint.Of(b.Result, b.ResultExactVertices), truth);
        }

        static string Closed(DMesh3 m)
        {
            string reason = BooleanFuzzCheck.ClosedOriented(m);
            return reason != "" ? reason : m.VertexIndices().Any(v => m.IsBowtieVertex(v)) ? "a bowtie vertex" : "";
        }

        static double Bound(ExactMeshBoolean b, IEnumerable<DMesh3> solids) => Math.Max(b.RoundingMaxDisplacement * Diagonal(solids), b.Rounding.MaxLength);

        static double Diagonal(IEnumerable<DMesh3> solids)
        {
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            foreach (DMesh3 m in solids) box.Contain(m.GetBounds());
            return box.DiagonalLength;
        }

        // "" if the rounded result is right (or says that it is not clean: counted)
        string RoundedFault(Random r, ExactMeshBoolean b, DMesh3[] solids, Func<int, bool> rule, double volume)
        {
            string closed = Closed(b.Result);
            if (closed != "") return closed;
            // (the rounding can turn two triangles past each other at an edge where solids touch; it repairs most of them, the rest is not clean: #3379)
            int crossed = b.RoundingClean || b.Rounding.RemainingCrossedContacts > 0 ? ContactEdgeOrder.WrongEdges(b.Result) : 0;
            if (crossed != b.Rounding.RemainingCrossedContacts) return $"{crossed} crossed contact edges, {b.Rounding.RemainingCrossedContacts} reported";
            if (crossed > 0) ++crossedContacts;
            if (!b.RoundingClean) { ++notClean; return ""; }
            double diagonal = Diagonal(solids), bound = Bound(b, solids);
            double area = solids.Sum(m => m.TriangleIndices().Sum(t => m.GetTriArea(t)));
            double tolerance = 4 * bound * area + 1e-9 * diagonal * diagonal * diagonal, v = BooleanOracle.Volume(b.Result);
            if (Math.Abs(v - volume) > tolerance) return FormattableString.Invariant($"volume {v:R}, exact {volume:R}, bound {tolerance:R}");
            string point = PointFault(r, b.Result, solids, rule, bound);
            // (a sliver thinner than the bound may come out inside out, documented on RoundingClean)
            return point != "" ? point : BooleanFuzzCheck.CleanExceptThinInsideOut(b.Result, b.RoundingMaxDisplacement, b.RoundingUlpFactor, true, out _);
        }

        // 40 points near vertices, edges and faces of the solids, at all distances from the bound to the size of the solids
        string PointFault(Random r, DMesh3 result, DMesh3[] solids, Func<int, bool> rule, double bound)
        {
            double size = Diagonal(solids);
            for (int i = 0; i < 40 && 3 * bound < size; ++i) {
                DMesh3 m = solids[r.Next(solids.Length)];
                Index3i t = m.GetTriangle(r.Next(m.MaxTriangleID));
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                double u = r.NextDouble(), w = r.NextDouble() * (1 - u);
                Vector3d p = r.Next(3) == 0 ? a : r.Next(2) == 0 ? a + u * (b - a) : a + u * (b - a) + w * (c - a);
                double low = Math.Log(2 * bound), away = Math.Exp(low + r.NextDouble() * (Math.Log(size) - low));
                p += away * new Vector3d(r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1).Normalized;
                if (solids.Any(x => Near(x, p, 1.5 * bound))) continue;
                int set = 0;
                for (int k = 0; k < solids.Length; ++k) if (BooleanOracle.Winding(solids[k], p) > 0.5) set |= 1 << k;
                double winding = BooleanOracle.Winding(result, p);
                ++points;
                if (Math.Abs(winding - (rule(set) ? 1 : 0)) > 0.02)
                    return FormattableString.Invariant($"at ({p.x:R}, {p.y:R}, {p.z:R}), in the solids {Convert.ToString(set, 2)}, the winding number is {winding:G4}");
            }
            return "";
        }

        static bool Near(DMesh3 m, Vector3d p, double distance)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) {
                m.GetTriVertices(t, ref a, ref b, ref c);
                if (new DistPoint3Triangle3(p, new Triangle3d(a, b, c)).GetSquared() < distance * distance) return true;
            }
            return false;
        }

        int notClean, crossedContacts, points, judged;

        // ---- several solids in one Boolean

        static List<(string Name, Func<int, bool> Rule, Ops? Op)> Rules(Random r, int n)
        {
            int all = (1 << n) - 1, k = r.Next(1, n + 1), bits = r.Next(), more = r.Next();
            return new List<(string, Func<int, bool>, Ops?)> {
                ("union", s => s != 0, Ops.Union), ("intersection", s => s == all, Ops.Intersection), ("difference", s => s == 1, Ops.Difference),
                ("in at least " + k, s => Count(s) >= k, null),
                ("rule " + bits + " " + more, s => s != 0 && Has(s < 16 ? bits : more, s % 16), null) };
        }

        static DMesh3[] Solids(string family, int seed, out string note)
        {
            DMesh3[] solids = BooleanManySolidsCases.Make(family, seed, out note);
            // (the oracle's cost is the product of the cells of the solids that are not convex)
            while (solids.Length > 2 && ConvexCellOracle.Cost(solids) > 1200) solids = solids.Take(solids.Length - 1).ToArray();
            return solids;
        }

        string RunSeeds(string family, int from, int count)
        {
            var faults = new List<string>();
            int rejected = 0;
            var withSolids = new int[6];
            for (int seed = from; seed < from + count; ++seed) {
                DMesh3[] solids = Solids(family, seed, out string note);
                // (tiny solids turned and moved to large coordinates can collapse in their doubles: no input for this test)
                if (!solids.All(ConvexCellOracle.IsSolid)) { ++rejected; continue; }
                ++withSolids[solids.Length];
                cellGraphFrom = seed % 2 == 0 ? 64 : 1;
                var oracle = new ConvexCellOracle(solids);
                var r = new Random(seed);
                foreach (var (name, rule, op) in Rules(r, solids.Length)) {
                    string fault = Check(r, oracle, solids, rule, op);
                    if (fault != "") faults.Add($"{family} {seed} ({note}) {name}: {fault}");
                }
            }
            output.WriteLine($"{family} {from}..{from + count - 1}: {judged} Booleans judged, {faults.Count} wrong; {notClean} reported not clean, {crossedContacts} with crossed contacts (#3379), {points} points, {rejected} cases rejected; cases with 2 to 5 solids: {string.Join(" ", withSolids.Skip(2))}");
            Assert.True(judged >= 4 * count, "too few cases judged: " + judged);
            Assert.True(notClean <= judged / 20, "too many results not clean: " + notClean);
            Assert.True(crossedContacts <= judged / 500, "too many crossed contacts: " + crossedContacts);
            return string.Join("\n", faults.Take(5));
        }

        string Check(Random r, ConvexCellOracle oracle, DMesh3[] solids, Func<int, bool> rule, Ops? op)
        {
            ++judged;
            SurfaceFingerprint truth = oracle.Boundary(rule);
            string fault = ExactFault(Run(solids, rule, op, true), truth);
            if (fault != "") return "exact: " + fault;
            ExactMeshBoolean b = Run(solids, rule, op, false);
            fault = RoundedFault(r, b, solids, rule, truth.Volume());
            if (fault != "") return "rounded: " + fault;
            foreach (double f in new[] { 1024.0, 1.0 / 4096 }) {
                ExactMeshBoolean s = Run(solids.Select(m => BooleanFuzzShapes.Map(m, p => p * f)), rule, op, false);
                fault = BooleanFuzzCheck.SameBits(b.Result, s.Result, f);
                if (fault != "" || s.RoundingClean != b.RoundingClean) return FormattableString.Invariant($"scaled by {f}: {fault}");
            }
            return "";
        }

        [Theory]
        [InlineData("touch", 30)] [InlineData("pencil", 25)] [InlineData("near", 8)] [InlineData("size", 12)] [InlineData("hollow", 8)]
        public void Smoke(string family, int count) => Assert.Equal("", RunSeeds(family, 0, count));

        /// <summary> Nightly: the run is the check (other seeds than Smoke; up to a minute per family on 4 cores) </summary>
        [Theory, Trait("Category", "Nightly")]
        [InlineData("touch", 300)] [InlineData("pencil", 250)] [InlineData("near", 80)] [InlineData("size", 120)] [InlineData("hollow", 80)]
        public void Campaign(string family, int count) =>
            Assert.Equal("", RunSeeds(family, Env("MANY_SOLIDS_FROM", 1000), Env("MANY_SOLIDS_COUNT", count)));

        static int Env(string name, int fallback) => int.TryParse(Environment.GetEnvironmentVariable(name), NumberStyles.Integer, CultureInfo.InvariantCulture, out int v) ? v : fallback;

        /// <summary>
        /// walls thinner than the rounding's bound: the repair may remove them, and what they enclosed must go too (#3609). A result
        /// that says it is clean is closed and its own union in exact arithmetic (no overlap, nothing inside out)
        /// </summary>
        [Fact]
        public void ThinHollowSolids_ACleanResultIsASolid()
        {
            var faults = new List<string>();
            int clean = 0, removed = 0;
            for (int seed = 0; seed < 500; ++seed) {
                DMesh3[] solids = BooleanManySolidsCases.Make("thin", seed, out string note);
                Ops op = new[] { Ops.Union, Ops.Difference, Ops.Intersection }[seed % 3];
                ExactMeshBoolean b = Run(solids, null, op, false);
                if (!b.RoundingClean) continue;
                ++clean;
                if (b.Rounding.RemovedComponents > 0) ++removed;
                DMesh3 m = b.Result;
                if (m.TriangleCount == 0) continue;
                string fault = Closed(m);
                if (fault == "") {
                    ExactMeshBoolean u = Run(new[] { m, m }, null, Ops.Union, true);
                    fault = SurfaceFingerprint.Difference(SurfaceFingerprint.Of(u.Result, u.ResultExactVertices), SurfaceFingerprint.Of(m));
                }
                if (fault != "") faults.Add($"thin {seed} ({note}) {op}: {fault}");
            }
            output.WriteLine($"{clean} clean, {removed} of them with a removed part, {faults.Count} wrong");
            Assert.True(clean >= 450 && removed >= 20, $"{clean} clean, {removed} with a removed part");
            Assert.Equal("", string.Join("\n", faults.Take(5)));
        }

        // ---- chains: the rounded result of a step is the input of the next

        string RunChain(int seed, int most)
        {
            var r = new Random(unchecked(seed * 7919 + 99));
            int steps = r.Next(3, most + 1), reach = r.Next(3) == 0 ? r.Next(1, 5) : 0;
            var tools = Enumerable.Range(0, steps + 1).Select(_ => BooleanManySolidsCases.Lattice(r, 4)).ToArray();
            if (r.Next(3) == 0) tools = BooleanManySolidsCases.Moved(r, tools);
            if (reach > 0) tools = tools.Select(m => r.Next(2) == 0 ? BooleanManySolidsCases.Nudged(r, m, reach) : m).ToArray();
            cellGraphFrom = seed % 2 == 0 ? 64 : 1;
            var ops = new List<Ops>();
            double drift = 0;
            DMesh3 x = tools[0];
            for (int k = 1; k <= steps; ++k) {
                Ops op = new[] { Ops.Union, Ops.Union, Ops.Union, Ops.Difference, Ops.Difference, Ops.Intersection }[r.Next(6)];
                // (sometimes an earlier tool again: its faces coincide with the rounded ones of the result)
                if (r.Next(6) == 0) tools[k] = tools[r.Next(k)];
                var pair = new[] { x, tools[k] };
                if (!pair.All(ConvexCellOracle.IsSolid)) return "";
                Func<int, bool> rule = s => BooleanOracle.Apply(op, Has(s, 0), Has(s, 1));
                ops.Add(op);
                string step = $"chain {seed} step {k} of {steps} ({op}): ";
                SurfaceFingerprint truth = new ConvexCellOracle(pair).Boundary(rule);
                ++judged;
                string fault = ExactFault(Run(pair, rule, op, true), truth);
                ExactMeshBoolean b = null;
                if (fault != "") fault = "exact: " + fault;
                else {
                    b = Run(pair, rule, op, false);
                    fault = RoundedFault(r, b, pair, rule, truth.Volume());
                    if (fault == "" && b.Rounding.RemainingCrossedContacts > 0) {
                        if (KnownCrossed.Contains((seed, k))) ++knownCrossed;
                        fault = CrossedFault(b, pair, op, truth.Volume());
                    }
                }
                if (fault != "") {
                    // (the two solids as code: a step of a chain cannot be made from the seed alone)
                    output.WriteLine(new FuzzCase { Family = step + fault, Seed = seed, A = pair[0], B = pair[1] }.ToCode());
                    return step + fault;
                }
                // (no input for the oracle: its winding number is not 0 or 1 everywhere, #3379)
                if (!b.RoundingClean || b.Result.TriangleCount == 0 || ContactEdgeOrder.WrongEdges(b.Result) > 0) return "";
                // the whole chain against the original solids, within the bounds of all steps
                drift += Bound(b, pair);
                bool Whole(int s)
                {
                    bool inside = Has(s, 0);
                    for (int i = 0; i < ops.Count; ++i) inside = BooleanOracle.Apply(ops[i], inside, Has(s, i + 1));
                    return inside;
                }
                fault = PointFault(r, b.Result, tools.Take(k + 1).ToArray(), Whole, drift);
                if (fault != "") return step + "against the original solids: " + fault;
                x = b.Result;
            }
            return "";
        }

        // known defect (#3379): steps (chain, step) whose sheets stay crossed, because no move of the rounding repair puts them right. About 1 in 44,000
        // steps of such chains. Every other one counts against the limit
        static readonly HashSet<(int Chain, int Step)> KnownCrossed = new HashSet<(int, int)> { (1003, 9) };
        int knownCrossed;

        // a step that stays crossed, known or not: it says that it is not clean, and SolidBooleanPipeline gives the right solid or none
        static string CrossedFault(ExactMeshBoolean b, DMesh3[] pair, Ops op, double volume)
        {
            if (b.RoundingClean) return "crossed contact edges in a result that is called clean";
            var pipeline = new SolidBooleanPipeline(new DMesh3(pair[0]), new DMesh3(pair[1]), op);
            if (!pipeline.Compute()) return "";
            string fault = BooleanOracle.CleanReason(pipeline.Result);
            if (fault == "" && ContactEdgeOrder.WrongEdges(pipeline.Result) > 0) fault = "crossed contact edges";
            double v = BooleanOracle.Volume(pipeline.Result);
            if (fault == "" && Math.Abs(v - volume) > 1e-5 * volume) fault = FormattableString.Invariant($"volume {v:R}, exact {volume:R}");
            return fault == "" ? "" : "SolidBooleanPipeline: " + fault;
        }

        string RunChains(int from, int count, int most)
        {
            string faults = string.Join("\n", Enumerable.Range(from, count).Select(seed => RunChain(seed, most)).Where(f => f != "").Take(5));
            output.WriteLine($"chains {from}..{from + count - 1}: {judged} steps judged, {notClean} reported not clean, {crossedContacts} with crossed contacts (#3379, known {knownCrossed}), {points} points");
            Assert.True(judged >= 2 * count, "too few steps judged: " + judged);
            Assert.True(notClean <= judged / 20, "too many results not clean: " + notClean);
            Assert.True(crossedContacts - knownCrossed <= judged / 500, $"too many crossed contacts: {crossedContacts}, known {knownCrossed}");
            return faults;
        }

        [Fact]
        public void Chains_Smoke() => Assert.Equal("", RunChains(0, 6, 4));

        /// <summary> Nightly: the run is the check (random chains of 3 to 10 steps, about a minute on 4 cores) </summary>
        [Fact, Trait("Category", "Nightly")]
        public void Chains_Campaign() => Assert.Equal("", RunChains(Env("MANY_SOLIDS_FROM", 1000), Env("MANY_SOLIDS_COUNT", 100), 10));

        // ---- the oracle and the checks themselves

        [Fact]
        public void Oracle_GivesKnownVolumes()
        {
            // the unit cubes at 0, (1/2, 0, 0) and (0, 1/2, 1/2), and an L of volume 3
            DMesh3 a = BooleanFuzzShapes.Box(0, 0, 0, 1, 1, 1), b = BooleanFuzzShapes.Box(0.5, 0, 0, 1.5, 1, 1), c = BooleanFuzzShapes.Box(0, 0.5, 0.5, 1, 1.5, 1.5);
            var o = new ConvexCellOracle(new[] { a, b, c });
            // a b: 1/2, a c: 1/4, b c: 1/8, a b c: 1/8
            Assert.Equal(new Rat(6 * 9, 4), o.Boundary(s => s != 0).SixVolume());
            Assert.Equal(new Rat(6, 8), o.Boundary(s => s == 7).SixVolume());
            Assert.Equal(new Rat(6 * 3, 8), o.Boundary(s => s == 1).SixVolume());
            Assert.Equal(new Rat(6 * 3, 8), o.RegionSixVolume(1));
            Assert.Equal(new Rat(6, 8), o.RegionSixVolume(5));
            Assert.Equal(Rat.Zero, o.RegionSixVolume(6));
            // faces that touch: the common part cancels, and the intersection is empty
            DMesh3 d = BooleanFuzzShapes.Box(1, 0, 0, 3, 1, 1);
            var touching = new ConvexCellOracle(new[] { a, d });
            Assert.True(touching.Boundary(s => s == 3).IsEmpty);
            Assert.Equal("", SurfaceFingerprint.Difference(touching.Boundary(s => s != 0), SurfaceFingerprint.Of(BooleanFuzzShapes.Box(0, 0, 0, 3, 1, 1))));
        }

        [Fact]
        public void Oracle_OfOneSolid_IsItsSurface()
        {
            // convex ones, and ones that it splits into signed tetrahedra (L, cavity)
            var r = new Random(5);
            for (int i = 0; i < 30; ++i) {
                DMesh3 m = i % 5 == 0 ? BooleanManySolidsCases.Hollow(r) : BooleanManySolidsCases.Lattice(r, 3);
                Assert.Equal("", SurfaceFingerprint.Difference(new ConvexCellOracle(new[] { m }).Boundary(s => s == 1), SurfaceFingerprint.Of(m)));
            }
        }

        /// <summary> a region decided the other way by the Boolean is a fault, for the exact result always, for the rounded one where the region is thicker than the bound </summary>
        [Theory]
        [InlineData("touch")] [InlineData("pencil")] [InlineData("near")] [InlineData("size")] [InlineData("hollow")]
        public void AWrongRegion_IsSeen(string family)
        {
            int exact = 0, rounded = 0;
            for (int seed = 0; seed < 8; ++seed) {
                DMesh3[] solids = Solids(family, seed, out _);
                if (!solids.All(ConvexCellOracle.IsSolid)) continue;
                var oracle = new ConvexCellOracle(solids);
                Func<int, bool> union = s => s != 0;
                SurfaceFingerprint truth = oracle.Boundary(union);
                for (int region = 1; region < 1 << solids.Length; ++region) {
                    double volume = oracle.RegionSixVolume(region).ToDouble() / 6;
                    if (volume == 0) continue;
                    int bad = region;
                    ++exact;
                    Assert.NotEqual("", ExactFault(Run(solids, s => union(s) && s != bad, null, true), truth));
                    ExactMeshBoolean b = Run(solids, s => union(s) && s != bad, null, false);
                    double diagonal = Diagonal(solids), area = solids.Sum(m => m.TriangleIndices().Sum(t => m.GetTriArea(t)));
                    if (!b.RoundingClean || volume < 10 * (Bound(b, solids) * area + 1e-9 * diagonal * diagonal * diagonal)) continue;
                    ++rounded;
                    Assert.NotEqual("", RoundedFault(new Random(1), b, solids, union, truth.Volume()));
                }
            }
            Assert.True(exact >= 10 && rounded >= 5, exact + " and " + rounded + " regions");
        }

        [Fact]
        public void AMovedVertex_AndALostPart_AreSeen()
        {
            var solids = new[] { BooleanFuzzShapes.Box(0, 0, 0, 2, 2, 2), BooleanFuzzShapes.Box(2, 2, 0, 3, 3, 1), BooleanFuzzShapes.Box(5, 5, 5, 5.125, 5.125, 5.125) };
            SurfaceFingerprint truth = new ConvexCellOracle(solids).Boundary(s => s != 0);
            ExactMeshBoolean b = Run(solids, null, Ops.Union, true);
            Assert.Equal("", ExactFault(b, truth));
            // (the solids touch along an edge only: the point is there, on two vertices)
            var lost = new DMesh3(b.Result);
            foreach (int t in lost.TriangleIndices().Where(t => lost.GetTriCentroid(t).x > 4).ToList()) lost.RemoveTriangle(t, true, false);
            Assert.NotEqual("", SurfaceFingerprint.Difference(SurfaceFingerprint.Of(lost), truth));
            var moved = new DMesh3(b.Result);
            int v = moved.VertexIndices().First(i => moved.GetVertex(i) == Vector3d.Zero);
            moved.SetVertex(v, new Vector3d(MathUtil.Epsilon, 0, 0));
            Assert.NotEqual("", SurfaceFingerprint.Difference(SurfaceFingerprint.Of(moved), truth));
        }

        /// <summary> two tetrahedra on both sides of one triangle; the second has a vertex in that face, apart from the first, on it or 2^-40 inside it </summary>
        [Theory]
        [InlineData(-1.0, 0)] [InlineData(0.0, 0)] [InlineData(1.0, 3)]
        public void ACrossingInAContactEdge_IsSeen(double side, int wrong)
        {
            DMesh3 Solid(Vector3d top, params Vector3d[] inFace)
            {
                var m = new DMesh3();
                foreach (Vector3d v in new[] { Vector3d.Zero, Vector3d.AxisY, Vector3d.AxisZ, top }.Concat(inFace)) m.AppendVertex(v);
                foreach (var e in new[] { new Index2i(0, 1), new Index2i(1, 2), new Index2i(2, 0) }) {
                    m.AppendTriangle(e.a, e.b, 3);
                    if (inFace.Length > 0) m.AppendTriangle(e.b, e.a, 4);
                }
                if (inFace.Length == 0) m.AppendTriangle(2, 1, 0);
                if (BooleanOracle.Volume(m) < 0) m.ReverseOrientation();
                return m;
            }
            DMesh3 both = Solid(Vector3d.AxisX);
            MeshEditor.Append(both, Solid(-Vector3d.AxisX, new Vector3d(side / (1L << 40), 0.25, 0.25)));
            foreach (Similarity s in Similarity.All().Where(s => s.IsExact))
                Assert.Equal(wrong, ContactEdgeOrder.WrongEdges(BooleanFuzzShapes.Map(both, s.Apply)));
            // no pair of triangles meets outside the common edges
            if (side != 0) Assert.Equal("", BooleanOracle.CleanReason(both, true));
        }

        [Fact]
        public void Cases_HaveWhatTheyAreFor()
        {
            // of 40 seeds: three or more solids at once, common planes, edges of two or more solids on one line (the others have it in a face or inside), sizes far apart, cavities
            int many = 0, planes = 0, line = 0, small = 0, hollow = 0;
            for (int seed = 0; seed < 40; ++seed) {
                DMesh3[] touch = BooleanManySolidsCases.Make("touch", seed, out _);
                if (touch.Length >= 3) ++many;
                List<string>[] keys = touch.Select(m => SurfaceFingerprint.Of(m).Planes.Keys.ToList()).ToArray();
                if (keys.SelectMany(k => k).GroupBy(k => k).Any(g => g.Count() >= 2)) ++planes;
                // (the z axis, or its image (0, bz, z) under the shear)
                DMesh3[] pencil = BooleanManySolidsCases.Make("pencil", seed, out _);
                if (new[] { -1, 0, 1 }.Any(b => pencil.Count(m => m.Vertices().Count(v => v.x == 0 && v.y == b * v.z) >= 2) >= 2)) ++line;
                double[] sizes = BooleanManySolidsCases.Make("size", seed, out _).Select(m => m.GetBounds().DiagonalLength).ToArray();
                if (sizes.Max() > 1000 * sizes.Min()) ++small;
                if (BooleanManySolidsCases.Make("hollow", seed, out _).Any(m => new MeshConnectedComponents(m).Let(c => { c.FindConnectedT(); return c.Count > 1; }))) ++hollow;
            }
            output.WriteLine($"{many} {planes} {line} {small} {hollow}");
            Assert.True(many >= 20 && planes >= 25 && line >= 20 && small >= 15 && hollow == 40, $"{many} {planes} {line} {small} {hollow}");
        }
    }
}
