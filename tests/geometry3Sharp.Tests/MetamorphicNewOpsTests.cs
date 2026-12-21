using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using H = geometry3Sharp.Tests.MetamorphicGapHelpers;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Nightly fuzzing of the newer exact operations on procedural seeded scenes (#2153 item 6), with one fast PR-tier smoke case each:
    /// <see cref="ToleranceBandBoolean"/> (#2138) and the coupled rounding escalation of <see cref="ExactMeshPartition"/> (#2148).
    /// <see cref="PolyhedralCutCellMesher"/> (#2139) has its own suite in <see cref="MetamorphicCutCellTests"/>.
    /// <para>
    /// ToleranceBandBoolean properties, per seeded scene (2 or 3 convex solids with scaled envelopes, one of nine expressions, some with a
    /// repeated operand): (T1) the status is Success, or an honest refusal with an error text; (T2) with a clean rounding, the three meshes
    /// are closed and clean, and the Certain mesh lies inside the Possible mesh with Certain volume &lt;= Possible volume;
    /// (T3) every admissible realization (each solid taken as its inner envelope, its nominal shape or its outer envelope, so both
    /// envelopes of every solid and mixtures) is evaluated as a plain exact boolean of the same expression, and its exact volume
    /// interval meets [CertainVolume.Lo, PossibleVolume.Hi]; (T4) for the read-once expressions without xor the Certain volume of the 3-valued
    /// result equals that of the plain boolean of the envelopes each in its worst polarity (and the Possible volume that in its best).
    /// </para>
    /// <para>
    /// Coupled escalation properties, per seeded scene (the families A, C, D, E of ExactMeshPartitionCoupledRoundingTests with random
    /// frames, ulp heights and gaps): (E1) on success the status is Success, RoundingClean holds and every material is closed, manifold,
    /// finite and has <c>MeshRobustRepair.NotCleanReason == ""</c>; (E2) otherwise the status is RoundingNotClean or BudgetExceeded with an
    /// error text; (E3) the escalation never turns a baseline success (<c>EnableCoupledEscalation = false</c>) into a failure.
    /// </para>
    /// Hand mutants that these properties kill are listed in the PR.
    /// </summary>
    public class MetamorphicNewOpsTests
    {
        readonly ITestOutputHelper output;
        public MetamorphicNewOpsTests(ITestOutputHelper output) { this.output = output; }

        // ------------------------------------------------------------------ ToleranceBandBoolean

        sealed class Scene
        {
            public ToleranceSolid[] Solids;
            public DMesh3[] Inner, Nominal, Outer;
            public ToleranceBooleanExpr Expr;
            public string ExprName;
            public bool[] Positive; // per input: true when the expression grows with the solid (null: not unate, as the xors and a repeated operand)
        }

        static DMesh3 ConvexShape(Random rng, out string name)
        {
            switch (rng.Next(4)) {
                case 0:
                    name = "box";
                    return QuadBooleanScenarioShapes.Box(new Vector3d(-0.5 - 0.4 * rng.NextDouble(), -0.5 - 0.4 * rng.NextDouble(), -0.4 - 0.3 * rng.NextDouble()),
                        new Vector3d(0.5 + 0.4 * rng.NextDouble(), 0.5 + 0.4 * rng.NextDouble(), 0.4 + 0.3 * rng.NextDouble()), 2);
                case 1:
                    name = "cylinder";
                    return QuadBooleanScenarioShapes.Cylinder(new Vector3d(0, 0, -0.5), new Vector3d(0, 0, 0.5), 0.4 + 0.3 * rng.NextDouble(), 10 + rng.Next(5), 2);
                case 2:
                    name = "sphere";
                    return QuadBooleanScenarioShapes.Sphere(Vector3d.Zero, 0.5 + 0.3 * rng.NextDouble(), 5);
                default:
                    name = "star";
                    return H.StarPrism(5 + rng.Next(3), 0.8, 0.4, 0.6);
            }
        }

        static DMesh3 ScaledAbout(DMesh3 m, Vector3d c, double f)
        {
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices()) r.SetVertex(v, c + f * (r.GetVertex(v) - c));
            return r;
        }

        // expression table: name, inputs, builder, polarity of each input: for a read-once expression without xor, Certain is the plain boolean of the inner envelopes of the positive and the outer envelopes of the negative inputs, Possible the opposite
        static readonly (string name, int n, Func<ToleranceBooleanExpr[], ToleranceBooleanExpr> build, bool[] positive)[] Expressions = {
            ("A|B", 2, a => ToleranceBooleanExpr.Union(a[0], a[1]), new[] { true, true }),
            ("A&B", 2, a => ToleranceBooleanExpr.Intersection(a[0], a[1]), new[] { true, true }),
            ("A\\B", 2, a => ToleranceBooleanExpr.Difference(a[0], a[1]), new[] { true, false }),
            ("A^B", 2, a => ToleranceBooleanExpr.SymmetricDifference(a[0], a[1]), null),
            ("(A|B)\\C", 3, a => ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Union(a[0], a[1]), a[2]), new[] { true, true, false }),
            ("A&(B|C)", 3, a => ToleranceBooleanExpr.Intersection(a[0], ToleranceBooleanExpr.Union(a[1], a[2])), new[] { true, true, true }),
            ("A\\(B|C)", 3, a => ToleranceBooleanExpr.Difference(a[0], ToleranceBooleanExpr.Union(a[1], a[2])), new[] { true, false, false }),
            ("(A\\B)|(B&C)", 3, a => ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Difference(a[0], a[1]), ToleranceBooleanExpr.Intersection(a[1], a[2])), null),
            ("(A&B)^C", 3, a => ToleranceBooleanExpr.SymmetricDifference(ToleranceBooleanExpr.Intersection(a[0], a[1]), a[2]), null),
        };

        static Scene MakeToleranceScene(int seed, bool farAndScaled = false)
        {
            var rng = new Random(seed * 6271 + 5);
            var (ename, n, build, positive) = Expressions[seed % Expressions.Length];
            var s = new Scene { ExprName = ename, Positive = positive, Inner = new DMesh3[n], Nominal = new DMesh3[n], Outer = new DMesh3[n], Solids = new ToleranceSolid[n] };
            double e = 0.03 + 0.05 * rng.NextDouble();
            var inputs = new ToleranceBooleanExpr[n];
            for (int i = 0; i < n; ++i) {
                DMesh3 shape = ConvexShape(rng, out _);
                Vector3d c = new Vector3d(0, 0, H.TriBounds(shape).Center.z);
                // a rotation about the origin keeps the envelopes nested: scaling is about a point in the kernel of the (convex or star) shape
                Vector3d axis = new Vector3d(rng.NextDouble() + 0.1, rng.NextDouble() + 0.1, rng.NextDouble() + 0.1);
                double deg = rng.NextDouble() * 60.0;
                Vector3d shift = new Vector3d(0.7 * (rng.NextDouble() - 0.5), 0.7 * (rng.NextDouble() - 0.5), 0.5 * (rng.NextDouble() - 0.5)) + new Vector3d(0.35 * i, 0, 0);
                DMesh3 inner = Frame(H.Shifted(RotateAbout(ScaledAbout(shape, c, 1.0 - e), axis, deg), shift), farAndScaled);
                DMesh3 nominal = Frame(H.Shifted(RotateAbout(shape, axis, deg), shift), farAndScaled);
                DMesh3 outer = Frame(H.Shifted(RotateAbout(ScaledAbout(shape, c, 1.0 + e), axis, deg), shift), farAndScaled);
                s.Inner[i] = inner; s.Nominal[i] = nominal; s.Outer[i] = outer;
                s.Solids[i] = new ToleranceSolid(inner, outer);
                inputs[i] = ToleranceBooleanExpr.Input(i);
            }
            s.Expr = build(inputs);
            return s;
        }

        /// <summary>the UTM-like frame of the Similarity set: scaled by 1000 about the origin and shifted far away (the same for every mesh of a scene, so the nesting of the envelopes stays)</summary>
        static DMesh3 Frame(DMesh3 m, bool farAndScaled)
        {
            if (!farAndScaled) return m;
            var r = new DMesh3(m);
            Vector3d utm = new Vector3d(632117.25, 5712043.5, 113.75);
            foreach (int v in r.VertexIndices()) r.SetVertex(v, 1000.0 * r.GetVertex(v) + utm);
            return r;
        }

        static DMesh3 RotateAbout(DMesh3 m, Vector3d axis, double deg) => H.Rotated(m, axis, deg, Vector3d.Zero);

        /// <summary>exact volume interval of the plain boolean (expression over the meshes) by one exact partition</summary>
        static MaterialVolumeInterval PlainVolume(DMesh3[] meshes, ToleranceBooleanExpr expr, out string error)
        {
            var part = new ExactMeshPartition(meshes) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => expr.EvalConcrete(w.Select(x => x > 0).ToArray()) ? 1 : 0,
                StrictRounding = false,
                AbsorbThinCells = false // the exact volumes stay those of the unrounded arrangement, as the operation's (its AbsorbThinCells is false)
            };
            var sw = Stopwatch.StartNew();
            bool ok = part.Compute();
            if (sw.Elapsed.TotalSeconds > H.SingleOpLimitSeconds) { error = $"ORACLE problem: the plain partition took {sw.Elapsed.TotalSeconds:F1} s"; return new MaterialVolumeInterval(double.NaN, double.NaN); }
            error = ok ? "" : $"ORACLE problem (the plain exact partition of a realization refused, not the operation under test): {part.Status} {part.Error}";
            if (!ok) return new MaterialVolumeInterval(double.NaN, double.NaN);
            return part.ExactMaterialVolumes.TryGetValue(1, out var v) ? v : new MaterialVolumeInterval(0.0, 0.0);
        }

        /// <summary>checks the properties T1-T4 of one scene; "" when all hold; sets ran when the operation produced a result</summary>
        internal static string CheckToleranceScene(int seed, out bool ran, bool farAndScaled = false)
        {
            ran = false;
            Scene sc = MakeToleranceScene(seed, farAndScaled);
            int n = sc.Solids.Length;
            string label = $"tolerance seed {seed} {sc.ExprName}{(farAndScaled ? " (scaled 1000, UTM shift)" : "")}";
            var sw = Stopwatch.StartNew();
            var op = new ToleranceBandBoolean(sc.Solids, sc.Expr) { StrictRounding = seed % 2 == 0 };
            bool ok = op.Compute();
            if (sw.Elapsed.TotalSeconds > H.SingleOpLimitSeconds) return $"{label}: ToleranceBandBoolean took {sw.Elapsed.TotalSeconds:F1} s";

            // T1 honest status
            if (!ok) {
                bool honest = (op.Status == ToleranceBandStatus.RoundingNotClean || op.Status == ToleranceBandStatus.BudgetExceeded) && !string.IsNullOrEmpty(op.Error);
                return honest ? "" : $"{label}: Compute() false with status {op.Status}, error \"{op.Error}\" (T1)";
            }
            if (op.Status != ToleranceBandStatus.Success) return $"{label}: Compute() true with status {op.Status} (T1)";
            ran = true;

            double diag = Math.Max(1e-9, H.TriBounds(op.PossibleMesh.TriangleCount > 0 ? op.PossibleMesh : sc.Outer[0]).DiagonalLength);
            double slack = op.MaxRoundingBound + 1e-9 * diag;
            // Volume comparisons use no tolerance. CertainVolume, PossibleVolume and the volume intervals of the plain partitions are all outward-rounded
            // enclosures of volumes of exact unrounded regions (not of the rounded meshes, so MaxRoundingBound does not enter), and the regions are
            // nested exactly: Certain <= realization <= Possible, and Certain = F(worst envelopes), Possible = F(best envelopes) as sets. Two enclosures
            // of nested volumes may therefore not be separated (T3: realization.Hi >= Certain.Lo and realization.Lo <= Possible.Hi), and two enclosures of
            // the same volume must overlap (T4).

            // T2 meshes
            if (op.RoundingClean) {
                foreach (var (m, nm) in new[] { (op.CertainMesh, "certain"), (op.UncertainBandMesh, "band"), (op.PossibleMesh, "possible") }) {
                    string r = H.CheckSolidMesh(m, allowEmpty: true, allowDegenerate: false);
                    if (r != "") return $"{label}: {nm} mesh unclean: {r} (T2)";
                }
                if (op.CertainMesh.TriangleCount > 0) {
                    string c = H.CheckContained(op.CertainMesh, op.PossibleMesh, slack, label + " certain in possible");
                    if (c != "") return c + " (T2)";
                }
            }
            if (op.CertainVolume.Lo > op.PossibleVolume.Hi) return $"{label}: certain volume above possible: {op.CertainVolume.Lo:R} > {op.PossibleVolume.Hi:R} (T2)";
            if (!(op.CertainVolume.Lo <= op.CertainVolume.Hi && op.PossibleVolume.Lo <= op.PossibleVolume.Hi)) return $"{label}: volume enclosure inverted (T2)";

            // T3 realizations: inner / nominal / outer per solid; all-inner, all-outer and 5 mixed
            var rng = new Random(seed * 3187 + 11);
            var picks = new List<int[]> { Enumerable.Repeat(0, n).ToArray(), Enumerable.Repeat(2, n).ToArray() };
            for (int k = 0; k < 5; ++k) picks.Add(Enumerable.Range(0, n).Select(_ => rng.Next(3)).ToArray());
            foreach (int[] pick in picks) {
                var meshes = pick.Select((p, i) => p == 0 ? sc.Inner[i] : (p == 1 ? sc.Nominal[i] : sc.Outer[i])).ToArray();
                MaterialVolumeInterval v = PlainVolume(meshes, sc.Expr, out string perr);
                if (perr != "") return $"{label}: {perr}";
                // exact enclosures of the same family: a realization can not lie entirely below Certain or above Possible
                if (v.Hi < op.CertainVolume.Lo || v.Lo > op.PossibleVolume.Hi)
                    return $"{label}: realization [{string.Join("", pick)}] volume [{v.Lo:R}, {v.Hi:R}] outside [{op.CertainVolume.Lo:R}, {op.PossibleVolume.Hi:R}] (T3)";
            }

            // T4 unate read-once expressions: Certain / Possible are the plain booleans of the worst / best envelope of every input
            if (sc.Positive != null) {
                DMesh3[] worst = Enumerable.Range(0, n).Select(i => sc.Positive[i] ? sc.Inner[i] : sc.Outer[i]).ToArray();
                DMesh3[] best = Enumerable.Range(0, n).Select(i => sc.Positive[i] ? sc.Outer[i] : sc.Inner[i]).ToArray();
                MaterialVolumeInterval vin = PlainVolume(worst, sc.Expr, out string e1);
                MaterialVolumeInterval vout = PlainVolume(best, sc.Expr, out string e2);
                if (e1 + e2 != "") return $"{label}: {e1}{e2}";
                if (op.CertainVolume.Hi < vin.Lo || op.CertainVolume.Lo > vin.Hi)
                    return $"{label}: certain volume [{op.CertainVolume.Lo:R}, {op.CertainVolume.Hi:R}] differs from the plain boolean of the inner envelopes [{vin.Lo:R}, {vin.Hi:R}] (T4)";
                if (op.PossibleVolume.Hi < vout.Lo || op.PossibleVolume.Lo > vout.Hi)
                    return $"{label}: possible volume [{op.PossibleVolume.Lo:R}, {op.PossibleVolume.Hi:R}] differs from the plain boolean of the outer envelopes [{vout.Lo:R}, {vout.Hi:R}] (T4)";
            }
            return "";
        }

        // seeds: 0 union, 2 difference, 3 xor, 6 difference of a union (T4 with a negative polarity), 5 intersection of a union
        [Theory]
        [InlineData(0, false)] [InlineData(2, false)] [InlineData(3, false)] [InlineData(6, false)] [InlineData(5, false)] [InlineData(2, true)] [InlineData(6, true)]
        public void ToleranceBand_Smoke_PropertiesHoldOnASeededScene(int seed, bool farAndScaled)
        {
            string r = CheckToleranceScene(seed, out bool ran, farAndScaled);
            Assert.True(r == "", r);
            Assert.True(ran, "the operation did not produce a result");
        }

        // ------------------------------------------------------------------ coupled escalation of the partition

        /// <summary>a rotation of the unit axis by degrees from the portable sin / cos (Math.Sin / Math.Cos may differ in the last bit between net48 and net10.0, which would move the pinned escalation outcomes of the smoke cases)</summary>
        static Quaterniond PortableRotation(Vector3d axis, double degrees)
        {
            double half = 0.5 * degrees * Math.PI / 180.0, sn = PortableMath.Sin(half);
            return new Quaterniond(axis.x * sn, axis.y * sn, axis.z * sn, PortableMath.Cos(half));
        }

        static double UlpOf(double x)
        {
            double ax = Math.Abs(x);
            if (ax == 0.0 || double.IsNaN(ax) || double.IsInfinity(ax)) return double.Epsilon;
            long bits = BitConverter.DoubleToInt64Bits(ax);
            int e = (int)((bits >> 52) & 0x7FF) - 1023;
            int uExp = e - 52;
            if (uExp < -1022) return double.Epsilon;
            return BitConverter.Int64BitsToDouble((long)(uExp + 1023) << 52);
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            return new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = 2 }.Generate().MakeDMesh();
        }

        static DMesh3 MakeRotatedBox(Vector3d center, Vector3d halfExtents, Quaterniond rot)
        {
            var m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, halfExtents), EdgeVertices = 2 }.Generate().MakeDMesh();
            MeshTransforms.Rotate(m, Vector3d.Zero, rot);
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 MakeTet(Vector3d p, Vector3d q0, Vector3d q1, Vector3d q2)
        {
            if (ExactPredicates.Orient3d(q0, q1, q2, p) > 0) { Vector3d t = q1; q1 = q2; q2 = t; }
            var tet = new DMesh3();
            int vp = tet.AppendVertex(p), v0 = tet.AppendVertex(q0), v1 = tet.AppendVertex(q1), v2 = tet.AppendVertex(q2);
            tet.AppendTriangle(v0, v1, v2); tet.AppendTriangle(v0, v2, vp); tet.AppendTriangle(v2, v1, vp); tet.AppendTriangle(v1, v0, vp);
            return tet;
        }

        static DMesh3 MakeWedge(double angleDeg, double x0, double x1, double z0, double z1)
        {
            double a = angleDeg * Math.PI / 180.0;
            double dy = (x1 - x0) * (PortableMath.Sin(a) / PortableMath.Cos(a));
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, 0, z0)), v1 = m.AppendVertex(new Vector3d(x1, 0, z0)), v2 = m.AppendVertex(new Vector3d(x1, dy, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, 0, z1)), v4 = m.AppendVertex(new Vector3d(x1, 0, z1)), v5 = m.AppendVertex(new Vector3d(x1, dy, z1));
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v3, v4, v5); m.AppendTriangle(v0, v1, v4); m.AppendTriangle(v0, v4, v3);
            m.AppendTriangle(v1, v2, v5); m.AppendTriangle(v1, v5, v4); m.AppendTriangle(v2, v0, v3); m.AppendTriangle(v2, v3, v5);
            return m;
        }

        /// <summary>a stress scene: kind 0 tet tip a few ulps out of a rotated box face (families A, B), 1 a sandwiched slice with an ulp gap (C), 2 a grazing tet between stacked boxes (E), 3 an acute wedge (D)</summary>
        internal static DMesh3[] MakePartitionScene(int seed, out string name, out PartitionMaterialRule rule, out bool absorb)
        {
            var rng = new Random(seed * 4813 + 29);
            int kind = seed % 4;
            Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() + 0.2).Normalized;
            Quaterniond q = PortableRotation(axis, 10.0 + 70.0 * rng.NextDouble());
            Vector3d shift = (seed % 3 == 0)
                ? new Vector3d(632117.25, 5712043.5, 113.75)
                : new Vector3d(0.2 * rng.NextDouble(), -0.2 * rng.NextDouble(), 0.3 * rng.NextDouble());
            rule = (seed % 2 == 0) ? PartitionMaterialRule.HighestIndexWins : PartitionMaterialRule.LowestIndexWins;
            absorb = kind >= 2 && (seed / 4) % 2 == 0;
            switch (kind) {
                case 0: {
                    name = "tet tip";
                    var boxB = MakeRotatedBox(shift + q * new Vector3d(0, 0, -1.0), new Vector3d(4.0, 4.0, 1.0), q);
                    Vector3d nTop = (q * Vector3d.AxisZ).Normalized;
                    Vector3d u = nTop.Cross(Vector3d.AxisX).Normalized, v = nTop.Cross(u).Normalized;
                    Vector3d faceCenter = shift + nTop * 0.0;
                    double h = (1 + rng.Next(60)) * UlpOf(4.0) * (Math.Abs(shift.x) > 1000 ? 1.0e3 : 1.0);
                    double depth = 1.1 * h + 1e-3 * rng.NextDouble();
                    var tet = MakeTet(faceCenter + v * (0.1 + 0.2 * rng.NextDouble()) + nTop * h,
                        faceCenter + u * -0.5 - nTop * depth, faceCenter + u * 0.5 - nTop * depth, faceCenter + v * 5e-4 - nTop * depth);
                    return new[] { tet, boxB };
                }
                case 1: {
                    name = "sandwich";
                    Vector3d nTop = (q * Vector3d.AxisZ).Normalized;
                    Vector3d u = nTop.Cross(Vector3d.AxisX).Normalized;
                    double gap = (2 + rng.Next(20)) * UlpOf(3.0) * (Math.Abs(shift.x) > 1000 ? 1.0e3 : 1.0);
                    var bot = MakeRotatedBox(shift - nTop, new Vector3d(3, 3, 1), q);
                    var top = MakeRotatedBox(shift + nTop * (1.0 + gap), new Vector3d(3, 3, 1), PortableRotation(u, 2e-12) * q);
                    var mid = MakeRotatedBox(shift, new Vector3d(0.6, 0.6, 0.6), PortableRotation(new Vector3d(0.41, 0.82, -0.39).Normalized, 67.0));
                    return new[] { mid, bot, top };
                }
                case 2: {
                    name = "grazing tet";
                    double height = (4 + rng.Next(40)) * UlpOf(2.0);
                    var bot = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1));
                    var top = MakeBox(new Vector3d(0, 0, 1), new Vector3d(2, 2, 2));
                    var tet = new DMesh3();
                    int a = tet.AppendVertex(new Vector3d(0.2, 0.2, 1.0)), b = tet.AppendVertex(new Vector3d(1.8, 0.2, 1.0)), c = tet.AppendVertex(new Vector3d(1.0, 1.8, 1.0));
                    int d = tet.AppendVertex(new Vector3d(0.5, 0.5, 1.0 + height));
                    tet.AppendTriangle(a, c, b); tet.AppendTriangle(a, b, d); tet.AppendTriangle(b, c, d); tet.AppendTriangle(c, a, d);
                    var inputs = new[] { bot, tet, top };
                    if (seed % 8 >= 4) foreach (var m in inputs) { MeshTransforms.Rotate(m, Vector3d.Zero, q); MeshTransforms.Translate(m, shift); }
                    return inputs;
                }
                default: {
                    name = "acute wedge";
                    var b0 = MakeBox(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
                    var b1 = MakeBox(new Vector3d(-0.2, -1.2, -0.8), new Vector3d(1.2, 2e-15 * (1 + rng.Next(5)), 0.8));
                    var w = MakeWedge(new[] { 1e-6, 3e-7, 1e-7, 3e-8, 1e-8 }[rng.Next(5)], -0.2, 1.4, -0.9, 0.9);
                    var inputs = new[] { b0, b1, w };
                    foreach (var m in inputs) { MeshTransforms.Rotate(m, Vector3d.Zero, q); MeshTransforms.Translate(m, shift); }
                    return inputs;
                }
            }
        }

        static ExactMeshPartition RunPartition(DMesh3[] inputs, PartitionMaterialRule rule, bool absorb, bool escalate, out double seconds)
        {
            var sw = Stopwatch.StartNew();
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = rule, SafeRounding = true, AbsorbThinCells = absorb, StrictRounding = true, EnableCoupledEscalation = escalate
            };
            p.Compute();
            seconds = sw.Elapsed.TotalSeconds;
            return p;
        }

        /// <summary>
        /// the second named exemption of E1, "pinch" (#2205): a small component of the material (|volume| below 1e-6 of the largest) that alone passes
        /// NotCleanReason, in a material with more than one component and no crossing triangles (checked by the caller). The contact points may lie on vertices,
        /// edges or faces of the other component. The owner decided on #2205 (comment 7455280156) that exact pinches are valid output and rounding-created
        /// pinches are a defect, fixed after #2203; the sliver of seed 1030401 is rounding-created. NARROW when the rounding-created part of #2205 is fixed
        /// (then only exact pinches remain exempt); REMOVE when #2205 is closed.
        /// </summary>
        static bool PinchContact(DMesh3 comp, List<DMesh3> others, double bigVolume, double vol)
        {
            if (others.Count == 0 || Math.Abs(vol) > 1e-6 * bigVolume) return false;
            if (!string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(comp, checkSelfIntersections: true))) return false;
            return true;
        }

        /// <summary>
        /// The touching-cavity exemption of E1 (#2205): a closed, valid, self-intersection free component of negative volume that shares a
        /// vertex position with its encloser (the largest component, as the partition's gate decides on the shells around a cavity) and lies
        /// in it (its winding number at least 0.4 at every vertex: inside or on the boundary, which it touches). The extraction gives the
        /// shared vertex as a contact; the exact partition is valid there. A position shared only with another cavity is not this contact.
        /// REMOVE when #2205 decides otherwise.
        /// </summary>
        internal static bool TouchingCavity(DMesh3 comp, List<DMesh3> comps)
        {
            if (H.Volume(comp) >= 0) return false;
            DMesh3 encloser = null;
            double big = double.MinValue;
            foreach (var c in comps) {
                double v = H.Volume(c);
                if (v > big) { big = v; encloser = c; }
            }
            if (encloser == null || ReferenceEquals(encloser, comp)) return false;
            var positions = new HashSet<Vector3d>();
            foreach (int v in encloser.VertexIndices())
                positions.Add(encloser.GetVertex(v));
            if (!comp.VertexIndices().Any(v => positions.Contains(comp.GetVertex(v)))) return false;
            var tree = new DMeshAABBTree3(encloser, true);
            foreach (int v in comp.VertexIndices())
                if (tree.WindingNumber(comp.GetVertex(v)) < 0.4) return false;
            return comp.IsClosed() && comp.CheckValidity(false, FailMode.ReturnOnly) && !MeshRepairMetrics.HasSelfIntersections(comp);
        }

        static string CheckPartitionClean(ExactMeshPartition part, string label, ref int contactsOut)
        {
            if (part.Status != PartitionStatus.Success) return $"{label}: Compute() true with status {part.Status} (E1)";
            if (!part.RoundingClean) return $"{label}: success without RoundingClean (E1)";
            if (part.Complex == null || part.Complex.TriangleCount == 0) return $"{label}: empty complex (E1)";
            foreach (int vid in part.Complex.VertexIndices()) {
                Vector3d p = part.Complex.GetVertex(vid);
                if (double.IsNaN(p.x + p.y + p.z) || double.IsInfinity(p.x + p.y + p.z)) return $"{label}: non-finite vertex (E1)";
            }
            foreach (int m in part.MaterialIds) {
                DMesh3 mat = part.ExtractMaterial(m);
                if (!mat.IsClosed()) return $"{label} material {m}: not closed (E1)";
                string reason = MeshRobustRepair.NotCleanReason(mat);
                if (!string.IsNullOrEmpty(reason)) {
                    // Two exact contacts are accepted (#2205, the owner's decision: exact contacts are valid output): pinch contacts, as in family D of
                    // ExactMeshPartitionCoupledRoundingTests (every component alone is clean), and a cavity that touches its encloser at a vertex: a
                    // closed, valid component of negative volume inside the largest component that shares a vertex position with another component.
                    // A cavity that touches nothing gets no exemption: since #2203 the partition absorbs a sub-ulp one or refuses it.
                    var comps = MeshConnectedComponents.Separate(mat).ToList();
                    double big = comps.Max(c => H.Volume(c));
                    foreach (var comp in comps) {
                        double vol = H.Volume(comp);
                        string cr = MeshRobustRepair.NotCleanReason(comp, checkSelfIntersections: true);
                        if (vol < 0 && -vol <= 1e-6 * big) {
                            var others = comps.Where(c => !ReferenceEquals(c, comp)).ToList();
                            if (TouchingCavity(comp, comps))
                                cr = "";
                            else
                                cr = PinchContact(comp, others, big, vol) ? "" : (string.IsNullOrEmpty(cr) ? "small negative component that is no pinch" : cr);
                        }
                        if (!string.IsNullOrEmpty(cr)) return $"{label} material {m}: NotCleanReason=\"{reason}\", component \"{cr}\" (E1)";
                    }
                    // the components must not cross each other (touching is the exempted contact), as H.CheckSolidMesh checks
                    int crossings = SolidBooleanPipeline.CrossingTrianglesOfAll(mat).Count;
                    if (crossings > 0) return $"{label} material {m}: NotCleanReason=\"{reason}\", {crossings} crossing triangles (E1)";
                    contactsOut++;
                }
            }
            return "";
        }

        internal static string CheckPartitionScene(int seed, out bool escalated, out bool refused, out bool contacts)
        {
            escalated = false; refused = false; contacts = false; int contactCount = 0;
            DMesh3[] inputs = MakePartitionScene(seed, out string name, out PartitionMaterialRule rule, out bool absorb);
            string label = $"partition seed {seed} {name}";
            var esc = RunPartition(inputs, rule, absorb, true, out double t1);
            if (t1 > H.SingleOpLimitSeconds) return $"{label}: took {t1:F1} s";
            escalated = esc.Counts != null && esc.Counts.ContainsKey("partition_coupled_escalations");
            if (esc.Status == PartitionStatus.Success) {
                string c = CheckPartitionClean(esc, label, ref contactCount);
                contacts = contactCount > 0;
                if (c != "") return c;
            } else {
                refused = true;
                bool honest = (esc.Status == PartitionStatus.RoundingNotClean || esc.Status == PartitionStatus.BudgetExceeded) && !string.IsNullOrEmpty(esc.Error);
                if (!honest) return $"{label}: status {esc.Status}, error \"{esc.Error}\" (E2)";
            }
            var baseline = RunPartition(inputs, rule, absorb, false, out double t0);
            if (t0 > H.SingleOpLimitSeconds) return $"{label}: the baseline run took {t0:F1} s";
            if (baseline.Status == PartitionStatus.Success && esc.Status != PartitionStatus.Success)
                return $"{label}: the baseline succeeds, the escalation enabled gives {esc.Status} (E3)";
            return "";
        }

        // seed 0 (tet tip) and 21 (sandwich): the baseline rounding is not clean, the escalation makes it clean; 30 (grazing tet): neither is, an honest refusal;
        // 24 (tet tip): the baseline is clean, the escalation does not start
        [Theory]
        [InlineData(0, true, false)] [InlineData(21, true, false)] [InlineData(30, false, true)] [InlineData(24, false, false)]
        public void CoupledEscalation_Smoke_PropertiesHoldOnASeededScene(int seed, bool expectEscalation, bool expectRefusal)
        {
            string r = CheckPartitionScene(seed, out bool escalated, out bool refused, out _);
            Assert.True(r == "", r);
            Assert.Equal(expectEscalation, escalated);
            Assert.Equal(expectRefusal, refused);
        }

        // ------------------------------------------------------------------ nightly

        // the touching-cavity exemption of the escalation fuzz on its own (PR tier): a box (the encloser, the largest component) with four
        // negative tets inside it. Exempt only the one that shares a position with the box; not the one that shares none, nor the two that
        // share a position only with each other
        [Fact]
        public void TouchingCavityExemption_OnlyForAContactWithTheEncloser()
        {
            // (three vertices per edge: the centre (3, 3, 6) of the top face is a vertex of the box)
            DMesh3 box = new GridBox3Generator { Box = new Box3d(new Vector3d(3, 3, 3), new Vector3d(3, 3, 3)), EdgeVertices = 3 }.Generate().MakeDMesh();
            DMesh3 Cavity(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
            {
                var m = new DMesh3();
                int ia = m.AppendVertex(a), ib = m.AppendVertex(b), ic = m.AppendVertex(c), id = m.AppendVertex(d);
                m.AppendTriangle(ia, ic, ib); m.AppendTriangle(ia, ib, id); m.AppendTriangle(ib, ic, id); m.AppendTriangle(ic, ia, id);
                if (H.Volume(m) > 0) m.ReverseOrientation();
                return m;
            }
            DMesh3 atFace = Cavity(new Vector3d(3, 3, 6), new Vector3d(2.5, 2.5, 5), new Vector3d(3.5, 2.5, 5), new Vector3d(3, 3.5, 5));
            Vector3d shared = new Vector3d(3, 3, 3);
            DMesh3 first = Cavity(new Vector3d(2, 2, 2), shared, new Vector3d(2, 3, 2), new Vector3d(2, 2, 3));
            DMesh3 second = Cavity(shared, new Vector3d(4, 3, 3), new Vector3d(3, 4, 3), new Vector3d(3, 3, 4));
            DMesh3 free = Cavity(new Vector3d(4, 1, 1), new Vector3d(5, 1, 1), new Vector3d(4, 2, 1), new Vector3d(4, 1, 2));
            Assert.Contains(box.VertexIndices(), v => box.GetVertex(v) == new Vector3d(3, 3, 6));
            var comps = new List<DMesh3> { box, atFace, first, second, free };
            Assert.True(TouchingCavity(atFace, comps), "a cavity whose apex is a vertex of the box's top face");
            Assert.False(TouchingCavity(first, comps), "a cavity that touches only another cavity");
            Assert.False(TouchingCavity(second, comps), "a cavity that touches only another cavity");
            Assert.False(TouchingCavity(free, comps), "a cavity that touches nothing");
            Assert.False(TouchingCavity(box, comps), "the encloser itself");
            // a negative tet outside the box that shares the vertex (3, 3, 6) with it: not in the encloser
            DMesh3 outside = Cavity(new Vector3d(3, 3, 6), new Vector3d(2.5, 2.5, 7), new Vector3d(3.5, 2.5, 7), new Vector3d(3, 3.5, 7));
            Assert.False(TouchingCavity(outside, new List<DMesh3> { box, outside }), "a negative tet outside the box that touches it");
        }

        // Nightly: the run is the check (rotating seeds, 400 scenes of 7 plain exact partitions each, about 25 s, above the 10 s of the PR tier)
        [Fact, Trait("Category", "Nightly")]
        public void Nightly_ToleranceBandBoolean_SeedsOfTheDay()
        {
            int baseSeed = H.ResolveNightlyBase(DateTime.UtcNow, Environment.GetEnvironmentVariable(H.NightlyOverrideVariable), Environment.GetEnvironmentVariable(NightlySeeds.OverrideVariable));
            output.WriteLine($"ToleranceBandBoolean nightly base seed {baseSeed} (repeat with {H.NightlyOverrideVariable}={baseSeed})");
            var failures = new List<string>();
            var wall = Stopwatch.StartNew();
            int total = 0, produced = 0;
            for (int i = 0; i < 400 && wall.Elapsed.TotalMinutes < 6.0; ++i, ++total) {
                if (!NightlyReplay.Wants(baseSeed + 200 + i)) continue;
                string r = CheckToleranceScene(baseSeed + 200 + i, out bool ran, farAndScaled: i % 4 == 3);
                if (ran) produced++;
                if (r != "") failures.Add(r);
            }
            output.WriteLine($"{total} scenes, {produced} with a result, {wall.Elapsed.TotalSeconds:F0} s");
            Assert.True(failures.Count == 0, $"ToleranceBandBoolean nightly base {baseSeed}: {failures.Count} failure(s):\n" + string.Join("\n", failures.Take(NightlyReplay.Shown)));
            Assert.True(NightlyReplay.Active || produced * 2 >= total, $"only {produced} of {total} scenes produced a result");
        }

        // Nightly: the run is the check (rotating seeds, 600 stress scenes with a baseline run each, about 30 s, above the 10 s of the PR tier)
        [Fact, Trait("Category", "Nightly")]
        public void Nightly_CoupledEscalation_SeedsOfTheDay()
        {
            int baseSeed = H.ResolveNightlyBase(DateTime.UtcNow, Environment.GetEnvironmentVariable(H.NightlyOverrideVariable), Environment.GetEnvironmentVariable(NightlySeeds.OverrideVariable));
            output.WriteLine($"coupled escalation nightly base seed {baseSeed} (repeat with {H.NightlyOverrideVariable}={baseSeed})");
            var failures = new List<string>();
            var wall = Stopwatch.StartNew();
            int total = 0, escalatedCount = 0, refusedCount = 0, contactCount = 0;
            for (int i = 0; i < 600 && wall.Elapsed.TotalMinutes < 6.0; ++i, ++total) {
                if (!NightlyReplay.Wants(baseSeed + 300 + i)) continue;
                string r = CheckPartitionScene(baseSeed + 300 + i, out bool esc, out bool refused, out bool contact);
                if (contact) contactCount++;
                if (esc) escalatedCount++;
                if (refused) refusedCount++;
                if (r != "") failures.Add(r);
            }
            output.WriteLine($"{total} scenes, {escalatedCount} escalated, {refusedCount} honest refusals, {contactCount} with a pinch or touching-cavity contact, {wall.Elapsed.TotalSeconds:F0} s");
            Assert.True(failures.Count == 0, $"coupled escalation nightly base {baseSeed}: {failures.Count} failure(s):\n" + string.Join("\n", failures.Take(NightlyReplay.Shown)));
        }
    }
}
