using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// remove_tiny_components of MeshRoundingRepair (B2 task 5, lever R1): a large component that is certainly neither tiny, nor
    /// thin, nor of numerically zero volume is passed over from block sums in parallel (clearly_kept), without its depth-first walk;
    /// every other component is walked and decided as before. The decisions, the removals and their order must be the same.
    /// </summary>
    public class RoundingClearlyKeptTests
    {
        static DMesh3 Blob(int ev, double r, Vector3d c)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { EdgeVertices = ev, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v).Normalized;
                double s = 1 + 0.25 * Math.Sin(5 * p.x + 0.3) * Math.Sin(6 * p.y + 0.7) * Math.Sin(7 * p.z + 1.1);
                m.SetVertex(v, c + p * (r * s));
            }
            return m;
        }

        static DMesh3 Box(Vector3d lo, Vector3d hi)
        {
            return new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(lo, hi)) }.Generate().MakeDMesh();
        }

        // a large blob (kept), a tiny closed box, a thin closed slab, a double-sided triangle (closed, volume 0), an open sheet and a
        // flat tetrahedron with a degenerate face (a defect, so that the repair runs remove_tiny_components)
        static DMesh3 Mixed(int ev)
        {
            var m = new DMesh3();
            MeshEditor.Append(m, Blob(ev, 1.0, Vector3d.Zero));
            MeshEditor.Append(m, Box(new Vector3d(3, 0, 0), new Vector3d(3 + 1e-9, 1e-9, 1e-9)));
            MeshEditor.Append(m, Box(new Vector3d(5, 0, 0), new Vector3d(6, 1, 1e-13)));
            int a = m.AppendVertex(new Vector3d(-3, 0, 0)), b = m.AppendVertex(new Vector3d(-2, 0, 0)), c = m.AppendVertex(new Vector3d(-3, 1, 0.1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, b);
            int s0 = m.AppendVertex(new Vector3d(0, 3, 0)), s1 = m.AppendVertex(new Vector3d(1, 3, 0)), s2 = m.AppendVertex(new Vector3d(0, 4, 0));
            m.AppendTriangle(s0, s1, s2);
            int t0 = m.AppendVertex(new Vector3d(0, -3, 0)), t1 = m.AppendVertex(new Vector3d(1, -3, 0)), t2 = m.AppendVertex(new Vector3d(2, -3, 0)),
                t3 = m.AppendVertex(new Vector3d(0, -2, 0));
            m.AppendTriangle(t0, t2, t1); m.AppendTriangle(t0, t1, t3); m.AppendTriangle(t1, t2, t3); m.AppendTriangle(t0, t3, t2);
            return m;
        }

        static (string hash, string infos, int skipped, int tested) Repair(DMesh3 input, int clearlyKeptFrom, bool check = false,
            Action<MeshRoundingRepair> set = null) =>
            Repair(input, clearlyKeptFrom, out DMesh3 _, check, set);

        static (string hash, string infos, int skipped, int tested) Repair(DMesh3 input, int clearlyKeptFrom, out DMesh3 m, bool check = false,
            Action<MeshRoundingRepair> set = null)
        {
            m = new DMesh3(input);
            bool prev = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var r = new MeshRoundingRepair(m) { ClearlyKeptFrom = clearlyKeptFrom };
                set?.Invoke(r);
                r.Apply();
                // (with the bits of the area and the volume: they are the loop's sums in its walk order)
                string infos = string.Join(";", r.RemovedComponentInfos.Select(i => i.Reason + ":" + i.Triangles + ":" + BitConverter.DoubleToInt64Bits(i.Area)
                    + ":" + BitConverter.DoubleToInt64Bits(i.Volume)));
                return (MeshHash(m), infos, r.ClearlyKeptSkipped, r.ClearlyKeptTested);
            } finally {
                MeshRoundingRepair.CheckOnThisThread = prev;
            }
        }

        static string Kinds(string infos) => string.Join(";", infos.Split(';').Select(i => string.Join(":", i.Split(':').Take(2))));

        static string MeshHash(DMesh3 m)
        {
            var sb = new System.Text.StringBuilder();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                sb.Append(v).Append(':').Append(BitConverter.DoubleToInt64Bits(p.x)).Append(',').Append(BitConverter.DoubleToInt64Bits(p.y))
                    .Append(',').Append(BitConverter.DoubleToInt64Bits(p.z)).Append(';');
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i q = m.GetTriangle(t);
                sb.Append(t).Append(':').Append(q.a).Append(',').Append(q.b).Append(',').Append(q.c).Append(';');
            }
            using (var sha = System.Security.Cryptography.SHA256.Create())
                return BitConverter.ToString(sha.ComputeHash(System.Text.Encoding.UTF8.GetBytes(sb.ToString()))).Replace("-", "");
        }

        // a flat tetrahedron with a degenerate face (a defect, so that the repair runs remove_tiny_components), at (x, y, z)
        static void AddDefect(DMesh3 m, double x, double y, double z, double e)
        {
            int t0 = m.AppendVertex(new Vector3d(x, y, z)), t1 = m.AppendVertex(new Vector3d(x + e, y, z)), t2 = m.AppendVertex(new Vector3d(x + 2 * e, y, z)),
                t3 = m.AppendVertex(new Vector3d(x, y + e, z));
            m.AppendTriangle(t0, t2, t1); m.AppendTriangle(t0, t1, t3); m.AppendTriangle(t1, t2, t3); m.AppendTriangle(t0, t3, t2);
        }

        static DMesh3 GridBox(double h, int ev) =>
            new GridBox3Generator() { EdgeVertices = ev, Box = new Box3d(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, h))) }.Generate().MakeDMesh();

        // a closed double-sided sheet in z = 0 over [0, 1]^2: (n - 1)^2 cells of two triangles on each side, the boundary vertices
        // shared, the interior ones each side's own (the same positions); every volume term is exactly 0
        static DMesh3 DoubleSidedSheet(int n)
        {
            var m = new DMesh3();
            var top = new int[n, n];
            var bottom = new int[n, n];
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    var p = new Vector3d((double)i / (n - 1), (double)j / (n - 1), 0);
                    top[i, j] = m.AppendVertex(p);
                    bool boundary = i == 0 || j == 0 || i == n - 1 || j == n - 1;
                    bottom[i, j] = boundary ? top[i, j] : m.AppendVertex(p);
                }
            for (int i = 0; i + 1 < n; ++i)
                for (int j = 0; j + 1 < n; ++j) {
                    // (the two corner cells whose diagonal (i, j)-(i+1, j+1) would join two boundary vertices take the other one)
                    bool other = (i == 0 && j == n - 2) || (i == n - 2 && j == 0);
                    foreach (int[,] g in new[] { top, bottom }) {
                        int a = g[i, j], b = g[i + 1, j], c = g[i + 1, j + 1], d = g[i, j + 1];
                        int[] q = other ? new[] { a, b, d, b, c, d } : new[] { a, b, c, a, c, d };
                        for (int k = 0; k < 6; k += 3) {
                            int tid = g == top ? m.AppendTriangle(q[k], q[k + 1], q[k + 2]) : m.AppendTriangle(q[k], q[k + 2], q[k + 1]);
                            if (tid < 0)
                                throw new InvalidOperationException("sheet: triangle not appended");
                        }
                    }
                }
            return m;
        }

        static readonly Action<MeshRoundingRepair> ZeroTolerances = r => { r.MaxDisplacement = 0; r.UlpFactor = 0; r.AbsoluteTolerance = 0; };

        // the area and twice the volume over the area of a component (any order: within 1e-14 of the loop's sums)
        static (double area, double ratio) AreaAndRatio(DMesh3 m)
        {
            double a = 0, v = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i q = m.GetTriangle(t);
                Vector3d pa = m.GetVertex(q.a), pb = m.GetVertex(q.b), pc = m.GetVertex(q.c);
                a += 0.5 * (pb - pa).Cross(pc - pa).Length;
                v += pa.Dot(pb.Cross(pc)) / 6;
            }
            return (a, 2 * Math.Abs(v) / a);
        }

        // with zero tolerances nothing is thin, nothing tiny by the length: only volume_below's keep shortcut guards a closed sheet of
        // volume exactly 0, which the loop removes (clearly_kept passing it over by the shortcut would keep it). n = 4 (36 triangles,
        // closed with interior vertices, area 2 >> 1e4 * sizeArea) hits the exact same zero-volume shortcut check without paying for
        // thousands of coincident-pair repair evaluations (#1928)
        [Fact]
        public void ADoubleSidedSheet_WithZeroTolerances_IsNeverPassedOver()
        {
            DMesh3 m = DoubleSidedSheet(4);
            Assert.True(m.IsClosed());
            AddDefect(m, 0, -3, 0, 1);
            var none = Repair(m, int.MaxValue, set: ZeroTolerances);
            var all = Repair(m, 1, set: ZeroTolerances);
            // (removed: its coincident sides are pairs, so it is edited and goes by the rule of #1216; zero volume decides it)
            Assert.True(none.infos.StartsWith("NotMeasured:36:", StringComparison.Ordinal), none.infos);
            Assert.Equal(none.hash, all.hash);
            Assert.Equal(none.infos, all.infos);
            Assert.Equal(0, all.skipped);
            Assert.True(all.tested >= 1, $"{all.tested} components tested");
            Repair(m, int.MaxValue, check: true, set: ZeroTolerances);
        }

        // the margin at the threshold of thin: a slab whose ratio 2 |V| / area is above the length by less than twice the margin
        // (1.5e-6 relative) is not thin by the loop's sums, but within the margin: walked. Above by 1e-4: passed over
        [Theory, InlineData(1.5e-6, 0), InlineData(1e-4, 1)]
        public void AtTheThresholdOfThin_TheMarginDecides(double above, int skipped)
        {
            DMesh3 m = GridBox(0.05, 10);
            var (_, ratio) = AreaAndRatio(m);
            AddDefect(m, 0, -3, 0, 1);
            double length = ratio / (1 + above);
            Action<MeshRoundingRepair> set = r => { r.MaxDisplacement = 0; r.UlpFactor = 0; r.AbsoluteTolerance = length; };
            var none = Repair(m, int.MaxValue, set: set);
            var all = Repair(m, 1, set: set);
            Assert.Equal(none.hash, all.hash);
            Assert.Equal(none.infos, all.infos);
            Assert.Equal(skipped, all.skipped);
            Repair(m, int.MaxValue, check: true, set: set);
        }

        // the margin at the threshold of tiny: a cube whose area is above 1e4 sizeArea by less than the margin (0.5e-6 relative)
        // is walked; above by 1e-4 passed over
        [Theory, InlineData(0.5e-6, 0), InlineData(1e-4, 1)]
        public void AtTheThresholdOfTiny_TheMarginDecides(double above, int skipped)
        {
            DMesh3 m = GridBox(1, 4);
            var (area, _) = AreaAndRatio(m);
            double size = m.CachedBounds.DiagonalLength;
            // (a small defect: the size is the largest component's diagonal, the cube's)
            AddDefect(m, 0, -3, 0, 0.2);
            double degenerate = area / (1 + above) / (1e4 * size * size);
            var none = Repair(m, int.MaxValue, set: r => r.DegenerateArea = degenerate);
            var all = Repair(m, 1, set: r => r.DegenerateArea = degenerate);
            Assert.Equal(none.hash, all.hash);
            Assert.Equal(none.infos, all.infos);
            Assert.Equal(skipped, all.skipped);
            Repair(m, int.MaxValue, check: true, set: r => r.DegenerateArea = degenerate);
        }

        // clearly_kept certifies volume_below's keep shortcut with its bound on the loop's margin: (n + 16) u n diag^3. A slab of
        // 41.8k triangles and thickness 5e-8 (zero tolerances) has a volume of about 10 % of the loop's 8 margin (no shortcut; the
        // exact test keeps it) and far above 8 (n + 16) u diag^3, the bound without its count n: walked (the check mode asks for the
        // shortcut itself)
        [Fact]
        public void BelowTheShortcutsMargin_IsNeverPassedOver()
        {
            DMesh3 m = GridBox(5e-8, 60);
            AddDefect(m, 0.2, 0.2, 0.5, 0.2);
            var all = Repair(m, 1, set: ZeroTolerances);
            Assert.Equal(0, all.skipped);
            var check = Repair(m, int.MaxValue, check: true, set: ZeroTolerances);
            Assert.Equal(all.hash, check.hash);
            // (only the defect goes: the slab is kept)
            Assert.StartsWith("NotMeasured:4:", all.infos);
            Assert.DoesNotContain(";", all.infos);
        }

        // the check mode throws where clearly_kept passed over a component that the loop decides on (forced: every component from
        // ClearlyKeptFrom triangles on), and where it passed over one that the loop keeps without the keep shortcut (the slab of
        // BelowTheShortcutsMargin: kept by the exact test)
        [Fact]
        public void TheCheckMode_ThrowsOnAForcedPassOver()
        {
            DMesh3 input = Mixed(12);
            var ex = Assert.Throws<InvalidOperationException>(() => Repair(input, 1, check: true, set: r => r.ClearlyKeptForced = true));
            Assert.Contains("clearly_kept passed over", ex.Message);
            DMesh3 slab = GridBox(5e-8, 60);
            AddDefect(slab, 0.2, 0.2, 0.5, 0.2);
            Action<MeshRoundingRepair> forced = r => { ZeroTolerances(r); r.ClearlyKeptForced = true; r.ClearlyKeptFrom = 1000; };
            ex = Assert.Throws<InvalidOperationException>(() => Repair(slab, 1000, check: true, set: forced));
            Assert.Contains("clearly_kept passed over", ex.Message);
        }

        // the labelling finds the components of connected_components, in its order, each with its triangles (a mesh with removed
        // triangles, so that the ids have gaps, and components of one triangle)
        [Fact]
        public void ComponentLabels_AreTheComponentsOfTheWalk_InItsOrder()
        {
            DMesh3 m = Mixed(12);
            foreach (int t in new[] { 5, 77, 300 })
                if (m.IsTriangle(t))
                    m.RemoveTriangle(t, false, false);
            MeshRoundingRepair.component_labels(m, out int[] start, out int[] tris);
            var walked = MeshRoundingRepair.connected_components(m).Select(c => c.ToList()).ToList();
            Assert.Equal(walked.Count, start.Length - 1);
            for (int c = 0; c < walked.Count; ++c) {
                var mine = tris.Skip(start[c]).Take(start[c + 1] - start[c]).ToList();
                Assert.Equal(walked[c].Min(), mine[0]);
                Assert.Equal(walked[c].OrderBy(t => t).ToList(), mine);
            }
        }

        // the components that remove_tiny_components walks (none passed over) are those of connected_components, in its order and
        // each in its order (the loop's sums and its removals follow these orders)
        [Fact]
        public void TheWalkedComponents_AreThoseOfConnectedComponents_InTheirOrder()
        {
            DMesh3 m = Mixed(12);
            foreach (int t in new[] { 5, 77, 300 })
                if (m.IsTriangle(t))
                    m.RemoveTriangle(t, false, false);
            var r = new MeshRoundingRepair(m) { ClearlyKeptFrom = int.MaxValue };
            var walked = r.components_unless_clearly_kept().Select(c => c.ToList()).ToList();
            var expected = MeshRoundingRepair.connected_components(m).Select(c => c.ToList()).ToList();
            Assert.Equal(expected.Count, walked.Count);
            for (int c = 0; c < expected.Count; ++c)
                Assert.Equal(expected[c], walked[c]);
        }

        // the same result and the same removals, with clearly_kept on every component and on none; it passes over the blob only
        [Theory, InlineData(12), InlineData(40)]
        public void ClearlyKept_ChangesNoDecision(int ev)
        {
            DMesh3 input = Mixed(ev);
            var none = Repair(input, int.MaxValue);
            var all = Repair(input, 1);
            Assert.Equal(0, none.skipped);
            Assert.Equal(none.hash, all.hash);
            Assert.Equal(none.infos, all.infos);
            Assert.NotEqual("", none.infos);
            Assert.Equal(1, all.skipped);
            Assert.True(all.tested >= 4, $"{all.tested} components tested");
            // CheckOnThisThread: every component tested, each one passed over is decided by the loop too (which throws where it would
            // not pass over it)
            var check = Repair(input, int.MaxValue, check: true);
            Assert.Equal(none.hash, check.hash);
            Assert.Equal(1, check.skipped);
            // the default threshold: the blob of ev = 40 (9.4k triangles) is tested, the one of ev = 12 (726) is not
            var def = Repair(input, MeshRoundingRepair.DefaultClearlyKeptFrom);
            Assert.Equal(none.hash, def.hash);
            Assert.Equal(ev == 40 ? 1 : 0, def.skipped);
        }

        // the margins: a slab whose thinness is decided at the threshold (thin by the loop's sums) is never passed over; with the
        // threshold of thin at the slab's own ratio both sides agree
        [Theory, InlineData(1e-3), InlineData(1e-6)]
        public void AThinComponent_IsNeverPassedOver(double h)
        {
            var m = new DMesh3();
            MeshEditor.Append(m, new GridBox3Generator() { EdgeVertices = 40, Box = new Box3d(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, h))) }.Generate().MakeDMesh());
            int t0 = m.AppendVertex(new Vector3d(0, -3, 0)), t1 = m.AppendVertex(new Vector3d(1, -3, 0)), t2 = m.AppendVertex(new Vector3d(2, -3, 0)),
                t3 = m.AppendVertex(new Vector3d(0, -2, 0));
            m.AppendTriangle(t0, t2, t1); m.AppendTriangle(t0, t1, t3); m.AppendTriangle(t1, t2, t3); m.AppendTriangle(t0, t3, t2);
            var none = Repair(m, int.MaxValue);
            var all = Repair(m, 1);
            Assert.Equal(none.hash, all.hash);
            Assert.Equal(none.infos, all.infos);
            Repair(m, int.MaxValue, check: true);
        }

        // a component that is tiny but not thin (a cube of side 3.5e-5 of the size: tiny below about 4.1e-5, thin below 3e-5 with the
        // defaults), inside out: the loop records it as an inside-out residue, so clearly_kept must not pass over it
        [Fact]
        public void ATinyComponentThatIsNotThin_IsNeverPassedOver()
        {
            DMesh3 m = Mixed(40);
            DMesh3 blob = Blob(40, 1.0, Vector3d.Zero);
            double size = blob.CachedBounds.DiagonalLength;
            double e = 3.5e-5 * size;
            DMesh3 cube = Box(new Vector3d(0, 0, 4), new Vector3d(e, e, 4 + e));
            foreach (int t in cube.TriangleIndices().ToList())
                cube.ReverseTriOrientation(t);
            MeshEditor.Append(m, cube);
            var none = Repair(m, int.MaxValue);
            var all = Repair(m, 1);
            Assert.Contains("InsideOutResidue:12:", none.infos);
            Assert.Equal(none.infos, all.infos);
            Assert.Equal(none.hash, all.hash);
            Repair(m, int.MaxValue, check: true);
        }

        // the two parallel loops (the neighbours of the labelling, the block sums of clearly_kept) in serial orders: the same result,
        // removals and counters as the parallel run
        [Fact]
        public void ClearlyKept_SerialOrdersEqualParallel()
        {
            DMesh3 input = Mixed(40);
            var par = Repair(input, 1);
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) {
                    gParallel.SerialOrderOnThisThread = order;
                    Assert.Equal(par, Repair(input, 1));
                }
            } finally {
                gParallel.SerialOrderOnThisThread = prevOrder;
                gParallel.SerialOnThisThread = prevSerial;
            }
        }

        [Fact]
        public void ClearlyKept_ApplyTwice_SameCounters()
        {
            var m = new DMesh3(Mixed(40));
            var r = new MeshRoundingRepair(m) { ClearlyKeptFrom = 1 };
            r.Apply();
            Assert.Equal(1, r.ClearlyKeptSkipped);
            Assert.True(r.ClearlyKeptTested >= 4, $"{r.ClearlyKeptTested} components tested");
            // the second run on the same instance: the counters are those of a fresh instance on the repaired mesh (reset per Apply),
            // and the mesh is the same
            var again = new DMesh3(m);
            var fresh = new MeshRoundingRepair(again) { ClearlyKeptFrom = 1 };
            fresh.Apply();
            r.Apply();
            Assert.Equal(MeshHash(again), MeshHash(m));
            Assert.Equal(fresh.ClearlyKeptSkipped, r.ClearlyKeptSkipped);
            Assert.Equal(fresh.ClearlyKeptTested, r.ClearlyKeptTested);
        }

        // the 2^k frames give the same bits (the margins are relative; ulp and the thresholds scale with the frame); every frame the
        // same decisions with and without the filter
        [Theory, MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ClearlyKept_IsInvariantUnderTheSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 input = Invariance.Transformed(Mixed(40), s);
            var none = Repair(input, int.MaxValue);
            var all = Repair(input, 1, out DMesh3 result);
            Assert.Equal(none.hash, all.hash);
            Assert.Equal(none.infos, all.infos);
            Assert.Equal(1, all.skipped);
            if (s.IsExact) {
                var id = Repair(Mixed(40), 1);
                Assert.Equal(id.hash, MeshHash(Invariance.MappedBack(result, s)));
                // (the reasons and sizes; the areas and volumes scale with the frame)
                Assert.Equal(Kinds(id.infos), Kinds(all.infos));
            }
        }
    }
}
