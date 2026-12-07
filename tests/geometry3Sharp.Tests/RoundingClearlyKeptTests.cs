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

        static (string hash, string infos, int skipped, int tested) Repair(DMesh3 input, int clearlyKeptFrom, bool check = false) =>
            Repair(input, clearlyKeptFrom, out DMesh3 _, check);

        static (string hash, string infos, int skipped, int tested) Repair(DMesh3 input, int clearlyKeptFrom, out DMesh3 m, bool check = false)
        {
            m = new DMesh3(input);
            bool prev = MeshRoundingRepair.CheckOnThisThread;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var r = new MeshRoundingRepair(m) { ClearlyKeptFrom = clearlyKeptFrom };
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
            int skipped = r.ClearlyKeptSkipped, tested = r.ClearlyKeptTested;
            string h = MeshHash(m);
            r.Apply();
            Assert.Equal(h, MeshHash(m));
            Assert.True(r.ClearlyKeptTested <= tested);
            Assert.True(skipped == 1);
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
