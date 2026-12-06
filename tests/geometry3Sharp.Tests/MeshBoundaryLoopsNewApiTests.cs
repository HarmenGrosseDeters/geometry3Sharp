using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshBoundaryLoopsNewApiTests
    {
        [Fact]
        public void Filtered_PerComponentFallback_LinearWorkAcrossSizes()
        {
            // Finding 2 (7457753536): K flipped-fan components (each preceded by a clean loop on the same
            // bowtie so fast-path loops must be unwound) must do O(K) total fallback work, not O(K^2).
            int MeasureWork(int K)
            {
                var mesh = new DMesh3();
                for (int c = 0; c < K; ++c) {
                    double x = c * 5.0;
                    int b = mesh.AppendVertex(new Vector3d(x, 0, 0));
                    int l1 = mesh.AppendVertex(new Vector3d(x - 1, 0, 0));
                    int l2 = mesh.AppendVertex(new Vector3d(x, -1, 0));
                    mesh.AppendTriangle(b, l1, l2); // clean fast-path loop unwound when flipped fan falls back
                    int v1 = mesh.AppendVertex(new Vector3d(x + 1, 0, 0));
                    int v2 = mesh.AppendVertex(new Vector3d(x + 1, 1, 0));
                    int v3 = mesh.AppendVertex(new Vector3d(x, 1, 0));
                    mesh.AppendTriangle(b, v1, v2);
                    mesh.AppendTriangle(b, v3, v2); // flipped
                }
                var bl = new MeshBoundaryLoops(mesh, false) { EdgeFilterF = e => true };
                Assert.True(bl.Compute());
                Assert.Equal(2 * K, bl.Count);
                Assert.Empty(bl.Spans);
                Assert.Equal(1, bl.CompactionCount);
                return bl.FallbackWorkCount;
            }

            int w64 = MeasureWork(64);
            int w256 = MeasureWork(256);
            int w1024 = MeasureWork(1024);
            Assert.True(w64 > 0);
            Assert.True(w256 < 5 * w64, $"Expected linear work growth: w64={w64}, w256={w256}");
            Assert.True(w1024 < 5 * w256, $"Expected linear work growth: w256={w256}, w1024={w1024}");
        }

        [Fact]
        public void Filtered_ReuseResetsFallbackNullCountsAndOpenSpanState()
        {
            // M2 (7459268127): verify reuse across Compute() calls resets all per-call state
            // (null_span_count, null_loop_count, open_span_bowties, ignored_span_edges).

            // 1. N4/N5 mesh (lower-eid open-span triangle + higher-eid interleaved-bowtie component):
            //    compute twice on one instance and verify identical SawOpenSpans, Loops, and Spans.
            var n45 = new DMesh3();
            int n45a = n45.AppendVertex(new Vector3d(-10, 0, 0));
            int n45b = n45.AppendVertex(new Vector3d(-9, 0, 0));
            int n45c = n45.AppendVertex(new Vector3d(-10, 1, 0));
            n45.AppendTriangle(n45a, n45b, n45c);
            int n45Drop = n45.FindEdge(n45b, n45c);
            MeshBoundaryLoopsTests.AppendInterleavedBowties(n45);

            var blN45 = new MeshBoundaryLoops(n45, false) { EdgeFilterF = e => e != n45Drop };
            Assert.True(blN45.Compute());
            bool saw1 = blN45.SawOpenSpans;
            int[][] loops1 = blN45.Loops.Select(l => l.Vertices.ToArray()).ToArray();
            int[][] spans1 = blN45.Spans.Select(s => s.Vertices.ToArray()).ToArray();
            Assert.True(saw1);
            Assert.Equal(2, loops1.Length);
            Assert.Single(spans1);

            Assert.True(blN45.Compute());
            Assert.Equal(saw1, blN45.SawOpenSpans);
            Assert.Equal(loops1.Length, blN45.Count);
            Assert.Equal(spans1.Length, blN45.SpanCount);
            for (int i = 0; i < loops1.Length; ++i)
                Assert.Equal(loops1[i], blN45.Loops[i].Vertices);
            for (int i = 0; i < spans1.Length; ++i)
                Assert.Equal(spans1[i], blN45.Spans[i].Vertices);

            // 2. Kills M2a (persistent null_span_count): Comp 1 emits a fast-path span [b, a] that is unwound
            //    (null_span_count++) by a flipped fan on b (both fan edges incoming to b) and re-emitted; Comp 2
            //    is an interleaved bowtie with 0 spans that recomputes SawOpenSpans = (Spans.Count > null_span_count).
            //    If null_span_count persists across Compute(), Run 2 has Spans.Count == 2 <= null_span_count == 2 -> SawOpenSpans == false.
            var spanUnwind = new DMesh3();
            int b = spanUnwind.AppendVertex(Vector3d.Zero);
            int a = spanUnwind.AppendVertex(new Vector3d(-1, 0, 0));
            int c = spanUnwind.AppendVertex(new Vector3d(-1, -1, 0));
            spanUnwind.AppendTriangle(b, a, c); // lowest eid: b->a (fast-path span), drop (a,c) & (c,b)
            int v1 = spanUnwind.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = spanUnwind.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = spanUnwind.AppendVertex(new Vector3d(0, 1, 0));
            spanUnwind.AppendTriangle(v1, b, v2); // incoming v1->b
            spanUnwind.AppendTriangle(v3, b, v2); // flipped, incoming v3->b -> triggers fallback unwinding [b,a]
            int dropAC = spanUnwind.FindEdge(a, c), dropCB = spanUnwind.FindEdge(c, b);
            MeshBoundaryLoopsTests.AppendInterleavedBowties(spanUnwind);

            var blSpanReuse = new MeshBoundaryLoops(spanUnwind, false) { EdgeFilterF = e => e != dropAC && e != dropCB };
            Assert.True(blSpanReuse.Compute());
            Assert.True(blSpanReuse.SawOpenSpans);
            int[][] suLoops1 = blSpanReuse.Loops.Select(l => l.Vertices.ToArray()).ToArray();
            int[][] suSpans1 = blSpanReuse.Spans.Select(s => s.Vertices.ToArray()).ToArray();
            Assert.Single(suSpans1);
            Assert.Equal(3, suLoops1.Length);

            Assert.True(blSpanReuse.Compute());
            Assert.True(blSpanReuse.SawOpenSpans);
            Assert.Equal(suLoops1.Length, blSpanReuse.Count);
            Assert.Equal(suSpans1.Length, blSpanReuse.SpanCount);
            for (int i = 0; i < suLoops1.Length; ++i)
                Assert.Equal(suLoops1[i], blSpanReuse.Loops[i].Vertices);
            for (int i = 0; i < suSpans1.Length; ++i)
                Assert.Equal(suSpans1[i], blSpanReuse.Spans[i].Vertices);

            // 3. Kills M2b (persistent open_span_bowties) and M2c (persistent null_loop_count):
            //    Run 1 drops one edge on each clean loop of the alternating pinwheel (adding bV and dV to
            //    open_span_bowties); Run 2 restores e => true on the same instance and must recover 3 closed loops,
            //    0 spans, and CompactionCount == 1 (only from unwinding clean loops, not stale counts).
            var pinwheel = new DMesh3();
            int bV = pinwheel.AppendVertex(new Vector3d(1, 0, 0));
            int bl1 = pinwheel.AppendVertex(new Vector3d(2, 0, 0));
            int bl2 = pinwheel.AppendVertex(new Vector3d(2, 1, 0));
            pinwheel.AppendTriangle(bl1, bl2, bV); // eid 0 is bl1->bl2 so loop_verts[0] = bl1 != bV
            int dV = pinwheel.AppendVertex(new Vector3d(-1, 0, 0));
            int dl1 = pinwheel.AppendVertex(new Vector3d(-2, 0, 0));
            int dl2 = pinwheel.AppendVertex(new Vector3d(-2, -1, 0));
            pinwheel.AppendTriangle(dl1, dl2, dV); // starts at dl1->dl2 so loop_verts[0] = dl1 != dV
            int o = pinwheel.AppendVertex(Vector3d.Zero);
            int aV = pinwheel.AppendVertex(new Vector3d(0, 1, 0));
            int cV = pinwheel.AppendVertex(new Vector3d(0, -1, 0));
            pinwheel.AppendTriangle(o, aV, bV);
            pinwheel.AppendTriangle(o, cV, bV);
            pinwheel.AppendTriangle(o, cV, dV);
            pinwheel.AppendTriangle(o, aV, dV);
            int dropB = pinwheel.FindEdge(bl2, bV), dropD = pinwheel.FindEdge(dl2, dV);

            var blPin = new MeshBoundaryLoops(pinwheel, false) {
                EdgeFilterF = e => e != dropB && e != dropD
            };
            Assert.True(blPin.Compute());
            Assert.True(blPin.SawOpenSpans);

            blPin.EdgeFilterF = e => true;
            Assert.True(blPin.Compute());
            Assert.False(blPin.SawOpenSpans);
            Assert.Equal(3, blPin.Count);
            Assert.Empty(blPin.Spans);
            Assert.Equal(1, blPin.CompactionCount);

            // Reuse after a run with null_loop_count > 0 on a mesh with 0 unwound loops must have CompactionCount == 0 (kills M2c).
            blPin.Mesh = n45;
            blPin.EdgeFilterF = e => e != n45Drop;
            Assert.True(blPin.Compute());
            Assert.Equal(0, blPin.CompactionCount);
        }
    }
}
