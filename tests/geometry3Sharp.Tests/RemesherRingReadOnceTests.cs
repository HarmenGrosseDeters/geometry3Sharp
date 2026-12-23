using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The collapse tests of the remesher read the triangles around the edge once (Remesher.collapse_creates_flat) and answer without a square root or without the quadratic
    /// ring test where the answer is clear. They must give exactly the answers of the plain tests, for every edge
    /// </summary>
    public class RemesherRingReadOnceTests
    {
        class Probe : Remesher
        {
            public Probe(DMesh3 m) : base(m) { MinTriangleQuality = 0.2; }
            public bool Flips(int a, int b, ref Vector3d p, Index2i t)
            {
                return collapse_creates_flip_or_invalid(a, b, ref p, t.a, t.b) || collapse_creates_flip_or_invalid(b, a, ref p, t.a, t.b);
            }
        }

        // the plain test, as it was: a triangle that has an area loses it
        static bool Flat(DMesh3 m, int a, int b, Vector3d p, Index2i et)
        {
            foreach (int tid in m.VtxTrianglesItr(a).Concat(m.VtxTrianglesItr(b))) {
                if (tid == et.a || tid == et.b) continue;
                Index3i t = m.GetTriangle(tid);
                Vector3d x = m.GetVertex(t.a), y = m.GetVertex(t.b), z = m.GetVertex(t.c);
                if (MeshRefinerBase.TriangleQuality(ref x, ref y, ref z) < 1e-6) continue;
                if (t.a == a || t.a == b) x = p;
                if (t.b == a || t.b == b) y = p;
                if (t.c == a || t.c == b) z = p;
                if (MeshRefinerBase.TriangleQuality(ref x, ref y, ref z) < 1e-6) return true;
            }
            return false;
        }

        static Vector3d Unit(Vector3d n) { double s = n.MaxAbs; return s > 0 ? n / s : n; }

        // the plain test, as it was: a triangle of v turns by more than 20 degrees
        static bool Turns(DMesh3 m, int v, int other, Vector3d p)
        {
            foreach (int tid in m.VtxTrianglesItr(v)) {
                Index3i t = m.GetTriangle(tid);
                if (t.a == other || t.b == other || t.c == other) continue;
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c), before = Unit((b - a).Cross(c - a));
                if (t.a == v) a = p; else if (t.b == v) b = p; else c = p;
                Vector3d after = Unit((b - a).Cross(c - a));
                if (before.Dot(after) < 0.93969262078590838 * before.Length * after.Length) return true;
            }
            return false;
        }

        static DMesh3 Shape(string name, Random rng)
        {
            DMesh3 m;
            double noise = 0;
            switch (name) {
                case "sphere": m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh(); break;
                case "rough sphere": m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh(); noise = 0.08; break;
                case "crumpled sphere": m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh(); noise = 0.3; break;
                default: m = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, name == "plate" ? 0.02 : 0.6)), EdgeVertices = 7, NoSharedVertices = false }.Generate().MakeDMesh(); break;
            }
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) + noise * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
            return m;
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1e-60)]         // (squares of squares leave the range of a double)
        [InlineData(1e-90)]         // (the normals are scaled)
        [InlineData(1e90)]
        [InlineData(3e-40)]       // (the product of two squared normals has only a few digits)
        [InlineData(5e-40)]
        public void SameAnswersAsThePlainTests(double scale)
        {
            var rng = new Random(5);
            var yes = new int[4];
            int all = 0, cone = 0;
            foreach (string name in new[] { "sphere", "rough sphere", "crumpled sphere", "box", "plate" }) {
                DMesh3 m = Shape(name, rng);
                MeshTransforms.Scale(m, scale);
                Probe read = new Probe(m), plain = new Probe(m);
                foreach (int eid in m.EdgeIndices()) {
                    Index2i ev = m.GetEdgeV(eid), et = m.GetEdgeT(eid);
                    Vector3d a = m.GetVertex(ev.a), b = m.GetVertex(ev.b);
                    // the ends, the middle, a point beside the edge, and one on the line of an opposite edge (flat)
                    Vector3d beside = 0.5 * (a + b) + 0.4 * a.Distance(b) * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                    int far = m.VtxTrianglesItr(ev.a).First(t => t != et.a && t != et.b);
                    Index3i ft = m.GetTriangle(far);
                    Vector3d onLine = ft.a == ev.a ? 0.5 * (m.GetVertex(ft.b) + m.GetVertex(ft.c)) : ft.b == ev.a ? 0.5 * (m.GetVertex(ft.a) + m.GetVertex(ft.c)) : 0.5 * (m.GetVertex(ft.a) + m.GetVertex(ft.b));
                    foreach (Vector3d q in new[] { a, b, 0.5 * (a + b), beside, onLine }) {
                        Vector3d p = q;
                        all++;
                        string where = $"{name} edge {eid}";
                        bool turns = Turns(m, ev.a, ev.b, p), flat = Flat(m, ev.a, ev.b, p, et);
                        Assert.True(turns == read.collapse_turns_triangle(ev.a, ev.b, ref p), where);
                        Assert.True(flat == read.collapse_creates_flat(ev.a, ev.b, ref p, et.a, et.b), where);
                        if (turns) yes[0]++;
                        if (flat) { yes[1]++; continue; }        // (the tests after it do not run then)
                        bool flips = plain.Flips(ev.a, ev.b, ref p, et), ring = plain.collapse_turns_from_ring(ev.a, ev.b, ref p, et.a, et.b);
                        Assert.True(flips == read.collapse_flips_in_ring(ev.a, ev.b, ref p, et.a, et.b), where);
                        if (read.ring_stays_in_cone(et.a, et.b)) {
                            cone++;
                            Assert.False(ring, where);
                        }
                        Assert.True(ring == read.collapse_turns_from_ring(ev.a, ev.b, ref p, et.a, et.b, true), where);
                        if (flips) yes[2]++;
                        if (ring) yes[3]++;
                    }
                }
            }
            // (at 1e-90 the length of every normal rounds to 0, so no triangle has an area that it could lose)
            Assert.True(all > 8000 && yes.Where((n, k) => k != 1 || scale != 1e-90).All(n => n > 100 && n < all - 100), $"{all}: {string.Join(" ", yes)}");
            if (scale == 1) Assert.True(cone > 1000 && cone < all - 1000, $"{cone} of {all}");
        }

        class TurnProbe : Remesher
        {
            DMesh3 before;
            public int Collapses, Turned;
            public TurnProbe(DMesh3 m) : base(m)
            {
                before = new DMesh3(m);
                EnableSplits = EnableFlips = EnableSmoothing = false;
            }
            protected override void OnEdgeCollapse(int edgeID, int va, int vb, DMesh3.EdgeCollapseInfo info)
            {
                Collapses++;
                foreach (int t in mesh.VtxTrianglesItr(va)) {
                    Vector3d o = Normal(before, t), n = Normal(mesh, t);
                    if (o.Dot(n) < (0.93969262078590838 - 1e-9) * o.Length * n.Length) { Turned++; break; }
                }
                before = new DMesh3(mesh);
            }
            static Vector3d Normal(DMesh3 m, int t)
            {
                Vector3d a = m.GetTriVertex(t, 0);
                return (m.GetTriVertex(t, 1) - a).Cross(m.GetTriVertex(t, 2) - a);
            }
        }

        // a vertex on a knife edge stays and the one beside it goes: that is another collapse than the one that was tested first, so it needs its own test
        [Fact]
        public void TheOtherDirectionAtAKnifeEdge_IsTestedToo()
        {
            int collapses = 0;
            for (int seed = 0; seed < 20; ++seed) {
                var rng = new Random(seed);
                DMesh3 m = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.8, 0.02)), EdgeVertices = 7, NoSharedVertices = false }.Generate().MakeDMesh();
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    // (a wedge: its thin side is a knife edge)
                    m.SetVertex(v, new Vector3d(p.x, p.y, p.z * (1.01 - p.x) * 8) + 0.03 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, 0.3 * rng.NextDouble()));
                }
                var r = new TurnProbe(m) { KeepNarrowGaps = true };
                r.SetTargetEdgeLength(0.5);
                for (int k = 0; k < 3; ++k)
                    r.BasicRemeshPass();
                collapses += r.Collapses;
                Assert.True(r.Turned == 0, $"seed {seed}: {r.Turned} of {r.Collapses}");
            }
            Assert.True(collapses > 100, collapses.ToString());
        }

        // a third triangle on both ends of the edge (the collapse is not allowed) is seen from the ring as well
        [Theory]
        [InlineData(0)]
        [InlineData(-0.5)]          // (a turn of 120 degrees is allowed, so the triangle without an area does not count as a flip)
        public void TriangleWithBothEnds_IsRefused(double tolerance)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 3 }.Generate().MakeDMesh();
            Probe r = new Probe(m) { EdgeFlipTolerance = tolerance }, plain = new Probe(m) { EdgeFlipTolerance = tolerance };
            foreach (int eid in m.EdgeIndices()) {
                Index2i ev = m.GetEdgeV(eid), et = m.GetEdgeT(eid);
                Vector3d p = 0.5 * (m.GetVertex(ev.a) + m.GetVertex(ev.b));
                // (only one of the two triangles is named: the other one is such a triangle)
                var one = new Index2i(et.a, DMesh3.InvalidID);
                r.collapse_creates_flat(ev.a, ev.b, ref p, one.a, one.b);
                Assert.True(r.collapse_flips_in_ring(ev.a, ev.b, ref p, one.a, one.b));
                Assert.True(plain.Flips(ev.a, ev.b, ref p, one));
            }
        }
    }
}
