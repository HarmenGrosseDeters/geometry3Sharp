using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Adversarial inputs of the review of #3184 (long thin triangles in many orientations, exactly axis-aligned and tilted by tiny angles, offsets, extreme scales, sub-ulp
    /// slivers, non-finite vertices, rays through shared vertices and starting on the mesh, crossing tubes, ids with gaps, a coplanar fold with exact ties, parallel queries):
    /// the ray tree answers like a brute force search and like the plain tree, and the evidence sums of the solver are bit for bit those of the plain tree.
    /// </summary>
    public class OrientationRayTreeAdversarialTests
    {
        readonly ITestOutputHelper output;
        public OrientationRayTreeAdversarialTests(ITestOutputHelper o) { output = o; }

        static int Brute(DMesh3 mesh, int[] order, Ray3d ray)
        {
            Vector3d ld = ExactRayTriangle.LineDirection(ray.Origin, ray.Direction);
            double nearest = double.MaxValue; int best = -1;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            for (int pos = 0; pos < order.Length; ++pos) {
                mesh.GetTriVertices(order[pos], ref a, ref b, ref c);
                if (IntrRay3Triangle3.Intersects(ref ray, ref ld, ref a, ref b, ref c, out double t) && (t < nearest || (t == nearest && pos < best))) { nearest = t; best = pos; }
            }
            return best;
        }

        static Vector3d RandUnit(Random r)
        {
            while (true) {
                var v = new Vector3d(r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1);
                double l = v.Length; if (l > 0.1 && l < 1) return v / l;
            }
        }

        // long thin triangles: kind 0 random oblique, 1 exactly axis-aligned direction in an axis plane, 2 axis-aligned tilted by tiny angles
        static DMesh3 Soup(int seed, int n, double offset, double scale, bool coplanarCopies)
        {
            var r = new Random(seed);
            var m = new DMesh3(true, false, false, false);
            for (int i = 0; i < n; ++i) {
                int kind = i % 3;
                Vector3d ctr = new Vector3d(r.NextDouble() * 20 - 10, r.NextDouble() * 20 - 10, r.NextDouble() * 20 - 10);
                double len = 5 + 45 * r.NextDouble(), w = Math.Pow(10, -1 - 5 * r.NextDouble());
                Vector3d u, v;
                if (kind == 0) { u = RandUnit(r); v = u.Cross(RandUnit(r)).Normalized; }
                else {
                    int ax = r.Next(3), ax2 = (ax + 1 + r.Next(2)) % 3;
                    u = Vector3d.Zero; u[ax] = 1; v = Vector3d.Zero; v[ax2] = 1;
                    if (kind == 2) { double eps = Math.Pow(10, -4 - 8 * r.NextDouble()); u = new Vector3d(u.x + eps * r.NextDouble(), u.y + eps * r.NextDouble(), u.z + eps * r.NextDouble()).Normalized; v = (v - v.Dot(u) * u).Normalized; }
                }
                Vector3d a = ctr - 0.5 * len * u, b = ctr + 0.5 * len * u, c = ctr + (r.NextDouble() - 0.5) * len * u + w * v;
                Func<Vector3d, Vector3d> place = p => scale * p + new Vector3d(offset, offset * 0.5, -offset);
                int ia = m.AppendVertex(place(a)), ib = m.AppendVertex(place(b)), ic = m.AppendVertex(place(c));
                m.AppendTriangle(ia, ib, ic);
                if (coplanarCopies && i % 5 == 0) m.AppendTriangle(m.AppendVertex(place(a)), m.AppendVertex(place(b)), m.AppendVertex(place(c)));
            }
            return m;
        }

        // rays: interior, vertex, edge points, points on edges at fractions k/p (slab planes of a p-piece split), grazing in-plane rays, solver rays along +-normal
        static List<Ray3d> Rays(DMesh3 mesh, int seed, int count)
        {
            var r = new Random(seed);
            var rays = new List<Ray3d>();
            AxisAlignedBox3d box = mesh.CachedBounds;
            double dist = 2 * box.DiagonalLength;
            int[] tris = mesh.TriangleIndices().ToArray();
            for (int k = 0; k < count; ++k) {
                int t = tris[r.Next(tris.Length)];
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero; mesh.GetTriVertices(t, ref a, ref b, ref c);
                mesh.GetTriInfo(t, out Vector3d n, out double ar, out Vector3d ce);
                Vector3d target; Vector3d dir = RandUnit(r);
                int p = 2 + r.Next(23), kk = r.Next(p + 1);
                switch (k % 7) {
                    case 0: target = ce; break;
                    case 1: target = a; break;
                    case 2: {
                        // point at the slab plane of the longest axis
                        Vector3d mn = new Vector3d(Math.Min(a.x, Math.Min(b.x, c.x)), Math.Min(a.y, Math.Min(b.y, c.y)), Math.Min(a.z, Math.Min(b.z, c.z)));
                        Vector3d mx = new Vector3d(Math.Max(a.x, Math.Max(b.x, c.x)), Math.Max(a.y, Math.Max(b.y, c.y)), Math.Max(a.z, Math.Max(b.z, c.z)));
                        Vector3d ex = mx - mn; int ax = (ex.x >= ex.y && ex.x >= ex.z) ? 0 : (ex.y >= ex.z ? 1 : 2);
                        double pl = mn[ax] + ex[ax] * kk / p;
                        Vector3d u = a, v = (k % 2 == 0) ? b : c;
                        if (u[ax] == v[ax]) { target = a; break; }
                        double s = (pl - u[ax]) / (v[ax] - u[ax]); s = Math.Max(0, Math.Min(1, s));
                        target = u + s * (v - u); break;
                    }
                    case 3: target = a + (kk / (double)p) * (b - a); break;
                    case 4: {
                        // grazing: nearly in the triangle's plane
                        target = a + r.NextDouble() * (b - a) + r.NextDouble() * 0.5 * (c - a);
                        if (n.IsFinite && n.LengthSquared > 0.5) {
                            Vector3d inpl = (b - a).Normalized;
                            double g = Math.Pow(10, -1 - 11 * r.NextDouble());
                            dir = (inpl + g * n * (r.Next(2) == 0 ? 1 : -1)).Normalized;
                        }
                        break;
                    }
                    case 5: target = ce; if (n.IsFinite && n.LengthSquared > 0.5) dir = -n; break;
                    default: target = ce; if (n.IsFinite && n.LengthSquared > 0.5) dir = n; break;
                }
                if (!dir.IsNormalized) dir.Normalize();
                rays.Add(new Ray3d(target - dist * dir, dir));
            }
            return rays;
        }

        void Check(DMesh3 mesh, int seed, int count, string name, bool plainToo = true)
        {
            int[] order = mesh.TriangleIndices().ToArray();
            var tree = new OrientationRayTree(mesh, order);
            var plain = new DMeshAABBTree3(mesh, true);
            int hits = 0, badBrute = 0, badPlain = 0, plainVsBrute = 0;
            string first = null;
            foreach (Ray3d ray in Rays(mesh, seed, count)) {
                int q = tree.FindNearestHit(ray), e = Brute(mesh, order, ray);
                if (e >= 0) hits++;
                if (q != e) { badBrute++; if (first == null) first = $"brute {e} tree {q}"; }
                if (plainToo) {
                    int pl = plain.FindNearestHitTriangle(ray);
                    if (pl != (q < 0 ? -1 : order[q])) { badPlain++; if (first == null) first = $"plain {pl} tree {q}"; }
                    if (pl != (e < 0 ? -1 : order[e])) plainVsBrute++;
                }
            }
            output.WriteLine($"{name}: tris {mesh.TriangleCount} entries {tree.EntryCount} split {tree.SplitTriangles} rays {count} hits {hits} tree!=brute {badBrute} tree!=plain {badPlain} plain!=brute {plainVsBrute} {first}");
            Assert.True(badBrute == 0 && badPlain == 0, name + " " + first);
        }

        [Theory]
        [InlineData(0.0, 1.0)]
        [InlineData(1e6, 1.0)]
        [InlineData(1e12, 1.0)]
        public void LongThinSoup_TreeIsBruteAndPlain(double offset, double scale)
        {
            DMesh3 m = Soup(5, 400, offset * scale, scale, true);
            Check(m, 17, 3000, $"soup off={offset} s={scale}");
        }

        [Theory]
        [InlineData(0.0, 9.332636185032189e-302)]   // 2^-1000
        [InlineData(0.0, 3.0549363634996047e-151)]  // 2^-500
        [InlineData(0.0, 3.273390607896142e150)]    // 2^500
        [InlineData(0.0, 1e-160)]
        public void ExtremeScale_LongThinSoup(double offset, double scale)
        {
            DMesh3 m = Soup(5, 120, offset * scale, scale, true);
            Check(m, 17, 1000, $"soup off={offset} s={scale}");
        }

        [Fact]
        public void SubUlpThinAndNeedles_TreeIsBruteAndPlain()
        {
            var r = new Random(3);
            var m = new DMesh3(true, false, false, false);
            for (int i = 0; i < 600; ++i) {
                Vector3d u = RandUnit(r), ctr = new Vector3d(r.NextDouble() * 10, r.NextDouble() * 10, r.NextDouble() * 10);
                double len = 1 + 30 * r.NextDouble();
                Vector3d a = ctr - len * u, b = ctr + len * u, mid = 0.5 * (a + b) + (r.NextDouble() - 0.5) * len * u;
                Vector3d c = mid;
                int ax = r.Next(3);
                int ulps = 1 + r.Next(4);
                for (int j = 0; j < ulps; ++j) c[ax] = Math.BitIncrement(c[ax]);   // one to four ulps off the line
                if (i % 4 == 3) c = mid + 1e-11 * RandUnit(r);                     // needle, ratio > 2^31
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            }
            Check(m, 23, 4000, "subulp/needles");
        }

        static DMesh3 Solve(DMesh3 input, bool? split)
        {
            var work = new DMesh3(input);
            var o = new MeshRepairOrientation(work) { SplitLongTriangles = split };
            o.OrientComponents();
            o.SolveGlobalOrientation();
            return work;
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(1e6)]
        public void Solver_SoupComponents_OnOffAutoSame(double offset)
        {
            // many components (own trees), long thin oblique triangles, coplanar copies (ties), plus a few strips joined by edges
            DMesh3 m = Soup(9, 900, offset, 1.0, true);
            DMesh3 off = Solve(m, false), on = Solve(m, true), auto = Solve(m, null);
            int diffOn = 0, diffAuto = 0, changed = 0;
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                if (off.GetTriangle(t) != on.GetTriangle(t)) diffOn++;
                if (off.GetTriangle(t) != auto.GetTriangle(t)) diffAuto++;
                if (off.GetTriangle(t) != m.GetTriangle(t)) changed++;
            }
            output.WriteLine($"offset {offset}: changed {changed} diffOn {diffOn} diffAuto {diffAuto} worthwhile {OrientationRayTree.Worthwhile(m, m.TriangleIndices().ToList())}");
            Assert.Equal(0, diffOn); Assert.Equal(0, diffAuto);
        }
    
        static DMesh3 Tube(double radius, Vector3d axis, double angle, bool reversed, Vector3d offset, int around, int along)
        {
            var mesh = new DMesh3(true, false, false, false);
            Quaterniond rot = new Quaterniond(axis.Normalized, angle);
            Func<Vector3d, Vector3d> place = p => rot * p + offset;
            var ring = new int[along + 1][];
            for (int j = 0; j <= along; ++j) {
                ring[j] = new int[around];
                for (int i = 0; i < around; ++i) {
                    double a = 2 * Math.PI * (i + (j % 2) * 0.37) / around;
                    ring[j][i] = mesh.AppendVertex(place(new Vector3d(100.0 * j / along, radius * Math.Cos(a), radius * Math.Sin(a))));
                }
            }
            int c0 = mesh.AppendVertex(place(Vector3d.Zero)), c1 = mesh.AppendVertex(place(new Vector3d(100, 0, 0)));
            Action<int, int, int> add = (x, y, z) => { if (reversed) mesh.AppendTriangle(x, z, y); else mesh.AppendTriangle(x, y, z); };
            for (int j = 0; j < along; ++j)
                for (int i = 0; i < around; ++i) {
                    int i1 = (i + 1) % around;
                    add(ring[j][i], ring[j + 1][i], ring[j][i1]);
                    add(ring[j][i1], ring[j + 1][i], ring[j + 1][i1]);
                }
            for (int i = 0; i < around; ++i) {
                int i1 = (i + 1) % around;
                add(c0, ring[0][i], ring[0][i1]);
                add(c1, ring[along][i1], ring[along][i]);
            }
            return mesh;
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(1e6)]
        public void Solver_CrossingTubes_OnOffAutoSame(double offset)
        {
            // five crossing and nested tubes, mixed orientation, axes near and exactly on the coordinate axes, plus coplanar copies; one is a single component case too
            var r = new Random(41);
            var all = new DMesh3(true, false, false, false);
            Vector3d o = new Vector3d(offset, -offset, 0.5 * offset);
            var tubes = new[] {
                Tube(3, new Vector3d(1, 2, 3), 40, false, o, 48, 40),
                Tube(2, new Vector3d(1, 2, 3), 40, true, o + new Vector3d(0.1, 0.05, 0), 48, 40),
                Tube(1.5, new Vector3d(0, 0, 1), 90, false, o + new Vector3d(50, -40, 0), 40, 30),          // exactly axis aligned
                Tube(1.2, new Vector3d(1, 1e-9, 0), 0.001, true, o + new Vector3d(-20, 10, 5), 40, 30),     // near axis aligned
                Tube(2.5, new Vector3d(-3, 1, 1), 70, false, o + new Vector3d(30, 0, 20), 64, 50),
            };
            foreach (var t in tubes) MeshEditor.Append(all, t);
            int n = all.MaxTriangleID;
            for (int t = 0; t < n; t += 53) { Index3i tri = all.GetTriangle(t); all.AppendTriangle(all.AppendVertex(all.GetVertex(tri.a)), all.AppendVertex(all.GetVertex(tri.c)), all.AppendVertex(all.GetVertex(tri.b))); }
            foreach (var single in new[] { false, true }) {
                DMesh3 m = single ? tubes[4] : all;
                DMesh3 off = Solve(m, false), on = Solve(m, true), auto = Solve(m, null);
                int diffOn = 0, diffAuto = 0, changed = 0;
                for (int t = 0; t < m.MaxTriangleID; ++t) {
                    if (off.GetTriangle(t) != on.GetTriangle(t)) diffOn++;
                    if (off.GetTriangle(t) != auto.GetTriangle(t)) diffAuto++;
                    if (off.GetTriangle(t) != m.GetTriangle(t)) changed++;
                }
                output.WriteLine($"tubes offset {offset} single {single}: tris {m.TriangleCount} changed {changed} diffOn {diffOn} diffAuto {diffAuto}");
                Assert.Equal(0, diffOn); Assert.Equal(0, diffAuto);
            }
        }
    
        [Theory]
        [InlineData(1e9, false)]
        [InlineData(1e12, false)]
        [InlineData(1e12, true)]
        public void NonFiniteVertexFarFromOrigin_TreeIsPlainAndSolverSame(double offset, bool nan)
        {
            DMesh3 m = Tube(1, new Vector3d(1, 2, 3), 40, false, new Vector3d(offset, 0.5 * offset, 0), 60, 30);
            m.SetVertex(m.GetTriangle(7).a, nan ? new Vector3d(double.NaN, 0, 0) : new Vector3d(double.PositiveInfinity, 0, 0));
            int[] order = m.TriangleIndices().ToArray();
            var tree = new OrientationRayTree(m, order);
            var plain = new DMeshAABBTree3(m, true);
            int bad = 0, badB = 0, n = 0, hits = 0;
            foreach (int t in order) {
                m.GetTriInfo(t, out Vector3d nn, out double ar, out Vector3d ce);
                if (!nn.IsFinite || !ce.IsFinite) continue;
                double dist = 2 * 200.0;
                foreach (var d in new[] { nn, -nn }) {
                    var ray = new Ray3d(ce - dist * d, d);
                    int q = tree.FindNearestHit(ray), pl = plain.FindNearestHitTriangle(ray), b = Brute(m, order, ray);
                    n++; if (b >= 0) hits++;
                    if (pl != (q < 0 ? -1 : order[q])) bad++;
                    if (q != b) badB++;
                }
            }
            DMesh3 off = Solve(m, false), on = Solve(m, true);
            int diff = 0; for (int t = 0; t < m.MaxTriangleID; ++t) if (m.IsTriangle(t) && off.GetTriangle(t) != on.GetTriangle(t)) diff++;
            output.WriteLine($"nonfinite offset {offset} nan {nan}: rays {n} hits {hits} tree!=plain {bad} tree!=brute {badB} solver diff {diff} entries {tree.EntryCount}");
            Assert.Equal(0, bad); Assert.Equal(0, badB); Assert.Equal(0, diff);
        }

        [Fact]
        public void NonCompactIds_SingleComponent_SolverSame()
        {
            // ids with gaps: the position in the sorted order is not the id
            var m = new DMesh3(true, false, false, false);
            int g0 = m.AppendVertex(new Vector3d(500, 500, 500)), g1 = m.AppendVertex(new Vector3d(501, 500, 500)), g2 = m.AppendVertex(new Vector3d(500, 501, 500));
            int dummy = m.AppendTriangle(g0, g1, g2);
            DMesh3 tube = Tube(1, new Vector3d(1, 2, 3), 40, false, Vector3d.Zero, 60, 30);
            MeshEditor.Append(m, tube);
            m.RemoveTriangle(dummy, true, false);
            DMesh3 off = Solve(m, false), on = Solve(m, true), auto = Solve(m, null);
            int diff = 0, changed = 0;
            for (int t = 0; t < m.MaxTriangleID; ++t) if (m.IsTriangle(t)) { if (off.GetTriangle(t) != on.GetTriangle(t) || off.GetTriangle(t) != auto.GetTriangle(t)) diff++; if (off.GetTriangle(t) != m.GetTriangle(t)) changed++; }
            output.WriteLine($"noncompact: changed {changed} diff {diff}");
            Assert.True(changed > 0); Assert.Equal(0, diff);
        }

        [Fact]
        public void ConcurrentQueries_AreTheSerialAnswers()
        {
            DMesh3 m = Soup(5, 400, 0, 1, true);
            int[] order = m.TriangleIndices().ToArray();
            var tree = new OrientationRayTree(m, order);
            var rays = Rays(m, 99, 10000);
            var serial = rays.Select(r => tree.FindNearestHit(r)).ToArray();
            for (int rep = 0; rep < 3; ++rep) {
                var par = new int[rays.Count];
                System.Threading.Tasks.Parallel.For(0, rays.Count, new System.Threading.Tasks.ParallelOptions { MaxDegreeOfParallelism = 8 }, i => par[i] = tree.FindNearestHit(rays[i]));
                Assert.Equal(serial, par);
            }
        }

        [Fact]
        public void FarOutlier_DoesNotSpoilTheTree()
        {
            // one far triangle used to put all the others into a few Morton cells (248 s instead of 1 s at 1e12): the tests of the leaf entries per ray stay the same
            DMesh3 plain = Tube(1, new Vector3d(1, 2, 3), 40, false, Vector3d.Zero, 120, 120);
            long without = 0, with = 0;
            foreach (double far in new[] { 0.0, 1e9, 1e12 }) {
                DMesh3 m = new DMesh3(plain);
                if (far > 0) m.AppendTriangle(m.AppendVertex(new Vector3d(far, 0, 0)), m.AppendVertex(new Vector3d(far + 1, 0, 0)), m.AppendVertex(new Vector3d(far, 1, 0)));
                int[] order = m.TriangleIndices().ToArray();
                var tree = new OrientationRayTree(m, order);
                int n = 0;
                foreach (int t in order) {
                    if (t % 5 != 0 || t >= plain.MaxTriangleID) continue;
                    m.GetTriInfo(t, out Vector3d nn, out double ar, out Vector3d ce);
                    tree.FindNearestHit(new Ray3d(ce + 400 * nn, -nn)); n++;
                }
                long perRay = tree.LeafTests / n;
                if (far == 0) without = perRay; else with = Math.Max(with, perRay);
            }
            Assert.True(with <= 2 * without + 8, $"leaf tests per ray {with} with an outlier, {without} without");
        }

        [Fact]
        public void RaysStartingAtSharedVertices_TieAtZero_AreBrute()
        {
            DMesh3 m = Tube(1, new Vector3d(1, 2, 3), 40, false, Vector3d.Zero, 40, 15);
            int n0 = m.MaxTriangleID;
            for (int t = 0; t < n0; t += 7) { Index3i tri = m.GetTriangle(t); m.AppendTriangle(m.AppendVertex(m.GetVertex(tri.a)), m.AppendVertex(m.GetVertex(tri.b)), m.AppendVertex(m.GetVertex(tri.c))); }
            var r = new Random(5);
            int bad = 0, n = 0, hits = 0;
            foreach (bool rev in new[] { false, true }) {
                int[] order = m.TriangleIndices().ToArray();
                if (rev) order = order.Reverse().ToArray();
                var tree = new OrientationRayTree(m, order);
                foreach (int v in m.VertexIndices()) {
                    for (int k = 0; k < 2; ++k) {
                        var ray = new Ray3d(m.GetVertex(v), RandUnit(r));
                        int e = Brute(m, order, ray), q = tree.FindNearestHit(ray);
                        n++; if (e >= 0) hits++; if (e != q) bad++;
                    }
                }
            }
            output.WriteLine($"vertex-origin rays {n} hits {hits} bad {bad}");
            Assert.Equal(0, bad);
        }
    
        static double[] Evidence(DMesh3 input, bool? split)
        {
            var work = new DMesh3(input);
            var o = new MeshRepairOrientation(work) { SplitLongTriangles = split };
            o.OrientComponents();
            o.ComputeStatistics();
            return o.ComponentEvidenceForTests().SelectMany(e => e).ToArray();
        }

        // open rotated tube, a coplanar flap F over the boundary strip triangle T, F appended first (lowest id) and inconsistent with T (own patch, last in the component's order)
        static DMesh3 FoldFixture(bool extraComponent)
        {
            int around = 60, along = 30;
            var mesh = new DMesh3(true, false, false, false);
            Quaterniond rot = new Quaterniond(new Vector3d(1, 2, 3).Normalized, 40.0);
            var ring = new int[along + 1][];
            for (int j = 0; j <= along; ++j) {
                ring[j] = new int[around];
                for (int i = 0; i < around; ++i) {
                    double a = 2 * Math.PI * (i + (j % 2) * 0.37) / around;
                    ring[j][i] = mesh.AppendVertex(rot * new Vector3d(100.0 * j / along, Math.Cos(a), Math.Sin(a)));
                }
            }
            // T = (ring0[0], ring1[0], ring0[1]); F = (ring0[1], ring0[0], s), s beyond ring1[0] from the edge midpoint
            Vector3d p0 = mesh.GetVertex(ring[0][0]), p1 = mesh.GetVertex(ring[0][1]), r = mesh.GetVertex(ring[1][0]);
            Vector3d mid = 0.5 * (p0 + p1);
            int sv = mesh.AppendVertex(mid + 1.25 * (r - mid));
            int F = mesh.AppendTriangle(ring[0][1], ring[0][0], sv);
            Assert.True(F >= 0);
            for (int j = 0; j < along; ++j)
                for (int i = 0; i < around; ++i) {
                    int i1 = (i + 1) % around;
                    mesh.AppendTriangle(ring[j][i], ring[j + 1][i], ring[j][i1]);
                    mesh.AppendTriangle(ring[j][i1], ring[j + 1][i], ring[j + 1][i1]);
                }
            if (extraComponent) {
                Vector3d cc = rot * new Vector3d(50, 0, 0); int a0 = mesh.AppendVertex(cc), a1 = mesh.AppendVertex(cc + new Vector3d(0.1, 0, 0)), a2 = mesh.AppendVertex(cc + new Vector3d(0, 0.1, 0)), a3 = mesh.AppendVertex(cc + new Vector3d(0, 0, 0.1));   // inside the bounds: the same far points
                mesh.AppendTriangle(a0, a2, a1); mesh.AppendTriangle(a0, a1, a3); mesh.AppendTriangle(a0, a3, a2); mesh.AppendTriangle(a1, a2, a3);
            }
            return mesh;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FoldTie_EvidenceIsBitIdentical(bool extraComponent)
        {
            DMesh3 m = FoldFixture(extraComponent);
            double[] off = Evidence(m, false), on = Evidence(m, true), auto = Evidence(m, null);
            output.WriteLine($"fold extra={extraComponent}: off [{string.Join(", ", off.Select(x => x.ToString("R")))}] on [{string.Join(", ", on.Select(x => x.ToString("R")))}]");
            Assert.Equal(off, on); Assert.Equal(off, auto);
        }
    }
}
