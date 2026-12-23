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
                for (int j = 0; j < ulps; ++j) c[ax] = BitIncrement(c[ax]);   // one to four ulps off the line
                if (i % 4 == 3) c = mid + 1e-11 * RandUnit(r);                     // needle, ratio > 2^31
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            }
            Check(m, 23, 4000, "subulp/needles");
        }

        static double BitIncrement(double x)     // (Math.BitIncrement is not in .NET Framework 4.8)
        {
            if (x == 0) return double.Epsilon;
            long b = BitConverter.DoubleToInt64Bits(x);
            return BitConverter.Int64BitsToDouble(x > 0 ? b + 1 : b - 1);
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
                var tree = new OrientationRayTree(m, order) { CountLeafTests = true };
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
                if (rev) order = Enumerable.Reverse(order).ToArray();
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

        // a long sliver A whose ray hits it near a corner of one of its pieces, with a computed parameter below the entry of the piece's box, and a triangle B
        // across the ray between the two parameters: B is behind A by the computed parameters, although A's box starts behind B
        [Theory]
        [InlineData(4e6, 0.02, 1e6)]
        [InlineData(4e6, 0.06, 1e6)]
        [InlineData(4e4, 3e-4, 1e4)]
        public void SliverWhoseComputedParameterIsBeforeItsBox_IsBruteAndPlain(double dist, double w, double len)
        {
            var r = new Random(1);
            int cases = 0;
            for (int it = 0; it < 60000; ++it) {
                Vector3d u = RandUnit(r); if (Math.Min(Math.Abs(u.x), Math.Min(Math.Abs(u.y), Math.Abs(u.z))) < 0.3) continue;
                Vector3d v = u.Cross(RandUnit(r)).Normalized;
                Vector3d a = RandUnit(r) * 10, b = a + len * u, c = a + (0.2 + 0.6 * r.NextDouble()) * len * u + w * v;
                Vector3d p = a + (1 + r.Next(23)) / 24.0 * len * u + (r.NextDouble() * 0.2 * w) * v, d = RandUnit(r);
                d.Normalize(); if (!d.IsNormalized) continue;
                var ray = new Ray3d(p - dist * d, d);
                if (!IntrRay3Triangle3.Intersects(ref ray, ref a, ref b, ref c, out double ta)) continue;
                var one = new DMesh3(true, false, false, false);
                one.AppendTriangle(one.AppendVertex(a), one.AppendVertex(b), one.AppendVertex(c));
                double gap = new OrientationRayTree(one, new[] { 0 }, true).EntryParameter(0, ray) - ta;
                if (!(gap > 2e-6)) continue;
                cases++;
                Vector3d m = ray.PointAt(ta + 0.3 * (gap - 1e-6)), e = d.Cross(RandUnit(r)).Normalized, f = d.Cross(e);
                var mesh = new DMesh3(true, false, false, false);
                mesh.AppendTriangle(mesh.AppendVertex(m - 0.01 * len * e), mesh.AppendVertex(m + 3 * len * e + 3 * len * f), mesh.AppendVertex(m + 3 * len * e - 3 * len * f));
                mesh.AppendTriangle(mesh.AppendVertex(a), mesh.AppendVertex(b), mesh.AppendVertex(c));
                int[] order = { 0, 1 };
                int hit = new OrientationRayTree(mesh, order).FindNearestHit(ray);
                Assert.Equal(Brute(mesh, order, ray), hit);
                Assert.Equal(new DMeshAABBTree3(mesh, true).FindNearestHitTriangle(ray), hit);
            }
            output.WriteLine("cases " + cases);
            Assert.True(cases >= 10, "cases " + cases);
        }

        // the query's limit covers that bound: a hit whose exact parameter t is behind the limit has a computed parameter behind the nearest one, for every nearest and reach q
        [Fact]
        public void SkipLimit_CoversTheErrorOfTheComputedParameter()
        {
            const double B = 1.0 / (1 << 23);
            double[] values = { 0, 1e-300, 1e-9, 1e-3, 1, 7, 1e4, 1e12, 1e150, 1e300 };
            foreach (double nearest in values)
                foreach (double q in values) {
                    double t = OrientationRayTree.SkipLimit(nearest, q);
                    Assert.True(t - B * (Math.Sqrt(3) * q + t) >= nearest * (1 - 1e-15), $"nearest {nearest} q {q} limit {t}");
                    Assert.True(t <= nearest + 3 * B * (q + nearest) + double.Epsilon, "the limit is much larger than needed");
                }
            // (a finite limit, whatever overflows: the entry of a box that is missed is infinite)
            Assert.Equal(double.MaxValue, OrientationRayTree.SkipLimit(double.MaxValue, 1));
            Assert.Equal(double.MaxValue, OrientationRayTree.SkipLimit(1, double.PositiveInfinity));
        }

        // and q is not less than the distance to any vertex, in any coordinate, from an origin inside, beside and far from the mesh
        [Fact]
        public void Reach_IsTheLargestCoordinateDistance()
        {
            DMesh3 m = Soup(3, 60, 5, 1, false);
            var tree = new OrientationRayTree(m, m.TriangleIndices().ToArray());
            var r = new Random(9);
            for (int i = 0; i < 200; ++i) {
                Vector3d o = RandUnit(r) * Math.Pow(10, r.Next(4));
                double q = 0;
                foreach (Vector3d p in m.Vertices()) for (int k = 0; k < 3; ++k) q = Math.Max(q, Math.Abs(p[k] - o[k]));
                Assert.InRange(tree.Reach(o), q, q * (1 + 1e-9));
            }
        }

        // the bound the query's margin is derived from (IntrRay3Triangle3, #1705), against the exact parameter: the computed parameter of a unit ray is within
        // 2^-23 (sqrt(3) q + t) of it, q the largest coordinate distance of the origin to the triangle
        [Fact]
        public void ComputedRayParameter_IsWithinTheBoundOfTheMargin()
        {
            var r = new Random(7);
            int hits = 0; double worst = 0;
            for (int it = 0; it < 60000; ++it) {
                double len = Math.Pow(10, 6 * r.NextDouble()), w = len * Math.Pow(10, -1 - 8 * r.NextDouble()), dist = len * Math.Pow(10, 3 * r.NextDouble() - 1);
                Vector3d u = RandUnit(r), v = u.Cross(RandUnit(r)).Normalized;
                Vector3d a = RandUnit(r) * len * r.NextDouble(), b = a + len * u, c = a + r.NextDouble() * len * u + w * v;
                Vector3d d = it % 3 == 0 ? RandUnit(r) : (RandUnit(r).Cross(u.Cross(v)) + Math.Pow(10, -8 * r.NextDouble()) * u.Cross(v));
                d.Normalize(); if (!d.IsNormalized) continue;
                Vector3d target = a + 0.5 * r.NextDouble() * (b - a) + 0.4 * r.NextDouble() * (c - a);
                var ray = new Ray3d(target - dist * d, d);
                if (!IntrRay3Triangle3.Intersects(ref ray, ref a, ref b, ref c, out double t)) continue;
                hits++;
                double exact = ExactParameter(ray, a, b, c);
                double q = 0;
                foreach (Vector3d x in new[] { a, b, c }) for (int k = 0; k < 3; ++k) q = Math.Max(q, Math.Abs(x[k] - ray.Origin[k]));
                worst = Math.Max(worst, Math.Abs(t - exact) / ((Math.Sqrt(3) * q + exact) / (1 << 23)));
            }
            output.WriteLine($"hits {hits} worst {worst}");
            Assert.True(hits > 5000 && worst > 1e-6 && worst <= 1, $"hits {hits} worst {worst}");
        }

        // (V0 - O) . N / (D . N) in rationals: the doubles are integers times a power of two
        static double ExactParameter(Ray3d ray, Vector3d a, Vector3d b, Vector3d c)
        {
            const int Shift = 200;      // (all coordinates here are multiples of 2^-200)
            System.Numerics.BigInteger I(double x) { var f = new BigFraction(x, Shift); return f.Value; }
            System.Numerics.BigInteger[] V(Vector3d p) => new[] { I(p.x), I(p.y), I(p.z) };
            System.Numerics.BigInteger[] o = V(ray.Origin), d = V(ray.Direction), v0 = V(a), v1 = V(b), v2 = V(c);
            System.Numerics.BigInteger[] Sub(System.Numerics.BigInteger[] x, System.Numerics.BigInteger[] y) => new[] { x[0] - y[0], x[1] - y[1], x[2] - y[2] };
            System.Numerics.BigInteger Dot(System.Numerics.BigInteger[] x, System.Numerics.BigInteger[] y) => x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
            var e1 = Sub(v1, v0); var e2 = Sub(v2, v0);
            var n = new[] { e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0] };
            System.Numerics.BigInteger num = Dot(Sub(v0, o), n), den = Dot(d, n);
            // (the quotient with 100 bits after the point)
            return (double)((num << 100) / den) / Math.Pow(2, 100);
        }

        readonly struct BigFraction
        {
            public readonly System.Numerics.BigInteger Value;
            public BigFraction(double x, int shift)
            {
                long bits = BitConverter.DoubleToInt64Bits(x);
                int exp = (int)((bits >> 52) & 0x7FF); long man = bits & 0xFFFFFFFFFFFFFL;
                if (exp == 0) exp = 1; else man |= 1L << 52;
                int s = exp - 1075 + shift;
                System.Numerics.BigInteger v = man;
                if (s < 0 && !((v >> -s) << -s == v)) throw new InvalidOperationException("below the grid");
                v = s >= 0 ? v << s : v >> -s;
                Value = bits < 0 ? -v : v;
            }
        }

        // the solver on the mesh that showed it (review of #3184): two hits a computed parameter apart, forced and (with a strip of long triangles) by the automatic rule
        [Theory]
        [InlineData(0, true)]
        [InlineData(220, true)]
        [InlineData(220, false)]
        public void Solver_SliverBeforeItsBox_SameEvidence(int strip, bool force)
        {
            var m = new DMesh3(false, false, false, false);
            foreach (Vector3d p in new[] { new Vector3d(1.8205214706873103, -2.6471182903691193, 9.469871505546406), new Vector3d(425230.80255795177, 462178.8313756968, 778192.3492599755),
                new Vector3d(159610.137387814, 173475.64724531327, 292097.8440713013), new Vector3d(250668.84561345653, 243711.31016627833, 310245.23021655425),
                new Vector3d(201326.1908505683, 605154.9381313324, 680277.3993916274), new Vector3d(504775.6336891154, 191034.13628243963, 760417.2591182664) }) m.AppendVertex(p);
            m.AppendTriangle(3, 4, 5); m.AppendTriangle(0, 1, 2); m.AppendTriangle(4, 3, 0); m.AppendTriangle(3, 2, 0);
            Vector3d o = ((m.GetVertex(4) + m.GetVertex(5)) * 0.5 - m.GetVertex(3)).Normalized;
            int p0 = 4, p1 = 5;
            for (int i = 1; i <= strip / 2; ++i) {
                int q0 = m.AppendVertex(m.GetVertex(4) - 1e-2 * i * o), q1 = m.AppendVertex(m.GetVertex(5) - 1e-2 * i * o);
                m.AppendTriangle(p1, p0, q0); m.AppendTriangle(p1, q0, q1); p0 = q0; p1 = q1;
            }
            var evidence = new double[2][]; var result = new DMesh3[2];
            for (int j = 0; j < 2; ++j) {
                result[j] = new DMesh3(m);
                var x = new MeshRepairOrientation(result[j]) { SplitLongTriangles = j == 0 ? false : force ? true : (bool?)null };
                x.OrientComponents(); x.SolveGlobalOrientation();
                evidence[j] = x.ComponentEvidenceForTests().SelectMany(z => z).ToArray();
                Assert.Equal(j, x.rayTreeComponents);
            }
            Assert.Equal(evidence[0], evidence[1]);
            foreach (int t in m.TriangleIndices()) Assert.Equal(result[0].GetTriangle(t), result[1].GetTriangle(t));
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+OrientationRayTreeAdversarialTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class OrientationRayTreeAdversarialTests
            {
                // coordinates near the limits of the doubles: sums of box faces and extents overflow
                [Theory]
                [InlineData(0)]
                [InlineData(1)]
                [InlineData(2)]
                [InlineData(3)]
                public void HugeCoordinates_TheBuildEnds_AndTheHitsAreThePlainTrees(int kind)
                {
                    var m = new DMesh3(true, false, false, false); var r = new Random(2);
                    void Add(Vector3d a, Vector3d b, Vector3d c) { m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c)); }
                    for (int i = 0; i < 300; ++i) { Vector3d a = RandUnit(r) * 10, u = RandUnit(r); Add(a, a + 20 * u, a + 10 * u + 1e-3 * u.Cross(RandUnit(r))); }
                    if (kind == 0) Add(new Vector3d(-1e308, 0, 0), new Vector3d(1e308, 0, 0), new Vector3d(0, 1, 0));
                    if (kind == 1) foreach (double x in new[] { -1.5e308, 1.5e308 }) Add(new Vector3d(x, 0, 0), new Vector3d(x, 1, 0), new Vector3d(x, 0, 1));
                    if (kind == 2) Add(new Vector3d(-1e300, 0, 0), new Vector3d(1e300, 0, 0), new Vector3d(0, 1, 0));
                    if (kind == 3) for (int i = 0; i < 9; ++i) Add(new Vector3d(1.7e308, i, 0), new Vector3d(1.79e308, i, 0), new Vector3d(1.7e308, i, 1));
                    int[] order = m.TriangleIndices().ToArray();
                    var build = System.Threading.Tasks.Task.Run(() => new OrientationRayTree(m, order));
                    Assert.True(build.Wait(20000), "the build does not end");
                    var plain = new DMeshAABBTree3(m, true);
                    int hits = 0;
                    for (int i = 0; i < 300; ++i) {
                        m.GetTriInfo(i, out Vector3d n, out _, out Vector3d c); n.Normalize();
                        var ray = new Ray3d(c - 100 * n, n);
                        int hit = build.Result.FindNearestHit(ray);
                        Assert.Equal(plain.FindNearestHitTriangle(ray), hit);
                        if (hit >= 0) hits++;
                    }
                    Assert.True(hits > 250);
                }
            }
        }

        // the smallest triangles that are split (below about 2^-268 their computed area is 0): the boxes of the slabs still cover them
        [Theory]
        [InlineData(0)]
        [InlineData(-262)]
        public void TinyLongTriangles_EntryBoxesCoverThem(int exponent)
        {
            var r = new Random(4); double s = Math.Pow(2, exponent);
            var m = new DMesh3(true, false, false, false);
            for (int i = 0; i < 50; ++i) {
                Vector3d u = RandUnit(r), v = u.Cross(RandUnit(r)).Normalized, a = RandUnit(r);
                m.AppendTriangle(m.AppendVertex(s * a), m.AppendVertex(s * (a + 20 * u)), m.AppendVertex(s * (a + 10 * u + 0.05 * v)));
            }
            int[] order = m.TriangleIndices().ToArray();
            var tree = new OrientationRayTree(m, order, true);
            Assert.True(tree.SplitTriangles > 0, "nothing is split at this scale");
            foreach (int t in order) {
                Vector3d a = Vector3d.Zero, b = a, c = a; m.GetTriVertices(t, ref a, ref b, ref c);
                for (int k = 0; k <= 200; ++k) {
                    double f = k / 200.0;
                    Assert.True(tree.EntryBoxesContain(t, a + f * (b - a)) && tree.EntryBoxesContain(t, a + f * (c - a)) && tree.EntryBoxesContain(t, b + f * (c - b)));
                }
            }
        }

        // an eighth of what is left (the least the midpoint may leave) at 2^-i, or mirrored at -2^-i: a chain of midpoint splits as long as it can be, so
        // the depth is bounded only by the switch to median splits; the query's stack holds one node per level
        [Theory]
        [InlineData(1)]
        [InlineData(-1)]
        public void ChainOfUnevenSplits_DepthIsBounded(int side)
        {
            var m = new DMesh3(true, false, false, false);
            int left = 60000;
            for (int i = 0; left > 0; ++i) {
                int n = Math.Min(left, left / 8 + 1); left -= n;
                double x = side * Math.Pow(2, -i), s = 1e-3 * Math.Abs(x);
                for (int k = 0; k < n; ++k) m.AppendTriangle(m.AppendVertex(new Vector3d(x - s, -s, 0)), m.AppendVertex(new Vector3d(x + s, -s, 0)), m.AppendVertex(new Vector3d(x, s, 0)));
            }
            int[] order = m.TriangleIndices().ToArray();
            var tree = new OrientationRayTree(m, order);
            output.WriteLine($"depth {tree.Depth} entries {tree.EntryCount}");
            Assert.InRange(tree.Depth, 49, 48 + 10);
            foreach (int t in new[] { 0, 9000, 30000, 59000 }) {
                Vector3d c = m.GetTriCentroid(t);
                var ray = new Ray3d(new Vector3d(c.x, c.y, 1), -Vector3d.AxisZ);
                Assert.Equal(Brute(m, order, ray), tree.FindNearestHit(ray));
            }
        }

        // centres one unit in the last place apart: the midpoint is one of them and leaves nothing on a side
        [Fact]
        public void AdjacentCentres_NoEmptyLeaves()
        {
            var m = new DMesh3(true, false, false, false);
            for (int g = 0; g < 500; ++g)
                for (int j = 0; j < 5; ++j) {
                    double lo = 1024 + 0.25 * g, hi = lo + 0.25;
                    if (j == 4) { lo += Math.Pow(2, -42); hi += Math.Pow(2, -42); }
                    m.AppendTriangle(m.AppendVertex(new Vector3d(lo, 0, 0)), m.AppendVertex(new Vector3d(hi, 0, 0)), m.AppendVertex(new Vector3d(lo, 0.25, 0)));
                }
            int[] order = m.TriangleIndices().ToArray();
            var tree = new OrientationRayTree(m, order);
            Assert.Equal(0, tree.EmptyLeaves());
            foreach (int t in order) {
                var ray = new Ray3d(m.GetTriCentroid(t) + 100 * Vector3d.AxisZ, -Vector3d.AxisZ);
                Assert.Equal(Brute(m, order, ray), tree.FindNearestHit(ray));
            }
        }
    }
}
