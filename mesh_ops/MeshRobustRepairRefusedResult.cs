using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// The choice of <see cref="MeshRobustRepair.RecoverLostSurface"/> (#3248): the exact result that only the volume checks refused, or the result of the fallback
    /// (solidify, alpha wrap) that lost surface which can be seen from outside. The volume check judges by a winding number of an open input, which near a
    /// large opening says little; here the input's own surface judges. The exact result is taken if all of these hold:
    /// - the triangles of the input are consistently oriented: at most MaxInconsistentEdges of the edges with two triangles (vertices welded by equal position)
    ///   have both in the same direction. Elsewhere the exact result's solid, from the same orientations, is not to be trusted;
    /// - the fallback lost more than MarkShare of the visible surface: samples of the input's surface, uniform by area, visible if one of Directions rays from
    ///   it leaves the input; lost if farther than Tolerance times the diagonal from the result;
    /// - the exact result lost at least MinGain less of it, or at most MaxVisibleLoss and half as much, without more loss of the whole surface and with a volume agreement of at
    ///   least MinAgreement that is no lower than the fallback's (points in the box; those where the input's winding number is within 1/4 of 1/2 are left out);
    /// - it fills no hollow space that the fallback kept (FillsAHollow, and FillsAStoredHollow for a hollow whose wall has holes).
    /// The limits are those of the registered tests on random shapes and web models in #3248. Deterministic: fixed seeds, the parallel loop writes one flag per
    /// sample; a 2^k scaled input gives the same choice.
    /// </summary>
    internal static class MeshRobustRepairRefusedResult
    {
        internal const double MaxInconsistentEdges = 0.05, MarkShare = 0.01, Tolerance = 1e-3, MinGain = 0.3, MaxVisibleLoss = 0.02, MinAgreement = 0.95;
        internal const int SurfaceSamples = 8000, VolumeSamples = 100000, Directions = 64;

        /// <summary> what the choice was made from (tests, measurements); shares of the visible and of the whole surface, volume agreements </summary>
        internal struct Report
        {
            public bool Take;
            public double InconsistentEdges, VisibleLostFallback, VisibleLostExact, LostFallback, LostExact, AgreementFallback, AgreementExact;
            public bool FillsHollow;
        }

        /// <summary> is exact to be taken in place of fallback? input: the triangles as given. false also if cancelled </summary>
        internal static Report Choose(DMesh3 input, DMesh3 exact, DMesh3 fallback, Func<bool> cancel, bool parallel = true)
        {
            var r = new Report();
            r.InconsistentEdges = InconsistentEdgeShare(input);
            if (!(r.InconsistentEdges <= MaxInconsistentEdges))
                return r;
            DMesh3 given = outward(input);
            var givenTree = new DMeshAABBTree3(given, true);
            var trees = new DMeshAABBTree3[] { new DMeshAABBTree3(fallback, true), new DMeshAABBTree3(exact, true) };
            // (built here: the queries below run in parallel)
            givenTree.FastWindingNumber(Vector3d.Zero);
            foreach (DMeshAABBTree3 t in trees)
                t.FastWindingNumber(Vector3d.Zero);
            if (cancel != null && cancel())
                return r;

            double[] visibleLost, lost;
            if (surface_loss(given, givenTree, trees, parallel, out visibleLost, out lost) == false)
                return r;
            r.VisibleLostFallback = visibleLost[0]; r.VisibleLostExact = visibleLost[1];
            r.LostFallback = lost[0]; r.LostExact = lost[1];
            if (!(r.VisibleLostFallback > MarkShare) || (cancel != null && cancel()))
                return r;
            bool gain = r.VisibleLostFallback - r.VisibleLostExact >= MinGain;
            if (gain == false && !(r.VisibleLostExact <= MaxVisibleLoss && r.VisibleLostExact <= r.VisibleLostFallback / 2 && r.LostExact <= r.LostFallback))
                return r;
            double[] agreement = volume_agreement(given, givenTree, new DMesh3[] { fallback, exact }, trees, parallel);
            r.AgreementFallback = agreement[0]; r.AgreementExact = agreement[1];
            if (gain == false && !(r.AgreementExact >= r.AgreementFallback && r.AgreementExact >= MinAgreement))
                return r;
            r.FillsHollow = FillsAHollow(fallback, trees[0], trees[1]) || FillsAStoredHollow(given, givenTree, trees[0], trees[1]);
            r.Take = r.FillsHollow == false && (cancel == null || cancel() == false);
            return r;
        }

        /// <summary> share of the edges with two triangles (vertices welded by equal position) that both run through in the same direction; 0 without such an edge </summary>
        internal static double InconsistentEdgeShare(DMesh3 mesh)
        {
            var ids = new Dictionary<Vector3d, int>();
            Func<int, int> id = (v) => {
                // (+ 0.0: -0 and 0 are one position, also where their hash codes differ, net48)
                Vector3d p = mesh.GetVertex(v);
                p = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                int i;
                if (ids.TryGetValue(p, out i) == false)
                    ids[p] = i = ids.Count;
                return i;
            };
            var edges = new Dictionary<Index2i, Index2i>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                var w = new Index3i(id(tri.a), id(tri.b), id(tri.c));
                if (w.a == w.b || w.b == w.c || w.c == w.a)
                    continue;
                for (int j = 0; j < 3; ++j) {
                    int a = w[j], b = w[(j + 1) % 3];
                    var key = new Index2i(Math.Min(a, b), Math.Max(a, b));
                    Index2i n;
                    edges.TryGetValue(key, out n);
                    edges[key] = a < b ? new Index2i(n.a + 1, n.b) : new Index2i(n.a, n.b + 1);
                }
            }
            int two = 0, same = 0;
            foreach (Index2i n in edges.Values)
                if (n.a + n.b == 2) {
                    two++;
                    if (n.a != 1)
                        same++;
                }
            return two == 0 ? 0 : (double)same / two;
        }

        // the input, reversed as a whole if its volume (cones to its first vertex) is negative
        static DMesh3 outward(DMesh3 input)
        {
            Vector3d o = Vector3d.Zero;
            bool first = true;
            double volume = 0;
            foreach (int t in input.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                input.GetTriVertices(t, ref a, ref b, ref c);
                if (first) {
                    o = a;
                    first = false;
                }
                volume += (a - o).Dot((b - o).Cross(c - o));
            }
            var copy = new DMesh3(input);
            if (volume < 0)
                copy.ReverseOrientation();
            return copy;
        }

        static bool surface_loss(DMesh3 given, DMeshAABBTree3 givenTree, DMeshAABBTree3[] results, bool parallel, out double[] visibleLost, out double[] lost)
        {
            visibleLost = new double[2];
            lost = new double[2];
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            int[] ids = given.TriangleIndices().ToArray();
            var sums = new double[ids.Length];
            double area = 0;
            for (int i = 0; i < ids.Length; ++i)
                sums[i] = area += given.GetTriArea(ids[i]);
            if (!(area > 0 && area < double.PositiveInfinity))
                return false;
            var directions = new Vector3d[Directions];
            for (int i = 0; i < Directions; ++i) {
                double z = 1 - (2 * i + 1) / (double)Directions, rad = Math.Sqrt(1 - z * z), phi = i * 2.399963229728653 + 0.3;
                directions[i] = new Vector3d(rad * Math.Cos(phi), rad * Math.Sin(phi), z);
            }
            var rnd = new Random(1);
            var points = new Vector3d[SurfaceSamples];
            var normals = new Vector3d[SurfaceSamples];
            for (int i = 0; i < SurfaceSamples; ++i) {
                int k = Array.BinarySearch(sums, rnd.NextDouble() * area);
                k = Math.Min(k < 0 ? ~k : k, ids.Length - 1);
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                given.GetTriVertices(ids[k], ref a, ref b, ref c);
                double x = Math.Sqrt(rnd.NextDouble()), y = rnd.NextDouble();
                points[i] = (1 - x) * a + x * (1 - y) * b + x * y * c;
                normals[i] = MathUtil.Normal(ref a, ref b, ref c);
            }
            // bit 0: counted, 1: visible, 2 and 3: lost by the fallback, by the exact result
            var flags = new byte[SurfaceSamples];
            double limit = Tolerance * diagonal, lift = 1e-6 * diagonal;
            gParallel.BlockStartEnd(0, SurfaceSamples - 1, (start, end) => {
                for (int i = start; i <= end; ++i) {
                    if (normals[i] == Vector3d.Zero)
                        continue;
                    int f = 1;
                    foreach (Vector3d d in directions) {
                        double dn = d.Dot(normals[i]);
                        if (Math.Abs(dn) < 0.05)
                            continue;
                        if (givenTree.FindNearestHitTriangle(new Ray3d(points[i] + (dn > 0 ? lift : -lift) * normals[i], d)) == DMesh3.InvalidID) {
                            f |= 2;
                            break;
                        }
                    }
                    for (int j = 0; j < 2; ++j) {
                        double distSqr;
                        results[j].FindNearestTriangle(points[i], out distSqr);
                        if (Math.Sqrt(distSqr) > limit)
                            f |= 4 << j;
                    }
                    flags[i] = (byte)f;
                }
            }, 64, parallel == false);
            int all = 0, visible = 0;
            var lostAll = new int[2];
            var lostVisible = new int[2];
            foreach (byte f in flags) {
                all += f & 1;
                visible += (f >> 1) & 1;
                for (int j = 0; j < 2; ++j)
                    if ((f & (4 << j)) != 0) {
                        lostAll[j]++;
                        lostVisible[j] += (f >> 1) & 1;
                    }
            }
            for (int j = 0; j < 2; ++j) {
                lost[j] = (double)lostAll[j] / Math.Max(all, 1);
                visibleLost[j] = (double)lostVisible[j] / Math.Max(visible, 1);
            }
            return all > 0;
        }

        static double[] volume_agreement(DMesh3 given, DMeshAABBTree3 givenTree, DMesh3[] results, DMeshAABBTree3[] trees, bool parallel)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            foreach (DMesh3 m in results)
                box.Contain(MeshRepairMetrics.TriangleBounds(m));
            var rnd = new Random(1);
            var points = new Vector3d[VolumeSamples];
            for (int i = 0; i < VolumeSamples; ++i)
                points[i] = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
            // bit 0: decided, 1: in the input, 2 and 3: in the results
            var flags = new byte[VolumeSamples];
            gParallel.BlockStartEnd(0, VolumeSamples - 1, (start, end) => {
                for (int i = start; i <= end; ++i) {
                    double w = givenTree.FastWindingNumber(points[i]);
                    if (Math.Abs(w) > 0.25 && Math.Abs(w) < 0.75)
                        continue;
                    int f = w >= 0.75 ? 3 : 1;
                    for (int j = 0; j < 2; ++j)
                        if (trees[j].FastWindingNumber(points[i]) > 0.5)
                            f |= 4 << j;
                    flags[i] = (byte)f;
                }
            }, 256, parallel == false);
            var agreement = new double[2];
            for (int j = 0; j < 2; ++j) {
                int both = 0, any = 0;
                foreach (byte f in flags) {
                    bool a = (f & 2) != 0, b = (f & (4 << j)) != 0;
                    if (a && b) both++;
                    if (a || b) any++;
                }
                agreement[j] = (double)both / Math.Max(any, 1);
            }
            return agreement;
        }

        /// <summary>
        /// Does exact fill a hollow space that fallback kept? The hollow spaces of fallback, a clean closed mesh: its connected components of negative volume.
        /// Up to 32 points inside each, empty in fallback; filled if most of them are solid in exact. A hollow space in which 2048 points of its box find
        /// fewer than 4 such points is not judged
        /// </summary>
        internal static bool FillsAHollow(DMesh3 fallback, DMeshAABBTree3 fallbackTree, DMeshAABBTree3 exactTree)
        {
            var comps = new MeshConnectedComponents(fallback);
            comps.FindConnectedT();
            foreach (var comp in comps.Components) {
                Vector3d o = fallback.GetTriVertex(comp.Indices[0], 0);
                double volume = 0;
                foreach (int t in comp.Indices) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    fallback.GetTriVertices(t, ref a, ref b, ref c);
                    volume += (a - o).Dot((b - o).Cross(c - o));
                }
                if (!(volume < 0))
                    continue;
                var wall = new DMesh3();
                var map = new Dictionary<int, int>();
                Func<int, int> vertex = (v) => {
                    int m;
                    if (map.TryGetValue(v, out m) == false)
                        map[v] = m = wall.AppendVertex(fallback.GetVertex(v));
                    return m;
                };
                foreach (int t in comp.Indices) {
                    Index3i tri = fallback.GetTriangle(t);
                    wall.AppendTriangle(vertex(tri.a), vertex(tri.b), vertex(tri.c));
                }
                var wallTree = new DMeshAABBTree3(wall, true);
                AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(wall);
                var rnd = new Random(1);
                int inside = 0, filled = 0;
                for (int tries = 0; tries < 2048 && inside < 32; ++tries) {
                    Vector3d p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    if (!(wallTree.FastWindingNumber(p) < -0.5) || fallbackTree.FastWindingNumber(p) > 0.5)
                        continue;
                    inside++;
                    if (exactTree.FastWindingNumber(p) > 0.5)
                        filled++;
                }
                if (inside >= 4 && 2 * filled > inside)
                    return true;
            }
            return false;
        }

        // winding numbers up to which a point is outside and from which it is inside a part with holes (as MeshRepairMetrics.LosesAPartOrCavity)
        const double DecidedInside = 0.75;

        /// <summary>
        /// Does exact fill a hollow space that the input stores, a part inside the rest of the input and wound against it, where fallback left it empty? The wall
        /// may have holes, so that the hollow of fallback is no closed component of its own. Parts: connected with vertices welded by equal position. Up to 32
        /// points of 2048 in the part's box where the winding numbers of the part and of the rest are both decided to be inside and cancel each other (a part
        /// wound like the rest is a body, not a hollow);
        /// filled if most are empty in fallback and most of those are solid in exact. Parts with fewer than 4 such points are not judged, nor parts beyond the
        /// MaxParts largest
        /// </summary>
        internal static bool FillsAStoredHollow(DMesh3 given, DMeshAABBTree3 givenTree, DMeshAABBTree3 fallbackTree, DMeshAABBTree3 exactTree)
        {
            List<DMesh3> parts = WeldedParts(given);
            if (parts.Count < 2)
                return false;
            foreach (DMesh3 part in parts.OrderByDescending((m) => MeshRepairMetrics.TriangleBounds(m).DiagonalLength).Take(MaxParts)) {
                if (part.TriangleCount < 4)
                    continue;
                var own = new DMeshAABBTree3(part, true);
                AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(part);
                var rnd = new Random(1);
                int ownInside = 0, inside = 0, empty = 0, filled = 0;
                for (int tries = 0; tries < 2048 && ownInside < 32; ++tries) {
                    Vector3d p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    double w = own.FastWindingNumber(p), all = givenTree.FastWindingNumber(p);
                    if (Math.Abs(w) < DecidedInside)
                        continue;
                    ownInside++;
                    if (Math.Abs(all - w) < DecidedInside || Math.Abs(all) > 1 - DecidedInside)
                        continue;
                    inside++;
                    if (fallbackTree.FastWindingNumber(p) > 0.5)
                        continue;
                    empty++;
                    if (exactTree.FastWindingNumber(p) > 0.5)
                        filled++;
                }
                if (inside >= 4 && inside >= NestedShare * ownInside && 2 * empty > inside && 2 * filled > empty)
                    return true;
            }
            return false;
        }
        internal const int MaxParts = 1000;
        internal const double NestedShare = 0.9;

        // the connected parts of mesh with vertices welded by equal position, triangles that this collapses left out
        static List<DMesh3> WeldedParts(DMesh3 mesh)
        {
            var ids = new Dictionary<Vector3d, int>();
            var parent = new List<int>();
            Func<int, int> root = (i) => {
                while (parent[i] != i)
                    i = parent[i] = parent[parent[i]];
                return i;
            };
            Func<int, int> id = (v) => {
                Vector3d p = mesh.GetVertex(v);
                p = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                int i;
                if (ids.TryGetValue(p, out i) == false) {
                    ids[p] = i = ids.Count;
                    parent.Add(i);
                }
                return i;
            };
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                int a = root(id(tri.a)), b = root(id(tri.b));
                parent[Math.Max(a, b)] = Math.Min(a, b);
                a = Math.Min(a, b);
                b = root(id(tri.c));
                parent[Math.Max(a, b)] = Math.Min(a, b);
            }
            var parts = new Dictionary<int, DMesh3>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                if (mesh.GetTriArea(t) == 0)
                    continue;
                int k = root(id(tri.a));
                DMesh3 part;
                if (parts.TryGetValue(k, out part) == false)
                    parts[k] = part = new DMesh3();
                // (three vertices for each triangle: only its winding number is asked)
                part.AppendTriangle(part.AppendVertex(mesh.GetVertex(tri.a)), part.AppendVertex(mesh.GetVertex(tri.b)), part.AppendVertex(mesh.GetVertex(tri.c)));
            }
            return parts.OrderBy((kv) => kv.Key).Select((kv) => kv.Value).ToList();
        }
    }
}
