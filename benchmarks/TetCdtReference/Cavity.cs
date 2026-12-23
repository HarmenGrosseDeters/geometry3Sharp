using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace TetCdtReference
{
    public enum CMutant { None, NoRemove, OneSide, WrongOrient, DropCell, KeepLid, PresentByTriangles, DropInterior, NoConflictCells }

    /// <summary>Milestone 3 of step 1 (pre-registration: issue 2736, "Step 1, milestone 3"): facet recovery by the cavity route. Starting from the Delaunay
    /// tetrahedralization of the segment-recovered points (Dt3, four far points as vertices), every input triangle that is not a face of the tetrahedralization is
    /// recovered by (1) an exact 2D Delaunay triangulation of the points in the triangle (Bowyer-Watson in the plane; its boundary edges are the sub-segments, which are
    /// edges of the tetrahedralization), (2) removing the tetrahedra whose interior meets the triangle (vertices strictly on both sides of its plane and a section that overlaps the
    /// triangle in positive area; since the triangle's boundary sub-segments are edges, the union of their sections is the triangle), (3) filling the upper and the lower part
    /// of the cavity by exact gift-wrapping from the triangle's 2D triangulation and the cavity boundary (new tetrahedron on a front face with the vertex whose circumsphere
    /// holds no other candidate). No Steiner points are added: when a side cannot be filled the facet is reported in `Failed` (the reason is in FailReasons; some of them mean the route would need a Steiner point, others a defect of the construction).
    /// Checks: every cell positive, the cell volumes add up exactly to the volume of the far tetrahedron, every face is shared by two cells except the far hull, every input
    /// segment sub-segment is an edge, every input triangle is covered by faces. Papers only (Diazzi et al. 2023; Si and Gaertner not read); not their implicit-point
    /// construction.</summary>
    public static class Cavity
    {
        public static CMutant Mutation = CMutant.None;

        public sealed class Result
        {
            public List<Pt> Points;               // Dt3 numbering: 0..3 far points, then the input and Steiner points
            public List<int[]> Cells;             // positively oriented
            public List<int> Failed = new List<int>();   // input triangles that could not be recovered (the reason is in FailReasons: not only "needs a Steiner point")
            public List<string> FailReasons = new List<string>();
            public int Recovered, Present;        // recovered by cavity filling / already present
        }

        /// <summary>Per input triangle (indices into the input list `pts`, which may contain Steiner points after Recovery) recover the facets in the tetrahedralization of pts.</summary>
        public static Result Run(IList<Pt> pts, IList<(int a, int b, int c)> tris, IList<(int u, int v)> segs)
        {
            var dt = new Dt3(pts);
            var res = new Result { Points = dt.Points.ToList(), Cells = dt.Cells.Select(c => (int[])c.Clone()).ToList() };
            for (int t = 0; t < tris.Count; t++)
            {
                if (System.Diagnostics.Stopwatch.GetTimestamp() > Recovery.Deadline) throw new DeadlineExceeded("cavity stage");
                Recovery.StageCounter = t;
                var f = Facets.MakeFacet(pts, tris[t]);
                LastWhy = ""; if (!RecoverFacet(res, f, pts)) { res.Failed.Add(t); res.FailReasons.Add(LastWhy); }
            }
            return res;
        }

        public static bool Trace;
        /// <summary>Test switch: the 2D triangulation treats a point exactly on a circumcircle as inside (another equally Delaunay tie-break).</summary>
        public static bool TwoDNonStrict;
        public static string LastWhy = "";
        static bool Why(string s) { LastWhy = s; if (Trace) Console.WriteLine("cavity: " + s); return false; }

        static bool PresentByArea(HashSet<(int, int, int)> faces, List<Pt> P, List<int> mem, Pt a, Pt b, Pt c)
        {
            var m = new HashSet<int>(mem); var sum = (BigInteger.Zero, BigInteger.One);
            foreach (var k in faces)
                if (m.Contains(k.Item1) && m.Contains(k.Item2) && m.Contains(k.Item3))
                { var d = Facets.AreaOf(P[k.Item1], P[k.Item2], P[k.Item3], a, b, c); sum = AddFrac(sum, d); }
            return Cmp(sum, Facets.AreaOf(a, b, c, a, b, c)) == 0;
        }

        static int Side(List<Pt> P, Pt a, Pt b, Pt c, int v) { return Pt.Orient(a, b, c, P[v]); }

        static bool RecoverFacet(Result res, Facets.Facet f, IList<Pt> inputPts)
        {
            var P = res.Points; int off = 4;
            Pt a = P[f.A + off], b = P[f.B + off], c = P[f.C + off];
            var mem = Enumerable.Range(0, P.Count).Where(i => i >= off && Facets.Locate(P, a, b, c, f.E, P[i]) > 0).ToList();
            // already present: the faces of the tetrahedralization inside the facet cover its area exactly (the tie-break of the 3D tetrahedralization may use the other diagonal than the 2D triangulation)
            var faces = FaceSet(res.Cells);
            if (PresentByArea(faces, P, mem, a, b, c) && Mutation != CMutant.PresentByTriangles) { res.Present++; return true; }
            var tri2 = Triangulate2D(P, mem, f, a, b, c);
            if (tri2 == null) return Why("2D triangulation failed");
            // cells crossed by the facet
            var crossed = new List<int>();
            for (int ci = 0; ci < res.Cells.Count; ci++) if (Crosses(P, res.Cells[ci], f, a, b, c) && Mutation != CMutant.NoRemove) crossed.Add(ci);
            // N1: a face in the facet's plane that is not a triangle of the 2D triangulation (the 3D tie-break chose the other diagonal of a cocircular quad) conflicts with the lid: its two cells join the cavity
            if (Mutation != CMutant.NoConflictCells)
            {
                var lidKeys = new HashSet<(int, int, int)>(tri2.Select(t => Key(t.Item1, t.Item2, t.Item3)));
                var mset = new HashSet<int>(mem);
                var conflict = new HashSet<(int, int, int)>(faces.Where(k => mset.Contains(k.Item1) && mset.Contains(k.Item2) && mset.Contains(k.Item3) && !lidKeys.Contains(k)));
                if (conflict.Count > 0)
                    for (int ci = 0; ci < res.Cells.Count; ci++)
                        if (!crossed.Contains(ci) && CellFaces(res.Cells[ci]).Any(fc => conflict.Contains(Key(fc.Item1, fc.Item2, fc.Item3)))) crossed.Add(ci);
            }
            if (crossed.Count == 0) return Why("no crossed cell");
            var removed = new HashSet<int>(crossed);
            // boundary faces of the cavity, oriented into the cavity (the fourth vertex of the removed cell is on the positive side)
            var count = new Dictionary<(int, int, int), int>();
            foreach (int ci in removed) foreach (var fc in CellFaces(res.Cells[ci])) { var k = Key(fc.Item1, fc.Item2, fc.Item3); count.TryGetValue(k, out int n); count[k] = n + 1; }
            var up = new List<(int, int, int)>(); var down = new List<(int, int, int)>();
            foreach (int ci in removed)
                foreach (var fc in CellFaces(res.Cells[ci]))
                {
                    if (count[Key(fc.Item1, fc.Item2, fc.Item3)] != 1) continue;
                    int s = 0;
                    foreach (int v in new[] { fc.Item1, fc.Item2, fc.Item3 }) { int sv = Side(P, a, b, c, v); if (sv != 0) { if (s != 0 && s != sv) return Why("boundary face crossing the plane"); s = sv; } }
                    if (s == 0) return Why("boundary face inside the plane");
                    (s > 0 ? up : down).Add(fc);
                }
            // the triangle's 2D triangulation is the lid of both parts: upper part sees it with its normal pointing up, lower part with its normal pointing down
            var upFront = new List<(int, int, int)>(up); var downFront = new List<(int, int, int)>(down);
            foreach (var t in tri2)
            {
                var (x, y, z) = t;
                // a triangle of the facet that is already a face of the tetrahedralization lies between two retained cells (a cell with a face in the plane is not crossed): not part of the cavity
                if (faces.Contains(Key(x, y, z)) && Mutation != CMutant.KeepLid) continue;
                // orientation of (x,y,z) with respect to the facet plane: positive side is where Orient(x,y,z,q) > 0; pick the sign from a point of the upper boundary
                int signUp = SignOfUp(P, x, y, z, up, a, b, c);
                if (signUp > 0) { upFront.Add((x, y, z)); downFront.Add((x, z, y)); } else { upFront.Add((x, z, y)); downFront.Add((x, y, z)); }
            }
            if (Mutation == CMutant.OneSide) downFront.Clear();
            // vertices that lie strictly inside the cavity (every cell around them is removed) are not on any boundary face: they must become vertices of the filling, so they are candidates of their side
            var retained = new HashSet<int>(); for (int i = 0; i < res.Cells.Count; i++) if (!removed.Contains(i)) foreach (int v in res.Cells[i]) retained.Add(v);
            var onFront = new HashSet<int>(upFront.Concat(downFront).SelectMany(t => new[] { t.Item1, t.Item2, t.Item3 }));
            var extraUp = new List<int>(); var extraDown = new List<int>();
            foreach (int ci in removed) foreach (int v in res.Cells[ci])
                if (v >= off && !retained.Contains(v) && !onFront.Contains(v) && !extraUp.Contains(v) && !extraDown.Contains(v) && Mutation != CMutant.DropInterior)
                { int sv = Side(P, a, b, c, v); if (sv > 0) extraUp.Add(v); else if (sv < 0) extraDown.Add(v); else return Why("a vertex in the facet plane inside the cavity"); }
            var newCells = new List<int[]>();
            if (!Fill(P, upFront, newCells, extraUp)) return Why("upper fill: " + LastWhy);
            if (!Fill(P, downFront, newCells, extraDown)) return Why("lower fill: " + LastWhy);
            // volume of the cavity equals the volume of the new cells
            if (Cmp(Volume(P, removed.Select(i => res.Cells[i])), Volume(P, newCells)) != 0 && Mutation != CMutant.OneSide) return Why("volume mismatch");
            var keep = new List<int[]>();
            for (int i = 0; i < res.Cells.Count; i++) if (!removed.Contains(i)) keep.Add(res.Cells[i]);
            keep.AddRange(newCells);
            res.Cells.Clear(); res.Cells.AddRange(keep);
            res.Recovered++;
            return true;
        }

        // orientation sign of (x,y,z) so that the upper side (the side of the upper boundary vertices) is the positive one
        static int SignOfUp(List<Pt> P, int x, int y, int z, List<(int, int, int)> up, Pt a, Pt b, Pt c)
        {
            foreach (var (p, q, r) in up)
                foreach (int v in new[] { p, q, r })
                    if (Side(P, a, b, c, v) > 0) return Pt.Orient(P[x], P[y], P[z], P[v]);
            return 0;
        }

        static bool Crosses(List<Pt> P, int[] cell, Facets.Facet f, Pt a, Pt b, Pt c)
        {
            var s = cell.Select(v => Side(P, a, b, c, v)).ToArray();
            if (!(s.Any(x => x > 0) && s.Any(x => x < 0))) return false;
            var poly = new List<Pt>();
            for (int i = 0; i < 4; i++) if (s[i] == 0) poly.Add(P[cell[i]]);
            for (int i = 0; i < 4; i++)
                for (int j = i + 1; j < 4; j++)
                    if (s[i] * s[j] < 0)
                    {
                        var (nu, du) = Delta(P[cell[i]], a, b, c); var (nv, dv) = Delta(P[cell[j]], a, b, c);
                        BigInteger num = nu * dv, den = nu * dv - nv * du;
                        poly.Add(Pt.Lerp(P[cell[i]], P[cell[j]], num, den));
                    }
            poly = poly.Distinct().ToList();
            if (poly.Count < 3) return false;
            return Overlaps(poly, new List<Pt> { a, b, c }, f.E);
        }

        // signed plane distance of p to the plane (a,b,c) as a fraction (numerator sign agrees with Orient)
        static (BigInteger, BigInteger) Delta(Pt p, Pt a, Pt b, Pt c)
        {
            var raw = Pt.Det(new BigInteger[,] { { a.X, a.Y, a.Z, a.W }, { b.X, b.Y, b.Z, b.W }, { c.X, c.Y, c.Z, c.W }, { p.X, p.Y, p.Z, p.W } });
            int s = Pt.Orient(a, b, c, p);
            return (BigInteger.Abs(raw) * s, a.W * b.W * c.W * p.W);
        }

        /// <summary>Do two convex planar point sets (given by their vertices, in the plane with off-plane point e) overlap in positive area? Candidate separating lines: through any two vertices of either set.</summary>
        static bool Overlaps(List<Pt> p, List<Pt> q, Pt e)
        {
            if (Collinear(p) || Collinear(q)) return false;
            foreach (var set in new[] { p, q })
                for (int i = 0; i < set.Count; i++)
                    for (int j = i + 1; j < set.Count; j++)
                    {
                        int minP = 1, maxP = -1, minQ = 1, maxQ = -1;
                        foreach (var x in p) { int s = Pt.Orient(set[i], set[j], e, x); minP = Math.Min(minP, s); maxP = Math.Max(maxP, s); }
                        foreach (var x in q) { int s = Pt.Orient(set[i], set[j], e, x); minQ = Math.Min(minQ, s); maxQ = Math.Max(maxQ, s); }
                        if ((maxP <= 0 && minQ >= 0) || (minP >= 0 && maxQ <= 0)) return false;   // separated, touching allowed
                    }
            return true;
        }
        static bool Collinear(List<Pt> s)
        {
            for (int i = 2; i < s.Count; i++)
            {
                var (x1, y1, z1, d1) = Sub(s[0], s[1]); var (x2, y2, z2, d2) = Sub(s[0], s[i]);
                BigInteger[] u = { x1 * d2, y1 * d2, z1 * d2 }, v = { x2 * d1, y2 * d1, z2 * d1 };
                if (!(u[1] * v[2] - u[2] * v[1]).IsZero || !(u[2] * v[0] - u[0] * v[2]).IsZero || !(u[0] * v[1] - u[1] * v[0]).IsZero) return false;
            }
            return true;
        }
        static (BigInteger, BigInteger, BigInteger, BigInteger) Sub(Pt a, Pt b) { return (b.X * a.W - a.X * b.W, b.Y * a.W - a.Y * b.W, b.Z * a.W - a.Z * b.W, a.W * b.W); }

        /// <summary>Gift-wrapping with a visibility test. Front faces are oriented into the region to fill. For a front face the candidates are the vertices of the front on its inner side, in the order
        /// of the Delaunay criterion (v before w when w is not inside the sphere of v); the first candidate whose new tetrahedron is valid is taken. Valid: no other front vertex in the closed
        /// tetrahedron, none of its three new faces meets a front face except along the glued faces (strict piercing of a triangle by an edge, a vertex inside a triangle, coplanar overlap are all
        /// rejected; a front face of the same triangle with the same orientation is glued, with the opposite orientation is an overlap). The test is conservative (it may refuse a valid
        /// tetrahedron, never accepts by itself the final result): the result is accepted only after the global exact checks of `Verify` (positive cells, exact volume, every face in two cells).
        /// Deviation from the registration: the choice among candidates is "Delaunay-most among the valid ones", not the unconstrained Delaunay vertex.</summary>
        static bool Fill(List<Pt> P, List<(int, int, int)> front0, List<int[]> outCells, List<int> extra)
        {
            int firstNew = outCells.Count;
            var front = new Dictionary<(int, int, int), (int, int, int)>();
            foreach (var fc in front0) { var k = Key(fc.Item1, fc.Item2, fc.Item3); if (front.ContainsKey(k)) front.Remove(k); else front[k] = fc; }
            var verts = new SortedSet<int>(front.Values.SelectMany(t => new[] { t.Item1, t.Item2, t.Item3 }));
            foreach (int v in extra) verts.Add(v);
            if (Trace) Console.WriteLine("fill start, front " + string.Join(" ", front.Values));
            int guard = 0;
            while (front.Count > 0)
            {
                if (++guard > 400) return Why("fill: guard");
                var key = front.Keys.OrderBy(k => k).First(); var (x, y, z) = front[key];
                var cand = verts.Where(v => v != x && v != y && v != z && Pt.Orient(P[x], P[y], P[z], P[v]) > 0).ToList();
                cand.Sort((v, w) => { if (v == w) return 0; int s = Pt.InSphere(P[x], P[y], P[z], P[v], P[w]); return s > 0 ? 1 : s < 0 ? -1 : v.CompareTo(w); });
                bool placed = false;
                foreach (int best in cand)
                {
                    var cell = new[] { x, y, z, best };
                    if (!ValidCell(P, cell, front, verts)) continue;
                    var inward = CellFaces(cell).Skip(1).ToList();
                    if (Trace) Console.WriteLine("place cell " + string.Join(",", cell));
                    outCells.Add(Mutation == CMutant.WrongOrient ? new[] { x, z, y, best } : cell);
                    front.Remove(key);
                    foreach (var nf in inward)
                    {
                        var k = Key(nf.Item1, nf.Item2, nf.Item3);
                        if (front.ContainsKey(k)) front.Remove(k); else front[k] = (nf.Item1, nf.Item3, nf.Item2);
                    }
                    placed = true; break;
                }
                if (!placed && Trace) Console.WriteLine("front: " + string.Join(" ", front.Values) + " verts " + string.Join(",", verts.Select(v => v + "=" + P[v])));
                if (!placed) return Why("fill: no valid candidate for face " + x + "," + y + "," + z + " (front " + front.Count + ", " + cand.Count + " candidates)");
            }
            if (Mutation == CMutant.DropCell && outCells.Count > 0) outCells.RemoveAt(outCells.Count - 1);
            var used = new HashSet<int>(outCells.Skip(firstNew).SelectMany(cl => cl));
            foreach (int v in extra) if (!used.Contains(v)) return Why("fill: an interior vertex was not used");
            return true;
        }

        static bool ValidCell(List<Pt> P, int[] cell, Dictionary<(int, int, int), (int, int, int)> front, IEnumerable<int> verts)
        {
            // no other front vertex in the closed cell
            foreach (int w in verts)
            {
                if (cell.Contains(w)) continue;
                bool inside = true;
                foreach (var fc in CellFaces(cell)) if (Pt.Orient(P[fc.Item1], P[fc.Item2], P[fc.Item3], P[w]) < 0) { inside = false; break; }
                if (inside) return Why("valid: front vertex " + w + " inside cell " + string.Join(",", cell));
            }
            // the three new faces against the front faces
            var inward = CellFaces(cell).Skip(1).ToList();
            foreach (var nf in inward)
            {
                var k = Key(nf.Item1, nf.Item2, nf.Item3);
                if (front.TryGetValue(k, out var old)) { if (!SameCycle(old, nf)) return Why("valid: opposite face " + k); continue; }
                foreach (var of in front.Values)
                    if (FacesConflict(P, nf, of, cell)) return Why("valid: new face " + k + " conflicts with front face " + of + " (cell " + string.Join(",", cell) + ")");
            }
            return true;
        }

        /// <summary>Do two triangles meet other than in shared vertices and shared edges? Strict edge-through-triangle piercing, a non-shared vertex in the closed other triangle, coplanar positive overlap.</summary>
        static bool FacesConflict(List<Pt> P, (int, int, int) f, (int, int, int) g, int[] cell)
        {
            int[] fv = { f.Item1, f.Item2, f.Item3 }, gv = { g.Item1, g.Item2, g.Item3 };
            if (EdgePierces(P, fv, gv) || EdgePierces(P, gv, fv)) return true;
            foreach (int v in fv) if (!gv.Contains(v) && VertexInTriangle(P, v, gv)) return true;
            foreach (int v in gv) if (!fv.Contains(v) && VertexInTriangle(P, v, fv)) return true;
            // coplanar triangles: positive-area overlap
            if (Pt.Orient(P[gv[0]], P[gv[1]], P[gv[2]], P[fv[0]]) == 0 && Pt.Orient(P[gv[0]], P[gv[1]], P[gv[2]], P[fv[1]]) == 0 && Pt.Orient(P[gv[0]], P[gv[1]], P[gv[2]], P[fv[2]]) == 0)
            {
                int off = cell.First(v => Pt.Orient(P[gv[0]], P[gv[1]], P[gv[2]], P[v]) != 0);
                if (Overlaps(fv.Select(v => P[v]).ToList(), gv.Select(v => P[v]).ToList(), P[off])) return true;
            }
            return false;
        }
        static bool VertexInTriangle(List<Pt> P, int v, int[] t)
        {
            if (Pt.Orient(P[t[0]], P[t[1]], P[t[2]], P[v]) != 0) return false;
            Pt a = P[t[0]], b = P[t[1]], c = P[t[2]];
            // an off-plane point for the in-plane edge tests: a + (b-a) x (c-a) in rational form
            var e = OffPlane(a, b, c);
            return Facets.Locate(P, a, b, c, e, P[v]) > 0;
        }
        static Pt OffPlane(Pt a, Pt b, Pt c)
        {
            var (ux, uy, uz, d1) = Sub(a, b); var (vx, vy, vz, d2) = Sub(a, c);
            BigInteger[] u = { ux * d2, uy * d2, uz * d2 }, v = { vx * d1, vy * d1, vz * d1 };
            BigInteger nx = u[1] * v[2] - u[2] * v[1], ny = u[2] * v[0] - u[0] * v[2], nz = u[0] * v[1] - u[1] * v[0];
            // a + n scaled: homogeneous (a.X * 1 + nx * a.W / ... ) any non-zero multiple of n works
            return new Pt(a.X + nx * a.W, a.Y + ny * a.W, a.Z + nz * a.W, a.W);
        }
        /// <summary>Does an edge of triangle f cross the interior or boundary of triangle g strictly (its endpoints strictly on both sides of g's plane)?</summary>
        static bool EdgePierces(List<Pt> P, int[] f, int[] g)
        {
            for (int i = 0; i < 3; i++)
            {
                int u = f[i], w = f[(i + 1) % 3];
                int su = Pt.Orient(P[g[0]], P[g[1]], P[g[2]], P[u]), sw = Pt.Orient(P[g[0]], P[g[1]], P[g[2]], P[w]);
                if (su * sw >= 0) continue;
                var (nu, du) = Delta(P[u], P[g[0]], P[g[1]], P[g[2]]); var (nv, dv) = Delta(P[w], P[g[0]], P[g[1]], P[g[2]]);
                var x = Pt.Lerp(P[u], P[w], nu * dv, nu * dv - nv * du);
                var e = OffPlane(P[g[0]], P[g[1]], P[g[2]]);
                if (Facets.Locate(P, P[g[0]], P[g[1]], P[g[2]], e, x) > 0) return true;
            }
            return false;
        }

        static bool SameCycle((int, int, int) p, (int, int, int) q)
        {
            return (p.Item1 == q.Item1 && p.Item2 == q.Item2 && p.Item3 == q.Item3) || (p.Item1 == q.Item2 && p.Item2 == q.Item3 && p.Item3 == q.Item1) || (p.Item1 == q.Item3 && p.Item2 == q.Item1 && p.Item3 == q.Item2);
        }

        /// <summary>Checks of the cavity route result (exact): all cells positive, cell volumes add up to the far tetrahedron, every face shared by two cells except the four far faces,
        /// every input segment sub-segment an edge, every input triangle covered by faces (area).</summary>
        public static List<string> Verify(IList<Pt> inputPts, IList<(int a, int b, int c)> tris, IList<List<int>> chains, Result r)
        {
            var bad = new List<string>(); var P = r.Points;
            if (System.Diagnostics.Stopwatch.GetTimestamp() > Recovery.Deadline) throw new DeadlineExceeded("verification");
            foreach (var cell in r.Cells) if (Pt.Orient(P[cell[0]], P[cell[1]], P[cell[2]], P[cell[3]]) <= 0) { bad.Add("a cell is not positive"); break; }
            var far = Volume(P, new[] { new[] { 0, 1, 2, 3 } }.Where(cl => Pt.Orient(P[0], P[1], P[2], P[3]) > 0));
            if (Pt.Orient(P[0], P[1], P[2], P[3]) < 0) far = Volume(P, new[] { new[] { 0, 2, 1, 3 } });
            if (Cmp(Volume(P, r.Cells), far) != 0) bad.Add("the cell volumes do not add up to the far tetrahedron");
            var cnt = new Dictionary<(int, int, int), int>();
            foreach (var cell in r.Cells) foreach (var fc in CellFaces(cell)) { var k = Key(fc.Item1, fc.Item2, fc.Item3); cnt.TryGetValue(k, out int n); cnt[k] = n + 1; }
            foreach (var kv in cnt) { bool farFace = kv.Key.Item1 < 4 && kv.Key.Item2 < 4 && kv.Key.Item3 < 4; if (kv.Value != (farFace ? 1 : 2)) { bad.Add("a face is in " + kv.Value + " cells"); break; } }
            var usedV = new HashSet<int>(r.Cells.SelectMany(cl => cl));
            for (int i = 4; i < P.Count; i++) if (!usedV.Contains(i)) { bad.Add("point " + i + " is not a vertex of any cell"); break; }
            var edges = new HashSet<(int, int)>();
            foreach (var cell in r.Cells) for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) edges.Add(cell[i] < cell[j] ? (cell[i], cell[j]) : (cell[j], cell[i]));
            foreach (var ch in chains) for (int k = 0; k + 1 < ch.Count; k++) { int u = ch[k] + 4, v = ch[k + 1] + 4; if (!edges.Contains(u < v ? (u, v) : (v, u))) bad.Add("a sub-segment is not an edge"); }
            var fs = FaceSet(r.Cells);   // once for all triangles (the cells do not change)
            for (int t = 0; t < tris.Count; t++)
            {
                if ((t & 7) == 0 && System.Diagnostics.Stopwatch.GetTimestamp() > Recovery.Deadline) throw new DeadlineExceeded("verification");
                Recovery.StageCounter = t;
                var f = Facets.MakeFacet(inputPts, tris[t]);
                var q = P; Pt a = q[f.A + 4], b = q[f.B + 4], cc = q[f.C + 4];
                var mem = Enumerable.Range(4, q.Count - 4).Where(i => Facets.Locate(q, a, b, cc, f.E, q[i]) > 0).ToHashSet();
                var areas = new List<(BigInteger, BigInteger)>();
                foreach (var k in fs) if (mem.Contains(k.Item1) && mem.Contains(k.Item2) && mem.Contains(k.Item3)) areas.Add(Facets.AreaOf(q[k.Item1], q[k.Item2], q[k.Item3], a, b, cc));
                var sum = SumTree(areas);
                var tot = Facets.AreaOf(a, b, cc, a, b, cc);
                if (Cmp(sum, tot) != 0) bad.Add("triangle " + t + " is not covered by faces");
            }
            return bad;
        }

        /// <summary>6 times the volume of the cells that do not use a far point (the volume inside the hull of the input points), exact.</summary>
        public static (BigInteger, BigInteger) InteriorVolume6(Result r) { return Volume(r.Points, r.Cells.Where(cl => cl.All(v => v >= 4))); }

        static (int, int, int) Key(int a, int b, int c)
        {
            if (a > b) (a, b) = (b, a); if (b > c) (b, c) = (c, b); if (a > b) (a, b) = (b, a);
            return (a, b, c);
        }
        static HashSet<(int, int, int)> FaceSet(List<int[]> cells)
        {
            var s = new HashSet<(int, int, int)>();
            foreach (var c in cells) foreach (var fc in CellFaces(c)) s.Add(Key(fc.Item1, fc.Item2, fc.Item3));
            return s;
        }
        /// <summary>The four faces of a positive cell, each oriented so that the fourth vertex is on its positive side (inward orientation).</summary>
        static IEnumerable<(int, int, int)> CellFaces(int[] c)
        {
            // for a positive cell (a,b,c,d): (a,b,c) has d on the positive side; the others by even permutations of the cell
            yield return (c[0], c[1], c[2]);
            yield return (c[0], c[3], c[1]);
            yield return (c[0], c[2], c[3]);
            yield return (c[1], c[3], c[2]);
        }

        static (BigInteger, BigInteger) Volume(List<Pt> P, IEnumerable<int[]> cells)
        {
            var terms = new List<(BigInteger, BigInteger)>();
            foreach (var c in cells) terms.Add(Delta(P[c[3]], P[c[0]], P[c[1]], P[c[2]]));   // 6 * volume as a fraction (sign of Orient)
            return SumTree(terms);
        }
        /// <summary>Exact sum of two fractions, reduced: unreduced sums over tens of thousands of cells made the denominators grow in bit length with every cell, so the sum (and the verification) costs quadratic time.</summary>
        public static (BigInteger, BigInteger) AddFracForTest((BigInteger, BigInteger) a, (BigInteger, BigInteger) b) { return AddFrac(a, b); }
        static (BigInteger, BigInteger) AddFrac((BigInteger, BigInteger) a, (BigInteger, BigInteger) b)
        {
            var n = a.Item1 * b.Item2 + b.Item1 * a.Item2; var d = a.Item2 * b.Item2;
            var g = BigInteger.GreatestCommonDivisor(n, d); if (g.IsZero || g.IsOne) return (n, d);
            return (n / g, d / g);
        }
        // summed in pairs, then pairs of pairs: the same value as one running sum, with most additions on small numbers
        static (BigInteger, BigInteger) SumTree(List<(BigInteger, BigInteger)> t)
        {
            if (t.Count == 0) return (BigInteger.Zero, BigInteger.One);
            for (int n = t.Count; n > 1; n = (n + 1) / 2) {
                if (System.Diagnostics.Stopwatch.GetTimestamp() > Recovery.Deadline) throw new DeadlineExceeded("verification");
                for (int i = 0; i < n / 2; ++i) t[i] = AddFrac(t[2 * i], t[2 * i + 1]);
                if ((n & 1) != 0) t[n / 2] = t[n - 1];
            }
            return t[0];
        }
        static int Cmp((BigInteger, BigInteger) x, (BigInteger, BigInteger) y) { return (x.Item1 * y.Item2).CompareTo(y.Item1 * x.Item2); }

        /// <summary>Exact 2D Delaunay triangulation (Bowyer-Watson) of the points of a triangle facet, in its plane; returns the triangles (indices in P) or null on a defect.</summary>
        static List<(int, int, int)> Triangulate2D(List<Pt> P, List<int> mem, Facets.Facet f, Pt a, Pt b, Pt c)
        {
            var work = new List<Pt>(P);   // super triangle vertices are appended
            // centroid and a triangle 10^12 times larger around it
            var cen = new Pt(a.X * b.W * c.W + b.X * a.W * c.W + c.X * a.W * b.W, a.Y * b.W * c.W + b.Y * a.W * c.W + c.Y * a.W * b.W, a.Z * b.W * c.W + b.Z * a.W * c.W + c.Z * a.W * b.W, 3 * a.W * b.W * c.W);
            Pt Far(Pt v) { return Pt.Lerp(cen, v, 1000000000000L, 1); }
            int s0 = work.Count; work.Add(Far(a)); work.Add(Far(b)); work.Add(Far(c));
            var tris = new List<(int, int, int)> { (s0, s0 + 1, s0 + 2) };
            foreach (int p in mem)
            {
                var bad = new List<int>();
                for (int i = 0; i < tris.Count; i++)
                {
                    var (x, y, z) = tris[i];
                    var cc = Facets.Circumcentre(work[x], work[y], work[z]);
                    { int bs = Facets.BallSign(cc, work[x], work[p]); if (bs < 0 || (TwoDNonStrict && bs == 0)) bad.Add(i); }
                }
                if (bad.Count == 0) return null;
                var edges = new Dictionary<(int, int), int>(); var order = new Dictionary<(int, int), (int, int)>();
                foreach (int i in bad)
                {
                    var (x, y, z) = tris[i];
                    foreach (var (u, v) in new[] { (x, y), (y, z), (z, x) }) { var k = u < v ? (u, v) : (v, u); edges.TryGetValue(k, out int n); edges[k] = n + 1; order[k] = (u, v); }
                }
                var keep = new List<(int, int, int)>(); for (int i = 0; i < tris.Count; i++) if (!bad.Contains(i)) keep.Add(tris[i]);
                foreach (var kv in edges) if (kv.Value == 1) keep.Add((order[kv.Key].Item1, order[kv.Key].Item2, p));
                tris = keep;
            }
            var result = tris.Where(t => t.Item1 < s0 && t.Item2 < s0 && t.Item3 < s0).ToList();
            // the triangles must cover the facet exactly (reduced sum so weighted Steiner points on a facet do not blow up the denominator)
            var tot = (BigInteger.Zero, BigInteger.One);
            foreach (var (x, y, z) in result) { var d = Facets.AreaOf(work[x], work[y], work[z], a, b, c); tot = AddFrac(tot, d); }
            LastTri2DTotForTest = tot;
            if (Cmp(tot, Facets.AreaOf(a, b, c, a, b, c)) != 0) return null;
            return result;
        }
        internal static (BigInteger, BigInteger) LastTri2DTotForTest;
    }
}
