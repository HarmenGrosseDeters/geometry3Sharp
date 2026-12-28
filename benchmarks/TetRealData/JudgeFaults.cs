using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace TetRealData
{
    /// <summary>
    /// Planted faults for Judge: solids of unit cells, as input their surface, as result tets (6 per cell) of the same or of a wrong solid. A judge that accepts a wrong one or refuses a right one is no judge.
    /// The faults are those that the review of PR 4016 found accepted, and those that were always caught.
    /// </summary>
    static class JudgeFaults
    {
        delegate bool Solid(int x, int y, int z);
        const int N = 24;
        static Solid Box(int x0, int y0, int z0, int x1, int y1, int z1) => (x, y, z) => x >= x0 && x < x1 && y >= y0 && y < y1 && z >= z0 && z < z1;
        static Solid Or(Solid a, Solid b) => (x, y, z) => a(x, y, z) || b(x, y, z);
        static Solid Less(Solid a, Solid b) => (x, y, z) => a(x, y, z) && !b(x, y, z);
        static readonly Solid Cube = Box(0, 0, 0, N, N, N), Other = Box(12, 12, 12, 36, 36, 36), Nothing = (x, y, z) => false;

        /// <summary> the way of another program's tets (Outside: text file, orientation, border) with a right result, one with a spike and one with a missing piece; number of wrong answers </summary>
        public static int RunOutside(string file)
        {
            int bad = 0; string R(double x) => x.ToString("R", System.Globalization.CultureInfo.InvariantCulture); DMesh3 input = Surface(Cube);
            foreach (var (right, name, solid) in new[] { (true, "cube", Cube), (false, "spike added", Or(Cube, Box(11, 11, N, 13, 13, N + 20))), (false, "a piece missing", Less(Cube, Box(16, 16, 16, N, N, N))) })
                foreach (bool turned in new[] { false, true }) {
                    TetMesh3 t = Tets(solid); var l = new System.Collections.Generic.List<string> { t.Vertices.Count + " " + t.Tets.Count };
                    foreach (Vector3d p in t.Vertices) l.Add(R(p.x) + " " + R(p.y) + " " + R(p.z)); foreach (Index4i q in t.Tets) l.Add(turned ? $"{q.b} {q.a} {q.c} {q.d}" : $"{q.a} {q.b} {q.c} {q.d}");
                    System.IO.File.WriteAllLines(file, l); TetMesh3 back = Outside.Read(file); System.IO.File.Delete(file);
                    string line = Judge.Line(back, input, out bool solved); bool side = SideCheck.Run(back, input, 1000).Passes; if (solved != right || side != right) bad++;
                    Console.WriteLine($"{(solved == right && side == right ? "ok   " : "WRONG")} outside {(right ? "right" : "fault")} {name}{(turned ? ", turned" : "")}: second check {(side ? "passes" : "refuses")}, {line}");
                }
            return bad;
        }

        /// <summary> number of cases judged wrongly </summary>
        public static int Run()
        {
            int bad = 0, other = 0;
            void test(bool right, string name, DMesh3 input, Solid result, string mustSay = "")
            {
                string line = Judge.Line(Tets(result), input, out bool solved); bool ok = solved == right && line.Contains(mustSay); if (!ok) bad++;
                Console.WriteLine($"{(ok ? "ok   " : "WRONG")} {(right ? "right " : "fault ")} {name}: {line}");
                // the second check finds what is deeper than 0.5 % of the diagonal; two right results have one cell (2.4 %) more or less by a reading of touching parts
                if (result == Nothing) return;
                SideCheck.Report side = SideCheck.Run(Tets(result), input, 1000); if (side.Passes != right) side = SideCheck.Run(Tets(result), input, 10000); bool agrees = side.Passes == right; if (!agrees) other++; Console.WriteLine($"      second check {(agrees ? "agrees" : "DISAGREES")}: {side.Line()}");
            }
            Solid hole = Box(10, 10, 0, 14, 14, N), thinHole = Box(10, 10, 0, 11, 11, N), pocket = Box(10, 10, 4, 14, 14, N), slit = Box(2, 11, 4, 22, 12, N), room = Box(8, 8, 8, 16, 16, 16), rib = Box(4, 4, N, 5, 20, N + 1);
            Solid spike = Box(11, 11, N, 13, 13, N + 20), far = Box(30, 0, 0, 40, 10, 10), farRoom = Box(33, 3, 3, 37, 7, 7), otherHole = Box(26, 26, 12, 30, 30, 36), otherThinHole = Box(26, 26, 12, 27, 27, 36), otherRoom = Box(26, 26, 26, 32, 32, 32);
            DMesh3 crossing(Solid a, Solid b) => Joined(Surface(a), Surface(b)); DMesh3 both = crossing(Cube, Other), holed = Surface(Less(Cube, hole));
            // right results
            test(true, "cube", Surface(Cube), Cube);
            test(true, "through hole", holed, Less(Cube, hole));
            test(true, "blind pocket", Surface(Less(Cube, pocket)), Less(Cube, pocket));
            test(true, "slit", Surface(Less(Cube, slit)), Less(Cube, slit));
            test(true, "hollow space", Surface(Less(Cube, room)), Less(Cube, room));
            test(true, "two crossing bodies", both, Or(Cube, Other));
            test(true, "crossing, through hole", crossing(Cube, Less(Other, otherHole)), Or(Cube, Less(Other, otherHole)));
            test(true, "crossing, hollow space", crossing(Cube, Less(Other, otherRoom)), Or(Cube, Less(Other, otherRoom)));
            test(true, "all triangles inward", Turned(Surface(Less(Cube, room))), Less(Cube, room));
            test(true, "one of two bodies inward", Joined(Surface(Cube), Turned(Surface(Less(far, farRoom)))), Or(Cube, Less(far, farRoom)));
            test(true, "a body stored twice", crossing(Cube, Cube), Cube);
            test(true, "hollow that touches the outside along a line", Joined(Surface(Cube), Turned(Surface(Box(0, 8, 8, 8, 16, 16)))), Less(Cube, Box(0, 8, 8, 8, 16, 16)));
            // the hollow space and a notch share an edge, the result has a cell between them: one shell in the exact union, two in the input and in the result
            Solid beside = Box(45, 0, 0, 49, 4, 4), notched = Less(Or(Cube, beside), Box(16, 16, 8, N, N, 16));
            test(true, "hollow space that touches a notch along a line", Joined(Surface(notched), Turned(Surface(room))), Less(notched, Box(8, 8, 8, 15, 16, 16)), "hollows 1 of 0");
            test(true, "slit of 0.12 % of the diagonal closed", Squeezed(Surface(Less(Cube, slit))), Box(0, 0, 0, N, N - 1, N));
            test(true, "open, a face missing", Opened(Surface(Less(Cube, hole))), Less(Cube, hole), "input open");
            // wrong results
            test(false, "spike added", Surface(Cube), Or(Cube, spike), "something added");
            test(false, "spike added, crossing", both, Or(Or(Cube, Other), Box(2, 2, N, 4, 4, N + 20)), "something added");
            test(false, "pocket filled", Surface(Less(Cube, pocket)), Cube, "lost or filled");
            test(false, "slit filled", Surface(Less(Cube, slit)), Cube, "lost or filled");
            test(false, "slit filled, crossing", crossing(Less(Cube, slit), Box(6, 6, 30, 7, 7, 31)), Or(Cube, Box(6, 6, 30, 7, 7, 31)), "lost or filled");
            test(false, "through hole filled", holed, Cube, "topology");
            test(false, "thin through hole filled", Surface(Less(Cube, thinHole)), Cube, "topology");
            test(false, "through hole filled, crossing", crossing(Cube, Less(Other, otherHole)), Or(Cube, Other), "topology");
            test(false, "thin through hole filled, crossing", crossing(Cube, Less(Other, otherThinHole)), Or(Cube, Other), "topology");
            test(false, "through hole filled, open", Opened(holed), Cube, "lost or filled");
            test(false, "pocket filled, open", Opened(Surface(Less(Cube, pocket))), Cube, "lost or filled");
            test(false, "hollow space lost", Surface(Less(Cube, room)), Cube, "hollows");
            test(false, "hollow space lost, crossing", crossing(Cube, Less(Other, otherRoom)), Or(Cube, Other), "hollows");
            test(false, "hollow space added", Surface(Cube), Less(Cube, room), "hollows");
            test(false, "crossing bodies apart", both, Less(Or(Cube, Other), (x, y, z) => x >= 12 && y >= 12 && z >= 12 && (x == N || y == N || z == N) && x <= N && y <= N && z <= N), "parts");
            test(false, "two bodies joined", Joined(Surface(Cube), Surface(Box(26, 0, 0, 40, N, N))), Or(Or(Cube, Box(26, 0, 0, 40, N, N)), Box(N, 10, 10, 26, 12, 12)), "topology");
            test(false, "a body lost", Joined(Surface(Cube), Surface(Box(30, 0, 0, 35, 5, 5))), Cube, "parts");
            test(false, "inward body lost", Joined(Surface(Cube), Turned(Surface(Box(30, 0, 0, 35, 5, 5)))), Cube, "parts");
            test(false, "hollow space of an inside-out body lost", Turned(Surface(Less(Cube, room))), Cube, "hollows");
            test(false, "antenna lost", Surface(Or(Cube, spike)), Cube, "lost or filled");
            // (2.4 % of the diagonal: just over the limit of 2 %)
            test(false, "rib lost", Surface(Or(Cube, rib)), Cube, "lost or filled");
            test(false, "nothing", Surface(Cube), Nothing);
            // from the second review: more than 64 parts (the library compares no more), and what is added to an open input
            Solid many = (x, y, z) => x >= 30 && x < 46 && y >= 26 && y < 42 && x % 2 == 0 && y % 2 == 0 && z == 0, flanged = Or(Cube, Box(24, 0, 0, 36, N, 1)), small = Box(28, 10, 0, 29, 11, 1); DMesh3 open = Opened(Surface(Cube));
            test(true, "hole in a flange, 64 other bodies", Joined(Surface(Less(flanged, small)), Surface(many)), Or(Less(flanged, small), many));
            test(false, "hole in a flange filled, 64 other bodies", Joined(Surface(Less(flanged, small)), Surface(many)), Or(flanged, many), "topology");
            test(false, "sheet 20 x 20 x 0.05 lost, 64 other bodies", Joined(Joined(Surface(Cube), Moved(Surface(Box(2, 2, 25, 22, 22, 26)), z => z > 25 ? 24.55 : 24.5)), Surface(many)), Or(Cube, many), "parts");
            test(true, "open", open, Cube, "input open");
            test(false, "spike added, open", open, Or(Cube, Box(11, 11, N, 12, 12, N + 20)), "something added");
            test(false, "hollow space added, open", open, Less(Cube, room), "something added");
            test(false, "blind hole added, open", open, Less(Cube, Box(11, 11, 1, 12, 12, N)), "something added");
            test(false, "body added, open", open, Or(Cube, far), "something added");
            Solid first = Box(0, 0, 0, 20, 20, 20), second = Box(20, 20, 0, 40, 40, 20), pair = Or(first, second);
            test(true, "two boxes that touch along an edge, joined there", Joined(Surface(first), Surface(second)), Or(pair, Box(20, 19, 0, 21, 20, 20)), "parts 1 of 2");
            Solid apart = Or(first, Box(21, 20, 0, 41, 40, 20)); test(false, "two boxes that do not touch, joined by such a bridge", Surface(apart), Or(apart, Box(20, 19, 8, 22, 21, 9)));
            // how fine a fault the second check sees: a slit of 1.2 and of 0.73 % of the diagonal filled
            foreach (double w in new[] { 0.5, 0.3 }) { DMesh3 narrow = Surface(Less(Cube, slit)); foreach (int v in narrow.VertexIndices().ToArray()) { Vector3d p = narrow.GetVertex(v); if (p.y >= 12) narrow.SetVertex(v, new Vector3d(p.x, p.y - 1 + w, p.z)); }
                var filled = new DMesh3(Surface(Cube)); foreach (int v in filled.VertexIndices().ToArray()) { Vector3d p = filled.GetVertex(v); if (p.y >= 12) filled.SetVertex(v, new Vector3d(p.x, p.y - 1 + w, p.z)); }
                TetMesh3 t = Tets(Cube); for (int v = 0; v < t.Vertices.Count; ++v) if (t.Vertices[v].y >= 12) t.Vertices[v] = new Vector3d(t.Vertices[v].x, t.Vertices[v].y - 1 + w, t.Vertices[v].z);
                Console.WriteLine($"slit {w / filled.GetBounds().DiagonalLength:P2} filled, second check: {SideCheck.Run(t, narrow, 1000).Line()}"); }
            Console.WriteLine($"second check disagrees in {other} cases");
            Console.WriteLine(bad == 0 ? "all cases judged right" : $"{bad} cases judged WRONG"); return bad;
        }

        static readonly int[][] Corners = { new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 } };
        static readonly (int X, int Y, int Z)[] Dirs = { (-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 1, 0), (0, 0, -1), (0, 0, 1) };
        static IEnumerable<(int X, int Y, int Z)> Cells(Solid s) { for (int x = 0; x < 50; ++x) for (int y = 0; y < 50; ++y) for (int z = 0; z < 50; ++z) if (s(x, y, z)) yield return (x, y, z); }
        static DMesh3 Surface(Solid s)
        {
            var soup = new List<double>();
            foreach (var (x, y, z) in Cells(s)) for (int f = 0; f < 6; ++f) {
                if (x + Dirs[f].X >= 0 && y + Dirs[f].Y >= 0 && z + Dirs[f].Z >= 0 && s(x + Dirs[f].X, y + Dirs[f].Y, z + Dirs[f].Z)) continue;
                int[] q = Corners[f]; foreach (int c in new[] { q[0], q[1], q[2], q[0], q[2], q[3] }) { soup.Add(x + (c & 1)); soup.Add(y + ((c >> 1) & 1)); soup.Add(z + ((c >> 2) & 1)); }
            }
            return Welded(soup);
        }
        static DMesh3 Welded(List<double> soup)
        {
            var m = new DMesh3(); var at = new Dictionary<Vector3d, int>(); int id(int i) { var p = new Vector3d(soup[i], soup[i + 1], soup[i + 2]); if (!at.TryGetValue(p, out int v)) at[p] = v = m.AppendVertex(p); return v; }
            var corners = new List<int>(); for (int i = 0; i < soup.Count; i += 3) corners.Add(id(i));
            for (int i = 0; i < corners.Count; i += 3) m.AppendTriangle(corners[i], corners[i + 1], corners[i + 2]);
            return m;
        }
        // 6 tets around the diagonal of a cell, one for every order of the axes: neighbours fit
        static TetMesh3 Tets(Solid s)
        {
            var r = new TetMesh3(); var at = new Dictionary<(int, int, int), int>();
            int id(int x, int y, int z) { if (!at.TryGetValue((x, y, z), out int i)) { at[(x, y, z)] = i = r.Vertices.Count; r.Vertices.Add(new Vector3d(x, y, z)); } return i; }
            int[][] orders = { new[] { 1, 2, 4 }, new[] { 2, 4, 1 }, new[] { 4, 1, 2 }, new[] { 2, 1, 4 }, new[] { 1, 4, 2 }, new[] { 4, 2, 1 } };
            foreach (var (x, y, z) in Cells(s)) for (int k = 0; k < 6; ++k) {
                int c1 = orders[k][0], c2 = c1 + orders[k][1]; int v(int c) => id(x + (c & 1), y + ((c >> 1) & 1), z + ((c >> 2) & 1));
                var t = new Index4i(v(0), v(c1), v(c2), v(7)); Vector3d a = r.Vertices[t.a];
                if (ExactPredicates.Orient3d(a, r.Vertices[t.b], r.Vertices[t.c], r.Vertices[t.d]) < 0) t = new Index4i(t.b, t.a, t.c, t.d);
                r.Tets.Add(t);
            }
            Judge.AddBorder(r); return r;
        }
        static DMesh3 Turned(DMesh3 m) { var r = new DMesh3(m); r.ReverseOrientation(); return r; }
        static DMesh3 Joined(DMesh3 a, DMesh3 b) { var r = new DMesh3(a); MeshEditor.Append(r, b); return r; }
        static DMesh3 Moved(DMesh3 m, Func<double, double> z) { var r = new DMesh3(m); foreach (int v in r.VertexIndices()) { Vector3d p = r.GetVertex(v); r.SetVertex(v, new Vector3d(p.x, p.y, z(p.z))); } return r; }
        // the layer of cells 11 <= y < 12 is only 0.05 thick
        static DMesh3 Squeezed(DMesh3 m) { var r = new DMesh3(m); foreach (int v in r.VertexIndices()) { Vector3d p = r.GetVertex(v); if (p.y >= 12) r.SetVertex(v, new Vector3d(p.x, p.y - 0.95, p.z)); } return r; }
        // without the triangles of the side x = 0
        static DMesh3 Opened(DMesh3 m) { var r = new DMesh3(m); foreach (int t in m.TriangleIndices().Where(t => m.GetTriBounds(t).Max.x == 0)) r.RemoveTriangle(t); return new DMesh3(r, true); }
    }
}
