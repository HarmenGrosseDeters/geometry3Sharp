// Planted cases that the judge must get right before a run counts: a known hollow, filled and kept
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

static class Plant {
    static DMesh3 Box(double half) { var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(half, half, half)) }; g.Generate(); return g.MakeDMesh(); }
    static DMesh3 Ball(double r) { var g = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = 8 }; g.Generate(); return g.MakeDMesh(); }
    static DMesh3 Slit() { var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.002, 3, 3)) }; g.Generate(); var m = g.MakeDMesh();
        MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37)); return m; }
    static DMesh3 Join(params DMesh3[] p) { var o = new DMesh3(); foreach (var x in p) MeshEditor.Append(o, x); return o; }
    static DMesh3 Reversed(DMesh3 m) { var o = new DMesh3(m); o.ReverseOrientation(); return o; }

    public static int Run() {
        DMesh3 outer = Box(5), ball = Ball(3), rev = Reversed(ball);
        var mixed = new DMesh3(rev); int k = 0; foreach (int t in mixed.TriangleIndices().ToList()) if (k++ % 2 == 0) mixed.ReverseTriOrientation(t);
        var holed = new DMesh3(rev); holed.RemoveTriangle(holed.TriangleIndices().First());
        var soup = new DMesh3(); foreach (int t in rev.TriangleIndices()) soup.AppendTriangle(soup.AppendVertex(rev.GetTriVertex(t, 0)), soup.AppendVertex(rev.GetTriVertex(t, 1)), soup.AppendVertex(rev.GetTriVertex(t, 2)));
        var cases = new (string name, string cls, DMesh3 inner)[] {
            ("hollow", "hollow", rev), ("same", "same", ball), ("mixed", "unclear-mixed", mixed), ("holed", "open-hollow", holed),
            ("soup", "hollow", soup), ("slit", "hollow", Reversed(Slit())),
        };
        int failed = 0;
        foreach (var (name, cls, wall) in cases) {
            var inner = J.Inner(Join(outer, wall));
            var keeps = name == "slit" ? Reversed(Slit()) : rev;
            bool ok = inner.Count == 1 && inner[0].Class == cls && inner[0].Points.Count >= 20
                && !Filled(inner, Join(outer, keeps)) && Filled(inner, outer)
                // (a shell left facing the same way means solid)
                && Filled(inner, Join(outer, Reversed(keeps)));
            Console.WriteLine($"plant {name}: {(ok ? "ok" : "WRONG")} ({string.Join(",", inner.Select(s => s.Class + ":" + s.Points.Count))})");
            if (!ok) failed++;
        }
        if (J.Inner(outer).Count != 0) { Console.WriteLine("plant no-inner: WRONG"); failed++; }
        // a part stored two-sided, alone (same and other triangles) and beside a body; a plain body, a hollow and a slit are not
        DMesh3 fine = Reversed(Box(5)), side = Box(1), far = Box(5);
        foreach (int e in fine.EdgeIndices().ToList()) fine.SplitEdge(e, out _);
        MeshTransforms.Translate(far, 20, 0, 0);
        foreach (var (name, file, want) in new[] { ("two-sided", Join(outer, Reversed(outer)), true), ("two-sided-fine", Join(outer, fine), true),
                ("two-sided-part", Join(far, side, Reversed(side)), true), ("one-sided", outer, false), ("one-sided-hollow", Join(outer, rev), false), ("one-sided-slit", Join(outer, Reversed(Slit())), false) }) {
            int n = J.TwoSided(file).Count;
            Console.WriteLine($"plant {name}: {((n > 0) == want ? "ok" : "WRONG")} ({n})");
            if ((n > 0) != want) failed++;
        }
        // a sheet stored with both sides in the wall of a hollow has no inside: no body, and no solid or empty point comes from its box
        {
            var sheet = new DMesh3(); double z = 3.5;
            int[] v = new[] { new Vector3d(-1, -1, z), new Vector3d(1, -1, z), new Vector3d(1, 1, z), new Vector3d(-1, 1, z) }.Select(p => sheet.AppendVertex(p)).ToArray();
            sheet.AppendTriangle(v[0], v[1], v[2]); sheet.AppendTriangle(v[0], v[2], v[3]);
            var file = Join(outer, rev, sheet, Reversed(sheet), sheet, Reversed(sheet)); var inner = J.Inner(file);
            int[] kept = J.Space(file, inner, Join(outer, rev));
            bool ok = inner.Count == 2 && Islands(inner, Join(outer, rev)) == "" && kept[1] == 0 && kept[3] == 0;
            Console.WriteLine($"plant sheet: {(ok ? "ok" : "WRONG")} ({string.Join(",", inner.Select(s => s.Class + ":" + s.SolidPoints.Count))})");
            if (!ok) failed++;
        }
        // a body in a hollow, and a pillar through its walls: both kept, both lost
        DMesh3 island = Ball(1), pillar = new DMesh3();
        { var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.8, 0.8, 4)) }; g.Generate(); pillar = g.MakeDMesh(); }
        foreach (var (name, part) in new[] { ("island", island), ("pillar", pillar) }) {
            var file = Join(outer, rev, part); var inner = J.Inner(file);
            int[] kept = J.Space(file, inner, file), lost = J.Space(file, inner, Join(outer, rev)), full = J.Space(file, inner, outer);
            bool ok = kept[1] == 0 && kept[3] == 0 && lost[1] >= 3 && lost[3] == 0 && full[1] == 0 && full[3] >= 3;
            if (name == "island")
                ok = ok && Islands(inner, file) == "True" && Islands(inner, Join(outer, rev)) == "False";
            Console.WriteLine($"plant {name}: {(ok ? "ok" : "WRONG")} (lost {lost[1]} of {lost[0]}, filled {full[3]} of {full[2]})");
            if (!ok) failed++;
        }
        return failed == 0 ? 0 : 1;
    }
    static string Islands(List<Shell> inner, DMesh3 result) => string.Join(",", J.Judge(inner, result, 1).Where(r => r.ToString().Contains("cls = island")).Select(r => r.ToString().Contains("filled = True")));
    static bool Filled(List<Shell> inner, DMesh3 result) => J.Judge(inner, result, 1).Single().ToString().Contains("filled = True");
}
