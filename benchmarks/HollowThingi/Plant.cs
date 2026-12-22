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
        return failed == 0 ? 0 : 1;
    }
    static bool Filled(List<Shell> inner, DMesh3 result) => J.Judge(inner, result, 1).Single().ToString().Contains("filled = True");
}
