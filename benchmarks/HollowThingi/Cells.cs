// The parts of a repair result with almost no volume (#3202): does the file, read as it is given, say the same at their inside?
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

static class Cells {
    public const double VolumeRel = 1e-9;   // of diagonal^3, the census rule of #3202

    // per such part: sign of its volume, size, average thickness, and at points inside it the winding number of the file and of the result
    public static List<Dictionary<string,object>> Of(DMesh3 file, DMesh3 res) {
        double D = file.GetBounds().DiagonalLength, big = Math.Max(file.GetBounds().Max.MaxAbs, file.GetBounds().Min.MaxAbs);
        var fs = J.Soup(J.Weld(file)); var rs = J.Soup(res); var rnd = new Random(3);
        var tree = new DMeshAABBTree3(file, true);
        var rows = new List<Dictionary<string,object>>();
        var cc = new MeshConnectedComponents(res); cc.FindConnectedT();
        foreach (var comp in cc.Components) {
            var st = comp.Indices.Select(t => new[]{res.GetTriVertex(t,0),res.GetTriVertex(t,1),res.GetTriVertex(t,2)}).ToList();
            Vector3d o = st[0][0]; double vol = 0, area = 0; var box = AxisAlignedBox3d.Empty; double far = 0;
            foreach (var t in st) {
                vol += (t[0]-o).Dot((t[1]-o).Cross(t[2]-o))/6; area += (t[1]-t[0]).Cross(t[2]-t[0]).Length/2;
                foreach (var p in t) box.Contain(p);
            }
            if (Math.Abs(vol) >= VolumeRel*D*D*D) continue;
            foreach (var t in st.Take(500)) { var c = (t[0]+t[1]+t[2])/3; int n = tree.FindNearestTriangle(c); far = Math.Max(far, MeshQueries.TriangleDistance(file, n, c).DistanceSquared); }
            // inside points: halfway from a triangle to the opposite wall of the same part, the thickest of many tries first
            var pts = new List<(Vector3d p, double h)>();
            for (int a=0; a<200; a++) {
                var t = st[rnd.Next(st.Count)]; var nrm = (t[1]-t[0]).Cross(t[2]-t[0]); if (nrm.Length==0) continue; nrm /= nrm.Length;
                double u = 0.1+0.4*rnd.NextDouble(), v = 0.1+0.4*rnd.NextDouble(); var c = t[0]+(t[1]-t[0])*u+(t[2]-t[0])*v;
                foreach (var d in new[]{nrm,-nrm}) {
                    double near = st.Where(x=>x!=t).Select(x=>J.Distance(c,d,x)).Where(h=>h>0).DefaultIfEmpty(0).Min();
                    if (near <= 0) continue;
                    var p = c+d*(0.5*near); if (Math.Abs(J.Winding(p,st))>0.9) { pts.Add((p,near)); break; }
                }
            }
            pts = pts.OrderByDescending(x=>x.h).Take(20).ToList();
            double[] wf = pts.Select(x=>Math.Round(J.Winding(x.p,fs),2)).ToArray(), wr = pts.Select(x=>Math.Round(J.Winding(x.p,rs),2)).ToArray();
            rows.Add(new() {
                ["sign"] = Math.Sign(vol), ["tris"] = st.Count, ["volRel"] = vol/(D*D*D), ["boxRel"] = box.DiagonalLength/D, ["thickRel"] = 2*Math.Abs(vol)/area/D,
                // thickness in steps of the single precision numbers most files store
                ["floatSteps"] = 2*Math.Abs(vol)/area/(big*Math.Pow(2,-23)), ["offFileRel"] = Math.Sqrt(far)/D,
                ["points"] = pts.Count, ["fileSolid"] = wf.Count(w=>Math.Abs(w)>=0.5), ["resultSolid"] = wr.Count(w=>Math.Abs(w)>=0.5),
                ["wFile"] = wf.Take(4).ToArray(), ["wResult"] = wr.Take(4).ToArray() });
        }
        return rows;
    }
    public static string Row(DMesh3 m, double timeout) {
        var clock = System.Diagnostics.Stopwatch.StartNew();
        var r = new MeshRobustRepair(new DMesh3(m)) { CancelF = ()=>clock.Elapsed.TotalSeconds>timeout };
        bool ok = r.Apply();
        return JsonSerializer.Serialize(new Dictionary<string,object> {
            ["lib"] = System.Reflection.CustomAttributeExtensions.GetCustomAttribute<System.Reflection.AssemblyInformationalVersionAttribute>(typeof(DMesh3).Assembly)?.InformationalVersion ?? "",
            ["ok"] = ok, ["path"] = r.ResultPath.ToString(), ["reason"] = r.ResultReason, ["repair_s"] = Math.Round(clock.Elapsed.TotalSeconds,1),
            ["parts_out"] = new MeshConnectedComponents(r.Mesh).Let(c=>{ c.FindConnectedT(); return c.Count; }), ["cells"] = Of(m, r.Mesh) });
    }
    static T2 Let<T,T2>(this T x, Func<T,T2> f) => f(x);

    // a thin void and a thin plate, each in a file that has it and in one that has not
    public static int Plant() {
        DMesh3 Box(double cx, double cy, double cz, double hx, double hy, double hz) { var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(cx,cy,cz), new Vector3d(hx,hy,hz)) }; g.Generate(); return g.MakeDMesh(); }
        var body = Box(0,0,0,5,5,5); var plate = Box(0,0,0,2,2,1e-7); var gap = new DMesh3(plate); gap.ReverseOrientation();
        var apart = new DMesh3(plate); MeshTransforms.Translate(apart, 0, 0, 8);
        DMesh3 Join(params DMesh3[] p) { var o = new DMesh3(); foreach (var x in p) MeshEditor.Append(o, x); return o; }
        int failed = 0;
        foreach (var (name, file, res, sign, solidInFile) in new[] {
                ("void of the file", Join(body, gap), Join(body, gap), -1, false), ("void the file has not", body, Join(body, gap), -1, true),
                ("plate of the file", Join(body, apart), Join(body, apart), 1, true), ("plate the file has not", body, Join(body, apart), 1, false) }) {
            var c = Of(file, res);
            bool ok = c.Count == 1 && (int)c[0]["sign"] == sign && (int)c[0]["points"] >= 10 && (int)c[0]["fileSolid"] == (solidInFile ? (int)c[0]["points"] : 0)
                && (int)c[0]["resultSolid"] == (sign > 0 ? (int)c[0]["points"] : 0);
            Console.WriteLine($"plant cell, {name}: {(ok ? "ok" : "WRONG")} {(c.Count > 0 ? JsonSerializer.Serialize(c[0]) : "")}"); if (!ok) failed++;
        }
        return failed;
    }
}
