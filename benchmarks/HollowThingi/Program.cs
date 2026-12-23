// An independent judge of hollow spaces: does a result keep the empty space that the input file stores inside inner shells? (#3248)
// It shares no code with MeshRobustRepair's own report. Usage: HollowThingi <model> | HollowThingi plant
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

class Shell {
    public List<int> Tris = new(); public bool Closed, Consistent; public double Volume; public AxisAlignedBox3d Box;
    public Shell Parent; public int Depth; public int Rejected; public List<Vector3d> Points = new(), SolidPoints = new(); public string Class = "";
}
static class J {
    static readonly Vector3d[] Dirs = { new(0.5377,0.6311,0.5591), new(-0.7012,0.2203,0.6781), new(0.1203,-0.8911,0.4377) };
    public static DMesh3 Weld(DMesh3 m) {
        var o = new DMesh3(); var id = new Dictionary<Vector3d,int>();
        int V(Vector3d p) => id.TryGetValue(p, out int v) ? v : id[p] = o.AppendVertex(p);
        var soup = new List<Index3i>();
        foreach (int t in m.TriangleIndices()) {
            int a = V(m.GetTriVertex(t,0)), b = V(m.GetTriVertex(t,1)), c = V(m.GetTriVertex(t,2));
            if (a!=b && b!=c && a!=c) soup.Add(new Index3i(a,b,c));
        }
        // keeps non-manifold and doubled triangles: own vertex copies where DMesh3 refuses
        foreach (var t in soup) if (o.AppendTriangle(t.a,t.b,t.c) < 0)
            o.AppendTriangle(o.AppendVertex(o.GetVertex(t.a)), o.AppendVertex(o.GetVertex(t.b)), o.AppendVertex(o.GetVertex(t.c)));
        return o;
    }
    public static List<Vector3d[]> Soup(DMesh3 m) => m.TriangleIndices().Select(t => new[]{m.GetTriVertex(t,0),m.GetTriVertex(t,1),m.GetTriVertex(t,2)}).ToList();
    static bool Hit(Vector3d o, Vector3d d, Vector3d[] t) => Distance(o,d,t) > 0;
    // the ray parameter of the hit, -1 if none
    public static double Distance(Vector3d o, Vector3d d, Vector3d[] t) {
        Vector3d e1=t[1]-t[0], e2=t[2]-t[0], p=d.Cross(e2); double det=e1.Dot(p); if (det==0) return -1;
        Vector3d s=o-t[0]; double u=s.Dot(p)/det; if (u<0||u>1) return -1;
        Vector3d q=s.Cross(e1); double v=d.Dot(q)/det; if (v<0||u+v>1) return -1;
        return e2.Dot(q)/det;
    }
    public static bool Inside(Vector3d p, List<Vector3d[]> tris) {
        int votes=0; foreach (var d in Dirs) { int n=0; foreach (var t in tris) if (Hit(p,d,t)) n++; if (n%2==1) votes++; }
        return votes>=2;
    }
    public static double Winding(Vector3d p, List<Vector3d[]> tris) {
        double sum=0; foreach (var t in tris) {
            Vector3d a=t[0]-p,b=t[1]-p,c=t[2]-p; double la=a.Length,lb=b.Length,lc=c.Length;
            sum += Math.Atan2(a.Dot(b.Cross(c)), la*lb*lc + a.Dot(b)*lc + b.Dot(c)*la + c.Dot(a)*lb);
        } return sum/(2*Math.PI);
    }
    public const int MaxShellsLooked = 400;
    // components over shared positions of edges, with 4 triangles or more, the largest boxes first
    static List<Shell> Components(DMesh3 w, List<Vector3d[]> soup) {
        var tids = w.TriangleIndices().ToList(); var uf = Enumerable.Range(0,tids.Count).ToArray();
        int F(int x){ while(uf[x]!=x) x=uf[x]=uf[uf[x]]; return x; }
        var pos = new Dictionary<Vector3d,int>(); int P(Vector3d p) => pos.TryGetValue(p,out int v)?v:pos[p]=pos.Count;
        var edges = new Dictionary<(int,int),List<(int tri,int dir)>>();
        for (int i=0;i<tids.Count;i++) { var t = soup[i]; int[] q={P(t[0]),P(t[1]),P(t[2])};
            for (int j=0;j<3;j++){ int a=q[j], b=q[(j+1)%3]; var k=a<b?(a,b):(b,a); if(!edges.TryGetValue(k,out var l)) edges[k]=l=new(); l.Add((i,a<b?1:-1)); } }
        foreach (var l in edges.Values) for (int i=1;i<l.Count;i++) uf[F(l[i].tri)] = F(l[0].tri);
        var by = new Dictionary<int,Shell>();
        for (int i=0;i<tids.Count;i++) { int r=F(i); if(!by.TryGetValue(r,out var s)) by[r]=s=new Shell{Closed=true,Consistent=true,Box=AxisAlignedBox3d.Empty}; s.Tris.Add(i); foreach(var p in soup[i]) s.Box.Contain(p); }
        foreach (var l in edges.Values) { var s=by[F(l[0].tri)]; if (l.Count%2==1) s.Closed=false; if (l.Count==2 && l[0].dir+l[1].dir!=0) s.Consistent=false; }
        foreach (var s in by.Values) { var c=s.Box.Center; s.Volume = s.Tris.Sum(i => (soup[i][0]-c).Dot((soup[i][1]-c).Cross(soup[i][2]-c))/6); }
        return by.Values.Where(s=>s.Tris.Count>=4).OrderByDescending(s=>s.Box.Volume).Take(MaxShellsLooked).ToList();
    }
    // the diagonals (of the model's) of the parts stored two-sided: at 8 or more of 10 triangle centroids another triangle lies on the same
    // surface, within single precision, and faces the other way. Nothing lies between the two sides, so this is no hollow space
    public static List<double> TwoSided(DMesh3 file) {
        var w = Weld(file); var soup = Soup(w); var found = new List<double>();
        double diagonal = w.GetBounds().DiagonalLength, eps = 2e-7*diagonal;
        var normal = soup.Select(t => (t[1]-t[0]).Cross(t[2]-t[0]).Normalized).ToArray();
        foreach (var s in Components(w, soup).Take(50)) {
            int hits = 0; var tris = s.Tris.OrderByDescending(i => (soup[i][1]-soup[i][0]).Cross(soup[i][2]-soup[i][0]).Length).ToList();
            int n = Math.Min(10, tris.Count);
            for (int k=0;k<n;k++) {
                int i = tris[k*tris.Count/n]; var c = (soup[i][0]+soup[i][1]+soup[i][2])/3;
                for (int j=0;j<soup.Count;j++) {
                    if (normal[i].Dot(normal[j]) > -0.9) continue;
                    var t = soup[j];
                    if (Math.Min(t[0].x,Math.Min(t[1].x,t[2].x))>c.x+eps || Math.Max(t[0].x,Math.Max(t[1].x,t[2].x))<c.x-eps
                        || Math.Min(t[0].y,Math.Min(t[1].y,t[2].y))>c.y+eps || Math.Max(t[0].y,Math.Max(t[1].y,t[2].y))<c.y-eps) continue;
                    if (new DistPoint3Triangle3(c, new Triangle3d(t[0],t[1],t[2])).GetSquared() <= eps*eps) { hits++; break; }
                }
            }
            if (hits >= 0.8*n) found.Add(s.Box.DiagonalLength/diagonal);
        }
        return found;
    }
    // inner shells of the file, each with sample points of the space it bounds
    public static List<Shell> Inner(DMesh3 file, int perShell=60, int maxShells=40) {
        var w = Weld(file); var soup = Soup(w); var shells = Components(w, soup);
        var inner = new List<Shell>(); var rnd = new Random(1);
        foreach (var s in shells) {
            // containment: the centroid of one triangle (and two more) inside a shell with a bigger box
            var probes = new[]{0, s.Tris.Count/3, 2*s.Tris.Count/3}.Select(k=>{var t=soup[s.Tris[k]]; return (t[0]+t[1]+t[2])/3.0;}).ToArray();
            foreach (var o in shells) {
                if (o==s || !o.Box.Contains(s.Box) || o.Box.Volume<=s.Box.Volume) continue;
                var ot = o.Tris.Select(i=>soup[i]).ToList();
                int n = probes.Count(p => o.Consistent ? Math.Abs(Winding(p,ot))>0.5 : Inside(p,ot));
                if (n>=2) { s.Depth++; if (s.Parent==null || o.Box.Volume<s.Parent.Box.Volume) s.Parent=o; }
            }
            if (s.Depth>0) inner.Add(s);
            if (inner.Count>=maxShells) break;
        }
        foreach (var s in inner) {
            var st = s.Tris.Select(i=>soup[i]).ToList();
            bool sameSign = Math.Sign(s.Volume)==Math.Sign(s.Parent.Volume);
            s.Class = !s.Consistent || !s.Parent.Consistent ? "unclear-mixed"
                : (s.Closed ? "" : "open-") + (sameSign ? "same" : "hollow");
            var children = inner.Where(c=>c.Parent==s).Select(c=>c.Tris.Select(i=>soup[i]).ToList()).ToList();
            for (int a=0; a<60*perShell && s.Points.Count<perShell; a++) {
                var p = new Vector3d(s.Box.Min.x+rnd.NextDouble()*s.Box.Width, s.Box.Min.y+rnd.NextDouble()*s.Box.Height, s.Box.Min.z+rnd.NextDouble()*s.Box.Depth);
                bool inS = s.Consistent ? Math.Abs(Winding(p,st))>0.5 : Inside(p,st);
                if (!inS || children.Any(c=>Inside(p,c))) continue;
                if (s.Class.EndsWith("hollow")) { if (Math.Abs(Winding(p,soup))>=0.5) { s.Rejected++; if (s.SolidPoints.Count<20) s.SolidPoints.Add(p); continue; } }
                else if (s.Class.EndsWith("same")) { if (Math.Abs(Winding(p,soup))<0.5) { s.Rejected++; continue; } }
                s.Points.Add(p);
            }
            // a thin slit fills little of its box: from triangle centroids, halfway to the next wall along the normal
            for (int a=0; a<4*perShell && s.Points.Count<perShell; a++) {
                var t = st[rnd.Next(st.Count)];
                var n = (t[1]-t[0]).Cross(t[2]-t[0]); if (n.Length==0) continue; n /= n.Length;
                var c = t[0] + (t[1]-t[0])*(0.2+0.3*rnd.NextDouble()) + (t[2]-t[0])*(0.2+0.3*rnd.NextDouble());
                foreach (var d in new[]{n, -n}) {
                    double near = double.MaxValue;
                    foreach (var o in st) { double h = Distance(c, d, o); if (h > 1e-12*s.Box.DiagonalLength && h < near) near = h; }
                    if (near == double.MaxValue) continue;
                    var p = c + d*(0.5*near);
                    bool inS = s.Consistent ? Math.Abs(Winding(p,st))>0.5 : Inside(p,st);
                    if (!inS || children.Any(x=>Inside(p,x))) continue;
                    if (s.Class.EndsWith("hollow")) { if (Math.Abs(Winding(p,soup))>=0.5) { s.Rejected++; if (s.SolidPoints.Count<20) s.SolidPoints.Add(p); continue; } }
                    else if (s.Class.EndsWith("same")) { if (Math.Abs(Winding(p,soup))<0.5) { s.Rejected++; continue; } }
                    s.Points.Add(p); break;
                }
            }
        }
        return inner;
    }
    // the whole solid, whatever its shells (a pillar through a hollow, a part stored twice): random points in the model's box and in the box of
    // each inner shell, where the file's winding number is clear. [solid in the file, of these empty in the result, empty in the file, of these solid]
    public static int[] Space(DMesh3 file, List<Shell> inner, DMesh3 res) {
        var soup = Soup(Weld(file)); var rs = Soup(res); var rnd = new Random(2); var n = new int[4];
        void At(AxisAlignedBox3d b, int count) {
            for (int i=0;i<count;i++) {
                var p = new Vector3d(b.Min.x+rnd.NextDouble()*b.Width, b.Min.y+rnd.NextDouble()*b.Height, b.Min.z+rnd.NextDouble()*b.Depth);
                double w = Math.Abs(Winding(p,soup)); if (w>=0.1 && w<=0.9) continue;
                bool solid = w>0.9, there = Math.Abs(Winding(p,rs))>0.5;
                n[solid ? 0 : 2]++; if (solid != there) n[solid ? 1 : 3]++;
            }
        }
        At(file.GetBounds(), 300);
        foreach (var s in inner.Where(s=>!Flat(s)).Take(10)) At(s.Box, 60);
        return n;
    }
    // no volume: every sample point lies on a surface, where the winding number says nothing
    static bool Flat(Shell s) => Math.Abs(s.Volume) <= 1e-12*Math.Pow(s.Box.DiagonalLength, 3);
    public const int MinPoints = 3;
    // why a shell is not judged: it has no volume (doubled triangles), its inside is not what its class says in the file
    // (eg another part fills it), or no sample point was found
    public static string Unjudged(Shell s) => Flat(s) ? "flat" : s.Rejected > 0 ? "filled-by-another-part" : "no-point";
    // the average thickness of the space a shell bounds (2 volume / area): a gap at rounding level has almost none
    static double Thickness(Shell s, List<Vector3d[]> soup) {
        double area = s.Tris.Sum(i => (soup[i][1]-soup[i][0]).Cross(soup[i][2]-soup[i][0]).Length/2);
        return area > 0 ? 2*Math.Abs(s.Volume)/area : 0;
    }
    // how many triangles of the rest of the file an edge of the shell passes through, or whose edge passes through the shell (inner points
    // only, so surfaces that touch at an edge or corner do not count); -1: too large to test
    static int Crossings(Shell s, List<Vector3d[]> soup) {
        if ((long)s.Tris.Count*soup.Count > 400000000L) return -1;
        var own = new HashSet<int>(s.Tris);
        Func<Vector3d[],AxisAlignedBox3d> box = t => { var b = new AxisAlignedBox3d(t[0]); b.Contain(t[1]); b.Contain(t[2]); return b; };
        var st = s.Tris.Select(i=>(t: soup[i], b: box(soup[i]))).ToList();
        int n = 0;
        for (int i=0;i<soup.Count;i++) {
            if (own.Contains(i)) continue;
            var o = soup[i]; var b = box(o);
            if (b.Intersects(s.Box) && st.Any(x => x.b.Intersects(b) && (Pierces(x.t,o) || Pierces(o,x.t)))) n++;
        }
        return n;
    }
    static bool Pierces(Vector3d[] a, Vector3d[] t) {
        for (int j=0;j<3;j++) {
            Vector3d o=a[j], d=a[(j+1)%3]-o, e1=t[1]-t[0], e2=t[2]-t[0], p=d.Cross(e2); double det=e1.Dot(p); if (det==0) continue;
            Vector3d v=o-t[0]; double u=v.Dot(p)/det; Vector3d q=v.Cross(e1); double w=d.Dot(q)/det, h=e2.Dot(q)/det;
            const double e=1e-9; if (u>e && w>e && u+w<1-e && h>e && h<1-e) return true;
        }
        return false;
    }
    // per judged shell (MinPoints or more): is more than half of its points solid in the result? A result means its nonzero winding number
    public static List<object> Judge(List<Shell> inner, DMesh3 res, double diagonal, List<Vector3d[]> file = null, bool ok = true) {
        var soup = Soup(res);
        var rows = new List<object>();
        foreach (var s in inner) {
            if (s.Points.Count < MinPoints) {
                // a shell that faces against the one around it and is solid inside: a body in a hollow; "filled" is right here, else it is lost
                if (s.SolidPoints.Count >= MinPoints && !Flat(s) && s.Class.EndsWith("hollow")) {
                    int there = s.SolidPoints.Count(p=>Math.Abs(Winding(p,soup))>0.5);
                    rows.Add(new { cls = "island", points = s.SolidPoints.Count, solid = there, filled = there > s.SolidPoints.Count/2,
                        boxRel = s.Box.DiagonalLength/diagonal, volRel = Math.Abs(s.Volume/s.Parent.Volume), tris = s.Tris.Count, thickRel = (double?)null, crossings = (int?)null });
                }
                continue;
            }
            int solid = s.Points.Count(p=>Math.Abs(Winding(p,soup))>0.5);
            rows.Add(new { cls = s.Class, points = s.Points.Count, solid, filled = solid > s.Points.Count/2,
                boxRel = s.Box.DiagonalLength/diagonal, volRel = Math.Abs(s.Volume/s.Parent.Volume), tris = s.Tris.Count,
                thickRel = file == null ? (double?)null : Thickness(s, file)/diagonal,
                // (only where the case has to be explained: filled, or the call refused)
                crossings = file != null && (!ok || solid > s.Points.Count/2) ? Crossings(s, file) : (int?)null });
        }
        return rows;
    }
}

class Program {
    static Dictionary<string,object> Row(DMesh3 m, double timeout) {
        var inner = J.Inner(m);
        var row = new Dictionary<string,object> {
            // the library this process really loaded (its commit), so that a row cannot be credited to the wrong arm
            ["lib"] = System.Reflection.CustomAttributeExtensions.GetCustomAttribute<System.Reflection.AssemblyInformationalVersionAttribute>(typeof(DMesh3).Assembly)?.InformationalVersion ?? "",
            ["tris_in"] = m.TriangleCount,
            ["twosided"] = J.TwoSided(m),
            ["inner"] = inner.GroupBy(s=>s.Class).ToDictionary(g=>g.Key, g=>g.Count()),
            ["unjudged"] = inner.Where(s=>s.Points.Count<J.MinPoints).GroupBy(J.Unjudged).ToDictionary(g=>g.Key, g=>g.Count()),
        };
        // (HOLLOW_REPAIR_ALL: also files without a judged inner shell, to see refusals that a hollow rule causes where there is no hollow)
        if (inner.All(s=>s.Points.Count<J.MinPoints) && Environment.GetEnvironmentVariable("HOLLOW_REPAIR_ALL") != "1") return row;
        var clock = Stopwatch.StartNew();
        var r = new MeshRobustRepair(new DMesh3(m)) { CancelF = ()=>clock.Elapsed.TotalSeconds>timeout };
        // an arm with the opt-in of PR 3339
        if (Environment.GetEnvironmentVariable("HOLLOW_RESOLVE_OPEN") == "1") Set(r, "ResolveOpenInputs", true);
        row["ok"] = r.Apply();
        row["repair_s"] = Math.Round(clock.Elapsed.TotalSeconds, 1);
        row["path"] = r.ResultPath.ToString();
        row["reason"] = r.ResultReason;
        row["flipped"] = r.ComponentsFlippedByNesting;
        foreach (var n in new[]{"HollowSpacesFilled","UnclearShellsFilled"}) { var v = Get(r, n); if (v != null) row[n] = v; }
        if (r.Mesh != null) { row["result"] = Digest(r.Mesh); row["volume"] = MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).x; }
        if (r.ResultPath != MeshRobustRepair.ResultPaths.None && r.Mesh != null && r.Mesh.TriangleCount > 0)
            row["shells"] = J.Judge(inner, r.Mesh, m.GetBounds().DiagonalLength, J.Soup(J.Weld(m)), (bool)row["ok"]);
        if (r.Mesh != null && r.Mesh.TriangleCount > 0) row["space"] = J.Space(m, inner, r.Mesh);
        return row;
    }
    // a digest of the result (coordinates bit for bit and triangles in order): does an arm change a result at all?
    static string Digest(DMesh3 m) {
        using var h = System.Security.Cryptography.IncrementalHash.CreateHash(System.Security.Cryptography.HashAlgorithmName.SHA256);
        foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); foreach (double x in new[]{p.x,p.y,p.z}) h.AppendData(BitConverter.GetBytes(x)); }
        foreach (int t in m.TriangleIndices()) { var q = m.GetTriangle(t); foreach (int x in new[]{q.a,q.b,q.c}) h.AppendData(BitConverter.GetBytes(x)); }
        return Convert.ToHexString(h.GetHashAndReset()).Substring(0, 16);
    }
    static object Get(object o, string name) => o.GetType().GetProperty(name)?.GetValue(o) ?? o.GetType().GetField(name)?.GetValue(o);
    static void Set(object o, string name, object value) {
        var f = o.GetType().GetField(name);
        if (f != null) f.SetValue(o, value);
        else (o.GetType().GetProperty(name) ?? throw new InvalidOperationException("this library has no " + name)).SetValue(o, value);
    }
    static int Main(string[] a) {
        if (a[0]=="plant") return Plant.Run() + Cells.Plant();
        if (a[0]=="cells") { Console.WriteLine(Cells.Row(StandardMeshReader.ReadMesh(a[1]), 120)); return 0; }
        double timeout = a.Length > 1 ? double.Parse(a[1], System.Globalization.CultureInfo.InvariantCulture) : 120;
        Console.WriteLine(JsonSerializer.Serialize(Row(StandardMeshReader.ReadMesh(a[0]), timeout)));
        return 0;
    }
}
