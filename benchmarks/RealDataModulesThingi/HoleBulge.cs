using System; using System.Collections.Generic; using System.Linq; using g3; using gs;
// Measurement of #3930 (hole bulging), not for master. Arms: L library, S copy with the switch off (must equal L), H held rings, R constrained + refine and fair, P flat rim gets a flat fill, Q strict P, C only where all triangles at the rim lie in its plane, M as P but only where less than half of the rim slopes away.
static class HoleBulge {
 static double DP(DMeshAABBTree3 t, Vector3d p){ int id=t.FindNearestTriangle(p); return Math.Sqrt(MeshQueries.TriangleDistance(t.Mesh,id,p).DistanceSquared); }
 static ulong Hash(DMesh3 m){ ulong h=1469598103934665603UL; void A(long v){ h=(h^(ulong)v)*1099511628211UL; } foreach(int v in m.VertexIndices()){ var p=m.GetVertex(v); A(v);A(BitConverter.DoubleToInt64Bits(p.x));A(BitConverter.DoubleToInt64Bits(p.y));A(BitConverter.DoubleToInt64Bits(p.z)); } foreach(int t in m.TriangleIndices()){ var q=m.GetTriangle(t); A(t);A(q.a);A(q.b);A(q.c);} return h; }
 static double Diam(DMesh3 m, EdgeLoop l){ var b=AxisAlignedBox3d.Empty; foreach(int v in l.Vertices) b.Contain(m.GetVertex(v)); return b.DiagonalLength; }
 static double Edge(DMesh3 m, EdgeLoop l){ double e=0; int n=l.Vertices.Length; for(int i=0;i<n;i++) e+=m.GetVertex(l.Vertices[i]).Distance(m.GetVertex(l.Vertices[(i+1)%n])); return e/n; }
 // arms: L library, S copy switched off, H copy with held rings, R existing option
 public static int PerKind=2; static void Hole(string id,string kind,int n,DMesh3 holed,int[] loopV,Func<Vector3d,double> dist,bool flat,bool si,string arms="fL"){ if(n>=PerKind) return; foreach(double fine in P.Fines) P.Hole($"{id} {kind} {n} x{fine}",holed,loopV,fine,true,P.Which,dist,Gone); }
 // share of the rim's length whose triangle outside slopes away from the rim's plane by 5 to 60 degrees (a dome or a cone goes on there)
        static DMesh3 Wedge(double degrees, int n, int k, double at, double hole, int seed)
        {
            var random = new Random(seed);
            double h = Math.Tan(degrees * Math.PI / 360);
            var m = new DMesh3();
            var id = new int[2, n + 1, k + 1];
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; j <= k; ++j)
                        id[side, i, j] = side == 1 && j == 0 ? id[0, i, 0] : m.AppendVertex(new Vector3d(2.0 * i / n, (double)j / k, (side == 0 ? h : -h) * j / k));
            void Triangle(int a, int b, int c, bool turned)
            {
                if (a != b && b != c && c != a) m.AppendTriangle(a, turned ? c : b, turned ? b : c);
            }
            void Quad(int a, int b, int c, int d, bool turned, bool other = false)
            {
                if (other) { Triangle(b, c, d, turned); Triangle(b, d, a, turned); }
                else { Triangle(a, b, c, turned); Triangle(a, c, d, turned); }
            }
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < k; ++j) Quad(id[side, i, j], id[side, i + 1, j], id[side, i + 1, j + 1], id[side, i, j + 1], side == 1, random.Next(2) == 0);
            for (int i = 0; i < n; ++i) Quad(id[0, i, k], id[0, i + 1, k], id[1, i + 1, k], id[1, i, k], false);
            for (int j = 0; j < k; ++j) {
                Quad(id[0, 0, j], id[0, 0, j + 1], id[1, 0, j + 1], id[1, 0, j], false);
                Quad(id[0, n, j], id[0, n, j + 1], id[1, n, j + 1], id[1, n, j], true);
            }
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).Distance(new Vector3d(at, 0, 0)) < hole) m.RemoveTriangle(t, true, false);
            return new DMesh3(m, true);
        }

 static void Revolved(string name,int n,(double r,double z)[] prof,int keep){ var m=new DMesh3(); foreach(var q in prof) for(int i=0;i<n;i++) m.AppendVertex(new Vector3d(q.r*Math.Cos(2*Math.PI*i/n),q.r*Math.Sin(2*Math.PI*i/n),q.z)); var top=new List<int>(); int k; for(k=0;k+1<prof.Length;k++) for(int i=0;i<n;i++){ int a=k*n+i,b=k*n+(i+1)%n; int t1=m.AppendTriangle(a,b,b+n),t2=m.AppendTriangle(a,b+n,a+n); if(k>=keep-1){top.Add(t1);top.Add(t2);} }
   int c0=m.AppendVertex(new Vector3d(0,0,prof[0].z)),c1=m.AppendVertex(new Vector3d(0,0,prof[^1].z)); for(int i=0;i<n;i++){ m.AppendTriangle(c0,(i+1)%n,i); top.Add(m.AppendTriangle(c1,k*n+i,k*n+(i+1)%n)); } var whole=new DMesh3(m); if(!Punch(m,top,out var h,out var lv)) throw new Exception("canary "+name); var tr=new DMeshAABBTree3(whole,true); Hole(name,"W",0,h,lv,p=>DP(tr,p),true,true); }
 static double Sloped(DMesh3 hm,int[] lv){ var pts=lv.Select(v=>hm.GetVertex(v)).ToArray(); Vector3d c=pts.Aggregate(Vector3d.Zero,(s,p)=>s+p)/pts.Length, nn=Vector3d.Zero; for(int k=0;k<pts.Length;k++) nn+=(pts[k]-c).Cross(pts[(k+1)%pts.Length]-c); nn.Normalize(); double all=0,sl=0; foreach(int e in EdgeLoop.FromVertices(hm,lv).Edges){ int t=hm.GetEdgeT(e).a; double len=hm.GetEdgePoint(e,0).Distance(hm.GetEdgePoint(e,1)); double ang=Math.Acos(Math.Min(1,Math.Abs(hm.GetTriNormal(t).Dot(nn))))*180/Math.PI; all+=len; if(ang>5&&ang<60) sl+=len; } return all>0?sl/all:0; }
 // Q: every triangle at the rim lies in the rim's plane (5 degrees) or stands at more than 60 degrees to it
 static bool RimClear(DMesh3 hm,EdgeLoop l,int[] lv,double d,double upper=60){ var pts=lv.Select(v=>hm.GetVertex(v)).ToArray(); Vector3d c=pts.Aggregate(Vector3d.Zero,(s,p)=>s+p)/pts.Length, nn=Vector3d.Zero; for(int k=0;k<pts.Length;k++) nn+=(pts[k]-c).Cross(pts[(k+1)%pts.Length]-c); nn.Normalize(); foreach(int e in EdgeLoop.FromVertices(hm,lv).Edges){ int t=hm.GetEdgeT(e).a; double ang=Math.Acos(Math.Min(1,Math.Abs(hm.GetTriNormal(t).Dot(nn))))*180/Math.PI; if(ang>5&&ang<upper) return false; } return true; }
 static bool RimFlat(DMesh3 m,int[] lv,double d){ var pts=lv.Select(v=>m.GetVertex(v)).ToArray(); Vector3d c=pts.Aggregate(Vector3d.Zero,(s,p)=>s+p)/pts.Length, nn=Vector3d.Zero; for(int k=0;k<pts.Length;k++) nn+=(pts[k]-c).Cross(pts[(k+1)%pts.Length]-c); double len=nn.Normalize(); return len>1e-6*d*d&&pts.All(p=>Math.Abs((p-c).Dot(nn))<1e-3*d); }
 static Vector3d[] Gone=new Vector3d[0]; static int FlatRims;
 static bool Punch(DMesh3 m, IList<int> tris, out DMesh3 holed, out int[] loopV){ holed=new DMesh3(m); loopV=null; var set=new HashSet<int>(tris); Gone=tris.Select(t=>m.GetTriCentroid(t)).Concat(tris.SelectMany(t=>{var q=m.GetTriangle(t);return new[]{m.GetVertex(q.a),m.GetVertex(q.b),m.GetVertex(q.c)};})).ToArray();
  foreach(int t in tris) if(holed.RemoveTriangle(t,true,false)!=MeshResult.Ok) return false; if(!holed.IsClosed()){ var L=new MeshBoundaryLoops(holed); if(L.Count!=1||L.SawOpenSpans) return false; loopV=L[0].Vertices; if(loopV.Distinct().Count()!=loopV.Length) return false; return holed.CheckValidity(false,FailMode.ReturnOnly);} return false; }
 static List<int> Disc(DMesh3 m,int seed,int k,Func<int,bool> ok){ var o=new List<int>{seed}; var s=new HashSet<int>{seed}; for(int i=0;i<o.Count&&o.Count<k;i++){ var nb=m.GetTriNeighbourTris(o[i]); for(int j=0;j<3;j++) if(nb[j]>=0&&ok(nb[j])&&s.Add(nb[j])&&o.Count<k) o.Add(nb[j]); } return o; }
 public static void Run(string[] a){ System.Threading.Thread.CurrentThread.CurrentCulture=System.Globalization.CultureInfo.InvariantCulture;
  if(a[0]=="canary"){ var g=new GridBox3Generator(){Box=new Box3d(Vector3d.Zero,Vector3d.One),EdgeVertices=4,NoSharedVertices=false}; var b=g.Generate().MakeDMesh(); var tr=b.TriangleIndices().Where(t=>{var c=b.GetTriCentroid(t);return c.z>0.99&&Math.Abs(c.x)<0.45&&Math.Abs(c.y)<0.45;}).ToList(); Punch(b,tr,out var h,out var lv); var tb=new DMeshAABBTree3(b,true); Hole("box","F",0,h,lv,p=>DP(tb,p),true,true);
   int n=32; var m=new DMesh3(); for(int r=0;r<2;r++)for(int i=0;i<n;i++)m.AppendVertex(new Vector3d(Math.Cos(2*Math.PI*i/n),Math.Sin(2*Math.PI*i/n),2*r)); for(int i=0;i<n;i++){int p=i,q=(i+1)%n;m.AppendTriangle(p,q,q+n);m.AppendTriangle(p,q+n,p+n);} int c0=m.AppendVertex(Vector3d.Zero),c1=m.AppendVertex(new Vector3d(0,0,2)); var top=new List<int>(); for(int i=0;i<n;i++){m.AppendTriangle(c0,(i+1)%n,i); top.Add(m.AppendTriangle(c1,i+n,(i+1)%n+n));} Punch(m,top,out h,out lv); var tm=new DMeshAABBTree3(m,true); Hole("cyl","W",0,h,lv,p=>DP(tm,p),true,true);
   // the rule must leave the cap of a sphere alone and must fill the lid of a flat frustum (walls at 20 degrees) flat
   Revolved("sph",32,Enumerable.Range(0,18).Select(i=>(-85+i*10)*Math.PI/180).Select(x=>(Math.Cos(x),Math.Sin(x))).ToArray(),14); Revolved("fru",4,new[]{(3.0,0.0),(2.0,0.364),(1.0,0.728)},3);{ var c=Wedge(0.7,8,9,1,0.39,70); var l=new MeshBoundaryLoops(c)[0]; P.Hole("canary wedge",c,l.Vertices,3.0/8/l.Edges.Average(x=>c.GetEdgePoint(x,0).Distance(c.GetEdgePoint(x,1))),true,null,p=>0,new Vector3d[0]); }
   if(Environment.GetEnvironmentVariable("PIERCE")=="wedges"){ var R=new Random(43763); for(int i=0;i<404;i++){ var w=i<4?new[]{(0.7,8,9,1.0,0.39,70),(0.9,10,9,1.28,0.38,30),(0.7,7,6,0.75,0.23,1586),(0.7,8,9,1.0,0.39,71)}[i]:(0.4+R.NextDouble(),6+R.Next(6),5+R.Next(6),0.5+R.NextDouble(),0.2+0.25*R.NextDouble(),i); DMesh3 c; try{ c=Wedge(w.Item1,w.Item2,w.Item3,w.Item4,w.Item5,w.Item6); }catch(Exception){ continue; } var L=new MeshBoundaryLoops(c); if(L.Count!=1) continue; var l=L[0]; P.Hole("wedge"+i,c,l.Vertices,3.0/8/l.Edges.Average(x=>c.GetEdgePoint(x,0).Distance(c.GetEdgePoint(x,1))),true,null,p=>0,new Vector3d[0]); } }
   return; }
  string id=System.IO.Path.GetFileNameWithoutExtension(a[1]); DMesh3 M=StandardMeshReader.ReadMesh(a[1]); M=new DMesh3(M,true); var rnd=new Random(3930+(int)(long.Parse(id)%1000003)); bool clean=!MeshRepairMetrics.HasSelfIntersections(M);
  if(a[0]=="A"){ if(!M.IsClosed()){Console.WriteLine("{\"verdict\":\"notclosed\"}");return;} var tree=new DMeshAABBTree3(M,true); Func<Vector3d,double> D=p=>DP(tree,p); double A=M.TriangleIndices().Sum(t=>M.GetTriArea(t));
   var grp=new Dictionary<int,int>(); var G=new List<List<int>>(); foreach(int t in M.TriangleIndices()){ if(grp.ContainsKey(t))continue; Vector3d nn=M.GetTriNormal(t); double c=nn.Dot(M.GetTriCentroid(t)),tol=1e-5*M.CachedBounds.DiagonalLength; var o=new List<int>{t}; grp[t]=G.Count; for(int i=0;i<o.Count;i++){ var nb=M.GetTriNeighbourTris(o[i]); for(int j=0;j<3;j++) if(nb[j]>=0&&!grp.ContainsKey(nb[j])&&M.GetTriNormal(nb[j]).Dot(nn)>0.999999&&Math.Abs(nn.Dot(M.GetTriCentroid(nb[j]))-c)<tol){grp[nb[j]]=G.Count;o.Add(nb[j]);} } G.Add(o); }
   Console.WriteLine("{\"verdict\":\"ok\",\"model\":\""+$"{M.TriangleCount} {G.Count} {clean}"+"\"}"); int cap=Math.Max(4,(int)(0.15*M.TriangleCount)); var T=M.TriangleIndices().ToArray();
   void Kind(string kind,Func<List<int>> pick,Func<List<int>,bool> isFlat){ int got=0; var seen=new HashSet<int>(); for(int q=0;q<200&&got<4;q++){ var tr=pick(); if(tr==null||tr.Count<2||tr.Count>cap||!seen.Add(tr.Min())) continue; if(!Punch(M,tr,out var h,out var lv)) continue; Hole(id,kind,got,h,lv,D,isFlat(tr),clean); got++; } }
   // Y (#4376): holes beside a place where the model crosses itself already: the crossing triangle stays, the hole starts one to three triangles away
   if(!clean){ var X=MeshRepairMetrics.SelfIntersectionPairs(M).SelectMany(x=>new[]{x.a,x.b}).Distinct().OrderBy(x=>x).ToArray(); var XS=new HashSet<int>(X); int got=0; var seen=new HashSet<int>(); for(int q=0;q<400&&got<10;q++){ int t0=X[rnd.Next(X.Length)],t=t0; int st=1+rnd.Next(3); for(int i=0;i<st;i++){ int nb=M.GetTriNeighbourTris(t)[rnd.Next(3)]; if(nb>=0) t=nb; } if(XS.Contains(t)) continue; var tr=Disc(M,t,2+rnd.Next(30),u=>!XS.Contains(u)); if(tr.Count<2||!seen.Add(tr.Min())||!Punch(M,tr,out var h,out var lv)) continue; Hole(id,"Y",got++,h,lv,D,false,false); } }
   var inner=G.Where(g=>g.Count>=6).ToArray(); if(inner.Length>0) Kind("F",()=>{var g=inner[rnd.Next(inner.Length)];int gi=grp[g[0]];return Disc(M,g[rnd.Next(g.Count)],2+rnd.Next(Math.Min(40,g.Count/2)),t=>grp[t]==gi);},x=>true);
   Kind("C",()=>Disc(M,T[rnd.Next(T.Length)],4+rnd.Next(57),t=>true),x=>x.All(t=>grp[t]==grp[x[0]]));
   // T: a cap cut off by a plane (flat rim, the missing part is not flat): the case against a flat fill
   { int got=0; for(int q=0;q<60&&got<2;q++){ Vector3d n=new Vector3d(rnd.NextDouble()-0.5,rnd.NextDouble()-0.5,rnd.NextDouble()-0.5); if(rnd.Next(2)==0){ int ax=rnd.Next(3); n=ax==0?Vector3d.AxisX:ax==1?Vector3d.AxisY:Vector3d.AxisZ; if(rnd.Next(2)==0) n=-n; } n.Normalize();
      double hi=double.MinValue,lo=double.MaxValue; foreach(int v in M.VertexIndices()){ double x=n.Dot(M.GetVertex(v)); hi=Math.Max(hi,x); lo=Math.Min(lo,x);} double h=hi-(0.01+0.09*rnd.NextDouble())*(hi-lo);
      var cutm=new DMesh3(M); var pc=new MeshPlaneCut(cutm,n*h,n); try{ if(!pc.Cut()) continue; }catch(Exception){continue;} if(cutm.TriangleCount==0) continue; var L=new MeshBoundaryLoops(cutm); if(L.Count!=1||L.SawOpenSpans) continue; var lv=L[0].Vertices; if(lv.Distinct().Count()!=lv.Length) continue;
      var gone=M.VertexIndices().Select(v=>M.GetVertex(v)).Concat(M.TriangleIndices().Select(t=>M.GetTriCentroid(t))).Where(p=>n.Dot(p)>h).ToArray(); double dd=Diam(cutm,L[0]); double deep=gone.Length==0?0:gone.Max(p=>n.Dot(p)-h)/dd; if(deep<0.02) continue; Gone=gone; Hole(id,"T",got++,cutm,lv,D,false,clean,"fL"); } }
   var whole=G.Where(g=>g.Count>=2&&g.Sum(t=>M.GetTriArea(t))>1e-3*A).ToArray(); if(whole.Length>0) Kind("W",()=>whole[rnd.Next(whole.Length)],x=>true);
   // U: four more caps, all cut along an axis and up to 30 % deep: these leave right-angled rims far more often
   { int got=0; for(int q=0;q<60&&got<4;q++){ int ax=rnd.Next(3); Vector3d n=ax==0?Vector3d.AxisX:ax==1?Vector3d.AxisY:Vector3d.AxisZ; if(rnd.Next(2)==0) n=-n; double hi=double.MinValue,lo=double.MaxValue; foreach(int v in M.VertexIndices()){ double x=n.Dot(M.GetVertex(v)); hi=Math.Max(hi,x); lo=Math.Min(lo,x);} double h=hi-(0.01+0.29*rnd.NextDouble())*(hi-lo);
      var cutm=new DMesh3(M); var pc=new MeshPlaneCut(cutm,n*h,n); try{ if(!pc.Cut()) continue; }catch(Exception){continue;} if(cutm.TriangleCount==0) continue; var L=new MeshBoundaryLoops(cutm); if(L.Count!=1||L.SawOpenSpans) continue; var lv=L[0].Vertices; if(lv.Distinct().Count()!=lv.Length) continue;
      var gone=M.VertexIndices().Select(v=>M.GetVertex(v)).Concat(M.TriangleIndices().Select(t=>M.GetTriCentroid(t))).Where(p=>n.Dot(p)>h).ToArray(); double dd=Diam(cutm,L[0]); double deep=gone.Length==0?0:gone.Max(p=>n.Dot(p)-h)/dd; if(deep<0.02) continue; Gone=gone; Hole(id,"U",got++,cutm,lv,D,false,clean); } }
   // S and B, the cases against rule E: the face is still beside the hole, but the missing part was not flat. S: everything above the plane of a flat face is cut off (a boss, the
   // upper part of a step). B: a boss or a pocket that a flat face surrounds is taken out
   { int got=0; var seen=new HashSet<int>(); if(whole.Length>0) for(int q=0;q<100&&got<4;q++){ var g=whole[rnd.Next(whole.Length)]; if(!seen.Add(g[0])) continue; Vector3d n=M.GetTriNormal(g[0]); double h=g.Average(t=>n.Dot(M.GetTriCentroid(t)));
      var cutm=new DMesh3(M); var pc=new MeshPlaneCut(cutm,n*h,n); try{ if(!pc.Cut()) continue; }catch(Exception){continue;} if(cutm.TriangleCount==0) continue; var L=new MeshBoundaryLoops(cutm); if(L.Count!=1||L.SawOpenSpans) continue; var lv=L[0].Vertices; if(lv.Distinct().Count()!=lv.Length) continue;
      var gone=M.VertexIndices().Select(v=>M.GetVertex(v)).Concat(M.TriangleIndices().Select(t=>M.GetTriCentroid(t))).Where(p=>n.Dot(p)>h).ToArray(); double dd=Diam(cutm,L[0]); double deep=gone.Length==0?0:gone.Max(p=>n.Dot(p)-h)/dd; if(deep<0.02) continue; Gone=gone; Hole(id,"S",got++,cutm,lv,D,false,clean); } }
   { int got=0; var seen=new HashSet<int>(); if(whole.Length>0) for(int q=0;q<100&&got<4;q++){ int gi=grp[whole[rnd.Next(whole.Length)][0]]; if(!seen.Add(gi)) continue; var done=new HashSet<int>(G[gi]);
      foreach(int t0 in G[gi]){ var nb0=M.GetTriNeighbourTris(t0); for(int j=0;j<3&&got<4;j++){ if(nb0[j]<0||!done.Add(nb0[j])) continue; var part=new List<int>{nb0[j]}; for(int i=0;i<part.Count;i++){ var nb=M.GetTriNeighbourTris(part[i]); for(int k=0;k<3;k++) if(nb[k]>=0&&done.Add(nb[k])) part.Add(nb[k]); }
        if(part.Count>cap||!Punch(M,part,out var h,out var lv)) continue; Hole(id,"B",got++,h,lv,D,false,clean); } } } } }
  else { var L=new MeshBoundaryLoops(M); Console.WriteLine("{\"verdict\":\"ok\",\"model\":\""+$"{M.TriangleCount} {L.Count} {clean}"+"\"}"); int n=0; foreach(int i in Enumerable.Range(0,L.Count).OrderBy(x=>rnd.Next())){ var lv=L[i].Vertices; if(lv.Length<3||lv.Distinct().Count()!=lv.Length||n>=10) continue; if(!(Diam(M,L[i])>0)) continue;
    var pts=lv.Select(v=>M.GetVertex(v)).ToArray(); Vector3d nn=Vector3d.Zero; for(int k=0;k<pts.Length;k++) nn+=pts[k].Cross(pts[(k+1)%pts.Length]-pts[k]*0); // Newell
    Vector3d c=pts.Aggregate(Vector3d.Zero,(s,p)=>s+p)/pts.Length; nn=Vector3d.Zero; for(int k=0;k<pts.Length;k++) nn+=(pts[k]-c).Cross(pts[(k+1)%pts.Length]-c); double len=nn.Normalize(); double d=Diam(M,L[i]); bool flat=len>1e-6*d*d&&pts.All(p=>Math.Abs((p-c).Dot(nn))<0.01*d);
    Hole(id,"N",n++,M,lv,p=>Math.Abs((p-c).Dot(nn)),flat,clean,"fL"); } }
 } }
