// Probe #2749 (never merged): refine the sound triangulation without moving it, fair it, back off where it folds or intersects
using System; using System.Collections.Generic; using System.Linq; using System.Diagnostics; using g3; using gs;
public static class Fair { static int T0Sliv; public static int IT=int.Parse(Environment.GetEnvironmentVariable("FIT")??"2");
  public class Out { public bool ok; public int[] tris; public double tMin, tMean; public int rounds; public string why=""; }
  static double Ang(DMesh3 m,int a,int b)=>LiepaHoleFill.NormalAngleR(LiepaHoleFill.UnitTriNormal(m,a),LiepaHoleFill.UnitTriNormal(m,b))*MathUtil.Rad2Deg;
  // m: mesh with the triangulated hole (fill = its triangles). Refine by splitting interior edges (geometry kept), fair, back off where not sound
  public static Out Run(DMesh3 m,int[] fill0,int[] loop,double target,int maxRounds=12,bool flips=false){
    T0Sliv=SmoothedHoleFill.CountSlivers(m,fill0); var fill=new HashSet<int>(fill0); var loopSet=new HashSet<int>(loop); var free=new List<int>();
    var pg=new Dictionary<int,int>(); foreach(int t in fill0) pg[t]=t;
    var sz=new Dictionary<int,double>(); for(int i=0;i<loop.Length;++i){ var a0=m.GetVertex(loop[i]); sz[loop[i]]=0.5*(a0.Distance(m.GetVertex(loop[(i+1)%loop.Length]))+a0.Distance(m.GetVertex(loop[(i+loop.Length-1)%loop.Length]))); }
    for(int pass=0; pass<30; ++pass){
      var q=new SortedDictionary<(double,int),int>();
      foreach(int t in fill.OrderBy(x=>x)){ var te=m.GetTriEdges(t); for(int j=0;j<3;++j){ int e=te[j]; var et=m.GetEdgeT(e); if(!fill.Contains(et.a)||et.b<0||!fill.Contains(et.b)) continue; var ev=m.GetEdgeV(e); double l=m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); if(l>1.4*0.5*(sz[ev.a]+sz[ev.b]) && Longest(m,et.a)<=l*(1+1e-9) && Longest(m,et.b)<=l*(1+1e-9)) q[(-l,e)]=e; } }
      if(q.Count==0) break; var touched=new HashSet<int>(); int n=0;
      foreach(var kv in q){ int e=kv.Value; if(!m.IsEdge(e)) continue; var et=m.GetEdgeT(e); if(touched.Contains(et.a)||touched.Contains(et.b)) continue;
        int pa=pg[et.a],pb=pg[et.b]; if(m.SplitEdge(e,out var info)!=MeshResult.Ok) continue; free.Add(info.vNew); { var ve=m.GetVertex(info.vNew); var ea=m.GetEdgeV(info.eNewBN); int o1=info.eNewBN>=0?(ea.a==info.vNew?ea.b:ea.a):-1; var ea2=m.GetEdgeV(e); int o2=ea2.a==info.vNew?ea2.b:ea2.a; sz[info.vNew]=0.5*(sz[o1]+sz[o2]); }
        fill.Add(info.eNewT2); if(info.eNewT3>=0) fill.Add(info.eNewT3); pg[info.eNewT2]=pa; pg[info.eNewT3]=pb; foreach(int x in new[]{et.a,et.b,info.eNewT2,info.eNewT3}) touched.Add(x); n++; }
      // Delaunay flips inside one parent triangle (the surface stays)
      for(int k=0;k<5;++k){ int fl=0; foreach(int t in fill.OrderBy(x=>x)){ var te=m.GetTriEdges(t); for(int j=0;j<3;++j){ int e=te[j]; var et=m.GetEdgeT(e); if(et.b<0||!fill.Contains(et.a)||!fill.Contains(et.b)||pg[et.a]!=pg[et.b]) continue;
          if(Delaunay(m,e)) continue; if(!Convex(m,e)) continue; if(m.FlipEdge(e,out _)==MeshResult.Ok) {fl++; break;} } } if(fl==0) break; }
      if(n==0) break;
    }
    var o=new Out{tris=fill.OrderBy(x=>x).ToArray()}; if(free.Count==0){o.why="no interior";return o;}
    free.Sort(); var p0=free.ToDictionary(v=>v,v=>m.GetVertex(v));
    // local: fill and one ring
    var sel=new HashSet<int>(o.tris); foreach(int v in loop) foreach(int t in m.VtxTrianglesItr(v)) sel.Add(t);
    var sub=new DSubmesh3(m,sel.OrderBy(x=>x).ToArray()); var L=sub.SubMesh;
    var c=m.GetVertex(loop[0]); double sc=1/target; foreach(int v in L.VertexIndices().ToList()) L.SetVertex(v,(L.GetVertex(v)-c)*sc);
    var lf=free.Select(v=>sub.MapVertexToSubmesh(v)).ToList(); var ls=new HashSet<int>(loop.Select(v=>sub.MapVertexToSubmesh(v)));
    var ord=lf.Zip(free,(a,b)=>(a,b)).OrderBy(x=>x.a).ToList();
    if(!BiharmonicHoleFill.solve_biharmonic(L,ls,ord.Select(x=>x.a).ToList(),Fair.IT)){o.why="solve slivers "+SmoothedHoleFill.CountSlivers(m,o.tris)+" T0 "+T0Sliv;return o;}
    var p1=ord.ToDictionary(x=>x.b,x=>L.GetVertex(x.a)/sc+c); var T=free.ToDictionary(v=>v,v=>1.0);
    for(int r=0;r<=maxRounds;++r){ o.rounds=r; foreach(int v in free) m.SetVertex(v,T[v]>=1?p1[v]:p0[v]+T[v]*(p1[v]-p0[v]));
      var bad=Bad(m,o.tris,fill); if(bad.Count==0){o.ok=true;break;}
      var vs=new HashSet<int>(); foreach(int t in bad){var tv=m.GetTriangle(t); for(int j=0;j<3;++j) if(T.ContainsKey(tv[j])) vs.Add(tv[j]);}
      // two rings around, smaller step there
      for(int k=0;k<2;++k) foreach(int v in vs.ToList()) foreach(int w in m.VtxVerticesItr(v)) if(T.ContainsKey(w)) vs.Add(w);
      if(vs.Count==0){o.why="loop only";break;}
      foreach(int v in vs) T[v]=T[v]<0.02?0:T[v]*0.5;
      for(int k=0;k<3;++k) foreach(int v in free){ double mn=1; foreach(int w in m.VtxVerticesItr(v)) if(T.TryGetValue(w,out double x)) mn=Math.Min(mn,x); T[v]=Math.Min(T[v],mn*1.5+0.05); }
    }
    if(!o.ok){ foreach(int v in free) m.SetVertex(v,p0[v]); o.why+=" kept flat"; T=free.ToDictionary(v=>v,v=>0.0); o.ok=Bad(m,o.tris,fill).Count==0;
      { int si=0,an=0,s0=SmoothedHoleFill.CountSlivers(m,o.tris); foreach(int t in o.tris) foreach(int nb in m.TriTrianglesItr(t)) if(nb>=0&&Ang(m,t,nb)>160) an++; int n2=0,ed=0; foreach(var p in MeshRepairMetrics.SelfIntersectionPairs(m)){n2++;} o.why+=$" slivers {s0} (T0 {T0Sliv}) angles {an} pairs {n2}"; } }
      o.tMin=T.Values.Min(); o.tMean=T.Values.Average(); return o; }
  static HashSet<int> Bad(DMesh3 m,int[] tris,HashSet<int> fill){ var bad=new HashSet<int>();
    var box=AxisAlignedBox3d.Empty; foreach(int t in tris) box.Contain(m.GetTriBounds(t)); var near=tris.ToList(); foreach(int t in m.TriangleIndices()) if(!fill.Contains(t)&&SmoothedHoleFill.BoxesTouch(m.GetTriBounds(t),box)) near.Add(t);
    var sub=new DSubmesh3(m){ComputeTriMaps=true}; sub.Compute(near); foreach(var p in MeshRepairMetrics.SelfIntersectionPairs(sub.SubMesh)){int a=sub.MapTriangleToBaseMesh(p.a),b=sub.MapTriangleToBaseMesh(p.b); if(fill.Contains(a))bad.Add(a); if(fill.Contains(b))bad.Add(b);}
    foreach(int t in tris){ foreach(int nb in m.TriTrianglesItr(t)) if(nb>=0&&Ang(m,t,nb)>160){bad.Add(t);} if(SmoothedHoleFill.CountSlivers(m,new[]{t})>0) bad.Add(t);} return bad; }
  static double Longest(DMesh3 m,int t){ Vector3d a=m.GetTriVertex(t,0),b=m.GetTriVertex(t,1),c=m.GetTriVertex(t,2); return Math.Max(a.Distance(b),Math.Max(b.Distance(c),c.Distance(a))); }
  static bool Delaunay(DMesh3 m,int e){ var ev=m.GetEdgeV(e); var ov=m.GetEdgeOpposingV(e); return A(m,ov.a,ev)+A(m,ov.b,ev)<=Math.PI+1e-6; }
  static double A(DMesh3 m,int o,Index2i ev)=>Vector3d.AngleR((m.GetVertex(ev.a)-m.GetVertex(o)).Normalized,(m.GetVertex(ev.b)-m.GetVertex(o)).Normalized);
  static bool Convex(DMesh3 m,int e){ var ev=m.GetEdgeV(e); var ov=m.GetEdgeOpposingV(e); Vector3d a=m.GetVertex(ev.a),b=m.GetVertex(ev.b),c=m.GetVertex(ov.a),d=m.GetVertex(ov.b); var n1=(d-c).Cross(a-c); var n2=(d-c).Cross(b-c); double s=(d-c).LengthSquared; return n1.Dot(n2)<0 && n1.Length>1e-3*s && n2.Length>1e-3*s; }
}

static class FairProbe {
  public static void Run(DMesh3 mesh,DMesh3 p,List<int> set,string key,IDictionary<string,object> row){

  var l=new MeshBoundaryLoops(p).Loops[0]; double e=l.Edges.Average(x=>p.GetEdgePoint(x,0).Distance(p.GetEdgePoint(x,1)));
  var bx=AxisAlignedBox3d.Empty; foreach(int t in set) bx.Contain(mesh.GetTriBounds(t)); double D=bx.DiagonalLength;
  // sharp share: length of input edges of more than 30 degrees at the loop's outer triangles, over all their edges
  double sh=0,tot=0; var se=new HashSet<int>(); foreach(int v in l.Vertices) foreach(int ed in p.VtxEdgesItr(v)) if(se.Add(ed)&&!p.IsBoundaryEdge(ed)){ var et=p.GetEdgeT(ed); double len=p.GetEdgePoint(ed,0).Distance(p.GetEdgePoint(ed,1)); tot+=len; if(Vector3d.AngleD(p.GetTriNormal(et.a),p.GetTriNormal(et.b))>30) sh+=len; }
  var inner=new DMesh3(p); var fi=new SmoothedHoleFill(inner,new MeshBoundaryLoops(inner).Loops[0]){TargetEdgeLength=e,ConstrainToHoleInterior=true}; bool iok=fi.Apply(); bool kept=iok&&fi.FillVertices.Length==0;
  var T=new DMesh3(p); var lf=new LiepaHoleFill(T,new MeshBoundaryLoops(T).Loops[0]); bool lok=lf.Apply(); var inTris=iok&&!kept?fi.FillTriangles:null;
  var orig=new DMeshAABBTree3(mesh,true);
  double[] M(DMesh3 m,int[] ft){ var rng=new Random(1); double[] ca=new double[ft.Length]; double s=0; for(int i=0;i<ft.Length;++i){s+=m.GetTriArea(ft[i]);ca[i]=s;} var fs=new HashSet<int>(ft); var ftree=new DMeshAABBTree3(m,true);
     double[] cr=new double[set.Count]; double s2=0; for(int i=0;i<set.Count;++i){s2+=mesh.GetTriArea(set[i]);cr[i]=s2;} double mean=0,max=0,nd=0; int N=400;
     Vector3d Pt(DMesh3 x,int t){double u=rng.NextDouble(),v=rng.NextDouble(); if(u+v>1){u=1-u;v=1-v;} Vector3d a=x.GetTriVertex(t,0); return a+u*(x.GetTriVertex(t,1)-a)+v*(x.GetTriVertex(t,2)-a);}
     int Pick(double[] c){int k=Array.BinarySearch(c,rng.NextDouble()*c[^1]); return Math.Min(k<0?~k:k,c.Length-1);}
     for(int i=0;i<N;++i){ int t=ft[Pick(ca)]; int nt=orig.FindNearestTriangle(Pt(m,t),out double d2); d2=Math.Sqrt(d2); mean+=d2; max=Math.Max(max,d2); nd+=Vector3d.AngleD(m.GetTriNormal(t),mesh.GetTriNormal(nt));
       int rt=set[Pick(cr)]; ftree.FindNearestTriangle(Pt(mesh,rt),out double e2); e2=Math.Sqrt(e2); mean+=e2; max=Math.Max(max,e2);} 
     double inA=0; foreach(int t in ft) foreach(int nb in m.TriTrianglesItr(t)) if(nb>=0) inA=Math.Max(inA,Vector3d.AngleD(m.GetTriNormal(t),m.GetTriNormal(nb)));
     return new[]{mean/(2*N)/D,max/D,nd/N,inA}; }
  string F(double[] a)=>$"mean {a[0]:F4} max {a[1]:F3} nrm {a[2]:F1} dih {a[3]:F0}";
  row[key+"_f_kept"]=kept; row[key+"_f_inner"]=iok; row[key+"_f_innerWhy"]=iok?"":"no inner fill"; row[key+"_f_loop"]=l.Vertices.Length; row[key+"_f_inClean"]=iok?MeshRobustRepair.NotCleanReason(inner,true):"-"; if(inTris!=null) row[key+"_f_IN"]=M(inner,inTris);
  { var N=new DMesh3(p); var ln=new MeshBoundaryLoops(N).Loops[0]; var sw1=Stopwatch.StartNew(); var fn=new SmoothedHoleFill(N,ln){TargetEdgeLength=e,ConstrainToHoleInterior=true,RefineAndFair=true}; bool nok=fn.Apply(); double t1=sw1.Elapsed.TotalMilliseconds; var N2=new DMesh3(p); var l2=new MeshBoundaryLoops(N2).Loops[0]; sw1.Restart(); new SmoothedHoleFill(N2,l2){TargetEdgeLength=e,ConstrainToHoleInterior=true}.Apply(); double t2=sw1.Elapsed.TotalMilliseconds;
    row[key+"_f_NEW"]=nok?M(N,fn.FillTriangles):null; row[key+"_f_NEWfaired"]=fn.RefinedAndFaired; row[key+"_f_NEWclean"]=nok?MeshRobustRepair.NotCleanReason(N,true):"-"; row[key+"_f_NEWms"]=t1; row[key+"_f_OFFms"]=t2; }
  if(!lok){row[key+"_f_liepa"]=false; return;}
  var a0=M(T,lf.FillTriangles); 
  var B=new DMesh3(p); var bf=new BiharmonicHoleFill(B,new MeshBoundaryLoops(B).Loops[0]){MaxFillTriangles=200000}; bool bok=bf.Apply(); double[] ab=bok?M(B,bf.FillTriangles):null;
  var C=new DMesh3(T); var sw=Stopwatch.StartNew(); var o=Fair.Run(C,lf.FillTriangles,l.Vertices,e); double ms=sw.Elapsed.TotalMilliseconds; double[] ac=o.ok?M(C,o.tris):null;
  string nc=o.ok?MeshRobustRepair.NotCleanReason(C,true):"-"; double[] ai=iok&&!kept?M(inner,fi.FillTriangles):null;

  // ideal arm: the removed surface's own triangles, inner vertices placed by the same smoothing from the border only
  { var S=new DMesh3(mesh); var ss=new HashSet<int>(set); var inn=new HashSet<int>(); foreach(int t in set){var tv=mesh.GetTriangle(t); for(int j=0;j<3;++j) if(mesh.VtxTrianglesItr(tv[j]).All(ss.Contains)&&!mesh.IsBoundaryVertex(tv[j])) inn.Add(tv[j]);}
    var bl=new HashSet<int>(); foreach(int t in set){var tv=mesh.GetTriangle(t); for(int j=0;j<3;++j) if(!inn.Contains(tv[j])) bl.Add(tv[j]);}
    var sel=new HashSet<int>(set); foreach(int v in bl) foreach(int t in mesh.VtxTrianglesItr(v)) sel.Add(t);
    var sub=new DSubmesh3(S,sel.OrderBy(x=>x).ToArray()); var L=sub.SubMesh; var c0=S.GetVertex(bl.Min()); foreach(int v in L.VertexIndices().ToList()) L.SetVertex(v,(L.GetVertex(v)-c0)/e);
    var o2=inn.Select(v=>(a:sub.MapVertexToSubmesh(v),b:v)).OrderBy(x=>x.a).ToList(); bool sok=inn.Count>0&&BiharmonicHoleFill.solve_biharmonic(L,new HashSet<int>(bl.Select(v=>sub.MapVertexToSubmesh(v))),o2.Select(x=>x.a).ToList(),Fair.IT);
    if(sok){ foreach(var x in o2) S.SetVertex(x.b,L.GetVertex(x.a)*e+c0); row[key+"_f_ID"]=M(S,set.ToArray()); } }
  bool sharpAny=false; foreach(int v in l.Vertices) foreach(int ed in p.VtxEdgesItr(v)) if(!p.IsBoundaryEdge(ed)){ var et=p.GetEdgeT(ed); if(Vector3d.AngleD(p.GetTriNormal(et.a),p.GetTriNormal(et.b))>30) sharpAny=true; }
  row[key+"_f_liepa"]=true; row[key+"_f_kept"]=kept; row[key+"_f_inner"]=iok; row[key+"_f_loop"]=l.Vertices.Length; row[key+"_f_sharp"]=sh/tot; row[key+"_f_sharpAny"]=sharpAny; row[key+"_f_T0"]=a0; row[key+"_f_IN"]=ai; row[key+"_f_BH"]=ab; row[key+"_f_RF"]=ac; row[key+"_f_clean"]=nc; row[key+"_f_t"]=new[]{o.tMin,o.tMean}; row[key+"_f_rounds"]=o.rounds; row[key+"_f_why"]=o.why; row[key+"_f_n"]=o.tris.Length; row[key+"_f_ms"]=ms;
  } }
