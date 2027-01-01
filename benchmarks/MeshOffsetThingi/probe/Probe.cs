// Review of PR 4831: one library per process (old = master 6a4cfd03, new = the PR's head); see ../Program.cs
using System; using System.Collections.Generic; using System.Diagnostics; using System.IO; using System.Linq; using System.Reflection; using System.Security.Cryptography; using System.Threading; using g3; using gs;
static class P {
  const BindingFlags BF = BindingFlags.Instance|BindingFlags.Static|BindingFlags.Public|BindingFlags.NonPublic;
  static void Hook(string n, object v){ var f=typeof(DualContouring).GetField(n,BF); if(f!=null) f.SetValue(null,v); }
  static int Runs(bool reset=false){ var f=typeof(DualContouring).GetField("ParallelSurfaceRunsForTests",BF); if(f==null) return -1; int r=(int)f.GetValue(null); if(reset) f.SetValue(null,0); return r; }
  class H { IncrementalHash h=IncrementalHash.CreateHash(HashAlgorithmName.SHA256); byte[] b=new byte[1<<16]; int n;
    public void L(long v){ if(n+8>b.Length){h.AppendData(b,0,n);n=0;} BitConverter.TryWriteBytes(new Span<byte>(b,n,8),v); n+=8; }
    public void D(double v)=>L(BitConverter.DoubleToInt64Bits(v)); public void V(Vector3d v){D(v.x);D(v.y);D(v.z);}
    public string Done(){h.AppendData(b,0,n); return BitConverter.ToString(h.GetHashAndReset()).Replace("-","").Substring(0,16);} }
  static void Mesh(H h, DMesh3 m){ if(m==null){h.L(-7);return;} h.L(m.VertexCount);h.L(m.MaxVertexID);h.L(m.TriangleCount);h.L(m.MaxTriangleID);h.L(m.EdgeCount);h.L(m.MaxEdgeID);h.L(m.Timestamp);h.L(m.ShapeTimestamp);h.L(m.HasVertexNormals?1:0);
    for(int v=0;v<m.MaxVertexID;++v) if(m.IsVertex(v)){h.L(v);h.V(m.GetVertex(v)); foreach(int e in m.VtxEdgesItr(v))h.L(e); h.L(-1);}
    for(int t=0;t<m.MaxTriangleID;++t) if(m.IsTriangle(t)){var a=m.GetTriangle(t);var e=m.GetTriEdges(t);h.L(t);h.L(a.a);h.L(a.b);h.L(a.c);h.L(e.a);h.L(e.b);h.L(e.c);}
    for(int i=0;i<m.MaxEdgeID;++i) if(m.IsEdge(i)){var e=m.GetEdge(i);h.L(i);h.L(e.a);h.L(e.b);h.L(e.c);h.L(e.d);} }
  // every public number, flag and status of an operation (times left out)
  static void Fields(H h, object o, bool all=false){ foreach(var f in o.GetType().GetFields(BindingFlags.Instance|BindingFlags.Public).OrderBy(f=>f.Name,StringComparer.Ordinal)) One(h,f.Name,f.FieldType,()=>f.GetValue(o));
    foreach(var p in o.GetType().GetProperties(BindingFlags.Instance|BindingFlags.Public).OrderBy(f=>f.Name,StringComparer.Ordinal)) if(p.GetIndexParameters().Length==0) One(h,p.Name,p.PropertyType,()=>p.GetValue(o)); }
  static void One(H h,string n,Type t,Func<object> g){ if(n=="ParallelCompute"||n=="UseParallel"||n.Contains("Millisec")||n.Contains("Seconds")) return; if(t.IsEnum){h.L(Convert.ToInt64(g()));return;} if(t==typeof(double)){h.D((double)g());return;} if(t==typeof(int)||t==typeof(long)||t==typeof(bool)){h.L(Convert.ToInt64(g()));return;} if(t==typeof(string)){h.L(((string)g()??"~").Aggregate(7L,(a,c)=>a*31+c));return;} if(t==typeof(List<Vector3i>)){var l=(List<Vector3i>)g(); if(l==null)h.L(-9); else foreach(var c in l){h.L(c.x);h.L(c.y);h.L(c.z);} } }
  static object Priv(object o,string n)=>o.GetType().GetField(n,BF).GetValue(o);
  static string DC(DualContouring dc, string extra=""){ var h=new H(); Mesh(h,dc.Mesh); Fields(h,dc); foreach(char c in extra)h.L(c);
    foreach(string n in new[]{"genMass","genPlane","genLast"}){ var l=(List<Vector3d>)Priv(dc,n); if(l==null)h.L(-3); else foreach(var v in l)h.V(v);} var gp=(List<int>)Priv(dc,"genPatches"); if(gp!=null)foreach(int i in gp)h.L(i);
    foreach(int t in dc.coveredTriangles)h.L(t); foreach(int t in dc.edgeVertexIds)h.L(t); h.L(dc.coveredTriangles.Count);
    var lc=(Array)Priv(dc,"lastCellList"); if(dc.Mesh!=null){h.L(lc.Length); foreach(object c in lc){var m=(Vector3i)c.GetType().GetField("Min").GetValue(c);h.L(m.x);h.L(m.y);h.L(m.z);}}
    return h.Done(); }
  class Fn:ImplicitFunction3d{public Func<Vector3d,double> F; public double Value(ref Vector3d p)=>F(p);}
  static uint Mix(int a,int b,int c,int s){ unchecked{ uint x=(uint)(a*73856093^b*19349663^c*83492791^s*1540483477); x^=x>>13;x*=0x5bd1e995;x^=x>>15;x*=0x27d4eb2d;x^=x>>16; return x;} }
  static double U(int a,int b,int c,int s)=>Mix(a,b,c,s)/4294967296.0;

  class Case { public string Name; public Func<DualContouring> Make; }
  static Case Build(int s, int big=0){ // one random scene
    var r=new Random(s*7919+13); int N=big>0?big:6+r.Next(12); int kind=r.Next(8); int cand=r.Next(7); int herm=r.Next(7); var off=new Vector3i(0,0,0);
    switch(r.Next(6)){case 1:off=new Vector3i(-N/2,-N/2,-N/2);break;case 2:off=new Vector3i(-(1<<20)+2,5,-7);break;case 3:off=new Vector3i((1<<20)-N-3,(1<<20)-N-3,(1<<20)-N-3);break;case 4:off=new Vector3i((1<<20)-N+2,0,0);break;}
    if(big>0){cand=r.Next(3);off=new Vector3i(0,0,0);}
    double k1=0.2+r.NextDouble()*0.7,k2=0.2+r.NextDouble()*0.7,ph=r.NextDouble()*6; double amp=new[]{0,0.15,0.5,1.5}[r.Next(4)]; var c0=new Vector3d(N/2.0+r.NextDouble()-.5,N/2.0+r.NextDouble()-.5,N/2.0+r.NextDouble()-.5); double R=N*(0.2+0.25*r.NextDouble());
    bool less=r.Next(2)==0; double iso=r.Next(3)==0?0.25:0; double scale=new[]{1.0,1.0,1e-40,1e40,Math.Pow(2,-60)}[r.Next(5)];
    Func<Vector3d,double> f=p=>{ double v; var q=p-c0; switch(kind){
      case 0:v=q.Length-R;break; case 1:v=Math.Round(Math.Abs(q.x)+Math.Abs(q.y)+Math.Abs(q.z)-R);break; case 2:v=Math.Max(Math.Abs(q.x),Math.Max(Math.Abs(q.y),Math.Abs(q.z)))-Math.Round(R);break;
      case 3:v=Math.Min(q.Length-R*0.6,(q-new Vector3d(R*.9,R*.3,0)).Length-R*0.5);break; case 4:v=Math.Max(q.Length-R*1.1,Math.Sin(k1*p.x+ph)*Math.Cos(k2*p.y)+Math.Sin(k2*p.z));break;
      case 5:v=Math.Max(q.Length-R,-(q.Length-R+0.7));break; case 6:{double a=Math.Abs(q.x*.8+q.y*.6)-R*.7,b=Math.Abs(-q.x*.6+q.y*.8)-R*.5,c=Math.Abs(q.z)-R*.4;v=Math.Max(a,Math.Max(b,c));break;} default:v=q.Length-R;break;} return v; };
    bool nan=r.Next(8)==0, inf=r.Next(8)==0;
    Func<Vector3i,double> node=n=>{ int x=n.x-off.x,y=n.y-off.y,z=n.z-off.z; double v=f(new Vector3d(x,y,z)); if(amp>0) v+=amp*(U(x,y,z,s)-.5); if(kind==1)v=Math.Round(v); double u=U(x,y,z,s+5); if(nan&&u<.01)v=double.NaN; else if(inf&&u<.02)v=double.NegativeInfinity; else if(inf&&u>.98)v=double.PositiveInfinity;
      if((x<=0||y<=0||z<=0||x>=N||y>=N||z>=N)&&!(cand==6)) v=1e3; return (less?v:-v)*scale+iso; };
    Func<double,bool> ins=v=>less?v<iso:v>iso;
    var cells=new List<Vector3i>(); for(int z=0;z<N;++z)for(int y=0;y<N;++y)for(int x=0;x<N;++x){ var c=new Vector3i(x,y,z)+off; if(cand>=1){int m=0;for(int k=0;k<8;++k)if(ins((float)node(c+new Vector3i(k&1,(k>>1)&1,(k>>2)&1))))m++; if(m==0||m==8){ if(cand!=4)continue;} } cells.Add(c);}   // cand 4: as 0
    if(cand==2||cand==3)for(int i=cells.Count-1;i>0;--i){int j=r.Next(i+1);(cells[i],cells[j])=(cells[j],cells[i]);} if(cand==3&&cells.Count>0)for(int i=0;i<20;++i)cells.Insert(r.Next(cells.Count+1),cells[r.Next(cells.Count)]);
    if(cand==5&&cells.Count>3)cells.RemoveAt(r.Next(cells.Count));
    IEnumerable<Vector3i> cc=r.Next(4)switch{0=>cells.ToArray(),1=>new HashSet<Vector3i>(cells),_=>cells}; double h=new[]{1.0,0.1,1e-5,1e6}[r.Next(4)]; var org=r.Next(3)==0?new Vector3d(5e5,5e6,100)*h:Vector3d.Zero; var bmin=org;
    bool resolve=r.Next(3)>0, exact=r.Next(4)>0; double tol=r.Next(2)==0?0.1:0.02; double floor=r.Next(3)==0?0.02*h*h:0; double wob=r.Next(2)*0.4;
    Func<DualContouring> mk=()=>{ var d=new DualContouring{IsoValue=iso,InsideIsLess=less,CellSize=h,Simplify=false,QEFEigenTolerance=tol,ExactHermite=exact,ResolveSelfIntersections=resolve,AreaFloor=floor,Bounds=new AxisAlignedBox3d(bmin,bmin+N*h*Vector3d.One),CandidateCells=cc,NodeValueF=node,NodeValuesAreStored=true};
      d.Implicit=new Fn{F=p=>{var q=(p-org)/h; return (less?1:-1)*scale*f(q-new Vector3d(off.x,off.y,off.z))+iso;}};
      DualContouring.HermiteFunc hf=(Vector3d a,Vector3d b,Vector3d p,out Vector3d pt,out Vector3d nm)=>{pt=p;nm=Vector3d.Zero; var q=(p-org)/h-new Vector3d(off.x,off.y,off.z); int i=(int)Math.Floor(q.x*3),j=(int)Math.Floor(q.y*3),k=(int)Math.Floor(q.z*3); double u=U(i,j,k,s+9); if(u<.1)return false; nm=q-c0+wob*R*new Vector3d(U(i,j,k,1)-.5,U(i,j,k,2)-.5,U(i,j,k,3)-.5); if(herm==4&&u<.15)nm=new Vector3d(double.NaN,0,1); if(herm==4&&u>.95)pt=p+3*h*new Vector3d(U(i,j,k,4)-.5,U(i,j,k,5)-.5,U(i,j,k,6)-.5); return true;};
      if(herm>=1&&herm<=4){d.HermiteF=hf; } if(herm>=2&&herm<=5) d.HermiteValuesF=(Vector3d a,Vector3d b,double fa,double fb,out Vector3d pt,out Vector3d nm)=>{double t=fa!=fb?(iso-fa)/(fb-fa):.5; if(!(t>=0&&t<=1))t=.5; return hf(a,b,Vector3d.Lerp(a,b,t),out pt,out nm);};
      return d; };
    return new Case{Name=$"s{s} N{N} kind{kind} cand{cand} herm{herm} amp{amp} off{off.x} nan{(nan?1:0)} inf{(inf?1:0)} exact{(exact?1:0)}",Make=mk}; }
  static string Run(DualContouring d){ string x=""; try{d.Generate();}catch(Exception e){var b=e; while(b.InnerException!=null)b=b.InnerException; x=e.GetType().Name+"/"+b.GetType().Name+"/"+b.Message;} return DC(d,x)+(x==""?"":" EX "+x); }
  static void Built(int from,int to){ for(int s=from;s<to;++s){ var c=Build(s); string info=""; var outp=new List<string>(); 
      // one fresh run per setting; then one instance: run, cancel somewhere, run, exception somewhere, run
      foreach(var (th,par,bs) in new[]{(1,false,0),(1,true,7),(2,true,64),(4,true,1),(4,true,0)}){ gParallel.MaxThreadsOnThisThread=th; Hook("ParallelSurfaceBlockSizeForTests",bs); Runs(true); var d=c.Make(); d.ParallelCompute=par; outp.Add(Run(d)); info+=Runs(); if(par==false)info+="t"+(d.Mesh?.TriangleCount??-1)+"fv"+d.FaceVertices+"ev"+d.EdgeVertices+"fd"+d.ForcedDiagonals+"nm"+d.NonManifoldTriangles+"si"+d.SelfIntersectionsFound+" "; }
      gParallel.MaxThreadsOnThisThread=4; Hook("ParallelSurfaceBlockSizeForTests",13); var rr=new Random(s); var u=c.Make(); outp.Add(Run(u)); var keep=u.CancelF;
      for(int i=0;i<3;++i){ int at=1+rr.Next(i==0?20:300),n=0; u.CancelF=()=>Interlocked.Increment(ref n)>at; u.Generate(); bool cut=n>at; if(cut&&u.Mesh!=null)outp.Add("MESH-AFTER-CANCEL"); u.CancelF=keep; outp.Add(Run(u)); }
      for(int i=0;i<3;++i){ var nf=u.NodeValueF; int at=1+rr.Next(3000),n=0; u.NodeValueF=v=>{if(Interlocked.Increment(ref n)==at)throw new InvalidOperationException("boom");return nf(v);}; try{u.Generate();}catch(Exception){ if(u.Mesh!=null&&u.Mesh.TriangleCount>0)info+=" meshAfterEx";} u.NodeValueF=nf; outp.Add(Run(u)); }
      bool same=outp.Distinct().Count()==1; Console.WriteLine($"{c.Name} | {outp[0]} {(same?"same":"DIFF "+string.Join(",",outp))} # {info}"); } }
  static double PeakMB(){ foreach(var l in File.ReadLines("/proc/self/status")) if(l.StartsWith("VmHWM")) return double.Parse(new string(l.Where(char.IsDigit).ToArray()))/1024; return 0; }
  static DMesh3 Bumpy(int n){ var m=new Sphere3Generator_NormalizedCube{Radius=1,EdgeVertices=n}.Generate().MakeDMesh(); foreach(int v in m.VertexIndices()){var p=m.GetVertex(v);m.SetVertex(v,p*(1+.1*Math.Sin(5*p.x+1)*Math.Cos(4*p.y-.5)+.05*Math.Sin(9*p.z)));} return m; }
  static int Main(string[] a){ System.Globalization.CultureInfo.CurrentCulture=System.Globalization.CultureInfo.InvariantCulture;
    if(a[0]=="built"){Built(int.Parse(a[1]),int.Parse(a[2]));return 0;}
    if(a[0]=="big"){ foreach(int s in Enumerable.Range(0,int.Parse(a[1]))){var c=Build(s,48); string o=null,i=""; foreach(int th in new[]{1,4}){gParallel.MaxThreadsOnThisThread=th;Runs(true);var d=c.Make();string x=Run(d);i+=Runs()+"t"+(d.Mesh?.TriangleCount??-1)+" ";if(o!=null&&o!=x)x="DIFF";o=x;}Console.WriteLine(c.Name+" | "+o+" # "+i);} return 0; }
    // offset <file|bumpyN> <signed fraction> <threads> <reps> [cell fraction]: one process, prints hash, paths, ms of each rep, peak
    DMesh3 m=a[1].StartsWith("bumpy")?Bumpy(int.Parse(a[1].Substring(5))):StandardMeshReader.ReadMesh(a[1]); if(m==null){Console.WriteLine("load-failed");return 0;} double fr=double.Parse(a[2]); int t=int.Parse(a[3]),reps=int.Parse(a[4]); gParallel.MaxThreadsOnThisThread=t;
    double diag=m.CachedBounds.DiagonalLength; var ms=new List<double>(); string hash=null; string st=""; int runs=0; string ph="";
    var all=Stopwatch.StartNew(); for(int i=0;i<reps&&(i==0||all.Elapsed.TotalSeconds<6);++i){ Runs(true); var op=new MeshOffset(new DMesh3(m),fr*diag); var sw=Stopwatch.StartNew(); op.Compute(); ms.Add(sw.Elapsed.TotalMilliseconds); runs=Runs(); {var h=new H();Mesh(h,op.Result);Fields(h,op);string x=h.Done();if(hash!=null&&hash!=x)x="UNSTABLE";hash=x;} st=op.ResultStatus+" in"+m.TriangleCount+" out"+(op.Result?.TriangleCount??0); ph=string.Join(" ",op.PhaseMilliseconds.Select(k=>k.Key.Replace(' ','_')+"="+k.Value)); }
    Console.WriteLine($"{hash} {st} runs{runs} ms {string.Join("/",ms.Select(x=>x.ToString("0.0")))} peak {PeakMB():0} | {ph}"); return 0; }
}
