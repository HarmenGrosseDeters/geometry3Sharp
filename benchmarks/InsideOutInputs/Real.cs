using System; using System.Collections.Generic; using System.Diagnostics; using System.Linq; using g3; using gs;
static class Real {
  static ExactMeshBoolean Run(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op, bool on, bool count=false){ var x=new ExactMeshBoolean(a,b,op){RefuseInsideOutInputs=on,CountInsideOutCells=count}; x.Compute(); return x; }
  static readonly bool Verbose=Environment.GetEnvironmentVariable("VERBOSE")!=null;
  static bool Refused(ExactMeshBoolean x)=>x.Status==ExactMeshBoolean.BooleanStatus.InsideOutInput;
  static DMesh3 Box(AxisAlignedBox3d b){ var g=new TrivialBox3Generator{Box=new Box3d(b),NoSharedVertices=false}; g.Generate(); return g.MakeDMesh(); }
  static double Area(DMesh3 m)=>MeshMeasurements.VolumeArea(m,m.TriangleIndices(),m.GetVertex).y;
  // the parts by position, those of negative volume with a negative winding number in front of their first triangles turned
  public static DMesh3 Turned(DMesh3 m, out int turned, out double lost){
    turned=0; lost=0; var w=new DMesh3(m,false,MeshComponents.None); var one=new ExactMeshBoolean(new List<DMesh3>{m},ExactMeshBoolean.Operations.Union){CountInsideOutCells=true,ReadOneSide=false,RefuseInsideOutInputs=false,SafeRounding=false}; one.Compute();
    var id=new Dictionary<Vector3d,int>(); int W(int v){ var p=m.GetVertex(v); if(!id.TryGetValue(p,out int k)) id[p]=k=id.Count; return k; }
    var E=new Dictionary<(int,int),List<int>>(); foreach(int t in m.TriangleIndices()){ var f=m.GetTriangle(t); for(int j=0;j<3;++j){ int a=W(f[j]),b=W(f[(j+1)%3]); var k=(Math.Min(a,b),Math.Max(a,b)); if(!E.TryGetValue(k,out var l)) E[k]=l=new List<int>(); l.Add(t);} }
    var P=m.TriangleIndices().ToDictionary(t=>t,t=>t); int F(int x){ while(P[x]!=x) x=P[x]=P[P[x]]; return x; } foreach(var l in E.Values) foreach(int t in l) P[F(t)]=F(l[0]);
    var tree=new DMeshAABBTree3(m,true); foreach(var g in m.TriangleIndices().GroupBy(F)){ var L=g.ToList(); var o=m.GetTriCentroid(L[0]); double v=MeshMeasurements.VolumeArea(m,L,q=>m.GetVertex(q)-o).x; if(v>=0) continue;
      double all=0,neg=Negative(m,tree,L,ref all);
      if(Verbose) Console.WriteLine($"PART t{L.Count} V {v:G4} neg {neg}/{all}"); if(2*neg>all){ turned++; lost+=v; foreach(int t in L) w.ReverseTriOrientation(t); } }
    return w; }
  // the area (of the 2,000 largest triangles) of a part with a negative winding number in front
  static double Negative(DMesh3 m,DMeshAABBTree3 tree,IEnumerable<int> part,ref double all){ double neg=0; foreach(int t in part.OrderByDescending(t=>m.GetTriArea(t)).Take(2000)){ double ar=m.GetTriArea(t); all+=ar; if(tree.WindingNumber(m.GetTriCentroid(t)+m.GetTriNormal(t)*(Math.Sqrt(ar)*1e-3))<-0.5) neg+=ar; } return neg; }
  static double plantedShare;
  static DMesh3 Plant(DMesh3 m,Random r,bool all){ plantedShare=1; var w=new DMesh3(m,false,MeshComponents.None); if(all){ w.ReverseOrientation(); return w; }
    var cc=new MeshConnectedComponents(m); cc.FindConnectedT(); if(cc.Count<2) return null; var c=cc[r.Next(cc.Count)]; if(MeshMeasurements.VolumeArea(m,c.Indices,m.GetVertex).x<=0) return null; foreach(int t in c.Indices) w.ReverseTriOrientation(t); double sum=0; plantedShare=Negative(w,new DMeshAABBTree3(w,true),c.Indices,ref sum); plantedShare/=Math.Max(sum,1e-300); return w; }
  static void Planted(string name,DMesh3 m,DMesh3 box,string what,Random r){ var w=Plant(m,r,what=="all"); if(w==null) return; double scale=Math.Abs(Scenes.Vol(m));
    foreach(var (kind,a,c,ta,tc) in new[]{("body",w,box,m,box),("tool",box,w,box,m)}) foreach(var op in new[]{ExactMeshBoolean.Operations.Union,ExactMeshBoolean.Operations.Intersection,ExactMeshBoolean.Operations.Difference}){ if(kind=="tool"&&op!=ExactMeshBoolean.Operations.Difference) continue;
      var x=Run(a,c,op,true); var y=Run(ta,tc,op,false); var z=x; x=Run(a,c,op,false); if(x.Status!=ExactMeshBoolean.BooleanStatus.Success||y.Status!=ExactMeshBoolean.BooleanStatus.Success){ Console.WriteLine($"PLANT {name} {what} {kind} {op} status {x.Status} {y.Status}"); continue; }
      double dv=Math.Abs(Scenes.Vol(x.Result)-Scenes.Vol(y.Result))/scale, da=Math.Abs(Area(x.Result)-Area(y.Result))/Area(m);
      Console.WriteLine($"PLANT {name} {what} {kind} {op} ok refused {(Refused(z)?1:0)} is {(dv<1e-12&&da<1e-9?"right":"WRONG")} dv {dv:G3} da {da:G3} share {plantedShare:F3}"); } }
  public static void Model(string path,string name){
    var b=new DMesh3Builder(); var r=new StandardMeshReader{MeshBuilder=b}.Read(path,ReadOptions.Defaults); if(r.code!=IOCode.Ok||b.Meshes.Count==0){ Console.WriteLine($"ROW {name} unread"); return; }
    var m=b.Meshes[0]; if(b.Meshes.Count>1){ m=new DMesh3(); foreach(var q in b.Meshes) MeshEditor.Append(m,q);} int T=m.TriangleCount; if(T<4||T>150000){ Console.WriteLine($"ROW {name} size {T}"); return; }
    var bb=m.CachedBounds; var d=bb.Diagonal; var box=Box(new AxisAlignedBox3d(bb.Center-d*0.05,bb.Max+d*0.1+Vector3d.One*bb.DiagonalLength*0.01));
    int turned; double lost; DMesh3 truth; var sw=Stopwatch.StartNew(); try{ truth=Turned(m,out turned,out lost);}catch(Exception e){ Console.WriteLine($"ROW {name} judge {e.GetType().Name}"); return; }
    foreach(var (kind,a,c,ta,tc) in new[]{("body",m,box,truth,box),("tool",box,m,box,truth)}) foreach(var op in new[]{ExactMeshBoolean.Operations.Union,ExactMeshBoolean.Operations.Intersection,ExactMeshBoolean.Operations.Difference}){
      if(kind=="tool"&&op!=ExactMeshBoolean.Operations.Difference) continue;
      Run(a,c,op,true); double t0=1e9,t1=1e9,t2=1e9; ExactMeshBoolean x=null; for(int k=0;k<4;++k){ for(int j=0;j<3;++j){ GC.Collect(); var s=Stopwatch.StartNew(); if((j+k)%3!=1){ Run(a,c,op,false); if((j+k)%3==0) t0=Math.Min(t0,s.Elapsed.TotalMilliseconds); else t2=Math.Min(t2,s.Elapsed.TotalMilliseconds); } else { x=Run(a,c,op,true); t1=Math.Min(t1,s.Elapsed.TotalMilliseconds); } } if(t0>3000) break; }
      var z=x; x=Run(a,c,op,false); if(z.Status!=x.Status&&!Refused(z)||z.Status==ExactMeshBoolean.BooleanStatus.Success&&!z.Result.IsSameMesh(x.Result,true)) Console.WriteLine($"ROW {name} {kind} {op} {T} DIFFERENT {z.Status} {x.Status}");
      if(x.Status!=ExactMeshBoolean.BooleanStatus.Success){ Console.WriteLine($"ROW {name} {kind} {op} {T} status {x.Status}"); if(x.Status==ExactMeshBoolean.BooleanStatus.OpenInput) return; continue; }
      int count=Run(a,c,op,false,true).InsideOutCells; string right="same"; double dv=0; if(turned>0){ var y=Run(ta,tc,op,false); double scale=Math.Abs(Scenes.Vol(truth)); if(y.Status!=ExactMeshBoolean.BooleanStatus.Success) right="none"; else { dv=Math.Abs(Scenes.Vol(x.Result)-Scenes.Vol(y.Result))/scale; right=dv<1e-12&&Math.Abs(Area(x.Result)-Area(y.Result))/Area(truth)<1e-9?"right":"WRONG"; } }
      Console.WriteLine($"ROW {name} {kind} {op} {T} ok count {count} turned {turned} lost {lost/Math.Max(1e-300,Math.Abs(Scenes.Vol(truth))):G3} refused {(Refused(z)?1:0)} matters {Refused(z)} is {right} dv {dv:G3} again {t2:F1} ms {t0:F1} {t1:F1}"); }
    if(turned==0){ var rnd=new Random(T); Planted(name,m,box,"all",rnd); Planted(name,m,box,"part",rnd); } }   public static int Canary(){ var A=Box(new AxisAlignedBox3d(0,0,0,4,4,4)); var B=Box(new AxisAlignedBox3d(2,2,2,6,6,6)); var I=new DMesh3(A); I.ReverseOrientation(); int bad=0;
    foreach(var op in new[]{ExactMeshBoolean.Operations.Union,ExactMeshBoolean.Operations.Intersection,ExactMeshBoolean.Operations.Difference}){ if(Refused(Run(A,B,op,true))) bad++; if(!Refused(Run(I,B,op,true))) bad++; } Console.WriteLine("canary "+(bad==0?"right":"WRONG")); return bad; }
  public static void Time(){ foreach(int n in new[]{12,60,130,260,366}){ var g=new Sphere3Generator_NormalizedCube{EdgeVertices=n,Radius=1,NoSharedVertices=false}; g.Generate(); var a=g.MakeDMesh(); if(Scenes.Vol(a)<0) a.ReverseOrientation(); var b=new DMesh3(a); MeshTransforms.Translate(b,new Vector3d(0.61,0.37,0.23));
      double[] t={1e9,1e9,1e9}; for(int k=0;k<(n>200?5:9);++k) for(int j=0;j<3;++j){ int q=(j+k)%3; GC.Collect(); var s=Stopwatch.StartNew(); Run(a,b,ExactMeshBoolean.Operations.Union,q==1,q==2); t[q]=Math.Min(t[q],s.Elapsed.TotalMilliseconds); } Console.WriteLine($"TIME two spheres, {a.TriangleCount+b.TriangleCount} triangles, union: {t[0]:F1} ms, with the refusal {t[1]/t[0]:F4}, with the plain count {t[2]/t[0]:F4}"); } } }
