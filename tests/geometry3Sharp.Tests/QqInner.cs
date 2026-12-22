using System; using System.IO; using System.Linq; using System.Collections.Generic; using g3; using gs; using Xunit; using Ops = g3.ExactMeshBoolean.Operations;
namespace geometry3Sharp.Tests { public class QqInner {
 static DMesh3 B(double a,double b,int n=1){ return B3(new Vector3d(a,a,a),new Vector3d(b,b,b)); }
 static DMesh3 B3(Vector3d a,Vector3d b){ var m=new TrivialBox3Generator{Box=new Box3d(new AxisAlignedBox3d(a,b))}.Generate().MakeDMesh(); var r=new DMesh3(); foreach(int v in m.VertexIndices()) r.AppendVertex(m.GetVertex(v)); foreach(int t in m.TriangleIndices()) r.AppendTriangle(m.GetTriangle(t)); if(Invariance.Volume(r)<0) r.ReverseOrientation(); return Fine(r); }
 static DMesh3 Fine(DMesh3 m){ for(int k=0;k<2;k++) { var to=new DMesh3(); var mid=new Dictionary<Index2i,int>(); foreach(int v in m.VertexIndices()) to.AppendVertex(m.GetVertex(v)); int M(int a,int b){ var key=new Index2i(Math.Min(a,b),Math.Max(a,b)); if(!mid.TryGetValue(key,out int q)) mid[key]=q=to.AppendVertex((m.GetVertex(a)+m.GetVertex(b))*.5); return q; } foreach(int t in m.TriangleIndices()){ var x=m.GetTriangle(t); int ab=M(x.a,x.b),bc=M(x.b,x.c),ca=M(x.c,x.a); to.AppendTriangle(x.a,ab,ca); to.AppendTriangle(ab,x.b,bc); to.AppendTriangle(ca,bc,x.c); to.AppendTriangle(ab,bc,ca);} m=to; } return m; }
 static DMesh3 R(DMesh3 m){ m=new DMesh3(m); m.ReverseOrientation(); return m; }
 static DMesh3 J(params DMesh3[] p){ var m=new DMesh3(); foreach(var q in p) MeshEditor.Append(m,q); return m; }
 static DMesh3 Hole(DMesh3 m){ m=new DMesh3(m); m.RemoveTriangle(5); return m; }
 static DMesh3 Flip(DMesh3 m){ m=new DMesh3(m); m.ReverseTriOrientation(5); return m; }
 static DMesh3 Soup(DMesh3 m){ var s=new DMesh3(); foreach(int t in m.TriangleIndices()){ var v=m.GetTriangle(t); s.AppendTriangle(s.AppendVertex(m.GetVertex(v.a)),s.AppendVertex(m.GetVertex(v.b)),s.AppendVertex(m.GetVertex(v.c))); } return s; }
 static DMesh3 Sheet(int n,bool both){ var s=new DMesh3(); void T(Vector3d a,Vector3d b,Vector3d c){ s.AppendTriangle(s.AppendVertex(a),s.AppendVertex(b),s.AppendVertex(c)); if(both) s.AppendTriangle(s.AppendVertex(a),s.AppendVertex(c),s.AppendVertex(b)); } Vector3d p(double x,double y)=>new Vector3d(x,y,5.1); T(p(3,3),p(7,3),p(7,7)); if(n>1) T(p(3,3),p(7,7),p(3,7)); return s; }
 // vol of A, of A with x>5.03; wall area of the hollow with x<5.03
 class C { public string n; public DMesh3 m, fill; public double v, half, wall; }
 const double X=5.03;
 static double Sq(double a){return a*a;}
 [Fact] public void Go(){ string o=Environment.GetEnvironmentVariable("QQ"); if(o==null) return; using var w=new StreamWriter(o){AutoFlush=true};
  var L=new List<C>(); double V=1000, H=100*(10-X); 
  double hv(double a,double b)=>Math.Pow(b-a,3); double hh(double a,double b)=>Sq(b-a)*(b-X); double wa(double a,double b)=>Sq(b-a)+4*(b-a)*(X-a);
  void Add(string n,DMesh3 m,double a,double b,DMesh3 fill=null){ L.Add(new C{n=n,m=m,fill=fill,v=V-(a==b?0:hv(a,b)),half=H-(a==b?0:hh(a,b)),wall=a==b?0:wa(a,b)}); }
  DMesh3 O()=>B(0,10); double s=.05;
  foreach(var (tag,a,b) in new[]{("6.4%",3.0,7.0),("0.7%",4.1,6.0),("tiny",5-s,5+s+.03)}){
   DMesh3 I()=>B(a,b);
   Add("clean "+tag,J(O(),R(I())),a,b); Add("outer hole "+tag,J(Hole(O()),R(I())),a,b); Add("outer flip "+tag,J(Flip(O()),R(I())),a,b); Add("inner flip "+tag,J(O(),Flip(R(I()))),a,b); Add("inner hole "+tag,J(O(),Hole(R(I()))),a,b);
   Add("soup "+tag,Soup(J(O(),R(I()))),a,b); Add("soup outer hole "+tag,Soup(J(Hole(O()),R(I()))),a,b); Add("outer selfcross "+tag,J(O(),B3(new Vector3d(-1,2,2),new Vector3d(1,4,4)),R(I())),a,b); L.Last().v+=4;
   Add("outward inner "+tag,J(O(),I()),a,b); Add("outward inner outer hole "+tag,J(Hole(O()),I()),a,b); Add("outward inner outer flip "+tag,J(Flip(O()),I()),a,b);
   Add("FILLED by repair "+tag,J(Hole(O()),R(I())),a,b,O()); }
  Add("thin wall",J(O(),R(B(.05,9.95))),.05,9.95); Add("thin wall outer hole",J(Hole(O()),R(B(.05,9.95))),.05,9.95); Add("thin wall soup flip",Soup(J(Flip(O()),R(B(.05,9.95)))),.05,9.95);
  { var two=new C{n="two hollows outer hole",m=J(Hole(O()),R(B(3,7)),R(B3(new Vector3d(4.5,8,8),new Vector3d(5.5,9,9)))),v=V-64-1,half=H-hh(3,7)-(5.5-X),wall=wa(3,7)+1+4*(X-4.5)}; L.Add(two); }
  foreach(bool h in new[]{false,true}) { var k=new C{n="body in hollow"+(h?" outer hole":""),m=J(h?Hole(O()):O(),R(B(3,7)),B(4,6)),v=V-64+8,half=H-hh(3,7)+hh(4,6),wall=wa(3,7)+wa(4,6)}; L.Add(k); }
  foreach(bool h in new[]{false,true}) { string t=h?" outer hole":""; DMesh3 P()=>h?Hole(O()):O(); Add("sheet 1 tri"+t,J(P(),Sheet(1,false)),0,0); Add("sheet open"+t,J(P(),Sheet(2,false)),0,0); Add("sheet double"+t,J(P(),Sheet(2,true)),0,0); }
  var tool=B3(new Vector3d(X,-20,-20),new Vector3d(30,30,30)); double tv=(30-X)*2500;
  foreach(var c in L) foreach(string path in new[]{"given","refusal","repair"}) { string line=$"{c.n,-34}|{path,-8}";
   foreach(Ops op in new[]{Ops.Union,Ops.Intersection,Ops.Difference}) { double want=op==Ops.Union?tv+c.v-c.half:op==Ops.Intersection?c.half:c.v-c.half; string r;
    DMesh3 m=c.m; string info="";
    if(path=="repair"){ if(c.fill!=null) continue; var rr=new MeshRobustRepair(new DMesh3(m)); bool ok=rr.Apply(); info=" "+rr.ResultPath+" nest"+rr.ComponentsFlippedByNesting; if(!ok){ line+=$" [{op.ToString()[0]} norepair {rr.ResultReason}]"; continue; } m=rr.Mesh; }
    var p=new SolidBooleanPipeline(new DMesh3(m),new DMesh3(tool),op){RepairOnRefusal=path!="given"}; if(c.fill!=null&&path=="refusal"){ int nt=c.m.TriangleCount; p.RobustRepairSetupForTests=q=>{ if(q.Mesh.TriangleCount==nt){ q.RepairF=z=>new DMesh3(c.fill); q.PassThroughCleanParts=false; } }; }
    try { bool ok=p.Compute(); if(!ok) r="refused "+p.Status; else { double v=Invariance.Volume(p.Result); double wall=0; if(op==Ops.Difference) foreach(int t in p.Result.TriangleIndices()){ var q=p.Result.GetTriCentroid(t); if(q.x<X-1e-9&&q.x>1e-6&&q.y>1e-6&&q.z>1e-6&&q.y<10-1e-6&&q.z<10-1e-6) wall+=p.Result.GetTriArea(t); }
      bool rv=Math.Abs(v-want)<=1e-6*Math.Max(1,Math.Abs(want)); bool rw=op!=Ops.Difference||Math.Abs(wall-c.wall)<1e-6*Math.Max(1,c.wall)||c.n.StartsWith("outer selfcross"); 
      r=(rv&&rw?"right":$"WRONG dv {v-want:G4} wall {wall:G4}/{c.wall:G4}")+(p.Report.RepairVolumeNotConfirmed?" marked":"")+(p.Report.RepairedInputs.Count>0?" ("+p.Report.RepairedInputs[0].RepairPath+$" err {p.Report.RepairResultError:G3} lost {p.Report.RepairLostParts})":""); } } catch(Exception e){ r="EXC "+e.GetType().Name; }
    line+=$" [{op.ToString()[0]} {r}{info}]"; } w.WriteLine(line); } } } }
