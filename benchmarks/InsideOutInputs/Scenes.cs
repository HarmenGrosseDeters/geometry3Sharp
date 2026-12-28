using System; using System.Collections.Generic; using System.Linq; using System.Threading.Tasks; using g3; using gs;
static class Scenes {
  public class Part { public DMesh3 M; public AxisAlignedBox3d B; public bool Hollow, Turned; public int Host=-1; }
  static DMesh3 Box(Vector3d a, Vector3d b){ var g=new TrivialBox3Generator{Box=new Box3d(new AxisAlignedBox3d(a.x,a.y,a.z,b.x,b.y,b.z)),NoSharedVertices=false}; g.Generate(); return g.MakeDMesh(); }
  static DMesh3 Shape(Random r, Vector3d a, Vector3d b, int kind){
    if(kind==0) return Box(a,b);
    DMesh3 m; if(kind==1){ var g=new Sphere3Generator_NormalizedCube{EdgeVertices=4,Radius=1,NoSharedVertices=false}; g.Generate(); m=g.MakeDMesh(); } else { var g=new CappedCylinderGenerator{BaseRadius=1,TopRadius=(float)(0.95+0.05*r.NextDouble()),Height=2,Slices=7,NoSharedVertices=false,Clockwise=false}; g.Generate(); m=g.MakeDMesh(); }
    var bb=m.CachedBounds; foreach(int v in m.VertexIndices().ToArray()){ var p=m.GetVertex(v); m.SetVertex(v,new Vector3d(a.x+(p.x-bb.Min.x)/bb.Width*(b.x-a.x),a.y+(p.y-bb.Min.y)/bb.Height*(b.y-a.y),a.z+(p.z-bb.Min.z)/bb.Depth*(b.z-a.z))); }
    if(Vol(m)<0) m.ReverseOrientation(); return m; }
  public static double Vol(DMesh3 m)=>MeshMeasurements.VolumeArea(m,m.TriangleIndices(),m.GetVertex).x;
  static double Area(DMesh3 m)=>MeshMeasurements.VolumeArea(m,m.TriangleIndices(),m.GetVertex).y;
  static Vector3d Rnd(Random r,double s,bool grid)=>grid?new Vector3d(r.Next(0,(int)s+1),r.Next(0,(int)s+1),r.Next(0,(int)s+1)):new Vector3d(r.NextDouble()*s,r.NextDouble()*s,r.NextDouble()*s);
  static List<Part> Input(Random r, bool grid, bool turn){
    var parts=new List<Part>(); int n=1+r.Next(4); double tiny=r.Next(12)==0?Math.Pow(10,-3-5*r.NextDouble()):1;
    for(int i=0;i<n;++i){ var a=Rnd(r,6,grid); var s=Rnd(r,3,grid)+Vector3d.One; if(i>0&&tiny<1){ s*=tiny; a+=new Vector3d(9,0,0);} int host=parts.Count; int kind=r.Next(3);
      parts.Add(new Part{M=Shape(r,a,a+s,kind),B=new AxisAlignedBox3d(a,a+s)});
      if(r.Next(3)==0){ var h0=a+s*0.3; var h1=a+s*0.7; var h=Shape(r,h0,h1,r.Next(3)); h.ReverseOrientation(); parts.Add(new Part{M=h,B=new AxisAlignedBox3d(h0,h1),Hollow=true,Host=host});
        if(r.Next(2)==0){ var c0=a+s*0.4; var c1=a+s*0.6; parts.Add(new Part{M=Shape(r,c0,c1,r.Next(3)),B=new AxisAlignedBox3d(c0,c1)}); } }
      if(r.Next(10)==0) parts.Add(new Part{M=new DMesh3(parts[host].M),B=parts[host].B,Host=host,Hollow=true});
      if(r.Next(12)==0){ var f=a+new Vector3d(5,5,5); parts.Add(new Part{M=Box(f,f+new Vector3d(1,1,0)),B=new AxisAlignedBox3d(f,f+new Vector3d(1,1,0)),Hollow=true}); } }
    if(turn){ if(r.Next(4)==0) foreach(var p in parts) p.Turned=true; else { foreach(var p in parts) if(!p.Hollow&&r.Next(3)==0) p.Turned=true; } }
    foreach(var p in parts) if(p.Hollow&&p.Host>=0&&Vol(p.M)>0) p.Turned=parts[p.Host].Turned;   // copies go together
    // a turned body wholly within the material of others is a cavity by the documented rule: it stays as given in both
    foreach(var p in parts.Where(q=>q.Turned&&!q.Hollow).ToList()){ var rest=new DMesh3(); foreach(var q in parts) if(!q.Turned) MeshEditor.Append(rest,q.M); if(rest.TriangleCount==0) continue;
      var tree=new DMeshAABBTree3(rest,true); var c=p.B.Center; bool within=p.M.VertexIndices().All(v=>{ var x=p.M.GetVertex(v); return tree.WindingNumber(x+(c-x)*1e-3)>0.5&&tree.WindingNumber(x+(c-x)*-1e-3)>0.5; });
      if(within){ p.M.ReverseOrientation(); p.Turned=false; p.Hollow=true; } }
    return parts; }
  static DMesh3 Join(List<Part> ps,bool given){ var m=new DMesh3(); foreach(var p in ps){ var q=new DMesh3(p.M); if(given&&p.Turned) q.ReverseOrientation(); MeshEditor.Append(m,q);} return m; }
  static void Rotate(DMesh3 m, Quaterniond q, Vector3d o){ foreach(int v in m.VertexIndices().ToArray()) m.SetVertex(v,q*m.GetVertex(v)+o); }
}
