using System;using System.IO;using System.Linq;using System.Globalization;using g3;using gs;
static class P{ static int Main(string[] a){ var inv=CultureInfo.InvariantCulture;
 DMesh3 m; if(a[1]=="slab") m=new TrivialBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(3000,3000,35))}.Generate().MakeDMesh(); else if(a[1]=="thinslab") m=new TrivialBox3Generator{Box=new Box3d(Vector3d.Zero,new Vector3d(.5,.5,.0015))}.Generate().MakeDMesh(); else m=StandardMeshReader.ReadMesh(a[1]); if(m.TriangleCount>0) new MergeCoincidentEdges(m).Apply();
 if(a[0]=="out"){ m=new DMesh3(m,true); using var w=new StreamWriter(a[2]); w.WriteLine(m.VertexCount+" "+m.TriangleCount); foreach(int v in m.VertexIndices()){var p=m.GetVertex(v); w.WriteLine(p.x.ToString("R",inv)+" "+p.y.ToString("R",inv)+" "+p.z.ToString("R",inv));} foreach(int t in m.TriangleIndices()){var i=m.GetTriangle(t); w.WriteLine(i.a+" "+i.b+" "+i.c);} return 0; }
 var tm=new TetMesh3(); using var r=new StreamReader(a[2]); var h=r.ReadLine().Split(' '); int nv=int.Parse(h[0]),nt=int.Parse(h[1]);
 for(int i=0;i<nv;++i){var x=r.ReadLine().Split(' ').Select(s=>double.Parse(s,inv)).ToArray(); tm.Vertices.Add(new Vector3d(x[0],x[1],x[2]));} int flipped=0;
 for(int i=0;i<nt;++i){var x=r.ReadLine().Split(' ').Select(int.Parse).ToArray(); Vector3d A=tm.Vertices[x[0]]; if((tm.Vertices[x[1]]-A).Dot((tm.Vertices[x[2]]-A).Cross(tm.Vertices[x[3]]-A))<0){(x[1],x[2])=(x[2],x[1]);++flipped;} tm.Tets.Add(new Index4i(x[0],x[1],x[2],x[3]));}
 var faces=new System.Collections.Generic.Dictionary<(int,int,int),(Index3i F,int n)>();
 foreach(Index4i c in tm.Tets) foreach(Index3i f0 in new[]{new Index3i(c.b,c.c,c.d),new Index3i(c.a,c.d,c.c),new Index3i(c.a,c.b,c.d),new Index3i(c.a,c.c,c.b)}){ int[] k={f0.a,f0.b,f0.c}; Array.Sort(k); var key=(k[0],k[1],k[2]); faces[key]=(f0,faces.TryGetValue(key,out var seen)?seen.n+1:1);} 
 foreach(var kv in faces) if(kv.Value.n==1) tm.BoundaryTriangles.Add(kv.Value.F);
 var (extra,gone)=Exact(tm,m);
 var f=TetMeshFidelity.Measure(tm,m); f.Judge(tm,m); var q=TetMeshQuality.Measure(tm); var rt=TetMeshQuality.CheckTargets(tm,10,2); 
 Console.WriteLine($"{a[3]},tets,{nt},ve,{f.VolumeError.ToString("G4",inv)},excess,{f.ExcessVolume.ToString("G4",inv)},missing,{f.MissingVolume.ToString("G4",inv)},drift,{f.VolumeDrift.ToString("G4",inv)},topo,{f.Topology},dist,{(f.SurfaceDistance/m.CachedBounds.DiagonalLength).ToString("G3",inv)},mindih,{q.MinDihedral.Worst.ToString("G4",inv)},p1,{q.MinDihedral.Worst1Percent.ToString("G3",inv)},exact,{(extra+gone).ToString("G4",inv)},extra,{extra.ToString("G4",inv)},gone,{gone.ToString("G4",inv)},below15,{TetMeshQuality.CheckTargets(tm,15,2).TetsBelowMinDihedral},re2,{rt.TetsAboveRadiusEdge},remax,{rt.WorstRadiusEdge.ToString("G4",inv)},valid,{TetMeshQuality.NotValidReason(tm)??"yes"}"); return 0; } 
 static double Vol(DMesh3 m){ double x=0; Vector3d o=default,p=o,q=o,r=o; bool first=true; foreach(int t in m.TriangleIndices()){ m.GetTriVertices(t,ref p,ref q,ref r); if(first){o=p;first=false;} x+=(p-o).Dot((q-o).Cross(r-o)); } return x/6; }
 // the volume of the tets outside the input and that of the input without tets, over the input's volume, by exact booleans; NaN for an open input or if one does not finish
 static (double,double) Exact(TetMesh3 tm,DMesh3 m){ var no=(double.NaN,double.NaN); if(OpenEdges(m)>0) return no;
  DMesh3 b=tm.ToSurfaceMesh(); if(b.TriangleCount!=tm.BoundaryTriangles.Count) return no; double all=0,both=0;
  for(int k=0;k<2;++k){ var c=new DMesh3(m,true); if(k==1) c.ReverseOrientation(); DMesh3 part=ExactMeshBoolean.Resolve(c); if(part==null) return no; if(part.TriangleCount==0) continue;
   var op=new ExactMeshBoolean(b,part,ExactMeshBoolean.Operations.Intersection); if(!op.Compute()) return no; all+=Vol(part); both+=Vol(op.Result); }
  return all>0?((Vol(b)-both)/all,(all-both)/all):no; }
 // edges not used equally often in both directions, equal positions taken as one vertex (a file with doubled vertices or edges used four times is closed too)
 static int OpenEdges(DMesh3 m){ var ids=new System.Collections.Generic.Dictionary<Vector3d,int>(); var n=new System.Collections.Generic.Dictionary<(int,int),int>();
  int id(int v){ var p=m.GetVertex(v)+Vector3d.Zero; if(!ids.TryGetValue(p,out int i)) ids[p]=i=ids.Count; return i; }
  foreach(int t in m.TriangleIndices()){ var x=m.GetTriangle(t); int a=id(x.a),b=id(x.b),c=id(x.c); if(a==b||b==c||a==c) continue; foreach(var (p,q) in new[]{(a,b),(b,c),(c,a)}){ var k=(Math.Min(p,q),Math.Max(p,q)); n.TryGetValue(k,out int u); n[k]=u+(p<q?1:-1); } }
  return n.Values.Count(u=>u!=0); }
}
