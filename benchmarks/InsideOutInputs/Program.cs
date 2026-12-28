using System; using System.Collections.Generic; using g3; using gs;
static class P {
  static DMesh3 Box(double a,double b,double c,double d,double e,double f){ var g=new TrivialBox3Generator{Box=new Box3d(new AxisAlignedBox3d(a,b,c,d,e,f)),NoSharedVertices=false}; g.Generate(); return g.MakeDMesh(); }
  static DMesh3 Inv(DMesh3 m){ m=new DMesh3(m); m.ReverseOrientation(); return m; }
  static DMesh3 Join(params DMesh3[] ms){ var r=new DMesh3(); foreach(var m in ms) MeshEditor.Append(r,m); return r; }
  static double Vol(DMesh3 m){ return m==null?double.NaN: MeshMeasurements.VolumeArea(m,m.TriangleIndices(),m.GetVertex).x; }
  static void Main(string[] args){ if(args.Length==1&&args[0]=="canary"){ Environment.Exit(Real.Canary()); } if(args.Length==1&&args[0]=="time"){ Real.Time(); return; } if(args.Length>2&&args[0]=="real"){ Real.Model(args[1],args[2]); return; } if(args.Length>0&&args[0]=="show"){ for(int i=1;i<args.Length;++i) Scenes.Show(int.Parse(args[i])); return; } if(args.Length>0){ Scenes.Run(int.Parse(args[0]),int.Parse(args[1]),true); return; }
    var U=ExactMeshBoolean.Operations.Union; var I=ExactMeshBoolean.Operations.Intersection; var D=ExactMeshBoolean.Operations.Difference;
    var A=Box(0,0,0,4,4,4); var B=Box(2,2,2,6,6,6); var far=Box(10,0,0,11,1,1);
    var cases=new (string,DMesh3,DMesh3,double,double,double)[]{
     ("both right",A,B,120,8,56),
     ("A inside out",Inv(A),B,120,8,56),
     ("B inside out",A,Inv(B),120,8,56),
     ("hollow (wall inward)",Join(A,Inv(Box(1,1,1,2,2,2))),B,119,8,55),
     ("hollow (wall outward)",Join(A,Box(1,1,1,2,2,2)),B,119,8,55),
     ("body in hollow, right",Join(A,Inv(Box(1,1,1,2,2,2)),Box(1.2,1.2,1.2,1.8,1.8,1.8)),B,119.216,8,55.216),
     ("body in hollow, inside out",Join(A,Inv(Box(1,1,1,2,2,2)),Inv(Box(1.2,1.2,1.2,1.8,1.8,1.8))),B,119.216,8,55.216),
     ("both inside out",Inv(A),Inv(B),120,8,56),
     ("far part inside out",Join(A,Inv(far)),B,121,8,57),
     ("tool with far part inside out",A,Join(B,Inv(far)),121,8,56),
     ("tool's inside out part within A",A,Join(B,Inv(Box(0.5,0.5,0.5,1,1,1))),120,8.125,55.875),
     ("speck 1e-6 inside out",Join(A,Inv(Box(10,0,0,10+1e-6,1e-6,1e-6))),B,120,8,56),
     ("flat part (no volume)",Join(A,Box(10,0,0,11,1,0)),B,120,8,56)};
    foreach(var (n,a,b,vu,vi,vd) in cases){ int k=0; foreach(var op in new[]{U,I,D}){ double want=new[]{vu,vi,vd}[k++];
      var x=new ExactMeshBoolean(a,b,op){CountInsideOutCells=true,RefuseInsideOutInputs=true}; bool ok=x.Compute(); var s=new SolidBooleanPipeline(new List<DMesh3>{a,b},op); s.Compute();
      Console.WriteLine($"{n,-34} {op,-12} want {want,8:F3} got {(ok?Vol(x.Result):double.NaN),8:F3} {x.Status} clean {x.RoundingClean} count {x.InsideOutCells} refuse {x.InsideOutRefused} matters {string.Join("",System.Array.ConvertAll(x.InsideOutMattersOfInput,q=>q?"1":"0"))} | pipeline {s.Status} {(s.Result==null?double.NaN:Vol(s.Result)):F3}"); } }
  } }
