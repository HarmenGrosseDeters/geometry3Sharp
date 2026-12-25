// Measurement only (not for merging): per model the oriented copy and the whole repair of one library version; prints numbers and hashes, no geometry
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;
foreach (string f in args) {
    string id = Path.GetFileNameWithoutExtension(f);
    try {
        DMesh3 m = new DMesh3();
        if (id == "canary") {       // two boxes, each with one triangle missing, the second inside out: volume 8 each
            for (int k = 0; k < 2; ++k) {
                var g = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(4 * k, 0, 0), Vector3d.One) };
                DMesh3 b = g.Generate().MakeDMesh();
                new MergeCoincidentEdges(b).Apply();
                b = new DMesh3(b, true, MeshComponents.None);
                b.RemoveTriangle(3);
                if (k == 1) b.ReverseOrientation(false);
                MeshEditor.Append(m, b);
            }
        } else {
            var reader = new StandardMeshReader() { MeshBuilder = new DMesh3Builder() };
            reader.Read(f, new ReadOptions());
            foreach (DMesh3 part in ((DMesh3Builder)reader.MeshBuilder).Meshes) MeshEditor.Append(m, new DMesh3(part, false, MeshComponents.None));
        }
        if (m.IsClosed() == false) { new MergeCoincidentEdges(m).Apply(); m = new DMesh3(m, true); }
        var cc = new MeshConnectedComponents(m); cc.FindConnectedT();
        int openIn = 0, open = 0;
        foreach (var c in cc.Components) {
            if (c.Indices.Any(t => { var e = m.GetTriEdges(t); return m.IsBoundaryEdge(e.a) || m.IsBoundaryEdge(e.b) || m.IsBoundaryEdge(e.c); }) == false) continue;
            ++open;
            Vector3d o = Vector3d.Zero; foreach (int t in c.Indices) o += m.GetTriCentroid(t) / c.Indices.Length;
            if (MeshMeasurements.VolumeArea(m, c.Indices, v => m.GetVertex(v) - o).x < 0) ++openIn;
        }
        var oc = typeof(DMesh3).Assembly.GetType("gs.WindingContouring").GetMethods().First(q => q.Name == "OrientedCopy" && q.GetParameters().Length == 1);
        var w = Stopwatch.StartNew();
        var copy = (DMesh3)oc.Invoke(null, new object[] { m });
        double cs = w.Elapsed.TotalSeconds;
        string line = $"C1 {id} tris {m.TriangleCount} parts {cc.Count} open {open} inward {openIn} copy {H(copy):x16} copyS {cs:f3}";
        if (Environment.GetEnvironmentVariable("COPYONLY") == null) {
            var r = new MeshRobustRepair(new DMesh3(m)) { MarkLostSurface = true, MeasureAddedSurface = true, MeasureFilledSpace = true, MeasureResultVolumeIoU = true, MeasureLostArea = true };
            w.Restart(); bool ok = r.Apply();
            Vector3d o = r.Mesh.TriangleCount > 0 ? r.Mesh.CachedBounds.Center : Vector3d.Zero;
            double vol = r.Mesh.TriangleCount > 0 ? MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), v => r.Mesh.GetVertex(v) - o).x / Math.Pow(m.CachedBounds.MaxDim, 3) : 0;
            line += $" | ok {ok} path {r.ResultPath} hash {H(r.Mesh):x16} resultTris {r.Mesh.TriangleCount} vol {vol:g6} iou {r.ResultVolumeIoU:g5} lost {r.LostSurfaceShare:g3} losses {r.ResultLosses} hollows {r.HollowSpacesFilled} back {r.HollowSpacesPutBack} reason {(r.ResultReason ?? "").Replace(' ', '_')} s {w.Elapsed.TotalSeconds:f1}";
        }
        Console.WriteLine(line);
    } catch (Exception e) { Console.WriteLine($"C1 {id} FAILED {e.GetType().Name}"); }
}
static ulong H(DMesh3 m) {
    ulong h = 14695981039346656037;
    foreach (Vector3d p in m.Vertices()) for (int q = 0; q < 3; q++) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p[q])) * 1099511628211;
    foreach (Index3i t in m.Triangles()) for (int q = 0; q < 3; q++) h = (h ^ (ulong)t[q]) * 1099511628211;
    return h;
}
