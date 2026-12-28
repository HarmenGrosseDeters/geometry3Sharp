// Probe, not for merge: fills every boundary loop of a mesh with AutoHoleFill at its defaults.
using System;
using g3;
using gs;
class P {
    static int Main(string[] a) {
        var read = StandardMeshReader.ReadMergedMesh(a[0]);
        new MergeCoincidentEdges(read).Apply();
        var mesh = new DMesh3(read, true);
        var loops = new MeshBoundaryLoops(mesh, false);
        loops.Compute();
        int failed = 0;
        foreach (var loop in loops) if (!new AutoHoleFill(mesh, loop).Apply()) ++failed;
        if (failed > 0) return 2;
        var result = StandardMeshWriter.WriteMesh(a[1], mesh, new WriteOptions { RealPrecisionDigits = 17 });
        return result.code == IOCode.Ok ? 0 : 3;
    }
}
