// Run branch only: MeshAutoRepair with and without KeepHollowSpaces on files with several parts, and how the parts of the file as given run (outward / inward, free / inside another part)
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    static double SignedVolume(DMesh3 m)
    {
        if (m.TriangleCount == 0) return 0;
        Vector3d c = MeshRepairMetrics.TriangleBounds(m).Center, a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
        double v = 0;
        foreach (int t in m.TriangleIndices()) { m.GetTriVertices(t, ref a, ref b, ref d); v += (a - c).Dot((b - c).Cross(d - c)); }
        return v / 6;
    }

    // closed parts: free outward, free inward, inside another one and running with it, inside and against it (as the wall of a hollow space), crossing; and the volumes of the fourth kind against the whole
    static (int[] n, List<double> inwardShare) Ways(DMesh3 m, double diag)
    {
        DMesh3[] parts = MeshConnectedComponents.Separate(m).Where(p => p.TriangleCount >= 4 && p.IsClosed()).ToArray();
        double[] vol = parts.Select(SignedVolume).ToArray();
        int[] keep = Enumerable.Range(0, parts.Length).Where(i => Math.Abs(vol[i]) > 1e-9 * diag * diag * diag).ToArray();
        parts = keep.Select(i => parts[i]).ToArray(); vol = keep.Select(i => vol[i]).ToArray();
        var trees = parts.Select(p => new DMeshAABBTree3(p, true)).ToArray();
        double all = vol.Sum(Math.Abs);
        var n = new int[5]; var share = new List<double>();
        for (int k = 0; k < parts.Length; ++k) {
            int[] vs = parts[k].VertexIndices().ToArray();   // (up to 24 corners: all inside, all outside, or crossing)
            int step = Math.Max(1, vs.Length / 24), most = 0, least = int.MaxValue, waySum = 0;
            for (int i = 0; i < vs.Length; i += step) {
                Vector3d p = parts[k].GetVertex(vs[i]);
                int depth = 0, way = 0;
                for (int j = 0; j < parts.Length; ++j)
                    if (j != k && parts[j].CachedBounds.Contains(p)) {
                        int w = (int)Math.Round(trees[j].WindingNumber(p));
                        depth += Math.Abs(w); way += w;
                    }
                most = Math.Max(most, depth); least = Math.Min(least, depth); waySum = way;
            }
            if (most > 0 && least == 0) { n[4]++; continue; }
            if (most == 0) n[vol[k] < 0 ? 1 : 0]++;
            else if (waySum != 0 && Math.Sign(waySum) != Math.Sign(vol[k])) { n[3]++; share.Add(Math.Abs(vol[k]) / all); }
            else n[2]++;
        }
        return (n, share);
    }

    static void HollowWalls(DMesh3 mesh, double diag)
    {
        (int[] n, List<double> share) = Ways(mesh, diag);
        row["given_free_out"] = n[0]; row["given_free_in"] = n[1]; row["given_inside_out"] = n[2]; row["given_inside_in"] = n[3]; row["given_crossing"] = n[4];
        row["inward_share"] = share.OrderByDescending(x => x).Take(5).Select(x => Math.Round(x, 7)).ToArray();
        var clock = Stopwatch.StartNew();
        var fill = new MeshAutoRepair(new DMesh3(mesh)) { KeepHollowSpaces = false }; bool okFill = fill.Apply();
        row["s_fill"] = Math.Round(clock.Elapsed.TotalSeconds, 3); clock.Restart();
        var keep = new MeshAutoRepair(new DMesh3(mesh)); bool okKeep = keep.Apply();
        row["s_keep"] = Math.Round(clock.Elapsed.TotalSeconds, 3);
        row["ok"] = okKeep; row["ok_fill"] = okFill;
        row["kept"] = keep.KeptHollowSpaces; row["unclear"] = keep.UnclearHollowSpaces; row["doubtful"] = keep.DoubtfulHollowSpaces;
        double d3 = diag * diag * diag;
        row["vol_keep"] = SignedVolume(keep.Mesh) / d3; row["vol_fill"] = SignedVolume(fill.Mesh) / d3;
        bool same = keep.Mesh.TriangleCount == fill.Mesh.TriangleCount && keep.Mesh.VertexCount == fill.Mesh.VertexCount;
        row["same_triangles"] = same;
        // (nothing but the direction of the kept walls may differ)
        if (okKeep != okFill || !same || (keep.KeptHollowSpaces == 0) != keep.Mesh.IsSameMesh(fill.Mesh, true)) Defect("differs-otherwise", 1);
        if (keep.DoubtfulHollowSpaces > 0) Defect("doubtful", keep.KeptHollowSpaces);
    }

    static DMesh3 HollowCanary()
    {
        DMesh3 box(double a, double b) => new TrivialBox3Generator { Box = new Box3d(new Vector3d((a + b) / 2, (a + b) / 2, (a + b) / 2), Vector3d.One * ((b - a) / 2)), NoSharedVertices = false }.Generate().MakeDMesh();
        DMesh3 m = box(0, 10), wall = box(3, 6);
        if (SignedVolume(m) < 0) m.ReverseOrientation();
        if (SignedVolume(wall) > 0) wall.ReverseOrientation();
        MeshEditor.Append(m, wall);
        return m;
    }
}
