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
        if (keep.KeptHollowSpaces > 0) {
            // how much of the area of each kept wall lies near the other parts, against the size of the wall, and its volume against that of the result; thin: 4 V / (A sqrt(A))
            DMesh3[] parts = MeshConnectedComponents.Separate(keep.Mesh);
            double all = Math.Abs(SignedVolume(keep.Mesh));
            var walls = new List<object>();
            foreach (int k in Enumerable.Range(0, parts.Length).Where(i => SignedVolume(parts[i]) < 0).OrderBy(i => SignedVolume(parts[i])).Take(4)) {
                var rest = new DMesh3();
                for (int j = 0; j < parts.Length; ++j) if (j != k) MeshEditor.Append(rest, parts[j]);
                var tree = new DMeshAABBTree3(rest, true);
                double size = MeshRepairMetrics.TriangleBounds(parts[k]).DiagonalLength, area = 0;
                double[] limits = { 1e-5, 1e-3, 3e-3, 1e-2, 3e-2 }, near = new double[5];
                int[] ts = parts[k].TriangleIndices().ToArray(); int step = Math.Max(1, ts.Length / 1000);
                for (int i = 0; i < ts.Length; i += step) {
                    Vector3d c = parts[k].GetTriCentroid(ts[i]); double a = parts[k].GetTriArea(ts[i]); area += a;
                    int t = tree.FindNearestTriangle(c); double d = Math.Sqrt(MeshQueries.TriangleDistance(rest, t, c).DistanceSquared);
                    for (int l = 0; l < 5; ++l) if (d <= limits[l] * size) near[l] += a;
                }
                double vol = -SignedVolume(parts[k]);
                walls.Add(new { t = ts.Length, vol = Math.Round(vol / all, 7), size = Math.Round(size / diag, 5), near = near.Select(x => Math.Round(x / area, 3)).ToArray() });
            }
            row["walls"] = walls;
        }
        row["vol_keep"] = SignedVolume(keep.Mesh) / d3; row["vol_fill"] = SignedVolume(fill.Mesh) / d3;
        bool same = keep.Mesh.TriangleCount == fill.Mesh.TriangleCount && keep.Mesh.VertexCount == fill.Mesh.VertexCount;
        row["same_triangles"] = same;
        // (nothing but the direction of the kept walls may differ)
        if (okKeep != okFill || !same || (keep.KeptHollowSpaces == 0) != keep.Mesh.IsSameMesh(fill.Mesh, true)) Defect("differs-otherwise", 1);
        if (keep.DoubtfulHollowSpaces > 0) Defect("doubtful", keep.KeptHollowSpaces);
    }

    static void Sections(string file)
    {
        DMesh3 m = Load(file);
        var r = new MeshAutoRepair(m); r.Apply();
        DMesh3[] parts = MeshConnectedComponents.Separate(r.Mesh);
        double[] v = parts.Select(SignedVolume).ToArray();
        int big = Array.IndexOf(v, v.Min());
        Console.WriteLine("P " + parts.Length + " neg " + v.Count(x => x < 0) + " big " + v[big].ToString("G4") + " all " + v.Sum().ToString("G4"));
        Vector3d c = MeshRepairMetrics.TriangleBounds(parts[big]).Center;
        for (int axis = 0; axis < 3; ++axis)
            for (int k = 0; k < parts.Length; ++k)
                foreach (int t in parts[k].TriangleIndices()) {
                    var q = new Vector3d[3]; parts[k].GetTriVertices(t, ref q[0], ref q[1], ref q[2]);
                    var hit = new List<Vector3d>();
                    double at = c[axis] + 1.234e-6;
                    for (int e = 0; e < 3; ++e) { Vector3d a = q[e], b = q[(e + 1) % 3]; if (a[axis] < at != b[axis] < at) hit.Add(a + (b - a) * ((at - a[axis]) / (b[axis] - a[axis]))); }
                    if (hit.Count == 2) { int u = axis == 0 ? 1 : 0, w = axis == 2 ? 1 : 2; Console.WriteLine($"S {axis} {(v[k] < 0 ? 1 : 0)} {hit[0][u]:R} {hit[0][w]:R} {hit[1][u]:R} {hit[1][w]:R}"); }
                }
    }

    // (the scene of the PR: a box from 0 to 10 without two of its triangles, an inward ball beside the hole; the surface that closes the hole runs through the ball)
    static DMesh3 HollowCanary()
    {
        DMesh3 m = new DMesh3(new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(Vector3d.Zero, 10 * Vector3d.One)) }.Generate().MakeDMesh(), false, MeshComponents.None);
        m.RemoveTriangle(0); m.RemoveTriangle(5);
        var ball = new DMesh3(new Sphere3Generator_NormalizedCube { Radius = 2, EdgeVertices = 4 }.Generate().MakeDMesh(), true, false, false, false);
        if (SignedVolume(ball) > 0) ball.ReverseOrientation();
        MeshTransforms.Translate(ball, new Vector3d(2.6, 5, 2.6));
        MeshEditor.Append(m, ball);
        return m;
    }

    // a prism that is inside out, turned, with a thin triangle on one edge (InsideOutThinTriangleTests)
    static DMesh3 PrismCanary(double degrees, bool inverted)
    {
        Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);
        var m = new DMesh3();
        for (int z = 0; z <= 2; ++z) { m.AppendVertex(turn * new Vector3d(0, 0, z + 2)); m.AppendVertex(turn * new Vector3d(1, inverted ? 1 : 0, z + 2)); m.AppendVertex(turn * new Vector3d(1, inverted ? 0 : 1, z + 2)); }
        int id(int c, int z) => 3 * z + c;
        m.AppendTriangle(id(0, 0), id(2, 0), id(1, 0)); m.AppendTriangle(id(0, 2), id(1, 2), id(2, 2));
        for (int z = 0; z < 2; ++z) {
            m.AppendTriangle(id(0, z), id(1, z), id(1, z + 1)); m.AppendTriangle(id(0, z), id(1, z + 1), id(0, z + 1));
            m.AppendTriangle(id(1, z), id(2, z), id(2, z + 1)); m.AppendTriangle(id(1, z), id(2, z + 1), id(1, z + 1));
            m.AppendTriangle(id(0, 2), id(2, z + 1), id(2, z));
            if (z > 0) m.AppendTriangle(id(0, 0), id(0, z), id(0, z + 1));
        }
        m.AppendTriangle(id(0, 2), id(2, 0), id(0, 0));
        return m;
    }
}
