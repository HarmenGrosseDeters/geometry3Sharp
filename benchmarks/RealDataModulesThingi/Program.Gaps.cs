using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// MEASUREMENT BRANCH ONLY: which part of our remesher fills narrow gaps (#2229): one change per arm against the default recipe, same sample points as the module remesh (its seed)
static partial class Program
{
    static Vector3d TangentialSmooth(DMesh3 m, int v, double t)
    {
        Vector3d p = m.GetVertex(v), c = Vector3d.Zero;
        if (m.GetVtxEdgeCount(v) == 0) return p;
        m.VtxOneRingCentroid(v, ref c);
        Vector3d n = MeshNormals.QuickCompute(m, v), d = c - p;
        return p + t * (d - n.Dot(d) * n);
    }

    // the nearest point on the input among the triangles that face the way the vertex does
    sealed class FacingTarget : IProjectionTarget
    {
        public DMesh3 Current, Input; public DMeshAABBTree3 Tree;
        public Vector3d Project(Vector3d p, int v)
        {
            if (v < 0) return MeshProjectionTarget.Auto(Input).Project(p, v);
            Vector3d n = MeshNormals.QuickCompute(Current, v);
            Tree.TriangleFilterF = t => Input.GetTriNormal(t).Dot(n) > 0;
            int near = Tree.FindNearestTriangle(p);
            Tree.TriangleFilterF = null;
            if (near < 0) near = Tree.FindNearestTriangle(p);
            return MeshQueries.TriangleDistance(Input, near, p).TriangleClosest;
        }
    }

    static void Gaps(DMesh3 mesh, double diag, ulong seed)
    {
        if (MeshRobustRepair.NotCleanReason(mesh, true) != "") { refused = "input not clean"; skipped = true; return; }
        double target = Math.Max(MeanEdge(mesh), diag / 120);
        var tree = new DMeshAABBTree3(mesh, true);
        var points = new List<Vector3d>(); var isWall = new List<bool>();
        Samples(mesh, tree, diag, target, seed, points, isWall);
        row["walls"] = isWall.Count(w => w); row["gaps"] = isWall.Count(w => !w); row["target"] = target;
        WarmUp();
        foreach (string arm in (Environment.GetEnvironmentVariable("GAP_ARMS") ?? "base,tangent,nosmooth,nocollapse,noproject,nocrease,noguard,facing").Split(',')) {
            var m = new DMesh3(mesh);
            Remesher used = null;
            Remesher.GapCollapse = arm.Contains("cproj") ? 1 : arm.Contains("ckeep") ? 2 : 0;
            Remesher.GapTurn = arm.Contains("turn20") ? Math.Cos(Math.PI / 9) : arm.Contains("turn30") ? Math.Cos(Math.PI / 6) : arm.Contains("turn45") ? Math.Sqrt(0.5) : arm.Contains("turn60") ? 0.5 : -1;
            Func<DMesh3, Remesher> make = c => {
                Remesher r = Recipe(mesh, target * (arm.Contains("fine8") ? 0.8 : arm.Contains("fine9") ? 0.9 : 1))(c);       // (fine: is a gain only that of more triangles?)
                if (arm.Contains("tangent")) r.CustomSmoothF = TangentialSmooth;
                if (arm.Contains("nosmooth")) r.EnableSmoothing = false;
                if (arm.Contains("nocollapse")) r.EnableCollapses = false;
                if (arm.Contains("noproject")) r.SetProjectionTarget(null);
                if (arm.Contains("nocrease")) r.SetExternalConstraints(null);
                if (arm.Contains("facing")) { r.EnableParallelProjection = false; r.SetProjectionTarget(new FacingTarget { Current = c, Input = mesh, Tree = new DMeshAABBTree3(mesh, true) }); }
                if (arm.Contains("band")) r.MaxDeviation = 0.5 * target;
                return used = r;
            };
            Action<Remesher> passes = r => { for (int k = 0; k < 7; ++k) r.BasicRemeshPass(); };
            var sw = Stopwatch.StartNew();
            string status = "plain";
            if (arm.Contains("noguard")) passes(make(m)); else status = GuardedRemesh.Run(m, make, passes, 0, GuardedRemesh.DefaultMaxRerunWork, out long _).ToString();
            string pre = arm + "_";
            row[pre + "ms"] = sw.ElapsedMilliseconds; row[pre + "status"] = status; row[pre + "tris"] = m.TriangleCount;
            row[pre + "edges_ok"] = m.EdgeIndices().Count(e => { Index2i ev = m.GetEdgeV(e); double len = m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)) / target; return len >= 0.6 && len <= 1.5; }) / (double)m.EdgeCount;
            row[pre + "slivers"] = m.TriangleIndices().Count(t => { Vector3d A = m.GetTriVertex(t, 0), B = m.GetTriVertex(t, 1), C = m.GetTriVertex(t, 2); return 2 * Math.Sqrt(3) * (B - A).Cross(C - A).Length / (A.DistanceSquared(B) + B.DistanceSquared(C) + C.DistanceSquared(A)) < 0.01; });
            foreach (string f in new[] { "PassesRepeated", "PassesFullyGuarded", "InvertingPassesRejected" })
                row[pre + f] = (int)typeof(Remesher).GetField(f, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic).GetValue(used);
            row[pre + "not_clean"] = Head(MeshRobustRepair.NotCleanReason(m, true));
            var hd = new MeshHausdorffDistance(mesh, m) { Tolerance = 0.02 * target }; hd.Compute(); row[pre + "dist"] = hd.UpperBound / target;
            var rt = new DMeshAABBTree3(m, true); rt.FastWindingNumber(Vector3d.Zero);
            int ww = 0, gw = 0;
            for (int i = 0; i < points.Count; ++i) if ((Math.Abs(rt.FastWindingNumber(points[i])) > 0.5) != isWall[i]) { if (isWall[i]) ww++; else gw++; }
            row[pre + "walls_wrong"] = ww; row[pre + "gaps_wrong"] = gw;
        }
    }
}
