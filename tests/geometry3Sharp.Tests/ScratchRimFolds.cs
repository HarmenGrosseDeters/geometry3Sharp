using System;
using System.Text;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    class Diag : Remesher
    {
        public DMesh3 Input; public DMeshAABBTree3 Tree;
        public System.Collections.Generic.Dictionary<string, int> New = new System.Collections.Generic.Dictionary<string, int>();
        public System.Collections.Generic.Dictionary<string, int> Fixed = new System.Collections.Generic.Dictionary<string, int>();
        public Diag(DMesh3 m) : base(m) { }
        public DMeshAABBTree3 Tree2;
        // independent classifier: a point just off the triangle on the side of its normal lies inside the input
        public bool Inv2(int t) { Vector3d n = mesh.GetTriNormal(t); Vector3d p = mesh.GetTriCentroid(t) + 1e-3 * n; return Tree2.IsInside(p); }
        public bool Inv(int t, bool second) => second ? Inv2(t) : Inv(t);
        bool Inv(int t) { int nt = Tree.FindNearestTriangle(mesh.GetTriCentroid(t)); return !(mesh.GetTriNormal(t).Dot(Input.GetTriNormal(nt)) > 0); }
        System.Collections.Generic.HashSet<int> InvSet()
        {
            var h = new System.Collections.Generic.HashSet<int>();
            foreach (int t in mesh.TriangleIndices()) if (Inv(t)) h.Add(t);
            return h;
        }
        void Add(string k, int n) { New[k] = (New.TryGetValue(k, out int v) ? v : 0) + n; }
        protected override ProcessResult ProcessEdge(int edgeID)
        {
            if (!mesh.IsEdge(edgeID)) return base.ProcessEdge(edgeID);
            Index2i ev = mesh.GetEdgeV(edgeID);
            var ring = new System.Collections.Generic.HashSet<int>();
            foreach (int v in new[] { ev.a, ev.b }) foreach (int t in mesh.VtxTrianglesItr(v)) ring.Add(t);
            var before = new System.Collections.Generic.HashSet<int>();
            foreach (int t in ring) if (Inv(t)) before.Add(t);
            Index2i et = mesh.GetEdgeT(edgeID);
            var pre = new System.Collections.Generic.List<string>();
            if (Trace != null) foreach (int pt in new[] { et.a, et.b }) if (pt != DMesh3.InvalidID) { Index3i q = mesh.GetTriangle(pt); pre.Add($"parent {pt} inv={Inv(pt)} inv2={Inv2(pt)} area={mesh.GetTriArea(pt):E2}"); }
            ProcessResult r = base.ProcessEdge(edgeID);
            if (r == ProcessResult.Ok_Collapsed || r == ProcessResult.Ok_Flipped || r == ProcessResult.Ok_Split) {
                var ring2 = new System.Collections.Generic.HashSet<int>();
                foreach (int v in new[] { ev.a, ev.b }) if (mesh.IsVertex(v)) foreach (int t in mesh.VtxTrianglesItr(v)) ring2.Add(t);
                int after = 0; foreach (int t in ring2) if (Inv(t)) after++;
                if (after > before.Count) {
                    Add(r.ToString(), after - before.Count);
                    if (Trace != null && r == ProcessResult.Ok_Split) {
                        Trace($"SPLIT birth edge {edgeID}: {string.Join(" | ", pre)}");
                        foreach (int t in ring2) if (Inv(t) && !before.Contains(t)) {
                            Vector3d c = mesh.GetTriCentroid(t); Target.Project(c, out Vector3d nt);
                            Trace($"   new inverted {t} inv2={Inv2(t)} n.dot(target)={mesh.GetTriNormal(t).Dot(nt):F2} area={mesh.GetTriArea(t):E2} faces-against-target-by-api={mesh.GetTriNormal(t).Dot(nt) <= 0}");
                        }
                    }
                }
                if (after < before.Count) Fixed[r.ToString()] = (Fixed.TryGetValue(r.ToString(), out int f) ? f : 0) + before.Count - after;
            }
            return r;
        }
        System.Collections.Generic.HashSet<int> mark;
        System.Collections.Generic.Dictionary<int, (Vector3d n, double area, Vector3d a, Vector3d b, Vector3d c)> snap;
        public System.Action<string> Log; public System.Action<string> Trace; public IOrientedProjectionTarget Target;
        protected override void begin_smooth() {
            mark = InvSet(); snap = new System.Collections.Generic.Dictionary<int, (Vector3d, double, Vector3d, Vector3d, Vector3d)>();
            foreach (int t in mesh.TriangleIndices()) { Index3i tr = mesh.GetTriangle(t); snap[t] = (mesh.GetTriNormal(t), mesh.GetTriArea(t), mesh.GetVertex(tr.a), mesh.GetVertex(tr.b), mesh.GetVertex(tr.c)); }
        }
        protected override void end_smooth() {
            int n = 0;
            foreach (int t in mesh.TriangleIndices()) if (!mark.Contains(t) && Inv(t)) {
                n++;
                if (Log != null && snap.TryGetValue(t, out var s0)) {
                    Index3i tr = mesh.GetTriangle(t);
                    Vector3d p0 = mesh.GetVertex(tr.a), p1 = mesh.GetVertex(tr.b), p2 = mesh.GetVertex(tr.c);
                    Log($"smooth-born tri {t}: before n=({s0.n.x:F2},{s0.n.y:F2},{s0.n.z:F2}) area {s0.area:E2} now n=({mesh.GetTriNormal(t).x:F2},{mesh.GetTriNormal(t).y:F2},{mesh.GetTriNormal(t).z:F2}) area {mesh.GetTriArea(t):E2}; moves {(p0-s0.a).Length:E1} {(p1-s0.b).Length:E1} {(p2-s0.c).Length:E1}; before-inverted? {mark.Contains(t)}; constraints {constraints?.GetVertexConstraint(tr.a).Fixed} {constraints?.GetVertexConstraint(tr.b).Fixed} {constraints?.GetVertexConstraint(tr.c).Fixed}");
                } else if (Log != null) Log($"smooth tri {t} new id");
            }
            Add("smooth", n);
        }
        protected override void begin_project() { mark = InvSet(); }
        protected override void end_project() { int n = 0; foreach (int t in mesh.TriangleIndices()) if (!mark.Contains(t) && Inv(t)) n++; Add("project", n); }
    }

    public class ScratchRimFolds
    {
        readonly ITestOutputHelper o;
        public ScratchRimFolds(ITestOutputHelper o) { this.o = o; }

        [Theory]
        [InlineData(0.1, 0.2)]
        [InlineData(0.1, 0.0)]
        [InlineData(0.05, 0.2)]
        [InlineData(0.04, 0.2)]
        [InlineData(0.03, 0.2)]
        public void Table(double edge, double q)
        {
            DMesh3 input = RemesherIssueCasesTests.RoundedCylinder(0.1, 10, 16);
            DMesh3 m = new DMesh3(input);
            bool tnc = Environment.GetEnvironmentVariable("TNC") == "1";
            Remesher r = RemesherIssueCasesTests.Remesher(m, input, edge, minQuality: q, targetNormal: tnc);
            var treeI = new DMeshAABBTree3(input, true); treeI.WindingNumber(Vector3d.Zero);
            var sb2 = new StringBuilder($"classifier2 edge {edge} q {q} tnc {tnc}: ");
            var sb = new StringBuilder($"edge {edge} q {q}: ");
            for (int k = 1; k <= 30; ++k) {
                r.BasicRemeshPass();
                sb.Append($"{k}:{RemesherIssueCasesTests.InvertedTriangles(m, input)}/{MeshRepairMetrics.SelfIntersections(m)} ");
                int inv2 = 0; foreach (int t in m.TriangleIndices()) { int nt = treeI.FindNearestTriangle(m.GetTriCentroid(t)); if (m.GetTriNormal(t).Dot(input.GetTriNormal(nt)) < -0.5) inv2++; }
                sb2.Append($"{k}:{inv2} ");
            }
            o.WriteLine(sb.ToString()); o.WriteLine(sb2.ToString());
            if (q == 0.2 && edge == 0.1) {
                var m3 = new DMesh3(input);
                var dg = new Diag(m3) { SmoothSpeedT = 0.5, PreventTargetNormalFlips = Environment.GetEnvironmentVariable("TNC") == "1", MinTriangleQuality = q, Input = input, Tree = new DMeshAABBTree3(input, true) };
                dg.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(input)));
                MeshConstraintUtil.PreserveBoundaryAndFeatures(dg, 30);
                dg.SetTargetEdgeLength(edge); dg.Trace = o.WriteLine; dg.Tree2 = dg.Tree; dg.Target = (IOrientedProjectionTarget)MeshProjectionTarget.Auto(new DMesh3(input));
                for (int k = 1; k <= 20; ++k) dg.BasicRemeshPass();
                o.WriteLine("NEW inverted triangles by source over 20 passes: " + string.Join(", ", System.Linq.Enumerable.Select(dg.New, kv => kv.Key + "=" + kv.Value)) + " | removed by: " + string.Join(", ", System.Linq.Enumerable.Select(dg.Fixed, kv => kv.Key + "=" + kv.Value)));
                DMesh3 m2 = new DMesh3(input);
                Remesher r2 = RemesherIssueCasesTests.Remesher(m2, input, edge, minQuality: q);
                var tree = new DMeshAABBTree3(input, true);
                for (int k = 1; k <= 9; ++k) {
                    r2.BasicRemeshPass();
                    if (k != 4 && k != 9) continue;
                    foreach (int t in m2.TriangleIndices()) {
                        int nt = tree.FindNearestTriangle(m2.GetTriCentroid(t));
                        Vector3d n = m2.GetTriNormal(t), ni = input.GetTriNormal(nt);
                        if (n.Dot(ni) > 0) continue;
                        Index3i tr = m2.GetTriangle(t);
                        var c = m2.GetTriCentroid(t);
                        double[] el = { m2.GetVertex(tr.a).Distance(m2.GetVertex(tr.b)), m2.GetVertex(tr.b).Distance(m2.GetVertex(tr.c)), m2.GetVertex(tr.c).Distance(m2.GetVertex(tr.a)) };
                        double area = m2.GetTriArea(t);
                        o.WriteLine($"pass {k} inv tri {t}: centroid ({c.x:F3},{c.y:F3},{c.z:F2}) n ({n.x:F2},{n.y:F2},{n.z:F2}) input n ({ni.x:F2},{ni.y:F2},{ni.z:F2}) edges {el[0]:F3} {el[1]:F3} {el[2]:F3} area {area:E2} dot {n.Dot(ni):F2}");
                    }
                }
            }
        }
    }
}
