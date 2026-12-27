using System;
using System.Collections.Generic;

namespace g3
{
	public partial class Reducer
	{
        public static int TrialLoss = 0;           // 0 off, 1 max, 2 sum
        public static bool TrialAdded = false;     // also the new surface's distance to the old
        public static double TrialWeight = 1;
        public static bool TrialPositions = true;
        public static long TrialEvals = 0, TrialRequeued = 0, TrialMoved = 0;

        readonly List<Vector3d> lossOld = new List<Vector3d>(), lossNew = new List<Vector3d>();

        static double nearest(List<Vector3d> tris, Vector3d p)
        {
            double best = double.MaxValue;
            for (int i = 0; i < tris.Count; i += 3) {
                Triangle3d t = new Triangle3d(tris[i], tris[i + 1], tris[i + 2]);
                Vector3d c, b;
                double d = DistPoint3Triangle3.DistanceSqr(ref p, ref t, out c, out b);
                if (d < best) best = d;
                if (best == 0) break;
            }
            return best;
        }
        // integral of the squared distance of the first surface to the second (a rule exact to degree 3)
        static double integral(List<Vector3d> from, List<Vector3d> to)
        {
            double sum = 0;
            for (int i = 0; i < from.Count; i += 3) {
                Vector3d a = from[i], b = from[i + 1], c = from[i + 2];
                double area = 0.5 * (b - a).Cross(c - a).Length;
                if (!(area > 0)) continue;
                double s = 3 * (nearest(to, a) + nearest(to, b) + nearest(to, c))
                    + 8 * (nearest(to, 0.5 * (a + b)) + nearest(to, 0.5 * (b + c)) + nearest(to, 0.5 * (c + a)))
                    + 27 * nearest(to, (a + b + c) * (1.0 / 3));
                sum += area * s / 60;
            }
            return sum;
        }

        void loss_begin(int a, int b)
        {
            lossOld.Clear();
            foreach (int t in mesh.VtxTrianglesFast(a)) loss_add(lossOld, t, -1, -1, Vector3d.Zero);
            foreach (int t in mesh.VtxTrianglesFast(b)) {
                Index3i tv = mesh.GetTriangle(t);
                if (tv.a != a && tv.b != a && tv.c != a) loss_add(lossOld, t, -1, -1, Vector3d.Zero);
            }
        }
        void loss_add(List<Vector3d> list, int t, int a, int b, Vector3d p)
        {
            Index3i tv = mesh.GetTriangle(t);
            for (int k = 0; k < 3; ++k)
                list.Add(((tv[k] == a || tv[k] == b ? p : mesh.GetVertex(tv[k])) - quadricOrigin) * quadricScale);
        }
        double surface_loss(int a, int b, Vector3d p)
        {
            TrialEvals++;
            lossNew.Clear();
            foreach (int t in mesh.VtxTrianglesFast(a)) {
                Index3i tv = mesh.GetTriangle(t);
                if (tv.a != b && tv.b != b && tv.c != b) loss_add(lossNew, t, a, b, p);
            }
            foreach (int t in mesh.VtxTrianglesFast(b)) {
                Index3i tv = mesh.GetTriangle(t);
                if (tv.a != a && tv.b != a && tv.c != a) loss_add(lossNew, t, a, b, p);
            }
            if (lossNew.Count == 0) return 0;
            double r = integral(lossOld, lossNew);
            if (TrialAdded) r += integral(lossNew, lossOld);
            return TrialWeight * r;
        }

        double combined(double q, double loss) => TrialLoss == 2 ? q + loss : Math.Max(q, loss);

        // the cost of the edge with the surface that its collapse leaves behind; may choose another position
        double true_cost(int eid)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            QuadricError q = EdgeQuadrics[eid].q;
            Vector3d p = EdgeQuadrics[eid].collapse_pt;
            double e = Math.Max(0, evaluate(ref q, p));
            loss_begin(ev.a, ev.b);
            double loss = surface_loss(ev.a, ev.b, p);
            double best = combined(e, loss);
            bool fixedPos = HaveBoundary && PreserveBoundaryShape && (IsBoundaryV(ev.a) || IsBoundaryV(ev.b));
            if (TrialPositions && loss > e && !fixedPos) {
                Vector3d pa = mesh.GetVertex(ev.a), pb = mesh.GetVertex(ev.b), bestP = p;
                for (int k = 0; k < 3; ++k) {
                    Vector3d c = k == 0 ? pa : k == 1 ? pb : 0.5 * (pa + pb);
                    double ec = Math.Max(0, evaluate(ref q, c));
                    if (ec >= best) continue;
                    double v = combined(ec, surface_loss(ev.a, ev.b, c));
                    if (v < best) { best = v; bestP = c; }
                }
                if (bestP != p) { EdgeQuadrics[eid].collapse_pt = bestP; TrialMoved++; }
            }
            if (TrialLog) Console.WriteLine($"T{mesh.TriangleCount} e{eid} {ev.a}-{ev.b} len {mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)):g3} q {e:g3} loss {loss:g3} best {best:g3} p {EdgeQuadrics[eid].collapse_pt} next {(EdgeQueue.Count>0?EdgeQueue.FirstPriority/PriorityScale:0):g3} a {mesh.GetVertex(ev.a)} b {mesh.GetVertex(ev.b)}");
            return best;
        }
        public static bool TrialLog = false;
	}
}
