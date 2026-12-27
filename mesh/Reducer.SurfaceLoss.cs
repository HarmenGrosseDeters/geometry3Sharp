using System;

namespace g3
{
	public partial class Reducer
	{
        // The quadric adds up squared distances of the new point to the planes of the old triangles. How far the old surface is from the new one it does not
        // see: cutting a wall of thickness t shorter by L costs t L^2 (only the narrow faces at its end notice it), but leaves about L L^2 of surface behind.
        // So the edge at the head of the queue gets a second look: the integral of the squared distance of the triangles around it to the triangles
        // that replace them. If that is more than the quadric error, it is the cost, and the edge goes back into the queue if another one is cheaper then.
        // Where the surface around the edge is not folded, the new triangles lie over the old ones and the quadric says it all: nothing is measured there.

        /// <summary> the integral counts this many times: a quadric counts every triangle once for each of its corners, and more above that keeps thin walls better </summary>
        internal static double SurfaceLossWeight = 10, SurfaceLossGross = 1, SurfaceLossBoost = 1, SurfaceLossMemory = 1, SurfaceLossEnds = 1, SurfaceLossFold = 0.25;     // (run branch only)
        static double lost_cost(double err, double loss) { return loss > SurfaceLossGross * err ? Math.Max(err, SurfaceLossBoost * loss) : err; }
        /// <summary> no second look around more triangles than this (the work grows with the square of their number) </summary>
        const int SurfaceLossMaxTriangles = 256;

        // per vertex: the loss of the collapses that led to it (the quadrics are added up as well), and the number of collapses when its triangles last changed
        double[] vertLoss;
        int[] vertChanged;
        // per edge: cost and loss of its last second look, valid while the triangles of its ends are the same
        double[] edgeCost, edgeLoss;
        int[] edgeLooked;
        int lossCollapses;

        // the triangles that replace those around the edge, as (new point, u, v), relative to the new point in the frame of the quadrics
        struct LossTriangle { public Vector3d u, v, n; public double uu, uv, vv; }
        LossTriangle[] lossTris = new LossTriangle[16];
        int lossCount;

        void begin_surface_loss()
        {
            vertLoss = null;
            SurfaceLossPutBack = 0;
            if (CountLostSurface == false || AreaWeightedQuadrics == false || pairTwin != null || (ReduceMode != TargetModes.TriangleCount && ReduceMode != TargetModes.VertexCount))
                return;
            vertLoss = new double[mesh.MaxVertexID];
            vertChanged = new int[mesh.MaxVertexID];
            edgeCost = new double[mesh.MaxEdgeID];
            edgeLoss = new double[mesh.MaxEdgeID];
            edgeLooked = new int[mesh.MaxEdgeID];
            lossCollapses = 0;
        }

        void add_surface_loss(int eid, int kept)
        {
            vertLoss[kept] = edgeLoss[eid];
            ++lossCollapses;            // (every edge of the kept vertex has one of these at its other end)
            foreach (int v in mesh.VtxVerticesFast(kept))
                vertChanged[v] = lossCollapses;
        }

        /// <summary> the cost of a collapse with the surface that it leaves behind; may move the queued position to an end or the middle of the edge </summary>
        double cost_with_surface_loss(int eid)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            if (edgeLooked[eid] > Math.Max(vertChanged[ev.a], vertChanged[ev.b]))
                return edgeCost[eid];
            edgeLooked[eid] = lossCollapses + 1;

            QuadricError q = EdgeQuadrics[eid].q;
            double err = evaluate(ref q, EdgeQuadrics[eid].collapse_pt);
            double before = SurfaceLossMemory * (vertLoss[ev.a] + vertLoss[ev.b]);
            edgeLoss[eid] = before;
            edgeCost[eid] = lost_cost(err, before);
            if (star_is_folded(ev.a, ev.b) == false)
                return edgeCost[eid];

            double loss = before + surface_loss(ev.a, ev.b, EdgeQuadrics[eid].collapse_pt);
            double best = lost_cost(err, loss);
            // (an end on the border keeps its place)
            if (best > err && SurfaceLossEnds > 0 && !(HaveBoundary && PreserveBoundaryShape && (IsBoundaryV(ev.a) || IsBoundaryV(ev.b)))) {
                Vector3d pa = mesh.GetVertex(ev.a), pb = mesh.GetVertex(ev.b);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = project(k == 0 ? pa : k == 1 ? pb : pa * 0.5 + pb * 0.5);
                    double e = evaluate(ref q, p);
                    if (!(e < best))
                        continue;
                    double l = before + surface_loss(ev.a, ev.b, p);
                    if (lost_cost(e, l) < best) {
                        best = lost_cost(e, l);
                        loss = l;
                        EdgeQuadrics[eid].collapse_pt = p;
                    }
                }
            }
            edgeLoss[eid] = loss;
            return edgeCost[eid] = best;
        }

        /// <summary> (tests) the integral for one edge and new point, with its weight; the quadrics' frame is that of the last reduction </summary>
        internal double SurfaceLossOf(int eid, Vector3d p)
        {
            Index2i ev = mesh.GetEdgeV(eid);
            return surface_loss(ev.a, ev.b, p);
        }
        /// <summary> (tests) edges put back into the queue by their second look, in the last reduction </summary>
        internal int SurfaceLossPutBack;

        // do the normals of the triangles around the edge differ from their mean by more than 60 degrees?
        bool star_is_folded(int a, int b)
        {
            Vector3d sum = Vector3d.Zero;
            int count = 0;
            for (int side = 0; side < 2; ++side) {
                foreach (int t in mesh.VtxTrianglesFast(side == 0 ? a : b)) {
                    if (side == 1 && has_vertex(t, a)) continue;
                    if (++count > SurfaceLossMaxTriangles)
                        return false;
                    sum += frame_cross(t);
                }
            }
            double limit = SurfaceLossFold * sum.LengthSquared;
            for (int side = 0; side < 2; ++side) {
                foreach (int t in mesh.VtxTrianglesFast(side == 0 ? a : b)) {
                    if (side == 1 && has_vertex(t, a)) continue;
                    Vector3d n = frame_cross(t);
                    double d = n.Dot(sum);
                    if (n.LengthSquared > 0 && !(d > 0 && d * d >= limit * n.LengthSquared))
                        return true;
                }
            }
            return false;
        }
        bool has_vertex(int t, int v)
        {
            Index3i tv = mesh.GetTriangle(t);
            return tv.a == v || tv.b == v || tv.c == v;
        }
        Vector3d frame_cross(int t)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(t, ref a, ref b, ref c);
            return ((b - a) * quadricScale).Cross((c - a) * quadricScale);
        }

        // The integral of the squared distance of the triangles around edge (a, b) to those that replace them if both ends move to p, times
        // the weight. The rule is exact to degree 3 (corners 3/60, middles of the edges 8/60, centroid 27/60 of the area); a point on an outer edge lies on both.
        double surface_loss(int a, int b, Vector3d p)
        {
            lossCount = 0;
            for (int side = 0; side < 2; ++side) {
                int v = side == 0 ? a : b, other = side == 0 ? b : a;
                foreach (int t in mesh.VtxTrianglesFast(v)) {
                    Index3i tv = mesh.GetTriangle(t);
                    if (tv.a == other || tv.b == other || tv.c == other)
                        continue;
                    int k = tv.a == v ? 0 : (tv.b == v ? 1 : 2);
                    if (lossCount == lossTris.Length)
                        Array.Resize(ref lossTris, 2 * lossCount);
                    lossTris[lossCount++] = loss_triangle((mesh.GetVertex(tv[(k + 1) % 3]) - p) * quadricScale, (mesh.GetVertex(tv[(k + 2) % 3]) - p) * quadricScale);
                }
            }
            if (lossCount == 0)
                return 0;
            double sum = 0;
            for (int side = 0; side < 2; ++side) {
                int v = side == 0 ? a : b;
                Vector3d pv = (mesh.GetVertex(v) - p) * quadricScale;
                double around = 0;
                foreach (int t in mesh.VtxTrianglesFast(v)) {
                    double area = frame_cross(t).Length;
                    around += area;
                    if (side == 1 && has_vertex(t, a))
                        continue;
                    Vector3d c = (mesh.GetTriCentroid(t) - p) * quadricScale;
                    sum += 27 * area * distance_to_new(c);
                }
                sum += 3 * around * distance_to_new(pv);
                foreach (int e in mesh.VtxEdgesFast(v)) {
                    Index2i en = mesh.GetEdgeV(e), et = mesh.GetEdgeT(e);
                    int u = en.a == v ? en.b : en.a;
                    if (side == 1 && u == a)
                        continue;
                    double area = frame_cross(et.a).Length + (et.b == DMesh3.InvalidID ? 0 : frame_cross(et.b).Length);
                    sum += 8 * area * distance_to_new(0.5 * (pv + (mesh.GetVertex(u) - p) * quadricScale));
                }
            }
            return SurfaceLossWeight * sum / 120;       // (the lengths of the cross products are twice the areas)
        }

        static LossTriangle loss_triangle(Vector3d u, Vector3d v)
        {
            LossTriangle t;
            t.u = u; t.v = v;
            t.uu = u.Dot(u); t.uv = u.Dot(v); t.vv = v.Dot(v);
            t.n = u.Cross(v);
            double l = t.n.LengthSquared;
            t.n *= l > 0 ? 1 / Math.Sqrt(l) : 0;
            return t;
        }

        // squared distance of x to the new triangles (Ericson, Real-Time Collision Detection, 5.1.5, with the corner of all of them at the origin)
        double distance_to_new(Vector3d x)
        {
            double xx = x.Dot(x), best = xx;
            for (int i = 0; i < lossCount && best > 0; ++i) {
                ref LossTriangle t = ref lossTris[i];
                double h = x.Dot(t.n);
                if (h * h >= best)
                    continue;
                double d1 = t.u.Dot(x), d2 = t.v.Dot(x), d;
                if (d1 <= 0 && d2 <= 0)
                    continue;                   // (nearest to the origin)
                double d3 = d1 - t.uu, d4 = d2 - t.uv, d5 = d1 - t.uv, d6 = d2 - t.vv;
                double vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6, va = d3 * d6 - d5 * d4;
                if (d3 >= 0 && d4 <= d3)
                    d = (x - t.u).LengthSquared;
                else if (d6 >= 0 && d5 <= d6)
                    d = (x - t.v).LengthSquared;
                else if (vc <= 0 && d1 >= 0 && d3 <= 0)
                    d = (x - (d1 / (d1 - d3)) * t.u).LengthSquared;
                else if (vb <= 0 && d2 >= 0 && d6 <= 0)
                    d = (x - (d2 / (d2 - d6)) * t.v).LengthSquared;
                else if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
                    d = (x - t.u - ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (t.v - t.u)).LengthSquared;
                else
                    d = h * h;
                if (d < best)                   // (a triangle without an area can give NaN: it does not count)
                    best = d;
            }
            return best;
        }
	}
}
