using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// S1 of the global rounding spike (#2535, docs: /mnt/project-files/reports/quad-global-rounding-design-2026-12-15.md): the matching of a cross
    /// field across the edges of a closed triangle mesh and the cone indices it gives (the MIQ formula). SPIKE, internal.
    /// The field of a face is CrossField.FaceDirection (one of its four directions); its angle theta_t is measured from the first edge of the
    /// face (v0 to v1) counter-clockwise about the face normal. Across an edge the direction is carried by unfolding: it keeps its angle to the
    /// edge, so the carried angle in the second face is a2 + (theta_1 - a1), where a_k is the angle of the edge in the frame of face k. The
    /// matching p of the edge is the rotation by quarter turns that fits the field of the second face best, delta = theta_2 - carried, p = round(delta / (pi / 2)),
    /// and the residual is delta - p pi / 2 (what the matching cannot absorb). Around a vertex the quarter turns plus the angle defect give the
    /// cone index in quarter turns (a multiple of 1 where the residuals vanish): Index = (sum of p pi / 2 + defect) / (pi / 2) (the exact indices sum to 4 chi, Gauss-Bonnet; the sign was fixed on the cube, which gives 8 = 4 chi at residual 0). Rounding every index separately does NOT give a sum of 4 chi on a smooth field (a sphere: 728 vertices of index 0.01 each); the cones of S2 are chosen from the singular faces of the field, not by rounding.
    /// </summary>
    internal sealed class IntegerFieldMatching
    {
        public readonly DMesh3 Mesh;
        /// <summary> per face: angle of the field in its frame (the edge v0 to v1 is angle 0) </summary>
        public double[] Theta;
        /// <summary> per face: the unit reference direction (v0 to v1) and the unit normal the angles are measured against </summary>
        public Vector3d[] RefDir, FaceNormal;
        /// <summary> per edge id: quarter turns p from the face Edge.a side to the other, as GetEdgeT(e).a to .b; -1 for a boundary edge </summary>
        public int[] Match;
        /// <summary> per edge: the residual of the matching (radians, within +-pi/4) </summary>
        public double[] Residual;
        /// <summary> per edge: the lifted quarter turns p in -2..2 (the direction .a to .b of GetEdgeT) </summary>
        public int[] PLift;
        double[] defectOf; int[] windU, windW;   // per vertex angle defect; per edge the directed edge u -> w of the winding of face GetEdgeT(e).a
        /// <summary> per vertex: the exact cone index in quarter turns before rounding (an integer where the field is integrable) </summary>
        public double[] IndexReal;
        /// <summary> per vertex: the rounded index in quarter turns </summary>
        public int[] Index; public int[] HMod; public static bool ConeFromH;
        /// <summary> spike: cone test; Index != 0, or with ConeFromH the loop sum of the matchings != 0 mod 4 </summary>
        public bool IsCone(int v) { return ConeFromH ? HMod[v] != 0 : Index[v] != 0; }
        /// <summary> per vertex: the distance of IndexReal to the nearest integer </summary>
        public double[] IndexResidual;
        public int IndexSum;
        public int Cones;                // vertices with an index other than 0
        public double MaxIndexResidual;
        public int OverResidual;         // vertices with a residual above 1/16

        public IntegerFieldMatching(DMesh3 m) { Mesh = m; }

        static double Wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a <= -Math.PI) a += 2 * Math.PI; return a; }

        static double AngleInFrame(Vector3d r, Vector3d n, Vector3d e) { return Math.Atan2(n.Dot(r.Cross(e)), r.Dot(e)); }

        public bool Compute(CrossField cf)
        {
            DMesh3 m = Mesh;
            int maxT = m.MaxTriangleID, maxE = m.MaxEdgeID, maxV = m.MaxVertexID;
            var refDir = new Vector3d[maxT]; var nrm = new Vector3d[maxT];
            Theta = new double[maxT]; RefDir = refDir; FaceNormal = nrm;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                Vector3d n = (b - a).Cross(c - a); double ln = n.Length;
                if (!(ln > 0)) return false;
                n /= ln; nrm[t] = n;
                Vector3d r = (b - a); r /= r.Length; refDir[t] = r;
                Vector3d d = cf.FaceDirection(t);
                d -= n * d.Dot(n); double ld = d.Length;
                if (!(ld > 0)) return false;
                Theta[t] = AngleInFrame(r, n, d / ld);
            }
            Match = new int[maxE]; Residual = new double[maxE];
            PLift = new int[maxE]; windU = new int[maxE]; windW = new int[maxE];
            foreach (int e in m.EdgeIndices()) {
                Index2i et = m.GetEdgeT(e);
                if (et.b == DMesh3.InvalidID) { Match[e] = -1; continue; }
                Index2i ev = m.GetEdgeV(e);
                Vector3d ed = m.GetVertex(ev.b) - m.GetVertex(ev.a);
                double a1 = AngleInFrame(refDir[et.a], nrm[et.a], ed), a2 = AngleInFrame(refDir[et.b], nrm[et.b], ed);
                double delta = Wrap(Theta[et.b] - (a2 + (Theta[et.a] - a1)));
                int p = (int)Math.Round(delta / (Math.PI / 2));
                Match[e] = ((p % 4) + 4) % 4;
                Residual[e] = delta - p * (Math.PI / 2);
                PLift[e] = p;
            }
            foreach (int e in m.EdgeIndices()) {
                Index2i et = m.GetEdgeT(e);
                if (et.b == DMesh3.InvalidID) return false;   // closed meshes only
                Index2i ev = m.GetEdgeV(e);   // (DMesh3 stores the two vertices sorted, not in the winding of a face)
                // the directed edge u -> w as it appears in the winding of the face et.a: that face is left counter-clockwise about w and clockwise about u
                Index3i ta = m.GetTriangle(et.a);
                int u = ev.a, w = ev.b;
                for (int k = 0; k < 3; ++k) if (ta[k] == ev.b && ta[(k + 1) % 3] == ev.a) { u = ev.b; w = ev.a; }
                windU[e] = u; windW[e] = w;
            }
            var angle = new double[maxV];
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p0 = m.GetVertex(tv[k]), p1 = m.GetVertex(tv[(k + 1) % 3]), p2 = m.GetVertex(tv[(k + 2) % 3]);
                    Vector3d u = p1 - p0, w = p2 - p0;
                    angle[tv[k]] += Math.Atan2(u.Cross(w).Length, u.Dot(w));
                }
            }
            defectOf = new double[maxV];
            foreach (int v in m.VertexIndices()) defectOf[v] = 2 * Math.PI - angle[v];
            ComputeIndices();
            return true;
        }

        /// <summary> the vertex indices from the lifted matchings PLift (call again after PLift changed) </summary>
        public void ComputeIndices()
        {
            DMesh3 m = Mesh; int maxV = m.MaxVertexID;
            IndexReal = new double[maxV]; Index = new int[maxV]; HMod = new int[maxV]; IndexResidual = new double[maxV];
            var sum = new double[maxV];
            foreach (int e in m.EdgeIndices()) { double turn = PLift[e] * (Math.PI / 2); sum[windU[e]] += turn; sum[windW[e]] -= turn; }
            IndexSum = 0; Cones = 0; MaxIndexResidual = 0; OverResidual = 0;
            foreach (int v in m.VertexIndices()) {
                HMod[v] = (((int)Math.Round(sum[v] / (Math.PI / 2)) % 4) + 4) % 4;
                double q = (sum[v] + defectOf[v]) / (Math.PI / 2);
                IndexReal[v] = q;
                // the unfolded turn around a vertex is only known up to whole turns (the frame angles wrap), so the index is a class mod 4: lifted to -1..2
                int k = (int)Math.Round(q); k = (((k + 1) % 4) + 4) % 4 - 1;
                IndexResidual[v] = Math.Abs(q - Math.Round(q));
                Index[v] = k;
                IndexSum += k; if (k != 0) ++Cones;
                if (IndexResidual[v] > MaxIndexResidual) MaxIndexResidual = IndexResidual[v];
                if (IndexResidual[v] > 1.0 / 16) ++OverResidual;
            }
        }

        /// <summary>
        /// S2: cancels opposite quarter cones (class +1 with class -1) closer than radius (measured along mesh edges): greedy by distance, ties by the
        /// ids of the two vertices; each cone is used once. A pair is cancelled by changing the matching by one quarter turn along the shortest edge path
        /// between the two vertices, which changes the holonomy at the two ends only. Returns the number of pairs.
        /// </summary>
        public int PairCones(double radius)
        {
            DMesh3 m = Mesh;
            if (!(radius > 0)) return 0;
            var plus = new List<int>(); var minus = new HashSet<int>();
            foreach (int v in m.VertexIndices()) { if (Index[v] == 1) plus.Add(v); else if (Index[v] == -1) minus.Add(v); }
            var cands = new List<(double d, int a, int b, List<int> path)>();
            foreach (int a in plus) {
                // Dijkstra over edges within the radius
                var dist = new Dictionary<int, double> { [a] = 0 }; var prev = new Dictionary<int, int>();
                var pq = new SortedSet<(double d, int v)> { (0, a) };
                while (pq.Count > 0) {
                    var cur = pq.Min; pq.Remove(cur);
                    if (cur.d > dist[cur.v]) continue;
                    if (minus.Contains(cur.v)) {
                        var path = new List<int> { cur.v }; int x = cur.v; while (x != a) { x = prev[x]; path.Add(x); } path.Reverse();
                        cands.Add((cur.d, a, cur.v, path));
                    }
                    foreach (int nb in m.VtxVerticesItr(cur.v)) {
                        double nd = cur.d + m.GetVertex(cur.v).Distance(m.GetVertex(nb));
                        if (nd > radius) continue;
                        if (!dist.TryGetValue(nb, out double od) || nd < od) { dist[nb] = nd; prev[nb] = cur.v; pq.Add((nd, nb)); }
                    }
                }
            }
            cands.Sort((x, y) => { int c = x.d.CompareTo(y.d); if (c != 0) return c; c = x.a.CompareTo(y.a); return c != 0 ? c : x.b.CompareTo(y.b); });
            var used = new HashSet<int>(); int pairs = 0;
            foreach (var c in cands) {
                if (used.Contains(c.a) || used.Contains(c.b)) continue;
                used.Add(c.a); used.Add(c.b); ++pairs;
                for (int i = 0; i + 1 < c.path.Count; ++i) {
                    int x = c.path[i], y = c.path[i + 1];
                    int e = m.FindEdge(x, y);
                    int sgn = windU[e] == x ? 1 : -1;       // the step x -> y runs along the winding direction (u to w) or against it
                    PLift[e] += -sgn;                        // s * d = -1 at every step: the start loses a quarter, the end gains one, the vertices between cancel
                    Match[e] = ((PLift[e] % 4) + 4) % 4;
                }
            }
            ComputeIndices();
            return pairs;
        }
    }
}
