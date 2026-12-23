using System;
using System.Collections.Generic;
using g3;

namespace FragmentAssembly
{
    /// <summary>
    /// Puts pieces together from their geometry alone: it gets one triangle mesh per piece and nothing else.
    /// </summary>
    sealed class Matcher
    {
        public static double MaxResidual = 0.045;   // mean outline distance / sqrt(face area)
        public static double RimWeight = 0.015;     // score bonus of a continuing outer surface
        public static double Margin = 0.008;        // a second fit within this score is as good: ambiguous
        public static double SupportWeight = 0.01;
        public static double SureResidual = 0.018;
        public static double SureRim = 0.25;
        public static double Penetration = 0.03;    // depth / mean piece size

        public sealed class Candidate
        {
            public Face A, B;
            public Rigid BtoA;          // piece of B into the piece of A
            public double Residual, Rim, Score;
        }

        public Rigid[] Pose;            // piece -> its cluster's frame
        public int[] Cluster;
        public List<(Candidate c, int support)> Accepted = new List<(Candidate, int)>();
        public int Ambiguous;           // faces left unused because two fits were as good
        public List<Face> AllFaces = new List<Face>();
        public List<Candidate> Candidates = new List<Candidate>();

        DMesh3[] pieces;
        DMeshAABBTree3[] trees;
        Vector3d[][] samples;
        double size;

        public Matcher(IReadOnlyList<DMesh3> input)
        {
            pieces = new DMesh3[input.Count];
            trees = new DMeshAABBTree3[input.Count];
            samples = new Vector3d[input.Count][];
            Pose = new Rigid[input.Count];
            Cluster = new int[input.Count];
            for (int i = 0; i < input.Count; ++i) {
                pieces[i] = input[i];
                trees[i] = new DMeshAABBTree3(input[i], true);
                var points = new List<Vector3d>();
                foreach (int v in input[i].VertexIndices()) points.Add(input[i].GetVertex(v));
                int stride = Math.Max(1, points.Count / 400);
                var chosen = new List<Vector3d>();
                for (int k = 0; k < points.Count; k += stride) chosen.Add(points[k]);
                samples[i] = chosen.ToArray();
                size += input[i].CachedBounds.DiagonalLength / input.Count;
                Pose[i] = Rigid.Identity;
                Cluster[i] = i;
                AllFaces.AddRange(Faces.Find(input[i], i));
            }
        }

        public void Compute()
        {
            for (int i = 0; i < AllFaces.Count; ++i)
                for (int j = i + 1; j < AllFaces.Count; ++j)
                    if (AllFaces[i].Piece != AllFaces[j].Piece)
                        Match(AllFaces[i], AllFaces[j]);
            Candidates.Sort((a, b) => a.Score.CompareTo(b.Score));
            Assemble();
        }

        void Match(Face a, Face b)
        {
            if (Math.Abs(a.Area - b.Area) > 0.3 * Math.Max(a.Area, b.Area))
                return;
            const int n = Face.Bins;
            double unit = Math.Sqrt(0.5 * (a.Area + b.Area));
            // face b is seen from the other side: its direction theta lies at (shift - theta) in face a
            var cost = new double[n];
            for (int s = 0; s < n; ++s) {
                double sum = 0;
                for (int i = 0; i < n; ++i)
                    sum += Math.Abs(a.Radius[i] - b.Radius[(s - i + 2 * n) % n]);
                cost[s] = sum / n / unit;
            }
            var minima = new List<int>();
            for (int s = 0; s < n; ++s)
                if (cost[s] <= cost[(s + n - 1) % n] && cost[s] < cost[(s + 1) % n] && cost[s] < 0.15)
                    minima.Add(s);
            minima.Sort((x, y) => cost[x].CompareTo(cost[y]));
            var found = new List<Candidate>();
            for (int m = 0; m < Math.Min(6, minima.Count); ++m) {
                // bin i is at (i + .5) / n * 2pi - pi, so theta_a = phi - theta_b with:
                double phi = (minima[m] + 1) * 2 * Math.PI / n - 2 * Math.PI;
                double c = Math.Cos(phi), s = Math.Sin(phi);
                Vector2d shift = Vector2d.Zero;
                double residual = Refine(a.Outline, b.Outline, ref c, ref s, ref shift) / unit;
                if (residual > MaxResidual)
                    continue;
                // b's U goes to (c, s) in a's (U, V), b's V to the mirror image (s, -c), b's N to -a.N
                Vector3d u = a.U * c + a.V * s, v = a.U * s - a.V * c;
                var motion = Rigid.Frames(b.U, b.V, b.N, u, v, -a.N, b.Center, a.Center + a.U * shift.x + a.V * shift.y);
                double rim = RimAgreement(a, b, motion);
                bool duplicate = false;
                foreach (var other in found)
                    duplicate |= Same(other.BtoA, motion, b.Piece);
                if (!duplicate)
                    found.Add(new Candidate { A = a, B = b, BtoA = motion, Residual = residual, Rim = rim, Score = residual - RimWeight * rim });
            }
            Candidates.AddRange(found);
        }

        // closest-point fit of b's outline (mirrored and turned) onto a's; returns the mean two-sided distance
        static double Refine(Vector2d[] a, Vector2d[] b, ref double c, ref double s, ref Vector2d shift)
        {
            var moved = new Vector2d[b.Length];
            double error = double.MaxValue;
            for (int it = 0; it < 12; ++it) {
                for (int i = 0; i < b.Length; ++i)
                    moved[i] = new Vector2d(c * b[i].x + s * b[i].y + shift.x, s * b[i].x - c * b[i].y + shift.y);
                var pairs = new List<(Vector2d from, Vector2d to)>(a.Length + b.Length);
                error = 0;
                for (int i = 0; i < b.Length; ++i) {
                    Vector2d q = Closest(a, moved[i]);
                    error += moved[i].Distance(q);
                    pairs.Add((b[i], q));
                }
                for (int i = 0; i < a.Length; ++i) {
                    int k = 0;
                    Vector2d q = Closest(moved, a[i], out k);
                    error += a[i].Distance(q);
                    pairs.Add((b[k], a[i]));
                }
                error /= pairs.Count;
                Vector2d mf = Vector2d.Zero, mt = Vector2d.Zero;
                foreach (var (from, to) in pairs) { mf += new Vector2d(from.x, -from.y); mt += to; }
                mf /= pairs.Count; mt /= pairs.Count;
                double dot = 0, cross = 0;
                foreach (var (from, to) in pairs) {
                    Vector2d f = new Vector2d(from.x, -from.y) - mf, t = to - mt;
                    dot += f.x * t.x + f.y * t.y;
                    cross += f.x * t.y - f.y * t.x;
                }
                double len = Math.Sqrt(dot * dot + cross * cross);
                if (len == 0) break;
                c = dot / len; s = cross / len;
                shift = mt - new Vector2d(c * mf.x - s * mf.y, s * mf.x + c * mf.y);
            }
            return error;
        }

        static Vector2d Closest(Vector2d[] loop, Vector2d p) => Closest(loop, p, out _);

        static Vector2d Closest(Vector2d[] loop, Vector2d p, out int index)
        {
            double best = double.MaxValue;
            Vector2d result = loop[0];
            index = 0;
            for (int i = 0; i < loop.Length; ++i) {
                Vector2d x = loop[i], d = loop[(i + 1) % loop.Length] - x;
                double len = d.LengthSquared;
                double t = len > 0 ? MathUtil.Clamp((p - x).Dot(d) / len, 0, 1) : 0;
                Vector2d q = x + d * t;
                double dist = p.DistanceSquared(q);
                if (dist < best) { best = dist; result = q; index = t < 0.5 ? i : (i + 1) % loop.Length; }
            }
            return result;
        }

        // share of the outline where the surface beyond it continues from one piece into the other
        static double RimAgreement(Face a, Face b, in Rigid motion)
        {
            int agree = 0;
            for (int i = 0; i < Face.Bins; ++i) {
                Vector3d rb = b.Rim[i];
                if (rb == Vector3d.Zero) continue;
                double angle = (i + 0.5) / Face.Bins * 2 * Math.PI - Math.PI;
                Vector3d at = motion.Map(b.Center + (b.U * Math.Cos(angle) + b.V * Math.Sin(angle)) * b.Radius[i]) - a.Center;
                int k = (int)((Math.Atan2(at.Dot(a.V), at.Dot(a.U)) + Math.PI) / (2 * Math.PI) * Face.Bins) % Face.Bins;
                Vector3d ra = a.Rim[k];
                if (ra == Vector3d.Zero) continue;
                Vector3d na = a.U * ra.x + a.V * ra.y + a.N * ra.z;
                Vector3d nb = motion.Turn(b.U * rb.x + b.V * rb.y + b.N * rb.z);
                if (na.Dot(nb) > 0.9) ++agree;
            }
            return (double)agree / Face.Bins;
        }

        bool Same(in Rigid x, in Rigid y, int piece)
        {
            var box = pieces[piece].CachedBounds;
            for (int k = 0; k < 8; ++k)
                if (x.Map(box.Corner(k)).Distance(y.Map(box.Corner(k))) > 0.06 * size)
                    return false;
            return true;
        }

        // the motion of B's whole cluster into A's cluster
        Rigid Join(Candidate c) => Pose[c.A.Piece].After(c.BtoA).After(Pose[c.B.Piece].Inverse());

        bool Overlaps(int ca, int cb, in Rigid move)
        {
            for (int i = 0; i < pieces.Length; ++i) {
                if (Cluster[i] != ca) continue;
                for (int j = 0; j < pieces.Length; ++j) {
                    if (Cluster[j] != cb) continue;
                    Rigid jInI = Pose[i].Inverse().After(move).After(Pose[j]);
                    if (Deep(i, j, jInI) || Deep(j, i, jInI.Inverse()))
                        return true;
                }
            }
            return false;
        }

        // more than 2% of j's points lie deeper than the limit inside i
        bool Deep(int i, int j, in Rigid jInI)
        {
            double limit = Penetration * size;
            var box = pieces[i].CachedBounds;
            int deep = 0, allowed = samples[j].Length / 50;
            foreach (var p in samples[j]) {
                Vector3d q = jInI.Map(p);
                if (!box.Contains(q) || !trees[i].IsInside(q)) continue;
                trees[i].FindNearestTriangle(q, out double d2);
                if (d2 > limit * limit && ++deep > allowed)
                    return true;
            }
            return false;
        }

        void Assemble()
        {
            var used = new HashSet<Face>();
            var overlapping = new Dictionary<(Candidate, int, int), bool>();
            var ambiguous = new HashSet<Face>();
            var size_of = new int[pieces.Length];
            for (int i = 0; i < pieces.Length; ++i) size_of[i] = 1;
            bool Fits(Candidate c)
            {
                if (used.Contains(c.A) || used.Contains(c.B)) return false;
                int ca = Cluster[c.A.Piece], cb = Cluster[c.B.Piece];
                if (ca == cb) return false;
                var key = (c, size_of[ca], size_of[cb]);
                if (!overlapping.TryGetValue(key, out bool o))
                    overlapping[key] = o = Overlaps(ca, cb, Join(c));
                return !o;
            }

            bool changed = true;
            while (changed) {
                changed = false;
                ambiguous.Clear();
                // best first, where each further pair of faces that the join would also bring together counts
                var ranked = new List<(double score, int support, Candidate c)>();
                foreach (var c in Candidates)
                    if (Fits(c)) {
                        int support = Support(c, used);
                        ranked.Add((c.Score - SupportWeight * support, support, c));
                    }
                ranked.Sort((a, b) => a.score.CompareTo(b.score));
                foreach (var (score, support, c) in ranked) {
                    // one face alone is weak evidence: without a closed loop it must be a very close fit or continue the surface
                    if (support == 0 && c.Residual > SureResidual && c.Rim < SureRim) continue;
                    bool doubt = false;
                    foreach (var (other, _, d) in ranked) {
                        if (other > score + Margin) break;
                        if (d == c) continue;
                        bool shares = d.A == c.A || d.B == c.A || d.A == c.B || d.B == c.B;
                        if (!shares) continue;
                        bool samePlace = (d.A == c.A && d.B.Piece == c.B.Piece || d.B == c.B && d.A.Piece == c.A.Piece)
                            && Same(c.BtoA, d.BtoA, c.B.Piece);
                        if (!samePlace) { doubt = true; break; }
                    }
                    if (doubt) { ambiguous.Add(c.A); ambiguous.Add(c.B); continue; }
                    Accepted.Add((c, support));
                    Merge(c, size_of, used);
                    changed = true;
                    break;
                }
            }
            ambiguous.ExceptWith(used);
            Ambiguous = ambiguous.Count;
        }

        static bool Touch(Face f, Face g, in Rigid gInF) =>
            f.N.Dot(gInF.Turn(g.N)) < -0.95 && f.Center.Distance(gInF.Map(g.Center)) < 0.15 * Math.Sqrt(f.Area)
            && Math.Abs(f.Area - g.Area) < 0.3 * Math.Max(f.Area, g.Area);

        int Support(Candidate c, HashSet<Face> used)
        {
            int ca = Cluster[c.A.Piece], cb = Cluster[c.B.Piece], count = 0;
            Rigid move = Join(c);
            foreach (var f in AllFaces) {
                if (f == c.A || Cluster[f.Piece] != ca || used.Contains(f)) continue;
                foreach (var g in AllFaces) {
                    if (g == c.B || Cluster[g.Piece] != cb || used.Contains(g)) continue;
                    if (Touch(f, g, Pose[f.Piece].Inverse().After(move).After(Pose[g.Piece]))) { ++count; break; }
                }
            }
            return count;
        }

        void Merge(Candidate c, int[] size_of, HashSet<Face> used)
        {
            int ca = Cluster[c.A.Piece], cb = Cluster[c.B.Piece];
            Rigid move = Join(c);
            for (int j = 0; j < pieces.Length; ++j)
                if (Cluster[j] == cb) { Pose[j] = move.After(Pose[j]); Cluster[j] = ca; }
            size_of[ca] += size_of[cb];
            // faces that now lie on each other are taken
            used.Add(c.A);
            used.Add(c.B);
            foreach (var f in AllFaces) {
                if (Cluster[f.Piece] != ca || used.Contains(f)) continue;
                foreach (var g in AllFaces) {
                    if (g.Piece == f.Piece || Cluster[g.Piece] != ca || used.Contains(g)) continue;
                    if (Pose[f.Piece].Turn(f.N).Dot(Pose[g.Piece].Turn(g.N)) < -0.95
                        && Pose[f.Piece].Map(f.Center).Distance(Pose[g.Piece].Map(g.Center)) < 0.15 * Math.Sqrt(f.Area)) {
                        used.Add(f);
                        used.Add(g);
                        break;
                    }
                }
            }
        }
    }
}
