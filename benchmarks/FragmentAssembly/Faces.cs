using System;
using System.Collections.Generic;
using g3;

namespace FragmentAssembly
{
    /// <summary>A nearly flat patch of a piece: a candidate break face.</summary>
    sealed class Face
    {
        public const int Bins = 144;
        public int Piece;
        public Vector3d Center, N, U, V;
        public double Area, Perimeter;
        public double[] Radius = new double[Bins];      // outline around the center
        public Vector3d[] Rim = new Vector3d[Bins];     // surface normal beyond the outline, in (U, V, N)
        public Vector2d[] Outline;                      // points along the boundary, in (U, V)
    }

    static class Faces
    {
        public static int DenoiseRounds = 3;
        public static double DepthFrom = 0.05, DepthTo = 0.16, GrowCos = 0.95;

        // Taubin smoothing: takes the noise out without shrinking
        static DMesh3 Denoise(DMesh3 input, int rounds)
        {
            var mesh = new DMesh3(input);
            var next = new Vector3d[mesh.MaxVertexID];
            for (int it = 0; it < 2 * rounds; ++it) {
                double step = (it & 1) == 0 ? 0.6 : -0.63;
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d sum = Vector3d.Zero;
                    int count = 0;
                    foreach (int o in mesh.VtxVerticesItr(v)) { sum += mesh.GetVertex(o); ++count; }
                    next[v] = mesh.GetVertex(v) + (sum / count - mesh.GetVertex(v)) * step;
                }
                foreach (int v in mesh.VertexIndices())
                    mesh.SetVertex(v, next[v]);
            }
            return mesh;
        }

        public static List<Face> Find(DMesh3 input, int piece)
        {
            DMesh3 mesh = Denoise(input, DenoiseRounds);
            int n = mesh.MaxTriangleID;
            var area = new double[n];
            var raw = new Vector3d[n];
            var mid = new Vector3d[n];
            double total = 0;
            foreach (int t in mesh.TriangleIndices()) {
                mesh.GetTriInfo(t, out raw[t], out area[t], out mid[t]);
                total += area[t];
            }
            var smooth = (Vector3d[])raw.Clone();
            for (int it = 0; it < 3; ++it) {
                var next = (Vector3d[])smooth.Clone();
                foreach (int t in mesh.TriangleIndices()) {
                    Vector3d sum = smooth[t] * area[t];
                    Index3i nb = mesh.GetTriNeighbourTris(t);
                    for (int k = 0; k < 3; ++k)
                        if (nb[k] >= 0 && smooth[nb[k]].Dot(smooth[t]) > 0.8)
                            sum += smooth[nb[k]] * area[nb[k]];
                    next[t] = sum.Normalized;
                }
                smooth = next;
            }

            double size = mesh.CachedBounds.DiagonalLength;
            var deviations = new List<double>();
            foreach (int v in mesh.VertexIndices()) {
                Vector3d sum = Vector3d.Zero;
                int count = 0;
                foreach (int o in mesh.VtxVerticesItr(v)) { sum += mesh.GetVertex(o); ++count; }
                deviations.Add(Math.Abs((mesh.GetVertex(v) - sum / count).Dot(MeshNormals.QuickCompute(mesh, v))));
            }
            deviations.Sort();
            double tolerance = Math.Max(0.006 * size, 4 * deviations[deviations.Count / 2]);

            // flattest triangles first
            var seeds = new List<(double bend, int t)>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i nb = mesh.GetTriNeighbourTris(t);
                double bend = 0;
                for (int k = 0; k < 3; ++k)
                    bend += nb[k] < 0 ? 2 : 1 - smooth[t].Dot(smooth[nb[k]]);
                seeds.Add((bend, t));
            }
            seeds.Sort((a, b) => a.bend != b.bend ? a.bend.CompareTo(b.bend) : a.t.CompareTo(b.t));

            var used = new bool[n];
            var faces = new List<Face>();
            foreach (var (_, seed) in seeds) {
                if (used[seed])
                    continue;
                var region = new List<int> { seed };
                used[seed] = true;
                Vector3d normal = smooth[seed], center = mid[seed], nsum = smooth[seed] * area[seed], csum = mid[seed] * area[seed];
                double a = area[seed];
                for (int head = 0; head < region.Count; ++head) {
                    Index3i nb = mesh.GetTriNeighbourTris(region[head]);
                    for (int k = 0; k < 3; ++k) {
                        int o = nb[k];
                        if (o < 0 || used[o] || smooth[o].Dot(normal) < GrowCos || Math.Abs((mid[o] - center).Dot(normal)) > tolerance)
                            continue;
                        used[o] = true;
                        region.Add(o);
                        nsum += smooth[o] * area[o];
                        csum += mid[o] * area[o];
                        a += area[o];
                        normal = nsum.Normalized;
                        center = csum / a;
                    }
                }
                if (a >= 0.02 * total)
                    faces.Add(Describe(mesh, piece, region, smooth, area, mid));
                else if (region.Count > 1)
                    for (int i = 1; i < region.Count; ++i)
                        used[region[i]] = false;
            }
            return faces;
        }

        static Face Describe(DMesh3 mesh, int piece, List<int> region, Vector3d[] smooth, double[] area, Vector3d[] mid)
        {
            var face = new Face { Piece = piece };
            var inside = new HashSet<int>(region);
            Vector3d nsum = Vector3d.Zero, csum = Vector3d.Zero;
            foreach (int t in region) {
                nsum += mesh.GetTriNormal(t) * area[t];
                csum += mid[t] * area[t];
                face.Area += area[t];
            }
            face.N = nsum.Normalized;
            face.Center = csum / face.Area;
            Vector3d.MakePerpVectors(ref face.N, out face.U, out face.V);
            if (face.U.Cross(face.V).Dot(face.N) < 0)
                (face.U, face.V) = (face.V, face.U);

            var outline = new List<Vector2d>();
            double step = Math.Sqrt(face.Area) / 40;
            foreach (int t in region) {
                Index3i nb = mesh.GetTriNeighbourTris(t);
                Index3i tri = mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    if (nb[k] >= 0 && inside.Contains(nb[k]))
                        continue;
                    Vector3d p = mesh.GetVertex(tri[k]) - face.Center, q = mesh.GetVertex(tri[(k + 1) % 3]) - face.Center;
                    double len = p.Distance(q);
                    face.Perimeter += len;
                    int parts = Math.Max(1, (int)(len / step));
                    for (int i = 0; i < parts; ++i) {
                        Vector3d x = p + (q - p) * ((i + 0.5) / parts);
                        outline.Add(new Vector2d(x.Dot(face.U), x.Dot(face.V)));
                    }
                }
            }
            // the outer outline only: the largest radius per direction (holes and ragged ends inside are dropped)
            foreach (var p in outline) {
                int bin = (int)((Math.Atan2(p.y, p.x) + Math.PI) / (2 * Math.PI) * Face.Bins) % Face.Bins;
                double r = p.Length;
                if (r > face.Radius[bin]) face.Radius[bin] = r;
            }
            for (int i = 0; i < Face.Bins; ++i) {
                if (face.Radius[i] > 0) continue;
                int lo = 1, hi = 1;
                while (lo < Face.Bins && face.Radius[(i - lo + Face.Bins) % Face.Bins] == 0) ++lo;
                while (hi < Face.Bins && face.Radius[(i + hi) % Face.Bins] == 0) ++hi;
                double a = face.Radius[(i - lo + Face.Bins) % Face.Bins], b = face.Radius[(i + hi) % Face.Bins];
                face.Radius[i] = a + (b - a) * lo / (lo + hi);
            }
            // Where wear rounded the edge, the two sides lose different amounts (it depends on the angle there). So take the
            // edge where the surface behind it, extended, meets the face's plane.
            double unit = Math.Sqrt(face.Area);
            var around = new List<int>();
            foreach (int t in mesh.TriangleIndices())
                if (!inside.Contains(t))
                    around.Add(t);
            var sharp = new double[Face.Bins];
            var points = new Vector2d[Face.Bins];
            for (int i = 0; i < Face.Bins; ++i) {
                double angle = (i + 0.5) / Face.Bins * 2 * Math.PI - Math.PI;
                Vector3d dir = face.U * Math.Cos(angle) + face.V * Math.Sin(angle);
                Vector3d at = face.Center + dir * face.Radius[i];
                Vector3d nsum2 = Vector3d.Zero, qsum = Vector3d.Zero;
                double weight = 0;
                foreach (int t in around) {
                    Vector3d d = mid[t] - at;
                    double depth = -(mid[t] - face.Center).Dot(face.N);
                    if (d.LengthSquared < 0.04 * unit * unit && depth > DepthFrom * unit && depth < DepthTo * unit
                        && smooth[t].Dot(face.N) < 0.85) {
                        nsum2 += smooth[t] * area[t];
                        qsum += mid[t] * area[t];
                        weight += area[t];
                    }
                }
                sharp[i] = face.Radius[i];
                if (weight > 0) {
                    Vector3d m = nsum2.Normalized, q = qsum / weight;
                    double along = m.Dot(dir);
                    if (along > 0.25) {
                        double r = m.Dot(q - face.Center) / along;
                        if (Math.Abs(r - face.Radius[i]) < 0.15 * unit)
                            sharp[i] = r;
                    }
                    face.Rim[i] = new Vector3d(m.Dot(face.U), m.Dot(face.V), m.Dot(face.N));
                }
            }
            // median of 5 against stray directions
            var window = new double[5];
            for (int i = 0; i < Face.Bins; ++i) {
                for (int k = 0; k < 5; ++k)
                    window[k] = sharp[(i + k - 2 + Face.Bins) % Face.Bins];
                Array.Sort(window);
                face.Radius[i] = window[2];
                double angle = (i + 0.5) / Face.Bins * 2 * Math.PI - Math.PI;
                points[i] = new Vector2d(Math.Cos(angle), Math.Sin(angle)) * face.Radius[i];
            }
            face.Outline = points;
            face.Area = 0;
            for (int i = 0; i < Face.Bins; ++i)
                face.Area += 0.5 * face.Radius[i] * face.Radius[i] * (2 * Math.PI / Face.Bins);

            return face;
        }
    }
}
