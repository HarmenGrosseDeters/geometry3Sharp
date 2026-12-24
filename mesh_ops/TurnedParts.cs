using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// Closed parts of a file that are inside out while the file as a whole is not (#3729, web pair 408: a small mirrored copy of a foot under a body). Alone in space such a part has the
        /// winding number -1, so a boolean loses it, and where it reaches into another part it takes a dent out of that one. A wall of a hollow space runs the same way, but has the solid around
        /// it: the winding number in it is 0. So points inside the part decide: it is turned if most of them have a negative winding number in the whole file. A part with another part in
        /// it is not turned, because the two belong together (a solid with its hollow space, both turned), unless that one is a closed solid that is inside out too. And a part that would cancel
        /// one that stays as it is, where the two overlap, stays too: both are solid as they are there (winding number -2)
        /// </summary>
        internal static class TurnedParts
        {
            /// <summary> the points taken in a part, each under a random point of its surface </summary>
            internal const int Samples = 64;
            /// <summary> a part with less volume than this share of its area to the power of 1.5 is flat: there is nothing to turn </summary>
            const double Flat = 1e-9;

            /// <summary> the triangles of the parts to turn (each part one list), null if there are none; volume: what they enclose </summary>
            public static List<List<int>> Find(DMesh3 mesh, out double volume)
            {
                volume = 0;
                int[] vid = ResultCheck.Weld(mesh);
                List<List<int>> parts = ResultCheck.Parts(mesh, vid);
                if (parts.Count < 2)
                    return null;
                var volumes = new double[parts.Count];
                var boxes = new AxisAlignedBox3d[parts.Count];
                double all = 0;
                bool any = false;
                for (int k = 0; k < parts.Count; ++k) {
                    boxes[k] = AxisAlignedBox3d.Empty;
                    foreach (int t in parts[k])
                        boxes[k].Contain(mesh.GetTriBounds(t));
                    volumes[k] = VolumeOf(mesh, parts[k]);
                    all += volumes[k];
                    any |= volumes[k] < 0;
                }
                // (a file that is inside out as a whole is turned as a whole, by the repair)
                if (any == false || !(all > 0))
                    return null;
                var turn = new List<int>();
                var overlaps = new List<List<Vector3d>>();
                ResultCheck.WindingNumber file = null;
                for (int k = 0; k < parts.Count; ++k) {
                    if (!(volumes[k] < 0) || IsFlat(mesh, parts[k], -volumes[k]) || !IsClosed(mesh, vid, parts[k]) || HoldsAnother(mesh, vid, parts, volumes, boxes, k))
                        continue;
                    file = file ?? new ResultCheck.WindingNumber(new DMesh3(mesh));
                    var overlap = new List<Vector3d>();
                    if (MostlyNegative(mesh, parts[k], file, overlap) == false)
                        continue;
                    turn.Add(k);
                    overlaps.Add(overlap);
                }
                // (a part that stays can be the reason for the next one to stay)
                while (overlaps.Exists(o => o.Count > 0)) {
                    var after = new ResultCheck.WindingNumber(Turned(mesh, turn.ConvertAll(k => parts[k])));
                    bool stays = false;
                    for (int i = turn.Count - 1; i >= 0; --i)
                        if (overlaps[i].Exists(p => Math.Abs(after.At(p)) < 0.5)) {
                            turn.RemoveAt(i);
                            overlaps.RemoveAt(i);
                            stays = true;
                        }
                    if (stays == false)
                        break;
                }
                foreach (int k in turn)
                    volume -= volumes[k];
                return turn.Count == 0 ? null : turn.ConvertAll(k => parts[k]);
            }

            /// <summary> a copy of the mesh with these parts turned; every triangle keeps its id </summary>
            public static DMesh3 Turned(DMesh3 mesh, List<List<int>> parts)
            {
                var m = new DMesh3(mesh);
                foreach (List<int> part in parts)
                    foreach (int t in part)
                        m.ReverseTriOrientation(t);
                return m;
            }

            static bool IsFlat(DMesh3 m, List<int> part, double volume)
            {
                double area = 0;
                foreach (int t in part)
                    area += m.GetTriArea(t);
                return volume <= Flat * area * Math.Sqrt(area);
            }

            // (over the mean of the corners, so that the volume of an open part does not depend on how the file is turned)
            static double VolumeOf(DMesh3 m, List<int> part)
            {
                double v = 0;
                Vector3d c = Vector3d.Zero;
                foreach (int t in part)
                    c += m.GetTriCentroid(t) / part.Count;
                foreach (int t in part) {
                    Index3i i = m.GetTriangle(t);
                    v += (m.GetVertex(i.a) - c).Dot((m.GetVertex(i.b) - c).Cross(m.GetVertex(i.c) - c)) / 6;
                }
                return v;
            }

            // every edge, by position, is run through as often one way as the other
            static bool IsClosed(DMesh3 m, int[] vid, List<int> part)
            {
                var net = new Dictionary<Index2i, int>();
                foreach (int t in part) {
                    Index3i i = m.GetTriangle(t);
                    for (int e = 0; e < 3; ++e) {
                        int a = vid[i[e]], b = vid[i[(e + 1) % 3]];
                        if (a == b)
                            continue;
                        var key = new Index2i(Math.Min(a, b), Math.Max(a, b));
                        net.TryGetValue(key, out int n);
                        net[key] = n + (a < b ? 1 : -1);
                    }
                }
                foreach (int n in net.Values)
                    if (n != 0)
                        return false;
                return true;
            }

            // whether another part lies in part k, other than a closed one that is inside out itself
            static bool HoldsAnother(DMesh3 m, int[] vid, List<List<int>> parts, double[] volumes, AxisAlignedBox3d[] boxes, int k)
            {
                for (int j = 0; j < parts.Count; ++j)
                    if (j != k && boxes[k].Contains(boxes[j]) && Math.Abs(WindingOf(m, parts[k], m.GetVertex(m.GetTriangle(parts[j][0]).a))) > 0.5
                        && !(volumes[j] < 0 && IsClosed(m, vid, parts[j])))
                        return true;
                return false;
            }

            // (overlap: gets the points where another part that is inside out is there too)
            static bool MostlyNegative(DMesh3 m, List<int> part, ResultCheck.WindingNumber file, List<Vector3d> overlap)
            {
                var rng = new Random(31337);
                int inside = 0, negative = 0;
                for (int i = 0; i < Samples; ++i) {
                    Vector3d p = HalfWayThrough(m, part, rng);
                    if (Math.Abs(WindingOf(m, part, p)) < 0.5)
                        continue;
                    inside++;
                    double w = file.At(p, true);
                    if (w < -0.5)
                        negative++;
                    if (w < -1.5)
                        overlap.Add(p);
                }
                return 2 * negative > inside;
            }

            // from a point of the surface against the way out, half way to the next triangle, so that a wall of any thickness gets points (the part is inside out, so the normals point inward)
            static Vector3d HalfWayThrough(DMesh3 m, List<int> part, Random rng)
            {
                int from = part[rng.Next(part.Count)];
                Index3i i = m.GetTriangle(from);
                double a = rng.NextDouble(), b = rng.NextDouble();
                if (a + b > 1) {
                    a = 1 - a;
                    b = 1 - b;
                }
                Vector3d p = m.GetVertex(i.a) * (1 - a - b) + m.GetVertex(i.b) * a + m.GetVertex(i.c) * b;
                var ray = new Ray3d(p, m.GetTriNormal(from));
                double nearest = double.MaxValue;
                foreach (int t in part) {
                    Index3i j = m.GetTriangle(t);
                    Vector3d u = m.GetVertex(j.a), v = m.GetVertex(j.b), w = m.GetVertex(j.c);
                    if (t != from && IntrRay3Triangle3.Intersects(ref ray, ref u, ref v, ref w, out double d) && d > 0 && d < nearest)
                        nearest = d;
                }
                return nearest < double.MaxValue ? ray.PointAt(0.5 * nearest) : p;
            }

            static double WindingOf(DMesh3 m, List<int> part, Vector3d p)
            {
                double w = 0;
                foreach (int t in part) {
                    Index3i i = m.GetTriangle(t);
                    w += MathUtil.TriSolidAngle(m.GetVertex(i.a), m.GetVertex(i.b), m.GetVertex(i.c), ref p);
                }
                return w / (4 * Math.PI);
            }
        }
    }
}
