using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    public static partial class GuardedRemesh
    {
        /// <summary> a closed part that keeps less than this share of its volume counts as collapsed </summary>
        const double MinPartVolumeShare = 0.5;

        /// <summary> finer runs for collapsed parts, at most </summary>
        const int MaxPartRounds = 3;

        /// <summary> a collapsed part gets no edge length that gives it more triangles than this, or than MaxPartGrowth times those it has in the input </summary>
        const int MinPartTriangles = 200, MaxPartGrowth = 4;

        /// <summary>
        /// As Run with a work budget and a report. With <paramref name="redoCollapsedParts"/> every closed connected part of the input is checked in the
        /// result: a part that is lost, inside out or keeps less than half its volume (typically one smaller than the target edge length) is given a finer
        /// target edge length (half the previous one, and at most 3 volume / area of the part, halved again in each further round, but not so fine that the
        /// part would get more than about four times its triangles of the input, or 200 if that is more), and the whole procedure is run again, up to three
        /// times. A finer result replaces the one before only if all its collapsed parts are collapsed in that one too and at least one is not any more, it
        /// has no defect that neither the input nor the first result has and no self-intersection within a part or between two parts where that one has none, and does not lie more than one edge length
        /// farther from the input. The guarded reruns of the finer runs share one more <paramref name="maxRerunWork"/>. No finer run starts, and
        /// none is taken, once the Progress that <paramref name="make"/> set is cancelled. <paramref name="run"/> must not renumber the vertices.
        /// The finer runs also move other parts a little, and they cost time and triangles. Without the option this is Run.
        /// </summary>
        public static GuardedRemeshStatus Run(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles, long maxRerunWork,
            bool redoCollapsedParts, out long rerunWork, out GuardedRemeshReport report)
        {
            if (!redoCollapsedParts)
                return Run(mesh, make, run, maxRerunTriangles, maxRerunWork, out rerunWork, out report);
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (make == null) throw new ArgumentNullException(nameof(make));
            DMesh3 original = new DMesh3(mesh);
            var parts = new ClosedParts(original);
            var limit = new double[parts.Count];
            for (int i = 0; i < limit.Length; ++i)
                limit[i] = double.PositiveInfinity;
            ProgressCancel progress = null;     // (the one of make: the guarded reruns replace it by their budget)
            Remesher tracked(DMesh3 m) {
                Remesher r = make(m);
                progress = r.Progress;
                parts.Track(r, limit);
                return r;
            }
            GuardedRemeshStatus status = run_kept(mesh, tracked, run, maxRerunTriangles, maxRerunWork, out rerunWork, out Remesher kept, out bool floor);
            List<int> collapsed = parts.Collapsed(mesh, kept.PartOfVertex);
            int rounds = 0;
            if (collapsed.Count > 0) {
                double target = kept.MaxEdgeLength / 1.33;      // (read after run: run may be what sets it)
                MeshRobustRepair.Defects allowed = MeshRobustRepair.FindDefects(original, false) | MeshRobustRepair.FindDefects(mesh, false);
                HashSet<Index2i> crossings = parts.Crossings(mesh, kept.PartOfVertex);
                long used = 0;
                for (int round = 0; round < MaxPartRounds && collapsed.Count > 0; ++round) {
                    if ((progress != null && progress.Cancelled()) || (maxRerunWork > 0 && used >= maxRerunWork))
                        break;
                    bool finer = false;
                    foreach (int i in collapsed) {
                        double before = Math.Min(limit[i], target);
                        double next_limit = Math.Max(Math.Min(0.5 * before, parts.Radius(i) / (1 << round)), parts.FinestEdgeLength(i));
                        if (next_limit < before) {
                            limit[i] = next_limit;
                            finer = true;
                        }
                    }
                    if (finer == false)
                        break;
                    DMesh3 next = new DMesh3(original);
                    GuardedRemeshStatus nextStatus = run_kept(next, tracked, run, maxRerunTriangles, maxRerunWork > 0 ? maxRerunWork - used : maxRerunWork,
                        out long nextWork, out Remesher nextKept, out bool nextFloor);
                    used += nextWork;
                    if (progress != null && progress.Cancelled())
                        break;
                    List<int> still = parts.Collapsed(next, nextKept.PartOfVertex);
                    if (still.Count >= collapsed.Count || still.Exists(i => collapsed.Contains(i) == false))
                        continue;
                    HashSet<Index2i> nextCrossings = parts.Crossings(next, nextKept.PartOfVertex);
                    if (nextCrossings.IsSubsetOf(crossings) == false || no_worse(next, mesh, original, allowed, 1.33 * target) == false)
                        continue;
                    mesh.Copy(next);
                    status = nextStatus;
                    rerunWork = nextWork;
                    kept = nextKept;
                    floor = nextFloor;
                    collapsed = still;
                    crossings = nextCrossings;
                    rounds++;
                }
            }
            report = new GuardedRemeshReport {
                SelfIntersectionsRejected = kept.SelfIntersectionsRejected,
                InvertingPassesRejected = kept.InvertingPassesRejected,
                AreaFloorUsed = floor,
                CollapsedParts = collapsed.Count,
                PartRedoRounds = rounds
            };
            return status;
        }

        // the closed connected parts of the input with a volume
        sealed class ClosedParts
        {
            readonly DMesh3 input;
            readonly int[] partOfVertex, partOfTriangle;
            readonly List<double> volume = new List<double>(), radius = new List<double>(), finest = new List<double>();

            public ClosedParts(DMesh3 input)
            {
                this.input = input;
                partOfTriangle = new int[input.MaxTriangleID];
                partOfVertex = new int[input.MaxVertexID];
                const int None = -1, Several = -2;
                for (int i = 0; i < partOfTriangle.Length; ++i)
                    partOfTriangle[i] = None;
                for (int i = 0; i < partOfVertex.Length; ++i)
                    partOfVertex[i] = None;
                var components = new MeshConnectedComponents(input);
                components.FindConnectedT();
                foreach (MeshConnectedComponents.Component c in components.Components) {
                    int part = volume.Count;
                    Vector2d va = MeshMeasurements.VolumeArea(input, c.Indices, input.GetVertex);
                    if (!(closed(input, c.Indices) && Math.Abs(va.x) > 0 && va.y > 0))
                        part = Several;
                    foreach (int t in c.Indices) {
                        if (part >= 0)
                            partOfTriangle[t] = part;
                        Index3i v = input.GetTriangle(t);
                        for (int k = 0; k < 3; ++k)
                            partOfVertex[v[k]] = partOfVertex[v[k]] == None || partOfVertex[v[k]] == part ? part : Several;
                    }
                    if (part < 0)
                        continue;
                    volume.Add(va.x);
                    radius.Add(3 * Math.Abs(va.x) / va.y);
                    // (an equilateral triangle of edge length e has the area sqrt(3) / 4 e^2)
                    finest.Add(Math.Sqrt(4 / Math.Sqrt(3) * va.y / Math.Max(MinPartTriangles, (double)MaxPartGrowth * c.Indices.Length)));
                }
                for (int i = 0; i < partOfVertex.Length; ++i)
                    partOfVertex[i] = Math.Max(partOfVertex[i], None);
            }

            public int Count => volume.Count;
            public double Radius(int i) => radius[i];
            public double FinestEdgeLength(int i) => finest[i];

            static bool closed(DMesh3 mesh, int[] triangles)
            {
                foreach (int t in triangles) {
                    Index3i edges = mesh.GetTriEdges(t);
                    if (mesh.IsBoundaryEdge(edges.a) || mesh.IsBoundaryEdge(edges.b) || mesh.IsBoundaryEdge(edges.c))
                        return false;
                }
                return true;
            }

            // the parts whose share of the volume in result is below MinPartVolumeShare (a component of the result belongs to the part that most of its
            // vertices come from; by origin and not by place, since the walls of a thin shell are nearer to each other than to the input; lost: 0,
            // inside out: negative)
            public List<int> Collapsed(DMesh3 result, int[] partOfVertexNow)
            {
                var bad = new List<int>();
                if (Count == 0)
                    return bad;
                var kept = new double[Count];
                var components = new MeshConnectedComponents(result);
                components.FindConnectedT();
                var votes = new Dictionary<int, int>();
                foreach (MeshConnectedComponents.Component c in components.Components) {
                    votes.Clear();
                    foreach (int t in c.Indices) {
                        Index3i v = result.GetTriangle(t);
                        for (int k = 0; k < 3; ++k) {
                            int p = v[k] < partOfVertexNow.Length ? partOfVertexNow[v[k]] : -1;
                            if (p < 0) continue;
                            votes.TryGetValue(p, out int n);
                            votes[p] = n + 1;
                        }
                    }
                    int part = -1, most = 0;
                    foreach (KeyValuePair<int, int> v in votes)
                        if (v.Value > most || v.Value == most && v.Key < part) { part = v.Key; most = v.Value; }
                    if (part >= 0)
                        kept[part] += MeshMeasurements.VolumeArea(result, c.Indices, result.GetVertex).x;
                }
                for (int i = 0; i < Count; ++i)
                    if (!(kept[i] / volume[i] >= MinPartVolumeShare))
                        bad.Add(i);
                return bad;
            }

            // the pairs of parts (-1: a part that is not closed) whose triangles cross, i i for a part that crosses itself. (Not the number of triangle pairs:
            // it changes with every other triangulation of the same two parts)
            public HashSet<Index2i> Crossings(DMesh3 result, int[] partOfVertexNow)
            {
                int part_of(int t) {
                    Index3i v = result.GetTriangle(t);
                    int part = -1;
                    for (int k = 0; k < 3; ++k)
                        part = Math.Max(part, v[k] < partOfVertexNow.Length ? partOfVertexNow[v[k]] : -1);
                    return part;
                }
                var crossing = new HashSet<Index2i>();
                foreach (Index2i pair in MeshRepairMetrics.SelfIntersectionPairs(result)) {
                    int a = part_of(pair.a), b = part_of(pair.b);
                    crossing.Add(new Index2i(Math.Min(a, b), Math.Max(a, b)));
                }
                return crossing;
            }

            // r remembers the part of each vertex and keeps to the edge lengths of the parts
            public void Track(Remesher r, double[] limit)
            {
                r.PartOfVertex = (int[])partOfVertex.Clone();
                if (Array.TrueForAll(limit, double.IsPositiveInfinity))
                    return;
                var cap = (double[])limit.Clone();
                r.PartEdgeLength = cap;
                if (!(r is RemesherPro))
                    return;
                // RemesherPro also asks the field, by position, which edges it has to look at: the parts by the nearest input triangle are good enough for that
                Func<Vector3d, double> own = r.TargetEdgeLengthF;
                var tree = new DMeshAABBTree3(input, true);
                r.TargetEdgeLengthF = p => {
                    double t = own != null ? own(p) : double.PositiveInfinity;
                    int part = partOfTriangle[tree.FindNearestTriangle(p)];
                    if (part < 0 || double.IsPositiveInfinity(cap[part]))
                        return t;
                    return t > 0 && t < cap[part] ? t : cap[part];
                };
            }
        }
    }
}
