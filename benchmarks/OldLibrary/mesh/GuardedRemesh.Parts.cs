using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    public static partial class GuardedRemesh
    {
        /// <summary> a closed part that keeps less than this share of its volume counts as collapsed </summary>
        const double MinPartVolumeShare = 0.5;

        /// <summary> a part with less than this share of its volume left is lost even if it crosses itself in the input: a crossing counts some volume twice, not twenty times </summary>
        const double MinMeasuredShare = 0.05;

        /// <summary> finer runs for collapsed parts, at most </summary>
        const int MaxPartRounds = 3;

        /// <summary> a collapsed part gets no edge length that gives it more triangles than this, or than MaxPartGrowth times those it has in the input </summary>
        const int MinPartTriangles = 200, MaxPartGrowth = 4;

        /// <summary>
        /// As Run with a work budget and a report. With <paramref name="redoCollapsedParts"/> every closed connected part of the input is checked in the
        /// result: a part that is lost, inside out or keeps less than half its volume (typically one smaller than the target edge length) is given a finer
        /// target edge length (half the previous one, and at most 3 volume / area of the part, so halved again in each further round, but not so fine that the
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
                        double next_limit = Math.Max(Math.Min(0.5 * before, parts.Radius(i)), parts.FinestEdgeLength(i));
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
            RemeshLoss loss = loss_of(original, mesh, kept.MaxEdgeLength / 1.33);
            parts.AddTo(ref loss, original, mesh, kept.PartOfVertex);
            report = new GuardedRemeshReport {
                SelfIntersectionsRejected = kept.SelfIntersectionsRejected,
                InvertingPassesRejected = kept.InvertingPassesRejected,
                InvertingPartsHeld = kept.InvertingPartsHeld,
                Unchanged = same_mesh(original, mesh),
                AreaFloorUsed = floor,
                CollapsedParts = collapsed.Count,
                PartRedoRounds = rounds,
                Loss = loss
            };
            return status;
        }

        // the closed connected parts of the input with a volume; for the numbers of RemeshLoss also the open ones with an area
        sealed class ClosedParts
        {
            readonly int[] partOfVertex;
            readonly List<double> volume = new List<double>(), radius = new List<double>(), finest = new List<double>();

            readonly List<int[]> triangles = new List<int[]>();
            int unmeasured;     // closed parts without a volume, open ones without an area

            // open part k has the number FirstOpen - k in partOfVertex: below 0, so that only OpenShares takes it for a part
            const int FirstOpen = -3;
            readonly List<double> openArea = new List<double>();
            readonly bool[] openHasVertices;

            // false: all its vertices belong to other parts too, so nothing of a result can be told to be this part (not checked)
            readonly bool[] hasVertices;

            public ClosedParts(DMesh3 input)
            {
                partOfVertex = new int[input.MaxVertexID];
                const int None = -1, Several = -2;
                for (int i = 0; i < partOfVertex.Length; ++i)
                    partOfVertex[i] = None;
                var components = new MeshConnectedComponents(input);
                components.FindConnectedT();
                foreach (MeshConnectedComponents.Component c in components.Components) {
                    int part = volume.Count;
                    // (measured from a vertex of the part: far from the origin the rounding would grow with the distance. A part without volume, eg a sheet
                    // with two sides, has only rounding noise left, whose sign and size depend on the rotation: the threshold of ComponentSigns)
                    Vector3d origin = input.GetVertex(input.GetTriangle(c.Indices[0]).a);
                    Vector2d va = MeshMeasurements.VolumeArea(input, c.Indices, v => input.GetVertex(v) - origin);
                    if (closed(input, c.Indices) == false) {
                        part = Several;
                        if (va.y > 0) {
                            part = FirstOpen - openArea.Count;
                            openArea.Add(va.y);
                        } else
                            unmeasured++;
                    } else if (!(Math.Abs(va.x) > 1e-9 * va.y * Math.Sqrt(va.y))) {
                        part = Several;
                        unmeasured++;
                    }
                    foreach (int t in c.Indices) {
                        Index3i v = input.GetTriangle(t);
                        for (int k = 0; k < 3; ++k)
                            partOfVertex[v[k]] = partOfVertex[v[k]] == None || partOfVertex[v[k]] == part ? part : Several;
                    }
                    if (part < 0)
                        continue;
                    volume.Add(va.x);
                    triangles.Add(c.Indices);
                    radius.Add(3 * Math.Abs(va.x) / va.y);
                    // (an equilateral triangle of edge length e has the area sqrt(3) / 4 e^2)
                    finest.Add(Math.Sqrt(4 / Math.Sqrt(3) * va.y / Math.Max(MinPartTriangles, (double)MaxPartGrowth * c.Indices.Length)));
                }
                hasVertices = new bool[volume.Count];
                openHasVertices = new bool[openArea.Count];
                for (int i = 0; i < partOfVertex.Length; ++i) {
                    if (partOfVertex[i] == Several) partOfVertex[i] = None;
                    if (partOfVertex[i] >= 0) hasVertices[partOfVertex[i]] = true;
                    if (partOfVertex[i] <= FirstOpen) openHasVertices[FirstOpen - partOfVertex[i]] = true;
                }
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

            // the parts whose share of the volume in result is below MinPartVolumeShare
            public List<int> Collapsed(DMesh3 result, int[] partOfVertexNow)
            {
                var bad = new List<int>();
                double[] share = Shares(result, partOfVertexNow);
                for (int i = 0; i < Count; ++i)
                    if (hasVertices[i] && !(share[i] >= MinPartVolumeShare))
                        bad.Add(i);
                return bad;
            }

            double[] Shares(DMesh3 result, int[] partOfVertexNow)
            {
                return shares(result, partOfVertexNow, volume, p => p, triangles => MeshMeasurements.VolumeArea(result, triangles, result.GetVertex).x);
            }

            double[] OpenShares(DMesh3 result, int[] partOfVertexNow)
            {
                return shares(result, partOfVertexNow, openArea, p => FirstOpen - p, triangles => MeshMeasurements.VolumeArea(result, triangles, result.GetVertex).y);
            }

            // the share of its volume (or area: measure, whole) that each part has in result (a component of the result belongs to the part that most of its
            // vertices come from; by origin and not by place, since the walls of a thin shell are nearer to each other than to the input; lost: 0,
            // inside out: negative). index: from the number in partOfVertexNow, below 0 for the other kind of part
            static double[] shares(DMesh3 result, int[] partOfVertexNow, List<double> whole, Func<int, int> index, Func<int[], double> measure)
            {
                if (whole.Count == 0)
                    return new double[0];
                var kept = new double[whole.Count];
                var components = new MeshConnectedComponents(result);
                components.FindConnectedT();
                var votes = new Dictionary<int, int>();
                foreach (MeshConnectedComponents.Component c in components.Components) {
                    votes.Clear();
                    foreach (int t in c.Indices) {
                        Index3i v = result.GetTriangle(t);
                        for (int k = 0; k < 3; ++k) {
                            int p = index(v[k] < partOfVertexNow.Length ? partOfVertexNow[v[k]] : -1);
                            if (p < 0) continue;
                            votes.TryGetValue(p, out int n);
                            votes[p] = n + 1;
                        }
                    }
                    int part = -1, most = 0;
                    foreach (KeyValuePair<int, int> v in votes)
                        if (v.Value > most || v.Value == most && v.Key < part) { part = v.Key; most = v.Value; }
                    if (part >= 0)
                        kept[part] += measure(c.Indices);
                }
                for (int i = 0; i < kept.Length; ++i)
                    kept[i] /= whole[i];
                return kept;
            }

            // the numbers per part of loss. A part of the input that crosses itself counts some of its volume twice or not at all, and pulling the
            // crossing apart changes that: it is not measured, unless less than MinMeasuredShare of it is left. (Tested only for a part that would be marked)
            public void AddTo(ref RemeshLoss loss, DMesh3 input, DMesh3 result, int[] partOfVertexNow)
            {
                loss.PartsNotMeasured = unmeasured;
                double[] share = Shares(result, partOfVertexNow);
                double worst = double.NaN;
                for (int i = 0; i < Count; ++i) {
                    bool lost = !(Math.Abs(share[i] - 1) <= RemeshLoss.MaxVolumeChange);
                    if (hasVertices[i] == false || (lost && Math.Abs(share[i]) > MinMeasuredShare && MeshRepairMetrics.HasSelfIntersections(new DSubmesh3(input, triangles[i]).SubMesh))) {
                        loss.PartsNotMeasured++;
                        continue;
                    }
                    if (lost)
                        loss.PartsLost++;
                    if (double.IsNaN(worst) || !(Math.Abs(share[i] - 1) <= Math.Abs(worst - 1)))
                        worst = share[i];
                }
                loss.WorstPartVolumeRatio = worst;
                worst = double.NaN;
                share = OpenShares(result, partOfVertexNow);
                for (int i = 0; i < share.Length; ++i) {
                    if (openHasVertices[i] == false) {
                        loss.PartsNotMeasured++;
                        continue;
                    }
                    if (!(Math.Abs(share[i] - 1) <= RemeshLoss.MaxVolumeChange))
                        loss.PartsLost++;
                    if (double.IsNaN(worst) || !(Math.Abs(share[i] - 1) <= Math.Abs(worst - 1)))
                        worst = share[i];
                }
                loss.WorstPartAreaRatio = worst;
                if (loss.PartsLost > 0)
                    loss.SurfaceLost = true;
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
                if (Array.Exists(limit, d => double.IsPositiveInfinity(d) == false))
                    r.PartEdgeLength = (double[])limit.Clone();
            }
        }
    }
}
