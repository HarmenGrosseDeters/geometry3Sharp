// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace QuadJudging
{
    /// <summary>
    /// Independent judge of a quad (or quad-dominant) remeshing result against its input (#2535). It uses only the two meshes, so every tool is judged alike.
    /// A result is <see cref="Clean"/> if it is a closed manifold with the input's components and genus, has no folded face, and its certified two-sided
    /// Hausdorff distance to the input is at most <see cref="MaxDistance"/> target edges. The face count is judged separately (<see cref="AtDensity"/>).
    ///
    /// The fold tests, the orientation and the distance are gs.PolyRemeshCheck, which QuadRemesher.ResultCheck uses too.
    ///
    /// Not part of Clean: a result whose walls pass through each other without a fold (its sheets are as many as the input's, only in the wrong order) shows in
    /// <see cref="SelfIntersections"/> alone, so report that count next to it.
    /// </summary>
    public class QuadJudge
    {
        public double MaxDistance = 1.0;
        public double DensityFactor = 2.0;
        public PolyMeshMetrics Metrics;
        public bool TriClosed, TopologyOk, OrientationOk, Finite, Clean, AtDensity;
        public int ConcaveQuads, DegenerateFaces;
        /// <summary> the test of the first judge, for comparison: the nearest input triangle faces the other way (wrong on thin walls) </summary>
        public int AgainstNearest;
        /// <summary> the faces of test 3 without an edge that turns by more than 120 degrees within two rings: a pleat has one, so a result where this is every layered face is doubtful (on a thin wall the other side of a pleat is flagged too). Information only </summary>
        public int LayeredWithoutTurn;
        /// <summary> pairs of intersecting triangles of the triangulated result (exact predicates); information only </summary>
        public int SelfIntersections = -1;
        /// <summary> in target edges; NaN if not computed </summary>
        public double Hausdorff = double.NaN, HausdorffOutToIn = double.NaN, HausdorffInToOut = double.NaN;
        public double TargetFaces;
        /// <summary> for the first faces of test 3: sheets of the result facing each way / of the input, and where the sheets of the result lie along the line, in target edges </summary>
        public List<string> LayeredNotes = new List<string>();
        /// <summary> the faces each test flags </summary>
        public HashSet<int> CrossedFaceIds = new HashSet<int>(), AgainstInputIds = new HashSet<int>(), LayeredIds = new HashSet<int>(), LayeredTightIds = new HashSet<int>();

        public int CrossedFaces { get { return CrossedFaceIds.Count; } }
        public int AgainstInput { get { return AgainstInputIds.Count; } }
        /// <summary> faces; rows of runs before PR 3264 count triangles in this column, so the numbers are not comparable (zero or not is) </summary>
        public int LayeredTriangles { get { return LayeredIds.Count; } }
        public int LayeredTight { get { return LayeredTightIds.Count; } }
        public int FoldedFaces { get { return CrossedFaceIds.Union(AgainstInputIds).Union(LayeredIds).Count(); } }

        public void Compute(DMesh3 input, DPolyMesh result, double edge, bool distance = true)
        {
            Metrics = null;
            TriClosed = TopologyOk = OrientationOk = Finite = Clean = AtDensity = false;
            ConcaveQuads = DegenerateFaces = AgainstNearest = LayeredWithoutTurn = 0;
            SelfIntersections = -1;
            Hausdorff = HausdorffOutToIn = HausdorffInToOut = double.NaN;
            CrossedFaceIds = new HashSet<int>(); AgainstInputIds = new HashSet<int>(); LayeredIds = new HashSet<int>(); LayeredTightIds = new HashSet<int>(); LayeredNotes = new List<string>();

            double area = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).y;
            TargetFaces = area / (edge * edge);
            if (result == null || result.FaceCount == 0 || !(edge > 0)) return;
            Metrics = PolyMeshMetrics.Compute(result);
            Finite = true;
            for (int v = 0; v < result.VertexCount; ++v) if (!result.GetVertex(v).IsFinite) Finite = false;
            if (!Finite) return;
            double ratio = Metrics.Faces / TargetFaces;
            AtDensity = ratio >= 1 / DensityFactor && ratio <= DensityFactor;

            var skipped = new List<int>();
            DMesh3 tris = result.ToDMesh3(out int[] triToFace, skipped);
            TriClosed = skipped.Count == 0 && tris.TriangleCount > 0 && tris.IsClosed();
            TopologyOk = ComponentEulers(input).SequenceEqual(ComponentEulers(tris));

            var check = new PolyRemeshCheck(input, result, edge) { ComputeDistance = distance && TriClosed };
            check.Compute();
            OrientationOk = TriClosed && !check.InsideOut;
            CrossedFaceIds = check.CrossedFaces; AgainstInputIds = check.OpposedFaces; LayeredIds = check.LayeredFaces; LayeredTightIds = check.DoubtfulFaces; LayeredNotes = check.LayeredDetails;
            ConcaveQuads = check.ConcaveQuads; DegenerateFaces = check.DegenerateFaces.Count; AgainstNearest = check.AgainstNearest;
            Hausdorff = check.Hausdorff; HausdorffOutToIn = check.HausdorffResultToInput; HausdorffInToOut = check.HausdorffInputToResult;
            LayeredWithoutTurn = WithoutTurn(tris, triToFace);
            SelfIntersections = MeshRepairMetrics.SelfIntersections(tris);

            Clean = TriClosed && Metrics.IsManifold && Metrics.BoundaryVertices == 0 && TopologyOk && OrientationOk && FoldedFaces == 0 && DegenerateFaces == 0 && Hausdorff <= MaxDistance;
        }

        int WithoutTurn(DMesh3 tris, int[] triToFace)
        {
            var near = new HashSet<int>();
            foreach (int e in tris.EdgeIndices()) {
                Index4i ei = tris.GetEdge(e);
                if (ei.d < 0 || tris.GetTriNormal(ei.c).Dot(tris.GetTriNormal(ei.d)) >= -0.5) continue;
                near.Add(ei.a); near.Add(ei.b);
            }
            for (int ring = 0; ring < 2; ++ring)
                foreach (int v in near.ToArray()) foreach (int o in tris.VtxVerticesItr(v)) near.Add(o);
            var confirmed = new HashSet<int>();
            foreach (int t in tris.TriangleIndices()) {
                Index3i tv = tris.GetTriangle(t);
                if (near.Contains(tv.a) || near.Contains(tv.b) || near.Contains(tv.c)) confirmed.Add(triToFace[t]);
            }
            return LayeredIds.Count(f => !confirmed.Contains(f));
        }

        /// <summary> the Euler characteristics of the edge-connected components, sorted </summary>
        public static int[] ComponentEulers(DMesh3 m)
        {
            var comps = new MeshConnectedComponents(m);
            comps.FindConnectedT();
            var r = new List<int>();
            foreach (var c in comps.Components) {
                var vs = new HashSet<int>(); var es = new HashSet<int>();
                foreach (int t in c.Indices) {
                    Index3i tv = m.GetTriangle(t), te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) { vs.Add(tv[k]); es.Add(te[k]); }
                }
                r.Add(vs.Count - es.Count + c.Indices.Length);
            }
            r.Sort();
            return r.ToArray();
        }

        /// <summary>
        /// Sensitivity control: copies the result, pushes up to count vertices (seeded, no two within two rings) across the opposite side of their one-ring, which folds
        /// faces there, and returns how many of these places the fold tests flag.
        /// </summary>
        public static void InjectedFolds(DMesh3 input, DPolyMesh result, double edge, int count, int seed, out int injected, out int found)
        {
            int nv = result.VertexCount;
            var faces = new List<int>[nv];
            var copy = new DPolyMesh();
            for (int v = 0; v < nv; ++v) copy.AppendVertex(result.GetVertex(v));
            for (int f = 0; f < result.FaceCount; ++f) {
                int[] fv = result.GetFace(f);
                copy.AppendFace(fv, 0);
                foreach (int v in fv) (faces[v] ?? (faces[v] = new List<int>())).Add(f);
            }
            var rnd = new Random(seed);
            var order = Enumerable.Range(0, nv).Where(v => faces[v] != null).OrderBy(v => rnd.Next()).ThenBy(v => v).ToList();
            var blocked = new HashSet<int>();   // vertices
            var places = new List<List<int>>();
            foreach (int v in order) {
                if (places.Count >= count) break;
                if (blocked.Contains(v)) continue;
                // the edge neighbour farthest away: the vertex goes past it by 60 % of that edge
                int far = -1; double best = 0;
                foreach (int f in faces[v]) {
                    int[] fv = result.GetFace(f); int i = Array.IndexOf(fv, v);
                    foreach (int o in new[] { fv[(i + 1) % fv.Length], fv[(i + fv.Length - 1) % fv.Length] }) {
                        double d = result.GetVertex(o).Distance(result.GetVertex(v));
                        if (d > best) { best = d; far = o; }
                    }
                }
                if (far < 0) continue;
                copy.SetVertex(v, result.GetVertex(v) + 1.6 * (result.GetVertex(far) - result.GetVertex(v)));
                var near = new HashSet<int> { v };
                for (int ring = 0; ring < 4; ++ring)
                    foreach (int x in near.ToArray()) foreach (int f in faces[x]) near.UnionWith(result.GetFace(f));
                blocked.UnionWith(near);
                places.Add(faces[v].Concat(faces[far]).Distinct().ToList());
            }
            var j = new QuadJudge();
            j.Compute(input, copy, edge, distance: false);
            injected = places.Count;
            found = places.Count(p => p.Any(f => j.CrossedFaceIds.Contains(f) || j.AgainstInputIds.Contains(f) || j.LayeredIds.Contains(f)));
        }
    }
}
