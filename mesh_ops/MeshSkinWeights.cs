// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    /// <summary>
    /// Skin weights for a mesh and given bones: which bones move a vertex, and how much. Heat method (Baran and Popovic 2007,
    /// section 4): every point of a closed surface is warmed by the nearest bone it sees through the inside, as strongly as the
    /// inverse square of the distance, and the heat spreads over the surface. The vertices of the mesh take the weights of the nearest place of
    /// that surface, four bones each.
    ///
    /// The mesh can be open, in many pieces and self-intersecting: the closed surface is a remeshed solid of it (<see cref="SolidResolution"/>),
    /// unless <see cref="ClosedMesh"/> is given. Bones are segments in the mesh's coordinates, joints inside the body (a bone outside moves nothing, unless <see cref="AllowedBones"/> leaves a vertex no other); nothing is searched or
    /// moved. Bones of different <see cref="BoneGroups"/> (left leg, right leg) never move the same vertex. When <see cref="BoneGroups"/> or <see cref="BoneAreas"/>
    /// is null, missing limb groups and trunk width are derived from <see cref="Bones"/> alone if the skeleton shows a clear central backbone with two separated pairs of limbs
    /// (see <see cref="DerivedBoneGroups"/>, <see cref="DerivedBoneAreaIndices"/> and <see cref="DerivedHintsReason"/>); caller-supplied hints always win, and passing
    /// an all-zero <see cref="BoneGroups"/> suppresses derivation. Known derivation limits: skeletons with only one pair of limbs abstain, steeply sloping shoulder bones may not register as trunk width, and straight clavicles longer than the upper arm stay part of the arm.
    /// The mesh is not modified. Experimental: where limbs touch, and on held objects and loose plates, a vertex can follow the wrong limb;
    /// the guide says what to do: docs/guides/deformation-and-cutting-reference.md.
    /// </summary>
    [Experimental("G3EXP003")]
    public partial class MeshSkinWeights
    {
        public enum Status
        {
            NotComputed, Success,
            /// <summary>empty or non-finite mesh, no or non-finite bones, or a list of the wrong length</summary>
            InvalidInput,
            /// <summary>no closed surface could be made, or <see cref="ClosedMesh"/> is not closed</summary>
            NoClosedSurface,
            /// <summary>no point of the closed surface sees a bone from the inside: the bones lie outside the body</summary>
            NoBoneInside,
            SolveFailed,
            Cancelled
        }

        /// <summary>How <see cref="Deform"/> mixes the motions of several bones.</summary>
        public enum Blending
        {
            /// <summary>Weighted mean of the moved positions, as game engines do. A joint that turns far gets thin, most when it twists.</summary>
            Linear,
            /// <summary>Weighted mean of the motions as unit dual quaternions (Kavan et al. 2008): the mix is a rigid motion, so joints keep their
            /// thickness. The default of <see cref="Deform"/>.</summary>
            DualQuaternion
        }

        /// <summary>Bones that move one vertex, the length of its run in <see cref="BoneIndex"/> and <see cref="Weight"/>.</summary>
        public const int BonesPerVertex = 4;

        public DMesh3 Mesh;
        /// <summary>From joint to joint, in the coordinates of the mesh.</summary>
        public IReadOnlyList<Segment3d> Bones;

        /// <summary>
        /// One number per bone, or null to derive groups from <see cref="Bones"/> when the skeleton shows a trunk with two separated pairs of limbs (otherwise all 0).
        /// Group 0 (the trunk) can share a vertex with any bone; no vertex follows two other groups, however close
        /// they lie: what they would share goes to group 0 where that pulls too (the crotch), else to the stronger one (feet that touch). A
        /// separate piece of the mesh follows, besides group 0, only the groups whose bones run through its inside (a hand resting on a robe does not pull it); where only group 0 does, also the bones that start in it (a jacket follows the thighs, a vest the upper arms).
        /// If the upper arm is split into several bones, one of them can run through the vest, which then follows the whole arm.
        /// Pass an all-zero array (<c>new int[Bones.Count]</c>) to disable both derived groups and derived trunk areas.
        /// </summary>
        public IReadOnlyList<int> BoneGroups;

        /// <summary>
        /// Triangles that stand for a bone besides its segment, per bone, or null to derive trunk width from <see cref="Bones"/> when recognised (single entries may also be null):
        /// a trunk is as wide as its shoulders and hips, and the middle line alone would leave its sides to the arms and legs.
        /// </summary>
        public IReadOnlyList<IReadOnlyList<Triangle3d>> BoneAreas;

        /// <summary>May this vertex (first) follow this bone (second)? Null: all. For what geometry does not show, eg long hair on the shoulders that follows only the
        /// head. Called from several threads. A vertex must be allowed at least one bone.</summary>
        public Func<int, int, bool> AllowedBones;

        /// <summary>A closed surface of the body to use as it is, eg the mesh itself; it must be free of inner walls. Null: made from the mesh.</summary>
        public DMesh3 ClosedMesh;

        /// <summary>Cells of the closed surface along the longest side of the bounding box. Gaps and limbs thinner than a cell are not seen.</summary>
        public int SolidResolution = 160;

        public ProgressCancel Cancel;

        public Status ResultStatus { get; private set; } = Status.NotComputed;

        /// <summary><see cref="BonesPerVertex"/> bones per vertex id, strongest first; -1 where fewer bones pull. Null unless Success.</summary>
        public int[] BoneIndex { get; private set; }
        /// <summary>The weights of <see cref="BoneIndex"/>; those of a vertex sum to 1. Null unless Success.</summary>
        public double[] Weight { get; private set; }

        static readonly IReadOnlyList<int> NoIndices = Array.AsReadOnly(new int[0]);

        /// <summary>
        /// Bone groups derived from <see cref="Bones"/> when <see cref="BoneGroups"/> is null: one number per bone (0 for the trunk, 1..4 for the limbs).
        /// Null when <see cref="BoneGroups"/> was given, nothing was derived, or <see cref="ResultStatus"/> is not <see cref="Status.Success"/>.
        /// </summary>
        public IReadOnlyList<int> DerivedBoneGroups { get; private set; }

        /// <summary>
        /// Indices of the bones that received a derived trunk width when <see cref="BoneAreas"/> is null, in ascending order.
        /// Empty when no bone received a derived width (including when <see cref="BoneAreas"/> was given, nothing was derived, or <see cref="ResultStatus"/> is not <see cref="Status.Success"/>).
        /// </summary>
        public IReadOnlyList<int> DerivedBoneAreaIndices { get; private set; } = NoIndices;

        /// <summary>
        /// Why no hints were derived from <see cref="Bones"/> on the last successful <see cref="Compute"/>: empty when groups or trunk width were derived,
        /// or a short reason otherwise (for example, caller supplied hints, fewer than five bones, or no two separated limb pairs).
        /// Empty when <see cref="ResultStatus"/> is not <see cref="Status.Success"/>.
        /// </summary>
        public string DerivedHintsReason { get; private set; } = "";

        // bones less than this share farther away than the nearest one warm a point too, fading out
        const double Together = 0.1;
        // share of group 0 from which on the groups that compete for a vertex hand their common part to it
        const double TrunkPulls = 0.2;

        int[] group; // per bone, 0 .. groupCount-1; 0 is the shared one
        int groupCount;
        bool[] warming; // per bone: some point of the closed surface is warmed by it
        IReadOnlyList<IReadOnlyList<Triangle3d>> activeAreas;

        public MeshSkinWeights(DMesh3 mesh, IReadOnlyList<Segment3d> bones)
        {
            Mesh = mesh;
            Bones = bones;
        }

        public bool Compute()
        {
            BoneIndex = null; Weight = null;
            DerivedBoneGroups = null;
            DerivedBoneAreaIndices = NoIndices;
            DerivedHintsReason = "";
            ResultStatus = Run();
            if (ResultStatus != Status.Success) {
                DerivedBoneGroups = null;
                DerivedBoneAreaIndices = NoIndices;
                DerivedHintsReason = "";
            }
            return ResultStatus == Status.Success;
        }

        bool Cancelled { get { return Cancel != null && Cancel.Cancelled(); } }

        Status Run()
        {
            if (!ValidInput()) return Status.InvalidInput;
            if (Cancelled) return Status.Cancelled;

            IReadOnlyList<int> useGroups = BoneGroups;
            activeAreas = BoneAreas;
            ResolveDerivedHints(ref useGroups, ref activeAreas);

            var names = new List<int> { 0 };
            group = new int[Bones.Count];
            for (int b = 0; b < group.Length && useGroups != null; b++) {
                int i = names.IndexOf(useGroups[b]);
                if (i < 0) { i = names.Count; names.Add(useGroups[b]); }
                group[b] = i;
            }
            groupCount = names.Count;

            DMesh3 body = ClosedMesh != null ? WindingContouring.OrientedCopy(Used(ClosedMesh)) : Solid();     // (the inside is where the normals do not point: each part of the given mesh turned by itself)
            if (Cancelled) return Status.Cancelled;
            if (body == null || body.TriangleCount == 0 || !body.IsClosed()) return Status.NoClosedSurface;
            var tree = new DMeshAABBTree3(body, true);
            double[][] heat;
            Status status = Heat(body, tree, out heat);
            if (status != Status.Success) return status;
            return Carry(body, tree, heat);
        }

        bool ValidInput()
        {
            if (Mesh == null || Mesh.TriangleCount == 0 || Bones == null || Bones.Count == 0 || SolidResolution < 2) return false;
            foreach (int v in Mesh.VertexIndices()) if (!Mesh.GetVertex(v).IsFinite) return false;
            if (ClosedMesh != null) foreach (int v in ClosedMesh.VertexIndices()) if (!ClosedMesh.GetVertex(v).IsFinite) return false;
            foreach (var b in Bones) if (!b.P0.IsFinite || !b.P1.IsFinite) return false;
            if (BoneGroups != null && BoneGroups.Count != Bones.Count) return false;
            if (BoneAreas != null) {
                if (BoneAreas.Count != Bones.Count) return false;
                foreach (var area in BoneAreas) if (area != null)
                    foreach (var t in area) if (!t.V0.IsFinite || !t.V1.IsFinite || !t.V2.IsFinite) return false;
            }
            return MeshRepairMetrics.TriangleBounds(Mesh).MaxDim > 0;
        }

        /// <summary>A copy without the vertices that no triangle uses: they are no part of the surface, but would be warmed and would count for its size.</summary>
        static DMesh3 Used(DMesh3 mesh)
        {
            var copy = new DMesh3(mesh);
            MeshEditor.RemoveUnusedVertices(copy);
            return new DMesh3(copy, true);
        }

        DMesh3 Solid()
        {
            var solid = new MeshWindingNumberSolidify(Mesh) {
                Method = MeshWindingNumberSolidify.Methods.MarchingCubes,
                CellSize = MeshRepairMetrics.TriangleBounds(Mesh).MaxDim / SolidResolution, // unused vertices can lie far away
                ReduceTolerance = 0, // heat needs small triangles, also where the body is flat
                MinVolumeIoU = 0, // the reading of nested shells does not matter for a skin
            };
            return solid.Compute() ? solid.Result : null;
        }

        /// <summary>The nearest place of every bone and its distance.</summary>
        void Nearest(Vector3d p, Vector3d[] at, double[] far)
        {
            for (int b = 0; b < Bones.Count; b++) {
                at[b] = Bones[b].NearestPoint(p);
                far[b] = at[b].Distance(p);
                if (activeAreas == null || activeAreas[b] == null) continue;
                foreach (var t in activeAreas[b]) {
                    var dist = new DistPoint3Triangle3(p, t);
                    double d = Math.Sqrt(dist.GetSquared());
                    if (d < far[b]) { far[b] = d; at[b] = dist.TriangleClosest; }
                }
            }
        }

        /// <summary>Weights on the closed surface, [bone][vertex id], each vertex sums to 1.</summary>
        Status Heat(DMesh3 body, DMeshAABBTree3 tree, out double[][] result)
        {
            int n = body.MaxVertexID, m = Bones.Count;
            result = null;
            double size = body.CachedBounds.MaxDim;
            var normals = new MeshNormals(body); normals.Compute();
            var near = new double[n];
            var share = new double[n][];
            gParallel.ForEach(Interval1i.Range(n), (int v) => {
                if (!body.IsVertex(v)) return;
                var p = body.GetVertex(v);
                // Step inward along -normals[v] without crossing the back wall or into a neighboring shell; skip if the inward ray exits the closed body (sharp spike/crease).
                var inside = p - normals[v] * (1e-4 * size);
                var back = p - inside;
                double maxAbs = back.MaxAbs;
                if (!(maxAbs > 0) || double.IsInfinity(maxAbs)) return;
                back /= maxAbs;
                double unitLen = back.Length;
                back /= unitLen;
                double dist = maxAbs * unitLen;
                if (!MathUtil.IsFinite(dist)) return;
                var backRay = new Ray3d(inside, back);
                var backHits = new List<int>();
                if (tree.FindAllHitTriangles(backRay, backHits, dist) > 0) {
                    double lastT = -1;
                    foreach (int hit in backHits) {
                        var tri = body.GetTriangle(hit);
                        if (tri.a == v || tri.b == v || tri.c == v) continue;
                        double t = MeshQueries.TriangleIntersection(body, hit, backRay).RayParameter;
                        if (t > lastT) lastT = t;
                    }
                    if (lastT >= 0)
                        inside = p - back * (0.5 * (dist - lastT));
                }
                if (!(Math.Abs(tree.FastWindingNumber(inside)) > 0.5)) return;
                near[v] = double.MaxValue;
                var at = new Vector3d[m]; var far = new double[m]; var order = new int[m];
                Nearest(p, at, far);
                for (int b = 0; b < m; b++) order[b] = b;
                Array.Sort(order, (a, b) => far[a] != far[b] ? far[a].CompareTo(far[b]) : a.CompareTo(b));
                foreach (int b in order) {
                    if ((1 - Together) * far[b] >= near[v]) break;
                    var way = at[b] - inside;
                    double length = way.Normalize();
                    if (length > 0 && tree.FindNearestHitTriangle(new Ray3d(inside, way), length) != DMesh3.InvalidID) continue;
                    near[v] = Math.Min(near[v], far[b]);
                    if (share[v] == null) share[v] = new double[m];
                    share[v][b] = Warms(near[v], far[b]);
                }
                if (share[v] == null) return;
                double sum = 0;
                for (int b = 0; b < m; b++) sum += share[v][b];
                for (int b = 0; b < m; b++) share[v][b] /= sum;
            });
            if (Cancelled) return Status.Cancelled;
            warming = new bool[m];
            foreach (var x in share) for (int b = 0; x != null && b < m; b++) warming[b] |= x[b] > 0;

            // (cotangent Laplacian + heat) w = heat * share
            var diagonal = new double[n]; var area = new double[n]; var heat = new double[n];
            var edges = new Dictionary<Index2i, double>();
            foreach (int t in body.TriangleIndices()) {
                var tri = body.GetTriangle(t);
                double third = body.GetTriArea(t) / 3;
                for (int k = 0; k < 3; k++) {
                    int i = tri[k], j = tri[(k + 1) % 3], o = tri[(k + 2) % 3];
                    area[i] += third;
                    Vector3d a = body.GetVertex(i) - body.GetVertex(o), b = body.GetVertex(j) - body.GetVertex(o);
                    double cross = a.Cross(b).Length;
                    var key = new Index2i(Math.Min(i, j), Math.Max(i, j));
                    double w;
                    edges.TryGetValue(key, out w);
                    edges[key] = w + (cross > 0 ? 0.5 * a.Dot(b) / cross : 0);
                }
            }
            var solver = new SparseCholesky(n);
            foreach (var e in edges) {
                double k = Math.Max(1e-6, e.Value); // a negative weight would let a bone push
                solver.Add(e.Key.a, e.Key.b, -k);
                diagonal[e.Key.a] += k; diagonal[e.Key.b] += k;
            }

            var parts = new MeshConnectedComponents(body);
            parts.FindConnectedT();
            var isCold = new bool[n];
            var cold = new List<int[]>(); var warm = new List<int[]>();
            foreach (var part in parts.Components) {
                var vertices = PartVertices(body, part.Indices);
                if (vertices.Any(v => share[v] != null)) { warm.Add(part.Indices); continue; }
                cold.Add(vertices);
                foreach (int v in vertices) isCold[v] = true;
            }
            if (warm.Count == 0) return Status.NoBoneInside;

            for (int v = 0; v < n; v++) {
                if (!body.IsVertex(v) || body.GetVtxEdgeCount(v) == 0) { solver.Add(v, v, 1); continue; }
                // the floor: a bone just under the skin would otherwise pin it, with a heat that grows without bound and swamps the solve
                if (share[v] != null) { double d = Math.Max(near[v], 0.005 * size); heat[v] = area[v] / (d * d); }
                solver.Add(v, v, diagonal[v] + (isCold[v] ? 1 : heat[v]));
            }
            if (!solver.Factorize()) return Status.SolveFailed;
            if (Cancelled) return Status.Cancelled;
            var weights = new double[m][];
            gParallel.ForEach(Interval1i.Range(m), (int b) => {
                var rhs = new double[n];
                for (int v = 0; v < n; v++) if (share[v] != null) rhs[v] = heat[v] * share[v][b];
                solver.Solve(rhs, weights[b] = new double[n]);
            });
            Hang(body, cold, warm, weights);
            for (int v = 0; v < n; v++) {
                double sum = 0;
                for (int b = 0; b < m; b++) sum += weights[b][v] = Math.Max(0, weights[b][v]);
                if (!MathUtil.IsFinite(sum)) return Status.SolveFailed;
                for (int b = 0; b < m && sum > 0; b++) weights[b][v] /= sum;
            }
            result = weights;
            return Status.Success;
        }

        static int[] PartVertices(DMesh3 body, int[] triangles)
        {
            var set = new HashSet<int>();
            foreach (int t in triangles) { var x = body.GetTriangle(t); set.Add(x.a); set.Add(x.b); set.Add(x.c); }
            var result = set.ToArray();
            Array.Sort(result);
            return result;
        }

        /// <summary>Parts that see no bone (buttons, a badge) follow rigidly the place where they come nearest to a part that has weights, the smallest gap first.
        /// The gap is measured from their vertices.</summary>
        static void Hang(DMesh3 body, List<int[]> cold, List<int[]> warm, double[][] weights)
        {
            if (cold.Count == 0) return;
            var gap = new double[cold.Count]; var from = new Index3i[cold.Count]; var place = new Vector3d[cold.Count]; var done = new bool[cold.Count];
            for (int c = 0; c < gap.Length; c++) gap[c] = double.MaxValue;
            Action<int[]> offer = (int[] triangles) => {
                var part = new DSubmesh3(body, triangles);
                var tree = new DMeshAABBTree3(part.SubMesh, true);
                gParallel.ForEach(Interval1i.Range(cold.Count), (int c) => {
                    if (done[c]) return;
                    foreach (int v in cold[c]) {
                        double d;
                        int t = tree.FindNearestTriangle(body.GetVertex(v), out d, gap[c]);
                        if (t == DMesh3.InvalidID || Math.Sqrt(d) >= gap[c]) continue;
                        gap[c] = Math.Sqrt(d);
                        var x = part.SubMesh.GetTriangle(t);
                        from[c] = new Index3i(part.MapVertexToBaseMesh(x.a), part.MapVertexToBaseMesh(x.b), part.MapVertexToBaseMesh(x.c));
                        place[c] = MeshQueries.TriangleDistance(part.SubMesh, t, body.GetVertex(v)).TriangleBaryCoords;
                    }
                });
            };
            offer(warm.SelectMany(t => t).ToArray());
            for (int step = 0; step < cold.Count; step++) {
                int c = -1;
                for (int i = 0; i < cold.Count; i++) if (!done[i] && (c < 0 || gap[i] < gap[c])) c = i;
                done[c] = true;
                var triangles = new HashSet<int>();
                for (int b = 0; b < weights.Length; b++) {
                    double w = place[c].x * weights[b][from[c].a] + place[c].y * weights[b][from[c].b] + place[c].z * weights[b][from[c].c];
                    foreach (int v in cold[c]) weights[b][v] = w;
                }
                foreach (int v in cold[c]) {
                    foreach (int t in body.VtxTrianglesItr(v)) triangles.Add(t);
                }
                if (step + 1 < cold.Count) offer(triangles.OrderBy(t => t).ToArray());
            }
        }

        /// <summary>The bones that the piece each vertex belongs to may follow: those of the groups that run through its inside or, if no limb does, that start in it; null for a vertex whose piece has none.</summary>
        bool[][] BonesInside()
        {
            var result = new bool[Mesh.MaxVertexID][];
            if (groupCount < 2) return result;
            // corners split at texture seams belong to one piece
            var parent = new int[Mesh.MaxVertexID];
            for (int v = 0; v < parent.Length; v++) parent[v] = v;
            Func<int, int> find = (int x) => { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; };
            var place = new Dictionary<Vector3d, int>();
            foreach (int v in Mesh.VertexIndices()) {
                int u;
                if (place.TryGetValue(Mesh.GetVertex(v), out u)) parent[find(v)] = find(u); else place[Mesh.GetVertex(v)] = v;
            }
            var pieces = new Dictionary<int, List<int>>();
            foreach (int t in Mesh.TriangleIndices()) { var x = Mesh.GetTriangle(t); parent[find(x.b)] = find(x.a); parent[find(x.c)] = find(x.a); }
            foreach (int t in Mesh.TriangleIndices()) {
                int root = find(Mesh.GetTriangle(t).a);
                List<int> list;
                if (!pieces.TryGetValue(root, out list)) pieces[root] = list = new List<int>();
                list.Add(t);
            }
            var inside = new Dictionary<int, bool[]>();
            foreach (var piece in pieces) {
                var tree = new DMeshAABBTree3(new DSubmesh3(Mesh, piece.Value).SubMesh, true);
                var found = new bool[groupCount]; var reached = new bool[Bones.Count];
                for (int b = 0; b < Bones.Count; b++) found[group[b]] = found[group[b]] || RunsThrough(Bones[b], tree, out reached[b]);
                if (!found.Any(x => x) && !reached.Any(x => x)) continue;
                // a jacket or high trousers: only the trunk runs through them, but they also follow the bones that start in them (the upper arm, not the hand)
                bool trunkOnly = !found.Skip(1).Any(x => x);
                inside[piece.Key] = group.Select((g, b) => g == 0 || found[g] || (trunkOnly && reached[b])).ToArray();
            }
            foreach (int v in Mesh.VertexIndices()) inside.TryGetValue(find(v), out result[v]);
            return result;
        }

        /// <summary>
        /// Is a good part of the bone inside this piece, or does it pass through it from one side to the other, however short the piece is (a cuff)? A bone that
        /// ends inside the piece must fill a quarter of its length along the bone (the leg's in short trousers does, the arm's in the trunk does not); a shorter
        /// one only reaches into it.
        /// </summary>
        static bool RunsThrough(Segment3d bone, DMeshAABBTree3 piece, out bool reaches)
        {
            reaches = false;
            var box = piece.Bounds;
            // the winding number is negative in a piece that is inside out
            Func<double, bool> inside = (double at) => { var p = Vector3d.Lerp(bone.P0, bone.P1, at); return box.Contains(p) && Math.Abs(piece.FastWindingNumber(p)) > 0.5; };
            for (int k = 1; k < 8; k++) if (inside(k / 8.0)) return true;
            bool endsInside = inside(0) || inside(1);

            var ray = new Ray3d(bone.P0, bone.Direction);
            var part = new IntrLine3AxisAlignedBox3(new Line3d(bone.P0, bone.Direction), box);
            if (!part.Find()) return false;
            // in between two places where it cuts the surface, or, in an open tube, where it comes into its box and leaves it
            double length = bone.Length;
            var cuts = new List<double> { MathUtil.Clamp(part.LineParam0 / length, 0, 1), MathUtil.Clamp(part.LineParam1 / length, 0, 1) };
            var hits = new List<int>();
            piece.FindAllHitTriangles(ray, hits, length);
            foreach (int t in hits) cuts.Add(MeshQueries.TriangleIntersection(piece.Mesh, t, ray).RayParameter / length);
            cuts.Sort();
            double within = 0;
            for (int i = 1; i < cuts.Count; i++) if (inside(0.5 * (cuts[i - 1] + cuts[i]))) within += cuts[i] - cuts[i - 1];
            if (!endsInside) return within > 0;
            var along = Interval1d.Empty;
            foreach (var p in piece.Mesh.Vertices()) along.Contain((p - bone.P0).Dot(bone.Direction));
            reaches = within * length > 0.01 * along.Length;      // not a bone that ends on the surface
            return within * length >= 0.25 * along.Length;
        }

        Status Carry(DMesh3 body, DMeshAABBTree3 tree, double[][] weights)
        {
            int n = Mesh.MaxVertexID, m = Bones.Count;
            var pieceBones = BonesInside();
            if (Cancelled) return Status.Cancelled;
            var index = new int[n * BonesPerVertex]; var weight = new double[n * BonesPerVertex];
            for (int i = 0; i < index.Length; i++) index[i] = -1;
            int bad = 0;
            gParallel.ForEach(Interval1i.Range(n), (int v) => {
                if (!Mesh.IsVertex(v)) return;
                var p = Mesh.GetVertex(v);
                int t = tree.FindNearestTriangle(p);
                var bary = MeshQueries.TriangleDistance(body, t, p).TriangleBaryCoords;
                var tri = body.GetTriangle(t);
                var w = new double[m]; var at = new Vector3d[m]; var far = new double[m];
                for (int b = 0; b < m; b++) w[b] = Math.Max(0, bary.x * weights[b][tri.a] + bary.y * weights[b][tri.b] + bary.z * weights[b][tri.c]);
                Nearest(p, at, far);
                // what heat brought from bones that may not move this vertex goes to the nearest one that may: the rest of the heat says little there
                var allowed = new bool[m];
                bool any = false;
                for (int b = 0; b < m; b++) any |= allowed[b] = AllowedBones == null || AllowedBones(v, b);
                if (!any) { System.Threading.Interlocked.Exchange(ref bad, 1); return; }
                if (pieceBones[v] != null) {
                    var both = new bool[m];
                    for (int b = 0; b < m; b++) both[b] = allowed[b] && pieceBones[v][b];
                    if (both.Any(x => x)) allowed = both;
                }
                // a bone that warms no point lies outside the body, or behind others everywhere: it takes over only where nothing else is allowed
                if (allowed.Where((x, b) => x && warming[b]).Any()) allowed = allowed.Select((x, b) => x && warming[b]).ToArray();
                var source = Source(far, allowed);
                double lost = 0;
                for (int b = 0; b < m; b++) if (!allowed[b]) { lost += w[b]; w[b] = 0; }
                if (!(lost + w.Sum() > 0)) lost = 1;
                for (int b = 0; b < m; b++) w[b] += lost * source[b];
                OneGroup(w);
                Strongest(w, index, weight, v * BonesPerVertex);
            });
            if (bad != 0) return Status.InvalidInput;
            BoneIndex = index; Weight = weight;
            return Status.Success;
        }

        /// <summary>Shares of the nearest bone and of those hardly farther away, sum 1.</summary>
        static double[] Source(double[] far, bool[] allowed)
        {
            double near = double.MaxValue, sum = 0;
            for (int b = 0; b < far.Length; b++) if (allowed[b]) near = Math.Min(near, far[b]);
            var share = new double[far.Length];
            for (int b = 0; b < far.Length; b++) if (allowed[b]) sum += share[b] = Warms(near, far[b]);
            for (int b = 0; b < far.Length; b++) share[b] /= sum;
            return share;
        }

        static double Warms(double near, double far) { return far > 0 ? Math.Max(0, (near / far - (1 - Together)) / Together) : 1; }

        /// <summary>No vertex follows two groups besides group 0, see <see cref="BoneGroups"/>. Continuous where group 0 pulls.</summary>
        void OneGroup(double[] w)
        {
            if (groupCount < 3) return;
            var sum = new double[groupCount];
            for (int b = 0; b < w.Length; b++) sum[group[b]] += w[b];
            int first = 1;
            double others = 0;
            for (int g = 2; g < groupCount; g++) if (sum[g] > sum[first]) first = g;
            for (int g = 1; g < groupCount; g++) if (g != first) others += sum[g];
            if (!(others > 0)) return;
            double all = sum[0] + sum[first] + others;
            double middle = Math.Min(1, sum[0] / (TrunkPulls * all));
            double kept = Math.Max(0, sum[first] + others - 2 * middle * others);
            for (int b = 0; b < w.Length; b++)
                w[b] = group[b] == first ? w[b] * (kept / sum[first]) : group[b] == 0 && sum[0] > 0 ? w[b] * ((all - kept) / sum[0]) : 0;
        }

        static void Strongest(double[] w, int[] index, double[] weight, int start)
        {
            double sum = 0;
            int count = 0;
            for (; count < BonesPerVertex; count++) {
                int b = -1;
                for (int i = 0; i < w.Length; i++) if (w[i] > 0 && (b < 0 || w[i] > w[b])) b = i;
                if (b < 0) break;
                index[start + count] = b; weight[start + count] = w[b];
                sum += w[b]; w[b] = 0;
            }
            for (int k = 0; k < count; k++) weight[start + k] /= sum;
        }

        /// <summary>
        /// A copy of the mesh with every vertex moved by its bones: bone b takes a point x of the rest pose to rotations[b] * x + translations[b]. Rotations
        /// are normalized; vertex normals are recomputed when the mesh has them. Needs a successful Compute() and the mesh unchanged since.
        /// </summary>
        public DMesh3 Deform(IReadOnlyList<Quaterniond> rotations, IReadOnlyList<Vector3d> translations, Blending blending = Blending.DualQuaternion)
        {
            if (ResultStatus != Status.Success) throw new InvalidOperationException("MeshSkinWeights.Deform: no weights, Compute() first");
            if (Weight.Length != Mesh.MaxVertexID * BonesPerVertex) throw new InvalidOperationException("MeshSkinWeights.Deform: the mesh has changed since Compute()");
            if (rotations == null || rotations.Count != Bones.Count) throw new ArgumentException("one rotation per bone", nameof(rotations));
            if (translations == null || translations.Count != Bones.Count) throw new ArgumentException("one translation per bone", nameof(translations));
            int m = Bones.Count;
            var real = new Quaterniond[m]; var dual = new Quaterniond[m];
            for (int b = 0; b < m; b++) {
                real[b] = rotations[b];
                if (!(real[b].LengthSquared > 0) || !MathUtil.IsFinite(real[b].LengthSquared) || !translations[b].IsFinite) throw new ArgumentException("zero or non-finite motion of a bone");
                real[b].Normalize();
                dual[b] = 0.5 * (new Quaterniond(translations[b].x, translations[b].y, translations[b].z, 0) * real[b]);
            }
            var result = new DMesh3(Mesh);
            foreach (int v in Mesh.VertexIndices()) {
                Vector3d p = Mesh.GetVertex(v), q = Vector3d.Zero;
                int start = v * BonesPerVertex;
                if (blending == Blending.Linear) {
                    for (int k = start; k < start + BonesPerVertex && BoneIndex[k] >= 0; k++) q += Weight[k] * (real[BoneIndex[k]] * p + translations[BoneIndex[k]]);
                } else {
                    Quaterniond r = Quaterniond.Zero, d = Quaterniond.Zero;
                    for (int k = start; k < start + BonesPerVertex && BoneIndex[k] >= 0; k++) {
                        int b = BoneIndex[k];
                        // q and -q are the same rotation: take the one on the side of the strongest bone
                        double w = real[b].Dot(real[BoneIndex[start]]) < 0 ? -Weight[k] : Weight[k];
                        r = r + w * real[b]; d = d + w * dual[b];
                    }
                    double length = r.Length; // at least the strongest weight, 1/4
                    r = (1 / length) * r; d = (1 / length) * d;
                    var t = 2.0 * (d * r.Conjugate());
                    q = r * p + new Vector3d(t.x, t.y, t.z);
                }
                result.SetVertex(v, q);
            }
            if (result.HasVertexNormals || result.NormalsLeftOut) MeshNormals.QuickCompute(result);
            return result;
        }
    }
}
