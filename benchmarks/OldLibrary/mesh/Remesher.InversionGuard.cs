using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;
using System.Linq;

namespace g3 {
	public partial class Remesher
    {
        // RejectInvertingPasses: the closed components of a mesh by the sign of their signed volume
        sealed class ComponentSigns
        {
            public Index2i Counts;          // components with a positive (a) and a negative (b) volume
            public double Volume, AbsVolume;    // the sum of the signed volumes of the closed components, and of their absolute values
            public double OpenArea;         // the area of the components with a border
            public sbyte[] VertexSign;      // per vertex id: the sign of its closed component (0: open, no volume, no vertex)
        }

        // the state before the pass
        sealed class InversionSnapshot
        {
            public DMesh3 Mesh;
            public MeshConstraints Constraints;
            public ComponentSigns Signs;
            public int[] Parts;        // (PartOfVertex)
            public PartLoss Loss;
        }

        // the signs after the last guarded pass, valid while mesh.Timestamp is unchanged (saves one count per pass)
        ComponentSigns signsCached;
        int signsTimestamp = -1;

        double volumeRatio = 1, volumeFirst;      // the ratio so far, and the volume it is relative to
        ComponentSigns volumeLast;                // the volumes after the last pass: a pass that starts with others follows a change by the caller
        // volumeRatio stands for something: 0 no pass measured yet, 1 yes, -1 the first pass (or one after a change by the caller) started with closed components whose volumes cancel each other
        int volumeMeasured;

        void count_volume(ComponentSigns before, ComponentSigns after)
        {
            // eg two equal parts with opposite orientation: the sum is rounding, so a ratio of it says nothing. (Not asked between two passes: the volume of
            // a thin shell that collapses comes close to zero too, and that is a loss)
            bool cancels = Math.Abs(before.Volume) < 1e-3 * before.AbsVolume;
            if (volumeMeasured == 0) {
                volumeMeasured = cancels ? -1 : 1;
                volumeFirst = before.Volume;
            } else if (volumeMeasured > 0 && ReferenceEquals(before, volumeLast) == false) {
                if (cancels || volumeRatio == 0)
                    volumeMeasured = -1;
                else
                    volumeFirst = before.Volume / volumeRatio;
            }
            volumeLast = after;
            if (volumeMeasured > 0)
                volumeRatio = after.Volume / volumeFirst;
        }

        // the projection passes that a mode makes after its last guarded pass belong to the remesh as well (RemesherPro.SharpEdgeReprojectionRemesh):
        // the volumes before them (null: not measured), those of the last guarded pass if the mesh is still as it left it
        private protected object begin_unguarded_volume()
        {
            if (RejectInvertingPasses == false)
                return null;
            begin_part_loss();
            update_component_signs(true);
            return (signsCached.Counts.a == 0 && signsCached.Counts.b == 0) ? null : signsCached;
        }

        private protected void end_unguarded_volume(object before)
        {
            if (before == null) {
                if (RejectInvertingPasses && partLoss != null)
                    update_component_signs(true);       // (only open parts)
                return;
            }
            update_component_signs(true);
            count_volume((ComponentSigns)before, signsCached);
        }

        // parts: also what is left of each part. Not when a status is read, since the caller may have changed the mesh since the last pass
        void update_component_signs(bool parts)
        {
            if (signsCached != null && mesh.Timestamp == signsTimestamp && (parts == false || part_loss_is_current()))
                return;
            if (parts) {
                signsCached = compute_component_signs(mesh, null, null, out _, true, ref partLoss);
                partLossTimestamp = mesh.ShapeTimestamp;
            } else
                signsCached = compute_component_signs(mesh, null, null, out _);
            signsTimestamp = mesh.Timestamp;
        }

        /// <summary>
        /// status: the volume of the closed components after the passes so far, divided by that before the first one (cavities count negative). A by-product of
        /// RejectInvertingPasses, so it takes no extra time. Passes that were undone and changes of the mesh by the caller between two passes do not count, a
        /// cancelled pass is not measured. NaN before the first pass (or if CheckedPasses took every pass back), without a closed component that has a volume, if the volumes of the components cancel (opposite orientations), and with RejectInvertingPasses off.
        /// It is one number for the whole mesh: a small part that is lost beside a large one hardly changes it (RemeshLoss and GuardedRemesh compare each part).
        /// </summary>
        public double ClosedVolumeRatio { get { return volumeMeasured > 0 ? volumeRatio : double.NaN; } }

        /// <summary>
        /// status: ClosedVolumeRatio differs from 1 by more than RemeshLoss.MaxVolumeChange (25 %), eg because thin walls were eaten from their rims: keep features and
        /// borders (MeshConstraintUtil.PreserveBoundaryAndFeatures), or use GuardedRemesh.Remesh. False does not say that nothing is lost.
        /// </summary>
        public bool LostVolume { get { return Math.Abs(ClosedVolumeRatio - 1) > gs.RemeshLoss.MaxVolumeChange; } }

        double openAreaFirst = double.NaN;       // before the first pass

        /// <summary>
        /// status: the area of the parts with a border as the mesh is now, divided by that before the first pass (#4613): remeshing can eat an open mesh from its
        /// borders and holes, and for such parts ClosedVolumeRatio says nothing. Summed when it is read, for the mesh of that moment, so changes by the caller count.
        /// Below 1 is not always a loss: folds and noise that are smoothed away take area with them. One number for the whole mesh, as ClosedVolumeRatio.
        /// NaN before the first pass, if no part had a border then, and with RejectInvertingPasses off.
        /// </summary>
        public double OpenAreaRatio {
            get {
                if (!(openAreaFirst > 0))
                    return double.NaN;
                update_component_signs(false);
                return signsCached.OpenArea / openAreaFirst;
            }
        }

        /// <summary> the area of the parts of mesh that have a border </summary>
        internal static double OpenAreaOf(DMesh3 mesh) => compute_component_signs(mesh, null, null, out _).OpenArea;

        // during a guarded pass: the vertex ids that a collapse removed (by id, up to the MaxVertexID before the pass). The
        // mesh reuses a removed id for a vertex that a later split makes, possibly on another component, so such an id no
        // longer stands for the vertex it was before the pass and does not vote in end_inversion_guard (#1801). Null outside one
        bool[] guardRemovedVertices;

        /// <summary> RejectInvertingPasses: snapshot of the mesh before a pass, or null (off, or no closed component with a volume) </summary>
        protected object begin_inversion_guard()
        {
            guardRemovedVertices = null;
            repeatPass = false;
            release_changed_parts();
            if (RejectInvertingPasses == false)
                return null;
            begin_part_loss();
            update_component_signs(true);
            if (double.IsNaN(openAreaFirst))
                openAreaFirst = signsCached.OpenArea;
            if (signsCached.Counts.a == 0 && signsCached.Counts.b == 0)
                return null;
            guardRemovedVertices = new bool[mesh.MaxVertexID];
            return new InversionSnapshot() {
                Mesh = new DMesh3(mesh), Constraints = constraints?.Copy(), Signs = signsCached,
                Parts = (int[])PartOfVertex?.Clone(), Loss = partLoss.Copy()
            };
        }

        /// <summary> Clear inversion-guard tracking when a pass ends early on cancellation without calling end_inversion_guard </summary>
        private protected void cancel_inversion_guard()
        {
            guardRemovedVertices = null;
        }

        /// <summary> RejectInvertingPasses: restore the snapshot if the pass turned a closed component inside out. Returns true if it did </summary>
        protected bool end_inversion_guard(object guard)
        {
            var snapshot = guard as InversionSnapshot;
            bool[] removed = guardRemovedVertices;
            guardRemovedVertices = null;
            if (snapshot == null) {
                if (RejectInvertingPasses && partLoss != null)
                    update_component_signs(true);       // (only open parts; the next pass starts with the same signs)
                return false;
            }
            ComponentSigns signs = compute_component_signs(mesh, snapshot.Signs.VertexSign, removed, out bool componentChanged, true, ref partLoss);
            if (componentChanged == false && signs.Counts.a == snapshot.Signs.Counts.a && signs.Counts.b == snapshot.Signs.Counts.b) {
                count_volume(snapshot.Signs, signs);
                signsCached = signs;
                signsTimestamp = heldTimestamp = mesh.Timestamp;
                partLossTimestamp = mesh.ShapeTimestamp;
                holdAttempts = 0;
                return false;
            }
            // (an attempt of CheckedPasses with the guard near the crossings only is repeated with the guard everywhere first)
            bool hold = (inCheckedPass == false || guardRegion == null) && holdAttempts < MaxHoldAttempts && hold_inverting_parts(snapshot, signs, removed);
            count_volume(snapshot.Signs, snapshot.Signs);       // (undone: nothing is lost)
            mesh.Copy(snapshot.Mesh);
            signsCached = snapshot.Signs;
            partLoss = snapshot.Loss;
            signsTimestamp = heldTimestamp = mesh.Timestamp;
            partLossTimestamp = mesh.ShapeTimestamp;
            if (constraints != null)
                constraints.CopyFrom(snapshot.Constraints);
            PartOfVertex = snapshot.Parts;
            ModifiedEdgesLastPass = 0;
            repeatPass = hold;
            holdAttempts = hold ? holdAttempts + 1 : 0;
            if (hold == false)
                InvertingPassesRejected++;
            OnPassRolledBack();
            return true;
        }

        // a pass is repeated at most this often: each attempt visits the edges in another order (the ids of the new vertices differ), so another part can turn
        // inside out in it. The parts found so far stay held in the next pass
        const int MaxHoldAttempts = 5;
        private protected int holdAttempts;
        private protected bool repeatPass;      // the pass that end_inversion_guard undid has to be repeated, with more parts held

        // heldVertices is valid while the mesh is as the last guarded pass left it, and for the edge lengths of that pass
        int heldTimestamp = -1;
        Vector2d heldLengths;

        /// <summary>
        /// status: the number of closed parts that RejectInvertingPasses keeps as they are, because a pass turned them inside out or flattened them, while the
        /// rest of the mesh is remeshed. They are tried again after a change of the mesh by the caller or of MinEdgeLength or MaxEdgeLength
        /// </summary>
        public int InvertingPartsHeld { get; private set; }

        void release_changed_parts()
        {
            var lengths = new Vector2d(MinEdgeLength, MaxEdgeLength);
            if (heldVertices != null && (RejectInvertingPasses == false || mesh.Timestamp != heldTimestamp || lengths != heldLengths)) {
                heldVertices = null;
                InvertingPartsHeld = 0;
            }
            heldLengths = lengths;
        }

        // finds the parts of the snapshot that the pass turned inside out (or flattened, or gave a volume) and adds them to heldVertices. False: none was found, or nothing
        // else is left to remesh
        bool hold_inverting_parts(InversionSnapshot snapshot, ComponentSigns after, bool[] removed)
        {
            DMesh3 before = snapshot.Mesh;
            var parts = new MeshConnectedComponents(before);
            parts.FindConnectedT();
            if (parts.Count < 2)
                return false;
            var partsAfter = new MeshConnectedComponents(mesh);
            partsAfter.FindConnectedT();
            int[] partBefore = parts_of_vertices(before, parts), partAfter = parts_of_vertices(mesh, partsAfter);
            // a vertex that became shared in the pass has the sign of only one of its parts, so a part can be held without need because of it. Such vertices count only if
            // no part is found without them, because then the whole mesh would stay as it is. Still none: it is a part that has no vertex of its own left
            return find_inverted_parts(false, false) || find_inverted_parts(true, false) || find_inverted_parts(true, true);

            bool find_inverted_parts(bool sharedAfterToo, bool withoutVertexToo) {
                bool[] held = new bool[before.MaxVertexID];
                int found = 0, kept = 0;
                foreach (MeshConnectedComponents.Component part in parts) {
                    bool wasHeld = part.Indices.All(t => { Index3i tv = before.GetTriangle(t); return vertex_is_held(tv.a) && vertex_is_held(tv.b) && vertex_is_held(tv.c); });
                    bool inverted = false, hasVertex = false;
                    if (wasHeld == false) {
                        // a vertex that belongs to this part only, before and after the pass, is in a part with another sign now. One is enough, also if the part fell
                        // into pieces or has only two vertices left: what comes of a part has no vertices of another one, except shared ones
                        foreach (int t in part.Indices) {
                            Index3i tv = before.GetTriangle(t);
                            for (int k = 0; k < 3; ++k) {
                                int v = tv[k];
                                if (removed[v] || mesh.IsVertex(v) == false || partBefore[v] == SeveralParts)
                                    continue;
                                hasVertex |= partAfter[v] != SeveralParts;
                                if (sharedAfterToo || partAfter[v] != SeveralParts)
                                    inverted |= after.VertexSign[v] != snapshot.Signs.VertexSign[v];
                            }
                        }
                        inverted |= withoutVertexToo && hasVertex == false;
                    }
                    if (wasHeld == false && inverted == false) {
                        kept++;
                        continue;
                    }
                    if (inverted)
                        found++;
                    foreach (int t in part.Indices) {
                        Index3i tv = before.GetTriangle(t);
                        held[tv.a] = held[tv.b] = held[tv.c] = true;
                    }
                }
                if (found == 0 || kept == 0)
                    return false;
                heldVertices = held;
                InvertingPartsHeld += found;
                return true;
            }
        }

        const int NoPart = -1, SeveralParts = -2;

        // the part (index in parts) of each vertex id; NoPart: no triangle, SeveralParts: in more than one
        static int[] parts_of_vertices(DMesh3 mesh, MeshConnectedComponents parts)
        {
            int[] partOf = new int[mesh.MaxVertexID];
            for (int v = 0; v < partOf.Length; ++v)
                partOf[v] = NoPart;
            for (int i = 0; i < parts.Count; ++i) {
                foreach (int t in parts[i].Indices) {
                    Index3i tv = mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k)
                        partOf[tv[k]] = partOf[tv[k]] == NoPart || partOf[tv[k]] == i ? i : SeveralParts;
                }
            }
            return partOf;
        }

        /// <summary> called after RejectInvertingPasses restored the mesh (subclasses reset their state that refers to ids) </summary>
        protected virtual void OnPassRolledBack()
        {
        }

        /// <summary>
        /// The number of closed components (connected through edges, without a boundary edge) of mesh with a positive
        /// (a) and a negative (b) signed volume; a volume within 1e-9 area^1.5 of zero counts as neither.
        /// </summary>
        internal static Index2i ClosedComponentSigns(DMesh3 mesh)
        {
            return compute_component_signs(mesh, null, null, out _).Counts;
        }

        static ComponentSigns compute_component_signs(DMesh3 mesh, sbyte[] before, bool[] removed, out bool componentChanged)
        {
            PartLoss none = null;
            return compute_component_signs(mesh, before, removed, out componentChanged, false, ref none);
        }

        // The signs of the closed components. With before (VertexSign of an earlier state), componentChanged is true
        // if a closed component has another sign than most of its vertices had before (by id): catches two components that
        // change sign in opposite directions in the same pass, which leaves the counts unchanged. The ids in removed (true:
        // removed since that state, so possibly reused by a new vertex elsewhere) do not vote; without removed a reused id
        // votes with its old sign, which outvoted a coarse component whose new vertices took the ids of a dense one (#1801)
        // parts: also what is left of each part since partLoss was started (null: start it here)
        static ComponentSigns compute_component_signs(DMesh3 mesh, sbyte[] before, bool[] removed, out bool componentChanged, bool parts, ref PartLoss partLoss)
        {
            // the buffers directly: this runs twice per pass
            DVector<int> edges = mesh.EdgesBuffer, tris = mesh.TrianglesBuffer;
            DVector<double> verts = mesh.VerticesBuffer;
            RefCountVector edgesRef = mesh.EdgesRefCounts, trisRef = mesh.TrianglesRefCounts;
            int NT = mesh.MaxTriangleID, NE = mesh.MaxEdgeID;
            int[] parent = new int[NT];
            for (int t = 0; t < NT; ++t)
                parent[t] = t;
            int find(int t) {
                while (parent[t] != t) {
                    parent[t] = parent[parent[t]];
                    t = parent[t];
                }
                return t;
            }
            var open = new List<int>();
            for (int eid = 0; eid < NE; ++eid) {
                if (edgesRef.isValidUnsafe(eid) == false)
                    continue;
                int ta = edges[4 * eid + 2], tb = edges[4 * eid + 3];
                if (tb == DMesh3.InvalidID) {
                    open.Add(ta);
                } else {
                    int ra = find(ta), rb = find(tb);
                    if (ra != rb)
                        parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
                }
            }
            bool[] isOpen = new bool[NT];
            foreach (int t in open)
                isOpen[find(t)] = true;

            // relative to a vertex of the component (the lowest triangle's first one), so a translation of the
            // mesh changes the volume only by rounding
            int[] origin = new int[NT];
            double[] volume = new double[NT], area = new double[NT];
            long[] votes = (before != null) ? new long[NT] : null;
            double openArea = 0;
            for (int t = 0; t < NT; ++t)
                origin[t] = -1;
            for (int t = 0; t < NT; ++t) {
                if (trisRef.isValidUnsafe(t) == false)
                    continue;
                int r = find(t);
                int va = tris[3 * t], vb = tris[3 * t + 1], vc = tris[3 * t + 2];
                if (isOpen[r]) {
                    double x = verts[3 * va], y = verts[3 * va + 1], z = verts[3 * va + 2];
                    double twiceArea = new Vector3d(verts[3 * vb] - x, verts[3 * vb + 1] - y, verts[3 * vb + 2] - z)
                        .Cross(new Vector3d(verts[3 * vc] - x, verts[3 * vc + 1] - y, verts[3 * vc + 2] - z)).Length;
                    openArea += twiceArea;
                    area[r] += twiceArea;
                    continue;
                }
                if (origin[r] < 0)
                    origin[r] = va;
                int o = 3 * origin[r];
                double ox = verts[o], oy = verts[o + 1], oz = verts[o + 2];
                Vector3d a = new Vector3d(verts[3 * va] - ox, verts[3 * va + 1] - oy, verts[3 * va + 2] - oz);
                Vector3d b = new Vector3d(verts[3 * vb] - ox, verts[3 * vb + 1] - oy, verts[3 * vb + 2] - oz);
                Vector3d c = new Vector3d(verts[3 * vc] - ox, verts[3 * vc + 1] - oy, verts[3 * vc + 2] - oz);
                volume[r] += a.Dot(b.Cross(c));
                area[r] += (b - a).Cross(c - a).Length;
                if (votes != null) {
                    if (va < before.Length && (removed == null || va >= removed.Length || removed[va] == false)) votes[r] += before[va];
                    if (vb < before.Length && (removed == null || vb >= removed.Length || removed[vb] == false)) votes[r] += before[vb];
                    if (vc < before.Length && (removed == null || vc >= removed.Length || removed[vc] == false)) votes[r] += before[vc];
                }
            }
            if (parts) {
                for (int t = 0; t < NT; ++t)
                    parent[t] = trisRef.isValidUnsafe(t) ? find(t) : -1;    // (find(t) <= t, so the ones below t are roots already)
                if (partLoss == null)
                    partLoss = PartLoss.Start(mesh, parent, isOpen, volume, area);
                else
                    partLoss.Measure(mesh, parent, isOpen, volume, area);
            }
            int nPositive = 0, nNegative = 0;
            double total = 0, totalAbs = 0;
            sbyte[] sign = new sbyte[NT];
            componentChanged = false;
            for (int r = 0; r < NT; ++r) {
                if (origin[r] < 0)
                    continue;
                double V = volume[r] / 6, A = area[r] / 2, tol = 1e-9 * A * Math.Sqrt(A);
                total += V;
                totalAbs += Math.Abs(V);
                if (V > tol) { nPositive++; sign[r] = 1; }
                else if (V < -tol) { nNegative++; sign[r] = -1; }
                if (votes != null && votes[r] != 0 && Math.Sign(votes[r]) != sign[r])
                    componentChanged = true;
            }
            var result = new ComponentSigns() { Counts = new Index2i(nPositive, nNegative), Volume = total, AbsVolume = totalAbs, OpenArea = openArea / 2, VertexSign = new sbyte[mesh.MaxVertexID] };
            for (int t = 0; t < NT; ++t) {
                if (trisRef.isValidUnsafe(t) == false)
                    continue;
                int r = find(t);
                if (isOpen[r])
                    continue;
                result.VertexSign[tris[3 * t]] = result.VertexSign[tris[3 * t + 1]] = result.VertexSign[tris[3 * t + 2]] = sign[r];
            }
            return result;
        }


        // subclasses can override these to implement custom behavior...
    }
}
