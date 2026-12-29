using System;
using System.Collections.Generic;
using g3;

namespace TerrainTilesBenchmark
{
    public enum CrackClosureMode
    {
        None = 0,
        JoiningStrips = 1,   // (a) coarse edge subset of fine + joining strips
        Skirts = 2,          // (b) downward skirt by fixed depth (z - d)
        CommonBottomWall = 3 // (c) vertical wall down to global zBottom below all levels
    }

    public static class CrackClosure
    {
        /// <summary>
        /// Option (a): builds the zero-gap joining strip mesh between a fine seam chain and a coarse seam chain
        /// where every coarse vertex is present in the fine chain (exact bit identity).
        /// Input <paramref name="fineSegs"/> are directed CCW edges from the fine tile's boundary;
        /// <paramref name="coarseSegs"/> are directed CCW edges from the coarse tile's boundary (opposite direction).
        /// The emitted strip triangles have boundary edges exactly matching fineSegs (reversed) and coarseSegs (reversed).
        /// </summary>
        public static DMesh3 BuildJoiningStrip(
            IReadOnlyList<SeamSegment> fineSegs,
            IReadOnlyList<SeamSegment> coarseSegs,
            bool isVertical)
        {
            var mesh = new DMesh3(MeshComponents.None);
            if (fineSegs == null || coarseSegs == null || fineSegs.Count == 0 || coarseSegs.Count == 0)
                return mesh;
            if (fineSegs.Count == coarseSegs.Count)
            {
                bool allMatch = true;
                var map = new HashSet<CrackChecker.ExactDirEdge>();
                foreach (var c in coarseSegs) map.Add(new CrackChecker.ExactDirEdge(c.B, c.A));
                foreach (var f in fineSegs)
                    if (!map.Contains(new CrackChecker.ExactDirEdge(f.A, f.B))) { allMatch = false; break; }
                if (allMatch) return mesh;
            }

            // Build ordered vertex map for the fine side (sort each segment along seam coordinate s).
            double S(Vector3d p) => isVertical ? p.y : p.x;
            var coarsePts = new SortedDictionary<double, Vector3d>();
            foreach (var c in coarseSegs)
            {
                coarsePts[S(c.A)] = c.A;
                coarsePts[S(c.B)] = c.B;
            }

            var vCache = new Dictionary<CrackChecker.ExactPt, int>();
            int GetVid(Vector3d p)
            {
                var k = new CrackChecker.ExactPt(p);
                if (!vCache.TryGetValue(k, out int vid))
                {
                    vid = mesh.AppendVertex(p);
                    vCache[k] = vid;
                }
                return vid;
            }

            // For each coarse segment c = (ca -> cb), collect the fine segments lying within [min(s), max(s)].
            foreach (var c in coarseSegs)
            {
                double s0 = Math.Min(S(c.A), S(c.B));
                double s1 = Math.Max(S(c.A), S(c.B));
                // Fine direction is opposite to coarse direction: from c.B to c.A!
                bool fineAscending = S(c.B) < S(c.A);
                var subPts = new List<Vector3d>();
                foreach (var f in fineSegs)
                {
                    double fa = S(f.A), fb = S(f.B);
                    if (Math.Min(fa, fb) >= s0 - 1e-12 && Math.Max(fa, fb) <= s1 + 1e-12)
                    {
                        subPts.Add(f.A);
                        subPts.Add(f.B);
                    }
                }
                // Deduplicate and order from c.B (start of fine chain) to c.A (end of fine chain).
                var unique = new SortedDictionary<double, Vector3d>();
                foreach (var p in subPts) unique[S(p)] = p;
                var chain = new List<Vector3d>(unique.Values);
                if (!fineAscending) chain.Reverse();
                if (chain.Count < 3) continue; // exact match: zero strip triangles needed

                // To cancel fineSegs (reversed) and coarseSegs (reversed):
                // Fine tile has edges chain[j] -> chain[j+1]. So strip wants chain[j+1] -> chain[j].
                // Coarse tile has edge c.A -> c.B (which is chain[last] -> chain[0]). So strip wants chain[0] -> chain[last].
                // Triangle (chain[0], chain[j+1], chain[j]) gives boundary edges:
                //   chain[j+1] -> chain[j] for j = 1..last-1, chain[1] -> chain[0] (for j=1), chain[0] -> chain[last] (for j=last-1).
                int v0 = GetVid(chain[0]);
                for (int j = 1; j + 1 < chain.Count; ++j)
                {
                    int va = GetVid(chain[j + 1]);
                    int vb = GetVid(chain[j]);
                    mesh.AppendTriangle(v0, va, vb);
                }
            }
            return mesh;
        }

        /// <summary>
        /// Option (b): appends a vertical downward skirt strip of constant drop <paramref name="depth"/>
        /// along the given shared boundary edges (returns a new mesh containing the top surface plus skirts,
        /// leaving the input <paramref name="topMesh"/> unmodified).
        /// </summary>
        public static DMesh3 AddSkirts(DMesh3 topMesh, IReadOnlyList<SeamSegment> sharedSegs, double depth, out int addedTriangles)
        {
            return AppendVerticalDrop(topMesh, sharedSegs, p => p.z - depth, out addedTriangles);
        }

        /// <summary>
        /// Option (c): appends a vertical wall along the given shared boundary edges down to a single global
        /// horizontal plane <paramref name="zBottom"/> strictly below min(z) - margin across all levels.
        /// Returns a new mesh containing the top surface plus the common-bottom wall.
        /// </summary>
        public static DMesh3 AddCommonBottomWall(DMesh3 topMesh, IReadOnlyList<SeamSegment> sharedSegs, double zBottom, out int addedTriangles)
        {
            return AppendVerticalDrop(topMesh, sharedSegs, _ => zBottom, out addedTriangles);
        }

        static DMesh3 AppendVerticalDrop(
            DMesh3 topMesh,
            IReadOnlyList<SeamSegment> sharedSegs,
            Func<Vector3d, double> bottomZF,
            out int addedTriangles)
        {
            var mesh = new DMesh3(topMesh, bCompact: true);
            addedTriangles = 0;
            if (sharedSegs == null || sharedSegs.Count == 0)
                return mesh;

            var topCache = new Dictionary<CrackChecker.ExactPt, int>();
            foreach (int vid in mesh.VertexIndices())
            {
                var k = new CrackChecker.ExactPt(mesh.GetVertex(vid));
                if (!topCache.ContainsKey(k)) topCache[k] = vid;
            }
            var botCache = new Dictionary<CrackChecker.ExactPt, int>();

            int GetTopVid(Vector3d p)
            {
                var k = new CrackChecker.ExactPt(p);
                if (!topCache.TryGetValue(k, out int vid))
                {
                    vid = mesh.AppendVertex(p);
                    topCache[k] = vid;
                }
                return vid;
            }

            int GetBotVid(Vector3d topP)
            {
                var botP = new Vector3d(topP.x, topP.y, bottomZF(topP));
                var k = new CrackChecker.ExactPt(botP);
                if (!botCache.TryGetValue(k, out int vid))
                {
                    vid = mesh.AppendVertex(botP);
                    botCache[k] = vid;
                }
                return vid;
            }

            // For each CCW boundary edge a -> b of the top surface, drop a -> aBot, b -> bBot.
            // Outward normal faces away from the tile interior: triangle (a, aBot, bBot) and (a, bBot, b)
            // share edge b -> a on the top edge, opposite to the top triangle's a -> b!
            foreach (var seg in sharedSegs)
            {
                int va = GetTopVid(seg.A);
                int vb = GetTopVid(seg.B);
                int ba = GetBotVid(seg.A);
                int bb = GetBotVid(seg.B);
                if (mesh.GetVertex(ba).z >= seg.A.z || mesh.GetVertex(bb).z >= seg.B.z)
                    continue;
                // (note: separate wall vertices vs shared top vertices? Sharing top vertices makes the mesh
                // edge-manifold with the top surface! For sharp shading normals in Godot/glTF, Stage 4 splits wall vertices.)
                mesh.AppendTriangle(va, ba, bb);
                mesh.AppendTriangle(va, bb, vb);
                addedTriangles += 2;
            }
            return mesh;
        }
    }
}
