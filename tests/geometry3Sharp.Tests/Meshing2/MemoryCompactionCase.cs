using System;
using System.Collections.Generic;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The seventh pinned case of <c>MemoryCompaction_BitIdenticalHashes_MatchMaster</c>: a hull domain (no outer ring) whose
    /// convex-hull edges have no input segment (so <c>SavedSources</c> holds <c>Hull</c> sources), a coordinate that is -0.0,
    /// and a <c>WithInputMapping</c> that drops an input vertex strictly inside a hole (so one saved source loses its vertex and
    /// keeps its coordinates detached). It compiles unchanged against master (the tests assembly sees the internal members on both).
    /// </summary>
    internal static class MemoryCompactionCase
    {
        public static ConstrainedMesh2Input Input()
        {
            var input = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(0, 0), new Vector2d(16, -0.0), new Vector2d(16, 16), new Vector2d(-0.0, 16),   // 0..3: hull corners, no segments
                    new Vector2d(4, 4), new Vector2d(12, 4), new Vector2d(12, 12), new Vector2d(4, 12),      // 4..7: hole ring
                    new Vector2d(1, 8),                                                                      // 8: segment end in the domain
                    new Vector2d(-0.0, 0),                                                                   // 9: duplicate of 0, bit pattern differs (-0.0)
                    new Vector2d(8, 8)                                                                       // 10: strictly inside the hole
                }
            };
            input.Rings.Add(new Mesh2Ring(new[] { 4, 5, 6, 7 }, true, 2));
            input.Segments.Add(new Mesh2Segment(8, 10, marker: 42, locked: true));   // its far end is dropped by the mapping
            input.Segments.Add(new Mesh2Segment(9, 8, marker: 7));
            input.Segments.Add(new Mesh2Segment(3, 8, marker: 5));                   // starts at the -0.0 duplicate
            return input;
        }

        internal sealed class Outcome
        {
            public ulong Hash;
            public ConstrainedMesh2 Base, Compact, CompactTwice, Refined, RefinedCompact;
        }

        public static Outcome Run()
        {
            var q = new[] { new Vector2d(0, 0), new Vector2d(8, 8), new Vector2d(1, 8), new Vector2d(2, 2), new Vector2d(20, 20) };
            var o = new Outcome();
            var res = new ConstrainedDelaunayMesh2().Compute(Input());
            ulong h = MemoryCompactionHash.Of(res, q);
            o.Base = res.Mesh;
            var map = new int[10];
            for (int i = 0; i < 10; ++i) map[i] = o.Base.InputToVertex[i];
            o.Compact = o.Base.WithInputMapping(10, map, true);
            h = (h ^ MemoryCompactionHash.OfMesh(o.Compact, q)) * 1099511628211UL;
            // a second mapping over the first: the already detached source is copied, not looked up again
            var map9 = new int[9];
            for (int i = 0; i < 9; ++i) map9[i] = o.Compact.InputToVertex[i];
            o.CompactTwice = o.Compact.WithInputMapping(9, map9, true);
            h = (h ^ MemoryCompactionHash.OfMesh(o.CompactTwice, q)) * 1099511628211UL;
            // hull edges without an input segment become Hull sources in the refinement of the point-set domain
            var refined = new QualityMesh2 { MaxArea = 8.0 }.Refine(o.Base);
            h = (h ^ MemoryCompactionHash.Of(refined, q)) * 1099511628211UL;
            o.Refined = refined.Mesh;
            var refinedCompact = new QualityMesh2 { MaxArea = 8.0 }.Refine(o.Compact);
            h = (h ^ MemoryCompactionHash.Of(refinedCompact, q)) * 1099511628211UL;
            o.RefinedCompact = refinedCompact.Mesh;
            o.Hash = h;
            return o;
        }
    }
}
