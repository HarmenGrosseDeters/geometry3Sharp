using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2764: the canonical input order of MeshMiteredOffset must not depend on the frame (exact isometries of the
    // coordinate grid, power-of-two scales) or on the numbering, except inside symmetric classes of the mesh.
    public class MeshMiteredOffsetTests_InvariantOrder
    {
        static (Vector3d[] v, List<Index3i> t) Jittered(int seed)
        {
            var m = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            var rng = new Random(seed);
            var v = new Vector3d[m.MaxVertexID];
            foreach (int i in m.VertexIndices()) { var p = m.GetVertex(i); v[i] = new Vector3d(p.x * (1 + 0.05 * rng.NextDouble()), p.y * (1 + 0.05 * rng.NextDouble()), p.z * (1 + 0.05 * rng.NextDouble())); }
            return (v, m.TriangleIndices().Select(t => m.GetTriangle(t)).ToList());
        }

        static (Vector3d[], List<Index3i>) Run(Vector3d[] v, List<Index3i> t)
        {
            var vv = (Vector3d[])v.Clone(); var tt = new List<Index3i>(t);
            MeshMiteredOffset.canonicalize_input_order(ref vv, ref tt);
            return (vv, tt);
        }

        static Func<Vector3d, Vector3d>[] Frames = {
            p => new Vector3d(-p.x, p.y, p.z),                 // mirror
            p => new Vector3d(-p.y, p.x, p.z),                 // rot90 z
            p => new Vector3d(p.z, p.x, p.y),                  // cyclic axes
            p => new Vector3d(p.x * 4, p.y * 4, p.z * 4),      // 2^k scale
            p => new Vector3d(p.y, -p.x, -p.z),
        };

        [Fact]
        public void CanonicalOrder_IsEquivariantUnderExactFrames_OnAnAsymmetricMesh()
        {
            var (v, t) = Jittered(5);
            var (v0, t0) = Run(v, t);
            foreach (var f in Frames) {
                var vf = v.Select(f).ToArray();
                var (v1, t1) = Run(vf, t);
                Assert.Equal(v0.Length, v1.Length);
                for (int i = 0; i < v0.Length; ++i) Assert.Equal(f(v0[i]), v1[i]);   // same vertex at the same position
                // triangles: same set up to the cyclic rotation (a frame that reverses the orientation leaves the index triples)
                Assert.Equal(t0.Select(x => (x.a, x.b, x.c)), t1.Select(x => (x.a, x.b, x.c)));
            }
        }

        [Fact]
        public void CanonicalOrder_IsIndependentOfTheNumbering_OnAnAsymmetricMesh()
        {
            var (v, t) = Jittered(6);
            var (v0, t0) = Run(v, t);
            var rng = new Random(9);
            for (int rep = 0; rep < 3; ++rep) {
                int n = v.Length;
                var perm = Enumerable.Range(0, n).OrderBy(_ => rng.Next()).ToArray();   // old id -> new id
                var pv = new Vector3d[n];
                for (int i = 0; i < n; ++i) pv[perm[i]] = v[i];
                var pt = t.Select(x => new Index3i(perm[x.a], perm[x.b], perm[x.c])).OrderBy(_ => rng.Next()).ToList();
                var (v1, t1) = Run(pv, pt);
                Assert.Equal(v0, v1);
                Assert.Equal(t0.Select(x => (x.a, x.b, x.c)), t1.Select(x => (x.a, x.b, x.c)));
            }
        }

        [Fact]
        public void CanonicalOrder_OnARotatedMesh_AgreesOnTheColours_UpToTheRoundingOfTheLengths()
        {
            var (v, t) = Jittered(7);
            var (v0, _) = Run(v, t);
            double c = Math.Cos(0.7), s = Math.Sin(0.7);
            var vr = v.Select(p => new Vector3d(c * p.x - s * p.y, s * p.x + c * p.y, p.z)).ToArray();
            var (v1, _) = Run(vr, t);
            int same = 0;
            for (int i = 0; i < v0.Length; ++i) { var q = new Vector3d(c * v0[i].x - s * v0[i].y, s * v0[i].x + c * v0[i].y, v0[i].z); if ((q - v1[i]).Length < 1e-12) ++same; }
            Assert.Equal(v0.Length, same);
        }
    }
}
