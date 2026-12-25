using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T1
{
    /// <summary>
    /// Procedural everyday-scale solid generators for G6 Wave T1 tests (net48-compatible, no mesh files).
    /// </summary>
    internal static class T1TestGeometry
    {
        internal static DMesh3 MakeGridBox(Vector3d min, Vector3d max, int subdiv = 4)
        {
            Vector3d c = 0.5 * (min + max);
            Vector3d ext = 0.5 * (max - min);
            if (subdiv <= 2)
                return new TrivialBox3Generator() { Box = new Box3d(c, ext) }.Generate().MakeDMesh();
            return new GridBox3Generator() { Box = new Box3d(c, ext), EdgeVertices = subdiv }.Generate().MakeDMesh();
        }

        internal static DMesh3 MakeSphere(Vector3d c, double r, int n = 6)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = r, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, c);
            return m;
        }

        internal static DMesh3 MakeTorus(Vector3d c, double major, double minor, int nu = 20, int nv = 12)
        {
            var m = new DMesh3();
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2.0 * Math.PI * i / nu, v = 2.0 * Math.PI * j / nv;
                    double r = major + minor * Math.Cos(v);
                    m.AppendVertex(c + new Vector3d(r * Math.Cos(u), minor * Math.Sin(v), r * Math.Sin(u)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    int a = i * nv + j;
                    int b = ((i + 1) % nu) * nv + j;
                    int cc = ((i + 1) % nu) * nv + (j + 1) % nv;
                    int d = i * nv + (j + 1) % nv;
                    m.AppendTriangle(a, cc, b);
                    m.AppendTriangle(a, d, cc);
                }
            if (T1IndependentOracle.SignedVolume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        internal static DMesh3 CarvePatchHole(DMesh3 src, Vector3d dir, int count)
        {
            var m = new DMesh3(src);
            var scored = new List<KeyValuePair<int, double>>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d c = (m.GetVertex(tv.a) + m.GetVertex(tv.b) + m.GetVertex(tv.c)) / 3.0;
                scored.Add(new KeyValuePair<int, double>(t, c.Dot(dir)));
            }
            scored.Sort((a, b) => b.Value.CompareTo(a.Value));
            for (int i = 0; i < Math.Min(count, scored.Count - 4); ++i)
                m.RemoveTriangle(scored[i].Key);
            return new DMesh3(m, true);
        }

        internal static DMesh3 CarveFacePatchHole(DMesh3 src, Func<Vector3d, bool> pred)
        {
            var m = new DMesh3(src);
            var toRem = new List<int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d c = (m.GetVertex(tv.a) + m.GetVertex(tv.b) + m.GetVertex(tv.c)) / 3.0;
                if (pred(c)) toRem.Add(t);
            }
            foreach (int t in toRem)
                m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }
    }
}
