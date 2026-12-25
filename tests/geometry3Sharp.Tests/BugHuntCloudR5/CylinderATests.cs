using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.CylinderA
{
    public class CylinderATests
    {
        static Vector3d FaceNormal(MeshGenerator g, Index3i t, out double area)
        {
            Vector3d a = g.vertices[t.a], b = g.vertices[t.b], c = g.vertices[t.c];
            Vector3d n = (b - a).Cross(c - a);
            area = 0.5 * n.Length;
            return n.Normalized;
        }

        /// <summary> smallest dot product of a triangle's geometric normal with the stored normals of its corners </summary>
        static double WorstAgreement(MeshGenerator g)
        {
            double worst = 2;
            for (int i = 0; i < g.triangles.Count; ++i) {
                Index3i t = g.triangles[i];
                double area;
                Vector3d n = FaceNormal(g, t, out area);
                if (area < 1e-9)
                    continue;
                for (int j = 0; j < 3; ++j) {
                    Vector3d vn = (Vector3d)g.normals[t[j]];
                    worst = Math.Min(worst, n.Dot(vn));
                }
            }
            return worst;
        }

        /// <summary> all corners of the non-degenerate triangles facing along 'outward' must have exactly that unit normal </summary>
        static void CheckFlatFace(string name, MeshGenerator g, Vector3d outward, List<string> problems)
        {
            int found = 0;
            string bad = null;
            for (int i = 0; i < g.triangles.Count; ++i) {
                Index3i t = g.triangles[i];
                double area;
                Vector3d n = FaceNormal(g, t, out area);
                if (area < 1e-9 || n.Dot(outward) < 0.9999)
                    continue;
                found++;
                for (int j = 0; j < 3; ++j) {
                    Vector3d vn = (Vector3d)g.normals[t[j]];
                    if (vn.Distance(outward) > 1e-4)
                        bad = "normal " + vn + ", expected " + outward;
                }
            }
            if (found == 0)
                problems.Add(name + ": no such face");
            if (bad != null)
                problems.Add(name + ": " + bad);
        }

        // Cone: the normal at angle 0 is perpendicular to the slope line (R,0) -> (0,H), so it is (H, R, 0) / sqrt(R^2 + H^2)
        [Fact]
        public void Cone_RingNormalIsPerpendicularToTheSlopeLine()
        {
            const double R = 1, H = 2;
            var g = new ConeGenerator() { BaseRadius = (float)R, Height = (float)H, Slices = 16, NoSharedVertices = true };
            g.Generate();
            Vector3d slope = new Vector3d(-R, H, 0).Normalized;
            Vector3d n = (Vector3d)g.normals[0];
            Assert.True(Math.Abs(n.Dot(slope)) < 1e-5, "normal . slope line = " + n.Dot(slope) + ", expected 0");
            Vector3d expected = new Vector3d(H, R, 0).Normalized;
            Assert.True(n.Distance(expected) < 1e-5, "normal " + n + ", expected " + expected);
        }

        // Frustum and step: the stored normals must be those of the surface, not the horizontal radial direction.
        // 16 slices: facet and surface normal differ by at most 11.25 degrees, so the dot product is above 0.98.
        [Fact]
        public void TaperedAndSteppedSides_NormalsMatchTheSurface()
        {
            var problems = new List<string>();
            var gens = new Dictionary<string, MeshGenerator>();
            gens["open frustum"] = new OpenCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 1, Slices = 16, NoSharedVertices = true };
            gens["capped frustum"] = new CappedCylinderGenerator() { BaseRadius = 2, TopRadius = 1, Height = 1, Slices = 16, NoSharedVertices = true };
            gens["stepped cylinder"] = new VerticalGeneralizedCylinderGenerator() {
                Sections = new MeshGenerator.CircularSection[] {
                    new MeshGenerator.CircularSection(2, 0), new MeshGenerator.CircularSection(2, 1),
                    new MeshGenerator.CircularSection(1, 1), new MeshGenerator.CircularSection(1, 3) },
                Slices = 16, NoSharedVertices = true };
            foreach (KeyValuePair<string, MeshGenerator> kv in gens) {
                double dot = WorstAgreement(kv.Value.Generate());
                if (dot < 0.97)
                    problems.Add(kv.Key + ": vertex normal . face normal = " + dot);
            }
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // Wedge 0..90 degrees: the start face looks along -z, the end face along -x; both normals have length 1
        [Fact]
        public void WedgeFaces_NormalsHaveUnitLength()
        {
            var problems = new List<string>();
            var cyl = new CappedCylinderGenerator() { Height = 1, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true };
            cyl.Generate();
            CheckFlatFace("cylinder start face", cyl, new Vector3d(0, 0, -1), problems);
            CheckFlatFace("cylinder end face", cyl, new Vector3d(-1, 0, 0), problems);
            var cone = new ConeGenerator() { BaseRadius = 1, Height = 2, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true };
            cone.Generate();
            CheckFlatFace("cone start face", cone, new Vector3d(0, 0, -1), problems);
            CheckFlatFace("cone end face", cone, new Vector3d(-1, 0, 0), problems);
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // A cone wedge made with TopRadius = 0 (or BaseRadius = 0): only the direction is checked, not the length
        [Fact]
        public void WedgeFaces_ZeroRadius_NormalIsNotZero()
        {
            var problems = new List<string>();
            for (int k = 0; k < 2; ++k) {
                var g = new CappedCylinderGenerator() { BaseRadius = k, TopRadius = 1 - k, Height = 1, Slices = 5, EndAngleDeg = 90, NoSharedVertices = true };
                g.Generate();
                for (int i = 0; i < g.triangles.Count; ++i) {
                    Index3i t = g.triangles[i];
                    double area;
                    FaceNormal(g, t, out area);
                    if (area < 1e-9)
                        continue;       // the collapsed half of a face
                    for (int j = 0; j < 3; ++j) {
                        if (((Vector3d)g.normals[t[j]]).Length < 1e-3)
                            problems.Add("BaseRadius " + k + ": triangle " + i + " (group " + g.groups[i] + ", area " + area + ") has a zero normal");
                    }
                }
            }
            Assert.True(problems.Count == 0, string.Join("\n", problems));
        }

        // "-1 if not Capped", also when the instance was used with Capped = true before
        [Fact]
        public void GeneralizedCylinder_CapCentersAreResetWithoutCaps()
        {
            var g = new VerticalGeneralizedCylinderGenerator() {
                Sections = new MeshGenerator.CircularSection[] { new MeshGenerator.CircularSection(1, 0), new MeshGenerator.CircularSection(1, 2) },
                Slices = 8, NoSharedVertices = false };
            g.Generate();
            Assert.Equal(16, g.startCapCenterIndex);
            Assert.Equal(17, g.endCapCenterIndex);
            g.Capped = false;
            g.Generate();
            Assert.Equal(16, g.vertices.Count);
            Assert.Equal(-1, g.startCapCenterIndex);
            Assert.Equal(-1, g.endCapCenterIndex);
        }

        // sides 1 (2 * 8 triangles), bottom cap 2 (8), top cap 3 (8); WantGroups is true by default
        [Fact]
        public void CappedCylinder_SimpleMeshKeepsTheGroups()
        {
            SimpleMesh m = new CappedCylinderGenerator() { Slices = 8 }.Generate().MakeSimpleMesh();
            Assert.True(m.HasTriangleGroups);
            int[] count = new int[6];
            for (int i = 0; i < m.TriangleCount; ++i)
                count[m.GetTriangleGroup(i)]++;
            Assert.Equal(new int[] { 0, 16, 8, 8, 0, 0 }, count);
        }

        // "Append the generated vertices and triangles to m": the second part must use its own vertices
        [Fact]
        public void MakeMesh_SimpleMesh_SecondPartUsesItsOwnVertices()
        {
            var a = new CappedCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Slices = 8 };
            var b = new CappedCylinderGenerator() { BaseRadius = 2, TopRadius = 2, Slices = 8 };
            var m = new SimpleMesh();
            a.Generate().MakeMesh(m);
            b.Generate().MakeMesh(m);
            int nA = a.triangles.Count;
            Assert.Equal(nA + b.triangles.Count, m.TriangleCount);
            int wrong = 0;
            for (int i = 0; i < b.triangles.Count; ++i) {
                Index3i t = m.GetTriangle(nA + i), s = b.triangles[i];
                for (int j = 0; j < 3; ++j) {
                    if (m.GetVertex(t[j]).Distance(b.vertices[s[j]]) > 1e-9) {
                        wrong++;
                        break;
                    }
                }
            }
            Assert.True(wrong == 0, wrong + " of " + b.triangles.Count + " triangles of the second cylinder use vertices of the first");
        }

        // Angles given from 90 down to 0: the same quarter as 0..90. Volume = 4 * sin(22.5 deg) / 2 * height
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void CappedCylinder_DescendingAngles_PositiveVolume()
        {
            var g = new CappedCylinderGenerator() { StartAngleDeg = 90, EndAngleDeg = 0, Slices = 5, Height = 1 };
            g.Generate();
            double vol = 0;
            for (int i = 0; i < g.triangles.Count; ++i) {
                Index3i t = g.triangles[i];
                Vector3d a = g.vertices[t.a], b = g.vertices[t.b], c = g.vertices[t.c];
                vol += a.Dot(b.Cross(c)) / 6;
            }
            double expected = 2 * Math.Sin(Math.PI / 8);
            Assert.True(Math.Abs(vol - expected) < 1e-4, "signed volume " + vol + ", expected " + expected);
        }
    }
}
