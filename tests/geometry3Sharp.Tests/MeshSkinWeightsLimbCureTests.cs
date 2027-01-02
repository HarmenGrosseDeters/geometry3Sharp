using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural regression, soft-part, invariance, determinism, reuse and cancellation tests for MeshSkinWeights
    /// limb-contact and loose-piece cures (#3714).
    /// </summary>
    public class MeshSkinWeightsLimbCureTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, int steps)
        {
            var lo = new Vector3d(x0, y0, z0);
            var hi = new Vector3d(x1, y1, z1);
            return new GridBox3Generator {
                Box = new Box3d((lo + hi) / 2, (hi - lo) / 2),
                EdgeVertices = steps + 1,
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        static DMesh3 GridSheet(int nu, int nv, Func<double, double, Vector3d> posF)
        {
            var m = new DMesh3();
            var vid = new int[nu + 1, nv + 1];
            for (int i = 0; i <= nu; i++)
                for (int j = 0; j <= nv; j++)
                    vid[i, j] = m.AppendVertex(posF(i / (double)nu, j / (double)nv));
            for (int i = 0; i < nu; i++) {
                for (int j = 0; j < nv; j++) {
                    m.AppendTriangle(vid[i, j], vid[i + 1, j], vid[i + 1, j + 1]);
                    m.AppendTriangle(vid[i, j], vid[i + 1, j + 1], vid[i, j + 1]);
                }
            }
            return m;
        }

        static DMesh3 ThickSheet(int nu, int nv, double thick, Func<double, double, Vector3d> posF, Func<double, double, Vector3d> normF)
        {
            var m = new DMesh3();
            var fId = new int[nu + 1, nv + 1];
            var bId = new int[nu + 1, nv + 1];
            for (int i = 0; i <= nu; i++) {
                for (int j = 0; j <= nv; j++) {
                    double u = i / (double)nu, v = j / (double)nv;
                    Vector3d p = posF(u, v);
                    Vector3d n = normF(u, v).Normalized;
                    fId[i, j] = m.AppendVertex(p + n * (0.5 * thick));
                    bId[i, j] = m.AppendVertex(p - n * (0.5 * thick));
                }
            }
            for (int i = 0; i < nu; i++) {
                for (int j = 0; j < nv; j++) {
                    m.AppendTriangle(fId[i, j], fId[i + 1, j], fId[i + 1, j + 1]);
                    m.AppendTriangle(fId[i, j], fId[i + 1, j + 1], fId[i, j + 1]);
                    m.AppendTriangle(bId[i, j], bId[i + 1, j + 1], bId[i + 1, j]);
                    m.AppendTriangle(bId[i, j], bId[i, j + 1], bId[i + 1, j + 1]);
                }
            }
            for (int i = 0; i < nu; i++) {
                m.AppendTriangle(fId[i, 0], bId[i, 0], bId[i + 1, 0]);
                m.AppendTriangle(fId[i, 0], bId[i + 1, 0], fId[i + 1, 0]);
                m.AppendTriangle(fId[i, nv], fId[i + 1, nv], bId[i + 1, nv]);
                m.AppendTriangle(fId[i, nv], bId[i + 1, nv], bId[i, nv]);
            }
            for (int j = 0; j < nv; j++) {
                m.AppendTriangle(fId[0, j], fId[0, j + 1], bId[0, j + 1]);
                m.AppendTriangle(fId[0, j], bId[0, j + 1], bId[0, j]);
                m.AppendTriangle(fId[nu, j], bId[nu, j + 1], fId[nu, j + 1]);
                m.AppendTriangle(fId[nu, j], bId[nu, j], bId[nu, j + 1]);
            }
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var all = new DMesh3();
            foreach (var p in parts) MeshEditor.Append(all, p);
            return all;
        }

        static Segment3d Bone(double x0, double y0, double z0, double x1, double y1, double z1)
            => new Segment3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        static double Share(MeshSkinWeights skin, int v, int bone)
        {
            double sum = 0;
            for (int k = 4 * v; k < 4 * v + 4; k++)
                if (skin.BoneIndex[k] == bone) sum += skin.Weight[k];
            return sum;
        }

        static double GroupShare(MeshSkinWeights skin, int v, int[] groups, int g)
        {
            double sum = 0;
            for (int k = 4 * v; k < 4 * v + 4; k++)
                if (skin.BoneIndex[k] >= 0 && groups[skin.BoneIndex[k]] == g) sum += skin.Weight[k];
            return sum;
        }

        static void AssertWellFormed(MeshSkinWeights skin)
        {
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);
            Assert.Equal(skin.Mesh.MaxVertexID * MeshSkinWeights.BonesPerVertex, skin.Weight.Length);
            foreach (int v in skin.Mesh.VertexIndices()) {
                double sum = 0;
                double prev = double.MaxValue;
                for (int k = 0; k < MeshSkinWeights.BonesPerVertex; k++) {
                    int b = skin.BoneIndex[4 * v + k];
                    double w = skin.Weight[4 * v + k];
                    Assert.True(MathUtil.IsFinite(w));
                    Assert.Equal(b >= 0, w > 0);
                    Assert.True(w <= prev);
                    prev = w;
                    sum += w;
                }
                Assert.Equal(1.0, sum, 12);
            }
        }

        static void AssertFiniteMesh(DMesh3 m)
        {
            Assert.True(m.VertexCount > 0 && m.TriangleCount > 0);
            foreach (int v in m.VertexIndices())
                Assert.True(m.GetVertex(v).IsFinite);
        }

        // Standard upright 13-bone articulated humanoid (height 1.78, Z up):
        // 0=Hips, 1=Spine, 2=Chest, 3=Neck, 4=Head (group 0)
        // 5=LUpperArm, 6=LForeArm (group 1), 7=LThigh, 8=LShin (group 2)
        // 9=RUpperArm, 10=RForeArm (group 3), 11=RThigh, 12=RShin (group 4)
        static DMesh3 BuildHumanoid(out Segment3d[] bones, out int[] groups, out IReadOnlyList<Triangle3d>[] areas)
        {
            var body = new DMesh3();
            MeshEditor.Append(body, Box(-0.16, -0.09, 0.88, 0.16, 0.09, 1.46, 8));   // Trunk
            MeshEditor.Append(body, Box(-0.055, -0.055, 1.45, 0.055, 0.055, 1.54, 4)); // Neck
            MeshEditor.Append(body, Box(-0.095, -0.095, 1.53, 0.095, 0.095, 1.78, 5)); // Head
            MeshEditor.Append(body, Box(0.21, -0.05, 0.84, 0.31, 0.05, 1.42, 6));     // LArm
            MeshEditor.Append(body, Box(-0.31, -0.05, 0.84, -0.21, 0.05, 1.42, 6));   // RArm
            MeshEditor.Append(body, Box(0.03, -0.075, 0.00, 0.16, 0.075, 0.90, 8));   // LLeg
            MeshEditor.Append(body, Box(-0.16, -0.075, 0.00, -0.03, 0.075, 0.90, 8)); // RLeg

            bones = new[] {
                Bone(0, 0, 0.90, 0, 0, 1.08),        // 0 Hips
                Bone(0, 0, 1.08, 0, 0, 1.26),        // 1 Spine
                Bone(0, 0, 1.26, 0, 0, 1.44),        // 2 Chest
                Bone(0, 0, 1.44, 0, 0, 1.53),        // 3 Neck
                Bone(0, 0, 1.53, 0, 0, 1.75),        // 4 Head
                Bone(0.26, 0, 1.38, 0.26, 0, 1.12),  // 5 LUpperArm
                Bone(0.26, 0, 1.12, 0.26, 0, 0.87),  // 6 LForeArm
                Bone(0.095, 0, 0.88, 0.095, 0, 0.46),// 7 LThigh
                Bone(0.095, 0, 0.46, 0.095, 0, 0.04),// 8 LShin
                Bone(-0.26, 0, 1.38, -0.26, 0, 1.12),// 9 RUpperArm
                Bone(-0.26, 0, 1.12, -0.26, 0, 0.87),// 10 RForeArm
                Bone(-0.095, 0, 0.88, -0.095, 0, 0.46),// 11 RThigh
                Bone(-0.095, 0, 0.46, -0.095, 0, 0.04),// 12 RShin
            };
            groups = new[] { 0, 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4 };
            areas = new IReadOnlyList<Triangle3d>[bones.Length];
            Triangle3d[] Quad(double z0, double z1, double hw)
            {
                Vector3d a = new Vector3d(-hw, 0, z0), b = new Vector3d(hw, 0, z0), c = new Vector3d(hw, 0, z1), d = new Vector3d(-hw, 0, z1);
                return new[] { new Triangle3d(a, b, c), new Triangle3d(a, c, d) };
            }
            areas[0] = Quad(0.90, 1.08, 0.13);
            areas[1] = Quad(1.08, 1.26, 0.13);
            areas[2] = Quad(1.26, 1.44, 0.14);
            return body;
        }

        [Fact]
        public void LooseHairAtShoulder_FollowsHeadNotArm()
        {
            // Long hair lock (span > 10% of body height so only the single-bone share rule admits it) anchored on the side of the head
            // and draping onto the left shoulder; on master the lower tip picks up left-arm weight.
            DMesh3 body = BuildHumanoid(out var bones, out var groups, out var areas);
            var hair = ThickSheet(4, 18, 0.018,
                (u, v) => {
                    double x, z;
                    if (v <= 0.30) {
                        double t = v / 0.30;
                        x = 0.02 + 0.082 * t;
                        z = 1.79 - 0.02 * t;
                    } else if (v <= 0.75) {
                        double t = (v - 0.30) / 0.45;
                        x = 0.102;
                        z = 1.77 - 0.24 * t;
                    } else {
                        double t = (v - 0.75) / 0.25;
                        x = 0.102 + 0.105 * t;
                        z = 1.53 - 0.12 * t;
                    }
                    return new Vector3d(x + (u - 0.5) * 0.025, -0.02 + (u - 0.5) * 0.025, z);
                },
                (u, v) => new Vector3d(0.7, 0, 0.7));
            int hStart = body.MaxVertexID;
            MeshEditor.Append(body, hair);
            int hEnd = body.MaxVertexID;

            var skin = new MeshSkinWeights(body, bones) { BoneGroups = groups, BoneAreas = areas, SolidResolution = 90 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            double maxArm = Enumerable.Range(hStart, hEnd - hStart).Max(v => GroupShare(skin, v, groups, 1));
            double minHead = Enumerable.Range(hStart, hEnd - hStart).Min(v => Share(skin, v, 4));
            Assert.Equal(0.0, maxArm);
            Assert.True(minHead > 0.65, $"expected head share > 0.65 on hair lock, got {minHead:F3}");

            var rots = Enumerable.Repeat(Quaterniond.Identity, bones.Length).ToArray();
            var trans = new Vector3d[bones.Length];
            rots[5] = Quaterniond.AxisAngleD(Vector3d.AxisX, 60);
            trans[5] = bones[5].P0 - rots[5] * bones[5].P0;
            AssertFiniteMesh(skin.Deform(rots, trans));
        }

        static DMesh3 VoxelSurface(bool[,,] occ, Vector3d origin, double step, Func<Vector3d, Vector3d> deform = null)
        {
            int nx = occ.GetLength(0), ny = occ.GetLength(1), nz = occ.GetLength(2);
            var vid = new int[nx + 1, ny + 1, nz + 1];
            for (int i = 0; i <= nx; i++)
                for (int j = 0; j <= ny; j++)
                    for (int k = 0; k <= nz; k++)
                        vid[i, j, k] = -1;
            var m = new DMesh3();
            int V(int i, int j, int k)
            {
                int id = vid[i, j, k];
                if (id < 0) {
                    var p = origin + new Vector3d(i * step, j * step, k * step);
                    if (deform != null) p = deform(p);
                    id = vid[i, j, k] = m.AppendVertex(p);
                }
                return id;
            }
            bool Has(int i, int j, int k) => i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz && occ[i, j, k];
            void Quad(int a, int b, int c, int d)
            {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            for (int i = 0; i < nx; i++) {
                for (int j = 0; j < ny; j++) {
                    for (int k = 0; k < nz; k++) {
                        if (!occ[i, j, k]) continue;
                        if (!Has(i - 1, j, k)) Quad(V(i, j, k), V(i, j, k + 1), V(i, j + 1, k + 1), V(i, j + 1, k));
                        if (!Has(i + 1, j, k)) Quad(V(i + 1, j, k), V(i + 1, j + 1, k), V(i + 1, j + 1, k + 1), V(i + 1, j, k + 1));
                        if (!Has(i, j - 1, k)) Quad(V(i, j, k), V(i + 1, j, k), V(i + 1, j, k + 1), V(i, j, k + 1));
                        if (!Has(i, j + 1, k)) Quad(V(i, j + 1, k), V(i, j + 1, k + 1), V(i + 1, j + 1, k + 1), V(i + 1, j + 1, k));
                        if (!Has(i, j, k - 1)) Quad(V(i, j, k), V(i, j + 1, k), V(i + 1, j + 1, k), V(i + 1, j, k));
                        if (!Has(i, j, k + 1)) Quad(V(i, j, k + 1), V(i + 1, j, k + 1), V(i + 1, j + 1, k + 1), V(i, j + 1, k + 1));
                    }
                }
            }
            return m;
        }

        static DMesh3 BuildConnectedFingersContactMesh(out Segment3d[] bones, out int[] groups, out List<int> thighPatchVerts)
        {
            // Single closed manifold connected piece: trunk + thigh column (ix=0..5), shoulder bridge (ix=6..8, iz=30..33),
            // hanging arm (ix=9..11, iz=12..33) and fingers reaching inward (ix=7..8, iz=12..14) whose inner face presses
            // against the thigh wall at x=0.240 (shifted to 0.237 so Marching Cubes fuses the contact across any grid phase).
            const double step = 0.04;
            var occ = new bool[12, 4, 35];
            void Fill(int x0, int x1, int y0, int y1, int z0, int z1)
            {
                for (int x = x0; x <= x1; x++)
                    for (int y = y0; y <= y1; y++)
                        for (int z = z0; z <= z1; z++)
                            occ[x, y, z] = true;
            }
            Fill(0, 5, 0, 3, 0, 34);    // Trunk + thigh
            Fill(6, 8, 1, 2, 30, 33);   // Shoulder bridge
            Fill(9, 11, 1, 2, 12, 33);  // Hanging arm
            Fill(7, 8, 1, 2, 12, 14);   // Fingers pointing toward thigh

            DMesh3 m = VoxelSurface(occ, Vector3d.Zero, step, p => {
                // Press the inner face of the fingers (x == 7*step = 0.28, z <= 0.61) to x=0.237 against the thigh wall at x=0.240
                if (p.z <= 0.61 && Math.Abs(p.x - 7 * step) < 1e-6)
                    return new Vector3d(0.237, p.y, p.z);
                return p;
            });

            bones = new[] {
                Bone(0.12, 0.08, 0.88, 0.12, 0.08, 1.34),   // 0 Trunk (group 0)
                Bone(0.12, 0.08, 0.84, 0.12, 0.08, 0.06),   // 1 Thigh (group 1)
                Bone(0.42, 0.08, 1.30, 0.42, 0.08, 0.54),   // 2 Arm (group 2)
                Bone(0.42, 0.08, 0.54, 0.246, 0.08, 0.54),  // 3 Hand/Fingers (group 2) close to thigh contact
            };
            groups = new[] { 0, 1, 2, 2 };
            thighPatchVerts = m.VertexIndices().Where(v => {
                var p = m.GetVertex(v);
                return Math.Abs(p.x - 0.24) < 1e-6 && p.z >= 0.43 && p.z <= 0.65;
            }).ToList();
            return m;
        }

        [Fact]
        public void LoosePlateAtHip_FollowsTrunkNotThigh()
        {
            // Small hip plate (span <= 10% of body height) straddling the Hips/Spine junction with its bottom edge brushing the left thigh.
            // Because Hips and Spine split the Trunk pull nearly evenly, max single-bone share stays below 55%, so the small-piece rule is what fires.
            DMesh3 body = BuildHumanoid(out var bones, out var groups, out var areas);
            bones[0] = Bone(0, 0, 0.88, 0, 0, 0.96);
            bones[1] = Bone(0, 0, 0.96, 0, 0, 1.26);
            Triangle3d[] Quad(double z0, double z1, double hw)
            {
                Vector3d a = new Vector3d(-hw, 0, z0), b = new Vector3d(hw, 0, z0), c = new Vector3d(hw, 0, z1), d = new Vector3d(-hw, 0, z1);
                return new[] { new Triangle3d(a, b, c), new Triangle3d(a, c, d) };
            }
            areas[0] = Quad(0.88, 0.96, 0.13);
            areas[1] = Quad(0.96, 1.26, 0.13);

            var plate = Box(0.10, -0.102, 0.875, 0.17, -0.078, 1.025, 4);
            int pStart = body.MaxVertexID;
            MeshEditor.Append(body, plate);
            int pEnd = body.MaxVertexID;

            var skin = new MeshSkinWeights(body, bones) { BoneGroups = groups, BoneAreas = areas, SolidResolution = 90 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            double maxLeg = Enumerable.Range(pStart, pEnd - pStart).Max(v => GroupShare(skin, v, groups, 2));
            double minTrunk = Enumerable.Range(pStart, pEnd - pStart).Min(v => GroupShare(skin, v, groups, 0));
            Assert.Equal(0.0, maxLeg);
            Assert.Equal(1.0, minTrunk, 12);
        }

        [Fact]
        public void ArmEnteringBody_DoesNotLetForearmPullTrunk()
        {
            // Upper-arm bone starts inside the trunk box so its 1/8 sample lies inside the trunk while filling < 25% of trunk width along x.
            // Without the XOR endpoint guard in RunsThrough, the 1/8 shortcut marks group 1 as running through the trunk, letting the forearm beside the hip pull it.
            var trunk = Box(-1.0, -0.4, 0.0, 1.0, 0.4, 5.0, 10);
            var upperArm = Box(0.95, -0.25, 3.8, 2.75, 0.25, 4.4, 6);
            var forearm = Box(1.02, -0.25, 1.0, 1.48, 0.25, 3.8, 6);
            var mesh = Join(trunk, upperArm, forearm);
            var bones = new[] {
                Bone(0.0, 0.0, 0.3, 0.0, 0.0, 4.7),    // 0 Trunk (group 0)
                Bone(0.65, 0.0, 4.1, 2.65, 0.0, 4.1),  // 1 UpperArm (group 1): P0 inside trunk, 1/8 sample at x=0.90 inside trunk, within=0.35 < 0.25*2.0
                Bone(1.25, 0.0, 3.6, 1.25, 0.0, 1.2),  // 2 ForeArm (group 1) hanging beside lower trunk
            };
            var skin = new MeshSkinWeights(mesh, bones) { BoneGroups = new[] { 0, 1, 1 }, SolidResolution = 64 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            double maxForearmOnTrunk = Enumerable.Range(0, trunk.MaxVertexID).Max(v => Share(skin, v, 2));
            Assert.Equal(0.0, maxForearmOnTrunk);
        }

        [Fact]
        public void FingersTouchingThigh_RemovesForeignLimbIslandAndHalo()
        {
            // Single connected manifold surface (trunk + thigh + shoulder + arm + fingers grazing thigh within 0.005 m < 1 solid cell).
            // On master the fused solid leaks a strong arm/hand island (> 0.70) and a bleed halo onto the thigh wall.
            // C2a removes both the foreign-limb island and its 2-hop bleed halo by harmonic refill from the surrounding thigh.
            DMesh3 mesh = BuildConnectedFingersContactMesh(out var bones, out var groups, out var thighPatch);
            Assert.NotEmpty(thighPatch);
            var skin = new MeshSkinWeights(mesh, bones) { BoneGroups = groups, SolidResolution = 80 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            double maxArmOnThigh = thighPatch.Max(v => GroupShare(skin, v, groups, 2));
            Assert.True(maxArmOnThigh < 0.08, $"expected arm weight on thigh patch < 0.08 after contact-island + 2-hop halo refill, got {maxArmOnThigh:F3}");
        }

        [Fact]
        public void HeldSwordTouchingThigh_FollowsHandNotLeg()
        {
            // Held sword is a separate bone-free piece gripped against the front of the right hand/forearm (no bone runs inside the sword)
            // while its lower blade angles inward to graze the right thigh within 1 solid cell.
            // On master Marching Cubes fuses the lower blade to the right thigh (> 0.30 leg weight); C1a's single-bone share rule keeps it 100% on the right arm.
            var parts = new[] {
                Box(-0.18, -0.10, 0.85,  0.18, 0.10, 1.45, 6), // Trunk
                Box(-0.10, -0.10, 1.46,  0.10, 0.10, 1.78, 5), // Head
                Box( 0.19, -0.06, 0.80,  0.31, 0.06, 1.42, 6), // Left arm
                Box(-0.31, -0.06, 0.80, -0.19, 0.06, 1.42, 6), // Right arm
                Box( 0.03, -0.08, 0.00,  0.17, 0.08, 0.84, 6), // Left leg
                Box(-0.17, -0.08, 0.00, -0.03, 0.08, 0.84, 6), // Right leg
            };
            // Sword lies in front of the right arm (y in [-0.095, -0.063], outside RArm bone at y=0 and RLeg bone at x=-0.10)
            // Upper grip/blade (z in [0.78, 1.12]) runs flush against the right arm (0.003 gap); lower blade angles into the right thigh corner.
            var sword = Box(-0.27, -0.095, 0.50, -0.23, -0.063, 1.12, 8);
            foreach (int v in sword.VertexIndices()) {
                var p = sword.GetVertex(v);
                if (p.z < 0.76) {
                    double t = (0.76 - p.z) / (0.76 - 0.50);
                    sword.SetVertex(v, new Vector3d(p.x + 0.080 * t, p.y, p.z));
                }
            }
            var mesh = Join(parts);
            int sStart = mesh.MaxVertexID;
            MeshEditor.Append(mesh, sword);
            int sEnd = mesh.MaxVertexID;

            var bones = new[] {
                Bone(0, 0, 0.88, 0, 0, 1.42),       // 0 Trunk (g0)
                Bone(0, 0, 1.48, 0, 0, 1.74),       // 1 Head (g0)
                Bone(0.25, 0, 1.38, 0.25, 0, 0.84), // 2 LArm (g1)
                Bone(0.10, 0, 0.80, 0.10, 0, 0.04), // 3 LLeg (g2)
                Bone(-0.25, 0, 1.38, -0.25, 0, 0.84), // 4 RArm (g3)
                Bone(-0.10, 0, 0.80, -0.10, 0, 0.04), // 5 RLeg (g4)
            };
            var skin = new MeshSkinWeights(mesh, bones) { BoneGroups = new[] { 0, 0, 1, 2, 3, 4 }, SolidResolution = 96 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            double maxLegOnSword = Enumerable.Range(sStart, sEnd - sStart).Max(v => Share(skin, v, 5));
            double minArmOnSword = Enumerable.Range(sStart, sEnd - sStart).Min(v => Share(skin, v, 4));
            Assert.Equal(0.0, maxLegOnSword);
            Assert.Equal(1.0, minArmOnSword, 12);
        }

        [Fact]
        public void TinyWarmSolidBubble_DemotesToColdAndHangsOnMainBody()
        {
            // Large main body (trunk + limb) with a tiny detached thin bubble right next to the trunk whose remeshed solid component has < 300 triangles
            // and < 0.5% of total solid triangles, with an exterior stray limb bone passing through that tiny bubble.
            // Without tiny-bubble demotion, the bubble solves its own isolated heat and gives 100% of the stray bone; with demotion it hangs rigidly on the trunk.
            var mainBody = Box(-0.5, -0.3, 0.0, 0.5, 0.3, 2.0, 10);
            var limb = Box(0.75, -0.15, 0.0, 1.05, 0.15, 1.6, 8);
            var tinyBadge = Box(-0.56, -0.025, 1.0, -0.525, 0.025, 1.05, 2);
            int bStart = mainBody.MaxVertexID + limb.MaxVertexID;
            var mesh = Join(mainBody, limb, tinyBadge);
            int bEnd = mesh.MaxVertexID;

            var bones = new[] {
                Bone(0.0, 0.0, 0.2, 0.0, 0.0, 1.8),          // 0 Trunk (group 0)
                Bone(0.90, 0.0, 0.2, 0.90, 0.0, 1.4),        // 1 Limb (group 1)
                Bone(-0.5425, 0.0, 1.01, -0.5425, 0.0, 1.04) // 2 Tiny bone inside the tiny bubble (group 2)
            };
            var skin = new MeshSkinWeights(mesh, bones) { BoneGroups = new[] { 0, 1, 2 }, SolidResolution = 110 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            double maxBubbleBone = Enumerable.Range(bStart, bEnd - bStart).Max(v => Share(skin, v, 2));
            double minTrunkOnBadge = Enumerable.Range(bStart, bEnd - bStart).Min(v => Share(skin, v, 0));
            Assert.Equal(0.0, maxBubbleBone);
            Assert.True(minTrunkOnBadge > 0.9, $"expected tiny bubble to hang on main trunk (> 0.9), got {minTrunkOnBadge:F3}");
        }

        [Fact]
        public void SoftLooseCape_BendsAcrossSpineAndHips_WithoutTearingBetweenLegs()
        {
            DMesh3 body = BuildHumanoid(out var bones, out var groups, out var areas);
            var cape = GridSheet(10, 18, (u, v) => {
                double x = -0.17 + 0.34 * u;
                double z = 1.44 - (1.44 - 0.45) * v;
                double y = z >= 0.88 ? 0.098 : 0.088 + 0.010 * (z - 0.45) / (0.88 - 0.45);
                return new Vector3d(x, y, z);
            });
            int cStart = body.MaxVertexID;
            MeshEditor.Append(body, cape);
            int cEnd = body.MaxVertexID;

            var skin = new MeshSkinWeights(body, bones) { BoneGroups = groups, BoneAreas = areas, SolidResolution = 96 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            var topVerts = Enumerable.Range(cStart, cEnd - cStart).Where(v => body.GetVertex(v).z > 1.35).ToList();
            var waistVerts = Enumerable.Range(cStart, cEnd - cStart).Where(v => body.GetVertex(v).z > 0.85 && body.GetVertex(v).z < 1.02).ToList();
            Assert.NotEmpty(topVerts);
            Assert.NotEmpty(waistVerts);

            double topChest = topVerts.Average(v => Share(skin, v, 2));
            double waistHips = waistVerts.Average(v => Share(skin, v, 0));
            double maxLegOnCape = Enumerable.Range(cStart, cEnd - cStart).Max(v => Math.Max(GroupShare(skin, v, groups, 2), GroupShare(skin, v, groups, 4)));
            Assert.True(topChest > 0.5, $"upper cape should follow Chest (> 0.5), got {topChest:F3}");
            Assert.True(waistHips > 0.4, $"lower cape should bend with Hips (> 0.4), got {waistHips:F3}");
            Assert.True(maxLegOnCape < 0.05, $"cape should not glue onto legs (< 0.05), got {maxLegOnCape:F3}");
        }

        [Fact]
        public void SoftLooseStrap_BendsFromShoulderToHip()
        {
            DMesh3 body = BuildHumanoid(out var bones, out var groups, out var areas);
            var strap = ThickSheet(14, 3, 0.010,
                (u, v) => new Vector3d(0.13 - 0.27 * u + (v - 0.5) * 0.04, -0.102, 1.45 - 0.55 * u + (v - 0.5) * 0.025),
                (u, v) => new Vector3d(0, -1, 0));
            int sStart = body.MaxVertexID;
            MeshEditor.Append(body, strap);
            int sEnd = body.MaxVertexID;

            var skin = new MeshSkinWeights(body, bones) { BoneGroups = groups, BoneAreas = areas, SolidResolution = 96 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            var topVerts = Enumerable.Range(sStart, sEnd - sStart).Where(v => body.GetVertex(v).z > 1.35).ToList();
            var botVerts = Enumerable.Range(sStart, sEnd - sStart).Where(v => body.GetVertex(v).z < 1.00).ToList();
            Assert.NotEmpty(topVerts);
            Assert.NotEmpty(botVerts);

            double topChest = topVerts.Average(v => Share(skin, v, 2));
            double botHips = botVerts.Average(v => Share(skin, v, 0));
            Assert.True(topChest > 0.55, $"top of strap should follow Chest (> 0.55), got {topChest:F3}");
            Assert.True(botHips > 0.55, $"bottom of strap should follow Hips (> 0.55), got {botHips:F3}");
        }

        [Fact]
        public void OpenTrouserHalves_BendAtKneeAndKeepSeamClosed()
        {
            DMesh3 body = BuildHumanoid(out var bones, out var groups, out var areas);
            DMesh3 MakeHalf(double sideSign)
            {
                var leg = GridSheet(8, 12, (u, v) => {
                    double ang = Math.PI * u;
                    double x = 0.095 + 0.080 * Math.Cos(ang);
                    double y = sideSign * (0.002 + 0.088 * Math.Sin(ang));
                    double z = 0.14 + 0.74 * v;
                    return new Vector3d(x, y, z);
                });
                if (sideSign < 0) leg.ReverseOrientation();
                return leg;
            }
            int fStart = body.MaxVertexID;
            MeshEditor.Append(body, MakeHalf(-1.0));
            int fEnd = body.MaxVertexID;
            int bStart = fEnd;
            MeshEditor.Append(body, MakeHalf(+1.0));
            int bEnd = body.MaxVertexID;

            var skin = new MeshSkinWeights(body, bones) { BoneGroups = groups, BoneAreas = areas, SolidResolution = 96 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            foreach (var range in new[] { (fStart, fEnd), (bStart, bEnd) }) {
                var thighV = Enumerable.Range(range.Item1, range.Item2 - range.Item1).Where(v => body.GetVertex(v).z > 0.56 && body.GetVertex(v).z < 0.78).ToList();
                var shinV = Enumerable.Range(range.Item1, range.Item2 - range.Item1).Where(v => body.GetVertex(v).z < 0.34).ToList();
                double thighAvg = thighV.Average(v => Share(skin, v, 7));
                double shinAvg = shinV.Average(v => Share(skin, v, 8));
                Assert.True(thighAvg > 0.65, $"upper trouser half must bend with thigh (> 0.65), got {thighAvg:F3}");
                Assert.True(shinAvg > 0.75, $"lower trouser half must bend with shin (> 0.75), got {shinAvg:F3}");
            }

            // Bend knee 65 degrees and verify the front/back side seam stays closed (< 1.5% of leg height)
            var rots = Enumerable.Repeat(Quaterniond.Identity, bones.Length).ToArray();
            var trans = new Vector3d[bones.Length];
            rots[8] = Quaterniond.AxisAngleD(Vector3d.AxisX, -65);
            trans[8] = bones[8].P0 - rots[8] * bones[8].P0;
            DMesh3 bent = skin.Deform(rots, trans);
            AssertFiniteMesh(bent);

            int halfCount = fEnd - fStart;
            double maxSeamOpen = 0;
            for (int i = 0; i < halfCount; i++) {
                Vector3d pf = body.GetVertex(fStart + i);
                if (Math.Abs(pf.y) > 0.005) continue;
                int match = Enumerable.Range(bStart, bEnd - bStart)
                    .OrderBy(vb => body.GetVertex(vb).DistanceSquared(new Vector3d(pf.x, -pf.y, pf.z))).First();
                double restGap = pf.Distance(body.GetVertex(match));
                double bentGap = bent.GetVertex(fStart + i).Distance(bent.GetVertex(match));
                maxSeamOpen = Math.Max(maxSeamOpen, Math.Max(0, bentGap - restGap));
            }
            Assert.True(maxSeamOpen < 0.015, $"trouser seam opened by {maxSeamOpen:F4} under 65 deg knee bend");
        }

        [Fact]
        public void NarrowSleeveRingAroundElbow_WrapsBoneAndStaysFlexible()
        {
            // Closed hollow sleeve cuff (span < 10% of body height) wrapping around the left elbow while its inner edge grazes the trunk
            // (so cross-group pull > 0.05 fires). Because the arm bone passes through the hollow center of the cuff, signed winding number is 0
            // (RunsThrough reports no bone inside); only WrapsAnyBone's unsigned solid-angle check keeps C1a from freezing the cuff rigidly.
            DMesh3 body = new DMesh3();
            MeshEditor.Append(body, Box(-0.16, -0.09, 0.88, 0.16, 0.09, 1.46, 8));   // Trunk
            MeshEditor.Append(body, Box(-0.095, -0.095, 1.50, 0.095, 0.095, 1.78, 5)); // Head
            MeshEditor.Append(body, Box(0.175, -0.045, 0.84, 0.255, 0.045, 1.42, 6));  // Left arm close to trunk
            MeshEditor.Append(body, Box(0.03, -0.075, 0.00, 0.16, 0.075, 0.90, 6));    // Left leg
            var bones = new[] {
                Bone(0, 0, 0.90, 0, 0, 1.44),         // 0 Trunk (g0)
                Bone(0, 0, 1.52, 0, 0, 1.75),         // 1 Head (g0)
                Bone(0.215, 0, 1.38, 0.215, 0, 1.12), // 2 LUpperArm (g1)
                Bone(0.215, 0, 1.12, 0.215, 0, 0.87), // 3 LForeArm (g1)
                Bone(0.095, 0, 0.88, 0.095, 0, 0.04), // 4 LLeg (g2)
            };
            var groups = new[] { 0, 0, 1, 1, 2 };

            // Hollow closed cuff (inner radius 0.048, outer radius 0.054 -> outer rim x=0.161, 0.001 m from trunk x=0.160)
            var ring = new DMesh3();
            int nTheta = 16, nZ = 4;
            var outIds = new int[nTheta, nZ + 1];
            var inIds = new int[nTheta, nZ + 1];
            for (int i = 0; i < nTheta; i++) {
                double a = 2.0 * Math.PI * i / nTheta;
                double ca = Math.Cos(a), sa = Math.Sin(a);
                for (int j = 0; j <= nZ; j++) {
                    double z = 1.07 + 0.10 * j / nZ;
                    outIds[i, j] = ring.AppendVertex(new Vector3d(0.215 + 0.054 * ca, 0.054 * sa, z));
                    inIds[i, j] = ring.AppendVertex(new Vector3d(0.215 + 0.048 * ca, 0.048 * sa, z));
                }
            }
            for (int i = 0; i < nTheta; i++) {
                int ni = (i + 1) % nTheta;
                for (int j = 0; j < nZ; j++) {
                    ring.AppendTriangle(outIds[i, j], outIds[ni, j], outIds[ni, j + 1]);
                    ring.AppendTriangle(outIds[i, j], outIds[ni, j + 1], outIds[i, j + 1]);
                    ring.AppendTriangle(inIds[i, j], inIds[ni, j + 1], inIds[ni, j]);
                    ring.AppendTriangle(inIds[i, j], inIds[i, j + 1], inIds[ni, j + 1]);
                }
                ring.AppendTriangle(outIds[i, 0], inIds[i, 0], inIds[ni, 0]);
                ring.AppendTriangle(outIds[i, 0], inIds[ni, 0], outIds[ni, 0]);
                ring.AppendTriangle(outIds[i, nZ], outIds[ni, nZ], inIds[ni, nZ]);
                ring.AppendTriangle(outIds[i, nZ], inIds[ni, nZ], inIds[i, nZ]);
            }
            int rStart = body.MaxVertexID;
            MeshEditor.Append(body, ring);
            int rEnd = body.MaxVertexID;

            var skin = new MeshSkinWeights(body, bones) { BoneGroups = groups, SolidResolution = 96 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            var upperRim = Enumerable.Range(rStart, rEnd - rStart).Where(v => body.GetVertex(v).z > 1.15).ToList();
            var lowerRim = Enumerable.Range(rStart, rEnd - rStart).Where(v => body.GetVertex(v).z < 1.09).ToList();
            Assert.True(upperRim.Average(v => Share(skin, v, 2)) > lowerRim.Average(v => Share(skin, v, 2)) + 0.15,
                "elbow cuff must bend between upper arm and forearm instead of freezing rigidly");
        }

        [Fact]
        public void SmallKneePatch_SingleGroupStaysFlexible()
        {
            // Small bone-free patch (span < 10% of height) sitting across the left knee with no competing limb group.
            // Because no competing bone group pulls it (cross-group guard), C1a leaves it untouched so it bends with both thigh and shin.
            DMesh3 body = BuildHumanoid(out var bones, out var groups, out var areas);
            var patch = GridSheet(5, 8, (u, v) => new Vector3d(0.055 + 0.08 * u, -0.082, 0.40 + 0.12 * v));
            patch.ReverseOrientation();
            int kStart = body.MaxVertexID;
            MeshEditor.Append(body, patch);
            int kEnd = body.MaxVertexID;

            var skin = new MeshSkinWeights(body, bones) { BoneGroups = groups, BoneAreas = areas, SolidResolution = 96 };
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            var topV = Enumerable.Range(kStart, kEnd - kStart).Where(v => body.GetVertex(v).z > 0.49).ToList();
            var botV = Enumerable.Range(kStart, kEnd - kStart).Where(v => body.GetVertex(v).z < 0.43).ToList();
            Assert.True(topV.Average(v => Share(skin, v, 7)) > botV.Average(v => Share(skin, v, 7)) + 0.25,
                "small single-group knee patch must bend across the knee rather than freezing rigidly");
        }

        // Compact upright figure combining loose hair (C1a) and loose hip plate (C1a small)
        // for invariance, determinism, reuse and cancellation checks.
        static MeshSkinWeights BuildCombinedFixture(Similarity s, out int hairStart, out int hairEnd, out int plateStart, out int plateEnd)
        {
            DMesh3 mesh = BuildHumanoid(out var bones, out var groups, out var areas);
            var hair = ThickSheet(3, 14, 0.018,
                (u, v) => {
                    double x, z;
                    if (v <= 0.30) {
                        double t = v / 0.30;
                        x = 0.02 + 0.082 * t;
                        z = 1.79 - 0.02 * t;
                    } else if (v <= 0.75) {
                        double t = (v - 0.30) / 0.45;
                        x = 0.102;
                        z = 1.77 - 0.24 * t;
                    } else {
                        double t = (v - 0.75) / 0.25;
                        x = 0.102 + 0.105 * t;
                        z = 1.53 - 0.12 * t;
                    }
                    return new Vector3d(x + (u - 0.5) * 0.025, -0.02 + (u - 0.5) * 0.025, z);
                },
                (u, v) => new Vector3d(0.7, 0, 0.7));
            hairStart = mesh.MaxVertexID;
            MeshEditor.Append(mesh, hair);
            hairEnd = mesh.MaxVertexID;

            var plate = Box(0.11, -0.105, 0.87, 0.175, -0.078, 1.00, 3);
            plateStart = mesh.MaxVertexID;
            MeshEditor.Append(mesh, plate);
            plateEnd = mesh.MaxVertexID;

            // Avoid axis-aligned plane ties on the Marching Cubes grid under exact similarities
            foreach (int v in mesh.VertexIndices()) {
                var p = mesh.GetVertex(v);
                mesh.SetVertex(v, new Vector3d(p.x + 0.0011 * p.z, p.y + 0.0017 * p.x, p.z + 0.0013 * p.y));
            }
            s = s ?? Similarity.Identity;
            foreach (int v in mesh.VertexIndices()) mesh.SetVertex(v, s.Apply(mesh.GetVertex(v)));
            var tBones = bones.Select(b => new Segment3d(s.Apply(b.P0), s.Apply(b.P1))).ToArray();
            var tAreas = areas.Select(a => a == null ? null : (IReadOnlyList<Triangle3d>)a.Select(t => new Triangle3d(s.Apply(t.V0), s.Apply(t.V1), s.Apply(t.V2))).ToArray()).ToArray();
            return new MeshSkinWeights(mesh, tBones) { BoneGroups = groups, BoneAreas = tAreas, SolidResolution = 64 };
        }

        [Fact]
        public void Determinism_Repeated1And4Threads_AreBitIdentical()
        {
            var skin = BuildCombinedFixture(null, out int h0, out int h1, out int p0, out int p1);
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            var refIdx = (int[])skin.BoneIndex.Clone();
            var refW = (double[])skin.Weight.Clone();
            var groups = skin.BoneGroups.ToArray();
            Assert.Equal(0.0, Enumerable.Range(h0, h1 - h0).Max(v => GroupShare(skin, v, groups, 1)));
            Assert.Equal(0.0, Enumerable.Range(p0, p1 - p0).Max(v => GroupShare(skin, v, groups, 2)));

            // 1-thread serial runs with adversarial item orders match parallel bit-for-bit
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { 0, -1, 7 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    var serial = BuildCombinedFixture(null, out _, out _, out _, out _);
                    Assert.True(serial.Compute());
                    Assert.Equal(refIdx, serial.BoneIndex);
                    Assert.Equal(refW, serial.Weight);
                }
            } finally {
                gParallel.SerialOnThisThread = false;
                gParallel.SerialOrderOnThisThread = 0;
            }

            // 4-thread parallel runs agree bit-for-bit with 1-thread serial
            var indices = new int[4][];
            var weights = new double[4][];
            Parallel.For(0, 4, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i => {
                var par = BuildCombinedFixture(null, out _, out _, out _, out _);
                Assert.True(par.Compute());
                indices[i] = par.BoneIndex;
                weights[i] = par.Weight;
            });
            for (int i = 0; i < 4; i++) {
                Assert.Equal(refIdx, indices[i]);
                Assert.Equal(refW, weights[i]);
            }
        }

        [Fact]
        public void Reuse_SameInstanceTwiceAndAcrossDifferentMeshes_IsBitIdentical()
        {
            var skin = BuildCombinedFixture(null, out _, out _, out _, out _);
            Assert.True(skin.Compute());
            AssertWellFormed(skin);
            var refIdx = (int[])skin.BoneIndex.Clone();
            var refW = (double[])skin.Weight.Clone();

            Assert.True(skin.Compute());
            Assert.Equal(refIdx, skin.BoneIndex);
            Assert.Equal(refW, skin.Weight);

            var smallBox = Box(-1, -1, -1, 1, 1, 1, 3);
            var smallBones = new[] { Bone(-0.5, 0, 0, 0.5, 0, 0) };
            var origMesh = skin.Mesh; var origBones = skin.Bones; var origGroups = skin.BoneGroups; var origAreas = skin.BoneAreas;
            skin.Mesh = smallBox; skin.Bones = smallBones; skin.BoneGroups = null; skin.BoneAreas = null;
            Assert.True(skin.Compute());
            AssertWellFormed(skin);

            skin.Mesh = origMesh; skin.Bones = origBones; skin.BoneGroups = origGroups; skin.BoneAreas = origAreas;
            Assert.True(skin.Compute());
            Assert.Equal(refIdx, skin.BoneIndex);
            Assert.Equal(refW, skin.Weight);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Similarities_PreserveLoosePieceCuresAndExactBitIdentity(string name)
        {
            Similarity s = Similarity.ByName(name);
            var skin = BuildCombinedFixture(s, out int h0, out int h1, out int p0, out int p1);
            Assert.True(skin.Compute(), name);
            AssertWellFormed(skin);

            var groups = skin.BoneGroups.ToArray();
            Assert.Equal(0.0, Enumerable.Range(h0, h1 - h0).Max(v => GroupShare(skin, v, groups, 1)));
            Assert.Equal(0.0, Enumerable.Range(p0, p1 - p0).Max(v => GroupShare(skin, v, groups, 2)));

            if (s.IsExact) {
                var plain = BuildCombinedFixture(null, out _, out _, out _, out _);
                Assert.True(plain.Compute());
                Assert.Equal(plain.BoneIndex, skin.BoneIndex);
                Assert.Equal(plain.Weight, skin.Weight);
            }
        }

        [Fact]
        public void Cancel_StopsInsideNewPieceAndContactSteps()
        {
            // Run serially so the number of Cancel.Cancelled() polls is exact and deterministic across Solid, Heat, BonesInside, Carry, C1a and C2a.
            try {
                gParallel.SerialOnThisThread = true;
                int totalChecks = 0;
                var probe = BuildCombinedFixture(null, out _, out _, out _, out _);
                probe.Cancel = new ProgressCancel(() => { totalChecks++; return false; });
                Assert.True(probe.Compute());
                Assert.True(totalChecks >= 10, $"expected >= 10 cancel polls across pipeline and new steps, got {totalChecks}");

                foreach (int triggerAt in new[] { 1, totalChecks }) {
                    int count = 0;
                    var cancelled = BuildCombinedFixture(null, out _, out _, out _, out _);
                    cancelled.Cancel = new ProgressCancel(() => ++count >= triggerAt);
                    Assert.False(cancelled.Compute());
                    Assert.Equal(MeshSkinWeights.Status.Cancelled, cancelled.ResultStatus);
                    Assert.Null(cancelled.BoneIndex);
                    Assert.Null(cancelled.Weight);
                }

                // Also verify cancellation inside C2a's 40-iteration harmonic refill loop on a limb-contact mesh.
                DMesh3 cMesh = BuildConnectedFingersContactMesh(out var cBones, out var cGroups, out _);
                int contactPolls = 0;
                var cProbe = new MeshSkinWeights(cMesh, cBones) { BoneGroups = cGroups, SolidResolution = 80, Cancel = new ProgressCancel(() => { contactPolls++; return false; }) };
                Assert.True(cProbe.Compute());
                Assert.True(contactPolls >= 40, $"expected >= 40 cancel polls including C2a Jacobi loop, got {contactPolls}");
                int cCount = 0;
                var cCancel = new MeshSkinWeights(cMesh, cBones) { BoneGroups = cGroups, SolidResolution = 80, Cancel = new ProgressCancel(() => ++cCount >= contactPolls - 5) };
                Assert.False(cCancel.Compute());
                Assert.Equal(MeshSkinWeights.Status.Cancelled, cCancel.ResultStatus);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }
    }
}
