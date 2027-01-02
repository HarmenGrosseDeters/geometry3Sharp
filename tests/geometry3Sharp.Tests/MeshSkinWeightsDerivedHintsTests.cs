using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Bone-only derivation of default <see cref="MeshSkinWeights.BoneGroups"/> and trunk-width <see cref="MeshSkinWeights.BoneAreas"/>:
    /// connected and disconnected rigs, collar and hip bridges, straight T-pose clavicles, tail-base fringe snap, satellite fingers/twists/cloth,
    /// order/direction/similarity invariance, joint gaps, unrecognised abstentions matching plain weights bit for bit, degenerate and duplicate bones,
    /// caller-hints precedence, opt-out bit-for-bit equality, thread determinism, reuse, and cancellation.
    /// </summary>
    public class MeshSkinWeightsDerivedHintsTests
    {
        static DMesh3 Box(Vector3d lo, Vector3d hi, int steps = 4)
        {
            var gen = new GridBox3Generator {
                Box = new Box3d((lo + hi) / 2, (hi - lo) / 2),
                EdgeVertices = steps + 1,
                NoSharedVertices = false
            };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var all = new DMesh3();
            var editor = new MeshEditor(all);
            foreach (var p in parts) editor.AppendMesh(p);
            return all;
        }

        static Segment3d Bone(double x0, double y0, double z0, double x1, double y1, double z1)
            => new Segment3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1));

        static double[] Row(MeshSkinWeights skin, int v)
        {
            var row = new double[skin.Bones.Count];
            for (int k = v * MeshSkinWeights.BonesPerVertex; k < (v + 1) * MeshSkinWeights.BonesPerVertex; k++)
                if (skin.BoneIndex[k] >= 0) row[skin.BoneIndex[k]] += skin.Weight[k];
            return row;
        }

        static void AssertWellFormed(MeshSkinWeights skin)
        {
            Assert.Equal(MeshSkinWeights.Status.Success, skin.ResultStatus);
            Assert.Equal(skin.Mesh.MaxVertexID * MeshSkinWeights.BonesPerVertex, skin.Weight.Length);
            for (int v = 0; v < skin.Mesh.MaxVertexID; v++) {
                var bones = skin.BoneIndex.Skip(v * MeshSkinWeights.BonesPerVertex).Take(MeshSkinWeights.BonesPerVertex).ToArray();
                var weights = skin.Weight.Skip(v * MeshSkinWeights.BonesPerVertex).Take(MeshSkinWeights.BonesPerVertex).ToArray();
                if (!skin.Mesh.IsVertex(v)) { Assert.All(bones, b => Assert.Equal(-1, b)); continue; }
                Assert.Equal(1.0, weights.Sum(), 12);
                Assert.True(bones[0] >= 0);
                for (int k = 0; k < bones.Length; k++) {
                    Assert.Equal(bones[k] >= 0, weights[k] > 0);
                    Assert.True(MathUtil.IsFinite(weights[k]));
                    if (k > 0) Assert.True(weights[k] <= weights[k - 1], "strongest first");
                    if (k > 0) Assert.True(bones[k - 1] >= 0 || bones[k] < 0, "no gap in run");
                }
                Assert.Equal(bones.Count(b => b >= 0), bones.Where(b => b >= 0).Distinct().Count());
            }
        }

        /// <summary>
        /// Procedural wide-torso biped mesh: wide trunk, two touching legs (0.02 gap so solid fuses them), and two A-pose arms close to the flanks.
        /// </summary>
        static DMesh3 WideBipedMesh(int steps = 5)
        {
            var torso = Box(new Vector3d(-1.05, -0.35, 3.0), new Vector3d(1.05, 0.35, 6.2), steps);
            var head = Box(new Vector3d(-0.35, -0.35, 6.2), new Vector3d(0.35, 0.35, 7.6), 3);
            var legL = Box(new Vector3d(-0.95, -0.30, 0.0), new Vector3d(-0.01, 0.30, 3.15), steps);
            var legR = Box(new Vector3d(0.01, -0.30, 0.0), new Vector3d(0.95, 0.30, 3.15), steps);
            var armL = Box(new Vector3d(-1.55, -0.25, 3.2), new Vector3d(-1.06, 0.25, 6.0), steps);
            var armR = Box(new Vector3d(1.06, -0.25, 3.2), new Vector3d(1.55, 0.25, 6.0), steps);
            var mesh = Join(torso, head, legL, legR, armL, armR);
            // Slight skew avoids axis-aligned marching-cubes tie planes
            foreach (int v in mesh.VertexIndices()) {
                var p = mesh.GetVertex(v);
                mesh.SetVertex(v, new Vector3d(p.x + 0.0013 * p.z, p.y + 0.0021 * p.x, p.z + 0.0017 * p.y));
            }
            return mesh;
        }

        /// <summary>
        /// Single closed box enveloping any test skeleton, for fast closed-mesh invariance and abstention tests.
        /// </summary>
        static DMesh3 HullBoxFor(IReadOnlyList<Segment3d> bones, int steps = 5)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (var b in bones) { box.Contain(b.P0); box.Contain(b.P1); }
            double pad = Math.Max(0.25 * box.DiagonalLength, 0.5);
            return Box(box.Min - new Vector3d(pad, pad, pad), box.Max + new Vector3d(pad, pad, pad), steps);
        }

        /// <summary>
        /// Connected 21-bone A-pose biped with hip bridges and shoulder collars:
        /// 0..4 spine (Hips, Spine, Chest, Neck, Head), 5..6 hip bridges (L, R),
        /// 7..9 legL, 10..12 legR, 13..14 collars (L, R), 15..17 armL, 18..20 armR.
        /// </summary>
        static Segment3d[] ConnectedBridgeBiped() => new[] {
            // 0..4 spine
            Bone(0, 0, 3.2, 0, 0, 4.1),
            Bone(0, 0, 4.1, 0, 0, 5.0),
            Bone(0, 0, 5.0, 0, 0, 5.9),
            Bone(0, 0, 5.9, 0, 0, 6.4),
            Bone(0, 0, 6.4, 0, 0, 7.3),
            // 5..6 hip bridges (L, R)
            Bone(0, 0, 3.2, -0.50, 0, 3.0),
            Bone(0, 0, 3.2,  0.50, 0, 3.0),
            // 7..9 left leg
            Bone(-0.50, 0, 3.0, -0.50, 0, 1.7),
            Bone(-0.50, 0, 1.7, -0.50, 0, 0.5),
            Bone(-0.50, 0, 0.5, -0.50, 0.35, 0.2),
            // 10..12 right leg
            Bone(0.50, 0, 3.0, 0.50, 0, 1.7),
            Bone(0.50, 0, 1.7, 0.50, 0, 0.5),
            Bone(0.50, 0, 0.5, 0.50, 0.35, 0.2),
            // 13..14 collars (L, R)
            Bone(0, 0, 5.9, -1.25, 0, 5.8),
            Bone(0, 0, 5.9,  1.25, 0, 5.8),
            // 15..17 left arm (A-pose downward alongside torso flank)
            Bone(-1.25, 0, 5.8, -1.30, 0, 4.7),
            Bone(-1.30, 0, 4.7, -1.32, 0, 3.8),
            Bone(-1.32, 0, 3.8, -1.32, 0, 3.3),
            // 18..20 right arm
            Bone(1.25, 0, 5.8, 1.30, 0, 4.7),
            Bone(1.30, 0, 4.7, 1.32, 0, 3.8),
            Bone(1.32, 0, 3.8, 1.32, 0, 3.3),
        };

        /// <summary>
        /// Disconnected 17-bone biped (legs and arms detached laterally from the spine, Mixamo/SMPL layout):
        /// 0..4 spine, 5..7 legL, 8..10 legR, 11..13 armL, 14..16 armR.
        /// </summary>
        static Segment3d[] DisconnectedBiped() => new[] {
            // 0..4 spine
            Bone(0, 0, 3.2, 0, 0, 4.1),
            Bone(0, 0, 4.1, 0, 0, 5.0),
            Bone(0, 0, 5.0, 0, 0, 5.9),
            Bone(0, 0, 5.9, 0, 0, 6.4),
            Bone(0, 0, 6.4, 0, 0, 7.3),
            // 5..7 left leg
            Bone(-0.50, 0, 3.0, -0.50, 0, 1.7),
            Bone(-0.50, 0, 1.7, -0.50, 0, 0.5),
            Bone(-0.50, 0, 0.5, -0.50, 0.35, 0.2),
            // 8..10 right leg
            Bone(0.50, 0, 3.0, 0.50, 0, 1.7),
            Bone(0.50, 0, 1.7, 0.50, 0, 0.5),
            Bone(0.50, 0, 0.5, 0.50, 0.35, 0.2),
            // 11..13 left arm (A-pose angling outward from shoulder to hand)
            Bone(-0.85, 0, 5.8, -1.35, 0, 4.8),
            Bone(-1.35, 0, 4.8, -1.75, 0, 3.9),
            Bone(-1.75, 0, 3.9, -1.95, 0, 3.5),
            // 14..16 right arm
            Bone(0.85, 0, 5.8, 1.35, 0, 4.8),
            Bone(1.35, 0, 4.8, 1.75, 0, 3.9),
            Bone(1.75, 0, 3.9, 1.95, 0, 3.5),
        };

        /// <summary>
        /// Connected T-pose biped with 4-bone arms (clavicle + upper arm + forearm + hand) to test straight clavicles.
        /// 0..4 spine, 5..6 hip bridges, 7..9 legL, 10..12 legR, 13..14 clavicles, 15..17 armL, 18..20 armR.
        /// </summary>
        static Segment3d[] StraightTposeClavicleBiped(double clavicleLen, double upperArmLen)
        {
            double s = clavicleLen;
            double e = s + upperArmLen;
            double w = e + 1.0;
            double h = w + 0.5;
            return new[] {
                Bone(0, 0, 3.2, 0, 0, 4.1),
                Bone(0, 0, 4.1, 0, 0, 5.0),
                Bone(0, 0, 5.0, 0, 0, 5.9),
                Bone(0, 0, 5.9, 0, 0, 6.4),
                Bone(0, 0, 6.4, 0, 0, 7.3),
                Bone(0, 0, 3.2, -0.50, 0, 3.0),
                Bone(0, 0, 3.2,  0.50, 0, 3.0),
                Bone(-0.50, 0, 3.0, -0.50, 0, 1.7),
                Bone(-0.50, 0, 1.7, -0.50, 0, 0.5),
                Bone(-0.50, 0, 0.5, -0.50, 0.35, 0.2),
                Bone(0.50, 0, 3.0, 0.50, 0, 1.7),
                Bone(0.50, 0, 1.7, 0.50, 0, 0.5),
                Bone(0.50, 0, 0.5, 0.50, 0.35, 0.2),
                // straight horizontal clavicles along +/-X
                Bone(0, 0, 5.9, -s, 0, 5.9),
                Bone(0, 0, 5.9,  s, 0, 5.9),
                // straight T-pose arms collinear with clavicles
                Bone(-s, 0, 5.9, -e, 0, 5.9),
                Bone(-e, 0, 5.9, -w, 0, 5.9),
                Bone(-w, 0, 5.9, -h, 0, 5.9),
                Bone(s, 0, 5.9, e, 0, 5.9),
                Bone(e, 0, 5.9, w, 0, 5.9),
                Bone(w, 0, 5.9, h, 0, 5.9),
            };
        }

        static void AssertSameGroupPartition(IReadOnlyList<int> expected, IReadOnlyList<int> actual, int[] oldToNew)
        {
            Assert.NotNull(expected);
            Assert.NotNull(actual);
            Assert.Equal(expected.Count, actual.Count);
            for (int i = 0; i < expected.Count; i++) {
                Assert.Equal(expected[i] == 0, actual[oldToNew[i]] == 0);
                for (int j = i + 1; j < expected.Count; j++) {
                    Assert.Equal(expected[i] == expected[j], actual[oldToNew[i]] == actual[oldToNew[j]]);
                }
            }
        }

        [Fact]
        public void ConnectedBipedWithBridges_DerivesGroupsAndTrunkWidthAndKeepsTorsoFlanks()
        {
            var mesh = WideBipedMesh();
            var bones = ConnectedBridgeBiped();

            var derived = new MeshSkinWeights(mesh, bones) { SolidResolution = 48 };
            Assert.True(derived.Compute(), derived.ResultStatus.ToString());
            AssertWellFormed(derived);

            Assert.NotNull(derived.DerivedBoneGroups);
            Assert.Equal(bones.Length, derived.DerivedBoneGroups.Count);
            Assert.Equal("", derived.DerivedHintsReason);
            // Spine (0..4), hip bridges (5..6), and collars (13..14) stay in trunk group 0
            foreach (int b in new[] { 0, 1, 2, 3, 4, 5, 6, 13, 14 })
                Assert.Equal(0, derived.DerivedBoneGroups[b]);
            // Four distinct limb groups for LL (7..9), RL (10..12), LA (15..17), RA (18..20)
            int gLL = derived.DerivedBoneGroups[7];
            int gRL = derived.DerivedBoneGroups[10];
            int gLA = derived.DerivedBoneGroups[15];
            int gRA = derived.DerivedBoneGroups[18];
            Assert.Equal(4, new[] { gLL, gRL, gLA, gRA }.Where(g => g > 0).Distinct().Count());
            foreach (int b in new[] { 7, 8, 9 }) Assert.Equal(gLL, derived.DerivedBoneGroups[b]);
            foreach (int b in new[] { 10, 11, 12 }) Assert.Equal(gRL, derived.DerivedBoneGroups[b]);
            foreach (int b in new[] { 15, 16, 17 }) Assert.Equal(gLA, derived.DerivedBoneGroups[b]);
            foreach (int b in new[] { 18, 19, 20 }) Assert.Equal(gRA, derived.DerivedBoneGroups[b]);

            // Trunk spine bones 0, 1, 2 receive derived trunk width; neck (3) and head (4) do not
            Assert.Equal(new[] { 0, 1, 2 }, derived.DerivedBoneAreaIndices.ToArray());

            // Compare against plain (non-derived) weights: derived hints keep touching legs separate AND torso flanks on trunk
            var plain = new MeshSkinWeights(mesh, bones) { SolidResolution = 48, BoneGroups = new int[bones.Length] };
            Assert.True(plain.Compute());

            // Torso flank vertices (|x| > 0.85, z in [3.8, 5.2], belonging to torso piece)
            var flanks = mesh.VertexIndices().Where(v => {
                var p = mesh.GetVertex(v);
                return Math.Abs(p.x) > 0.85 && Math.Abs(p.x) < 1.07 && p.z > 3.8 && p.z < 5.2;
            }).ToList();
            Assert.True(flanks.Count >= 8);
            double derivedFlankTrunk = flanks.Average(v => {
                var r = Row(derived, v);
                return r[0] + r[1] + r[2] + r[5] + r[6] + r[13] + r[14];
            });
            double plainFlankTrunk = flanks.Average(v => {
                var r = Row(plain, v);
                return r[0] + r[1] + r[2] + r[5] + r[6] + r[13] + r[14];
            });
            Assert.True(derivedFlankTrunk > 0.70, $"derived flank trunk share={derivedFlankTrunk:F3} (plain={plainFlankTrunk:F3})");
            Assert.True(derivedFlankTrunk > plainFlankTrunk + 0.25, $"expected clear torso-flank gain over plain ({plainFlankTrunk:F3} -> {derivedFlankTrunk:F3})");

            // No vertex follows both left and right legs under derived hints (plain fails this because legs are 0.02 apart)
            bool plainSharesLegs = mesh.VertexIndices().Any(v => {
                var r = Row(plain, v);
                return (r[7] + r[8] + r[9]) > 0.1 && (r[10] + r[11] + r[12]) > 0.1;
            });
            Assert.True(plainSharesLegs, "plain solve should bleed between touching legs");
            foreach (int v in mesh.VertexIndices()) {
                var r = Row(derived, v);
                double ll = r[7] + r[8] + r[9], rl = r[10] + r[11] + r[12];
                Assert.True(ll == 0 || rl == 0, $"derived weights should never mix left ({ll:F3}) and right ({rl:F3}) leg");
            }
        }

        [Fact]
        public void SeparateDisconnectedBiped_DerivesGroupsAndTrunkWidth()
        {
            var bones = DisconnectedBiped();
            var mesh = HullBoxFor(bones, 4);
            var skin = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
            Assert.True(skin.Compute(), skin.ResultStatus.ToString());
            AssertWellFormed(skin);

            Assert.NotNull(skin.DerivedBoneGroups);
            Assert.Equal("", skin.DerivedHintsReason);
            for (int b = 0; b < 5; b++) Assert.Equal(0, skin.DerivedBoneGroups[b]);
            int gLL = skin.DerivedBoneGroups[5], gRL = skin.DerivedBoneGroups[8];
            int gLA = skin.DerivedBoneGroups[11], gRA = skin.DerivedBoneGroups[14];
            Assert.Equal(4, new[] { gLL, gRL, gLA, gRA }.Where(g => g > 0).Distinct().Count());
            foreach (int b in new[] { 5, 6, 7 }) Assert.Equal(gLL, skin.DerivedBoneGroups[b]);
            foreach (int b in new[] { 8, 9, 10 }) Assert.Equal(gRL, skin.DerivedBoneGroups[b]);
            foreach (int b in new[] { 11, 12, 13 }) Assert.Equal(gLA, skin.DerivedBoneGroups[b]);
            foreach (int b in new[] { 14, 15, 16 }) Assert.Equal(gRA, skin.DerivedBoneGroups[b]);
            Assert.Equal(new[] { 0, 1, 2 }, skin.DerivedBoneAreaIndices.ToArray());
        }

        [Fact]
        public void StraightTposeClavicles_ShortActAsBridge_LongerThanUpperArmStaysInArm()
        {
            // Short straight T-pose clavicle (0.6 < 0.75 * 1.2): recognised as trunk bridge and widens torso
            var shortClav = StraightTposeClavicleBiped(clavicleLen: 0.6, upperArmLen: 1.2);
            var shortMesh = HullBoxFor(shortClav, 3);
            var skinShort = new MeshSkinWeights(shortMesh, shortClav) { ClosedMesh = shortMesh };
            Assert.True(skinShort.Compute());
            Assert.NotNull(skinShort.DerivedBoneGroups);
            Assert.Equal(0, skinShort.DerivedBoneGroups[13]);
            Assert.Equal(0, skinShort.DerivedBoneGroups[14]);
            Assert.True(skinShort.DerivedBoneGroups[15] > 0);
            Assert.True(skinShort.DerivedBoneGroups[18] > 0);
            Assert.NotEmpty(skinShort.DerivedBoneAreaIndices);

            // Straight T-pose clavicle longer than upper arm (1.3 > 1.2): documented limit, stays part of arm
            var longClav = StraightTposeClavicleBiped(clavicleLen: 1.3, upperArmLen: 1.2);
            var longMesh = HullBoxFor(longClav, 3);
            var skinLong = new MeshSkinWeights(longMesh, longClav) { ClosedMesh = longMesh };
            Assert.True(skinLong.Compute());
            Assert.NotNull(skinLong.DerivedBoneGroups);
            Assert.Equal(skinLong.DerivedBoneGroups[15], skinLong.DerivedBoneGroups[13]);
            Assert.Equal(skinLong.DerivedBoneGroups[18], skinLong.DerivedBoneGroups[14]);
            Assert.True(skinLong.DerivedBoneGroups[13] > 0);
        }

        [Fact]
        public void TailBaseFringeSnap_ExcludesTailFromDerivedTrunkWidth()
        {
            // Quadruped/dinosaur connected rig: tail (0, 1) extends behind hips (2) while hip bridges angle slightly back
            var bones = new[] {
                // 0..1 tail
                Bone(0, -3.5, 2.0, 0, -2.0, 2.0),
                Bone(0, -2.0, 2.0, 0, -0.5, 2.0), // TailBase (ends at hips joint y=-0.5)
                // 2..5 spine + neck + head
                Bone(0, -0.5, 2.0, 0,  0.5, 2.0), // Hips
                Bone(0,  0.5, 2.0, 0,  1.6, 2.0), // Torso
                Bone(0,  1.6, 2.0, 0,  2.3, 2.4), // Neck
                Bone(0,  2.3, 2.4, 0,  3.1, 2.4), // Head
                // 6..7 hip bridges (slightly angled back by 0.15 so corner projects slightly onto TailBase!)
                Bone(0, -0.5, 2.0, -0.7, -0.65, 1.9),
                Bone(0, -0.5, 2.0,  0.7, -0.65, 1.9),
                // 8..10 hind legs L, 11..13 hind legs R
                Bone(-0.7, -0.65, 1.9, -0.7, -0.65, 1.0),
                Bone(-0.7, -0.65, 1.0, -0.7, -0.65, 0.2),
                Bone(-0.7, -0.65, 0.2, -0.7, -0.35, 0.1),
                Bone( 0.7, -0.65, 1.9,  0.7, -0.65, 1.0),
                Bone( 0.7, -0.65, 1.0,  0.7, -0.65, 0.2),
                Bone( 0.7, -0.65, 0.2,  0.7, -0.35, 0.1),
                // 14..15 shoulder bridges
                Bone(0, 1.6, 2.0, -0.7, 1.6, 1.9),
                Bone(0, 1.6, 2.0,  0.7, 1.6, 1.9),
                // 16..18 front legs L, 19..21 front legs R
                Bone(-0.7, 1.6, 1.9, -0.7, 1.6, 1.0),
                Bone(-0.7, 1.6, 1.0, -0.7, 1.6, 0.2),
                Bone(-0.7, 1.6, 0.2, -0.7, 1.9, 0.1),
                Bone( 0.7, 1.6, 1.9,  0.7, 1.6, 1.0),
                Bone( 0.7, 1.6, 1.0,  0.7, 1.6, 0.2),
                Bone( 0.7, 1.6, 0.2,  0.7, 1.9, 0.1),
            };
            var mesh = HullBoxFor(bones, 3);
            var skin = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            Assert.NotNull(skin.DerivedBoneGroups);
            Assert.Equal(0, skin.DerivedBoneGroups[0]);
            Assert.Equal(0, skin.DerivedBoneGroups[1]);
            // TailBase (index 1) must be snapped off; only Hips (2) and Torso (3) get derived trunk areas
            Assert.DoesNotContain(1, skin.DerivedBoneAreaIndices);
            Assert.Contains(2, skin.DerivedBoneAreaIndices);
            Assert.Contains(3, skin.DerivedBoneAreaIndices);
        }

        [Fact]
        public void DetachedFingersTwistBonesAndCloth_AttachToLimbsWhileClothStaysTrunk()
        {
            var list = ConnectedBridgeBiped().ToList();
            int fingerL = list.Count;
            // Detached finger near left hand (-1.32, 0, 3.3)
            list.Add(Bone(-1.38, 0.08, 3.25, -1.40, 0.08, 3.05));
            list.Add(Bone(-1.40, 0.08, 3.05, -1.40, 0.08, 2.90));
            int twistL = list.Count;
            // Parallel twist bone slightly offset beside left upper arm (bone 15: (-1.25,0,5.8)->(-1.30,0,4.7))
            list.Add(Bone(-1.26, 0.06, 5.65, -1.29, 0.06, 4.85));
            int skirtFront = list.Count;
            // Skirt chain attached to hips (0,0,3.2) hanging down in front of the trunk
            list.Add(Bone(0, 0, 3.2, 0, 0.55, 2.2));
            list.Add(Bone(0, 0.55, 2.2, 0, 0.65, 1.1));
            int ponytail = list.Count;
            // Ponytail attached to head (0,0,7.3) hanging behind the neck
            list.Add(Bone(0, 0, 7.3, 0, -0.5, 6.6));
            list.Add(Bone(0, -0.5, 6.6, 0, -0.6, 5.6));

            var bones = list.ToArray();
            var mesh = HullBoxFor(bones, 3);
            var skin = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
            Assert.True(skin.Compute());
            Assert.NotNull(skin.DerivedBoneGroups);

            int gLA = skin.DerivedBoneGroups[15];
            Assert.True(gLA > 0);
            Assert.Equal(gLA, skin.DerivedBoneGroups[fingerL]);
            Assert.Equal(gLA, skin.DerivedBoneGroups[fingerL + 1]);
            Assert.Equal(gLA, skin.DerivedBoneGroups[twistL]);
            Assert.Equal(0, skin.DerivedBoneGroups[skirtFront]);
            Assert.Equal(0, skin.DerivedBoneGroups[skirtFront + 1]);
            Assert.Equal(0, skin.DerivedBoneGroups[ponytail]);
            Assert.Equal(0, skin.DerivedBoneGroups[ponytail + 1]);
        }

        [Fact]
        public void OrderAndDirectionInvariance_GivesIdenticalPartitionAndWeights()
        {
            foreach (var baseBones in new[] { ConnectedBridgeBiped(), DisconnectedBiped() }) {
                var mesh = HullBoxFor(baseBones, 4);
                var reference = new MeshSkinWeights(mesh, baseBones) { ClosedMesh = mesh };
                Assert.True(reference.Compute());
                AssertWellFormed(reference);

                // (a) Reversing P0 <-> P1 (keeping bone order) gives bit-for-bit identical groups, area indices, and weights
                var reversed = baseBones.Select((b, i) => (i % 2 == 0) ? new Segment3d(b.P1, b.P0) : b).ToArray();
                var revSkin = new MeshSkinWeights(mesh, reversed) { ClosedMesh = mesh };
                Assert.True(revSkin.Compute());
                Assert.Equal(reference.DerivedBoneGroups, revSkin.DerivedBoneGroups);
                Assert.Equal(reference.DerivedBoneAreaIndices, revSkin.DerivedBoneAreaIndices);
                Assert.Equal(reference.BoneIndex, revSkin.BoneIndex);
                Assert.Equal(reference.Weight, revSkin.Weight);

                // (b) Permuted bone order + random endpoint flips gives identical partition, mapped area indices, and weights
                foreach (int seed in new[] { 11, 29, 73 }) {
                    var rng = new Random(seed);
                    int n = baseBones.Length;
                    int[] perm = Enumerable.Range(0, n).OrderBy(_ => rng.Next()).ToArray();
                    int[] oldToNew = new int[n];
                    for (int newIdx = 0; newIdx < n; newIdx++) oldToNew[perm[newIdx]] = newIdx;
                    var permBones = new Segment3d[n];
                    for (int newIdx = 0; newIdx < n; newIdx++) {
                        var b = baseBones[perm[newIdx]];
                        permBones[newIdx] = rng.Next(2) == 0 ? b : new Segment3d(b.P1, b.P0);
                    }
                    var permSkin = new MeshSkinWeights(mesh, permBones) { ClosedMesh = mesh };
                    Assert.True(permSkin.Compute());
                    AssertWellFormed(permSkin);
                    AssertSameGroupPartition(reference.DerivedBoneGroups, permSkin.DerivedBoneGroups, oldToNew);
                    var expectedAreas = reference.DerivedBoneAreaIndices.Select(oldIdx => oldToNew[oldIdx]).OrderBy(x => x).ToArray();
                    Assert.Equal(expectedAreas, permSkin.DerivedBoneAreaIndices.ToArray());

                    foreach (int v in mesh.VertexIndices()) {
                        double[] rRef = Row(reference, v), rPerm = Row(permSkin, v);
                        for (int b = 0; b < n; b++)
                            Assert.Equal(rRef[b], rPerm[oldToNew[b]], 10);
                    }
                }
            }
        }

        [Fact]
        public void Similarities_GiveSameDerivedHintsAndBitIdenticalPow2Weights()
        {
            var baseBones = ConnectedBridgeBiped();
            var baseMesh = HullBoxFor(baseBones, 4);
            var reference = new MeshSkinWeights(baseMesh, baseBones) { ClosedMesh = baseMesh };
            Assert.True(reference.Compute());
            AssertWellFormed(reference);
            Assert.NotNull(reference.DerivedBoneGroups);
            Assert.NotEmpty(reference.DerivedBoneAreaIndices);

            foreach (var sim in Similarity.All()) {
                var mesh = Invariance.Transformed(baseMesh, sim);
                var bones = baseBones.Select(b => new Segment3d(sim.Apply(b.P0), sim.Apply(b.P1))).ToArray();
                var skin = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
                Assert.True(skin.Compute(), sim.Name);
                AssertWellFormed(skin);

                Assert.Equal(reference.DerivedBoneGroups, skin.DerivedBoneGroups);
                Assert.Equal(reference.DerivedBoneAreaIndices, skin.DerivedBoneAreaIndices);
                Assert.Equal("", skin.DerivedHintsReason);

                if (sim.IsExact) {
                    Assert.Equal(reference.BoneIndex, skin.BoneIndex);
                    Assert.Equal(reference.Weight, skin.Weight);
                } else {
                    double worst = mesh.VertexIndices().Max(v =>
                        Row(reference, v).Zip(Row(skin, v), (a, b) => Math.Abs(a - b)).Max());
                    Assert.True(worst < 1e-3, $"{sim.Name}: worst weight diff = {worst}");
                }
            }
        }

        [Fact]
        public void BrokenJointGaps_StillDeriveIdenticalHintsWithoutAsymmetricHipMerge()
        {
            var baseBones = ConnectedBridgeBiped();
            // Shrink every bone by 4% around its midpoint to break every joint into a small gap
            var gapped = baseBones.Select(b => {
                Vector3d m = b.Center, half = 0.5 * (b.P1 - b.P0) * 0.96;
                return new Segment3d(m - half, m + half);
            }).ToArray();

            var mesh = HullBoxFor(baseBones, 4);
            var refSkin = new MeshSkinWeights(mesh, baseBones) { ClosedMesh = mesh };
            var gapSkin = new MeshSkinWeights(mesh, gapped) { ClosedMesh = mesh };
            Assert.True(refSkin.Compute());
            Assert.True(gapSkin.Compute());
            AssertWellFormed(gapSkin);

            Assert.Equal(refSkin.DerivedBoneGroups, gapSkin.DerivedBoneGroups);
            Assert.Equal(refSkin.DerivedBoneAreaIndices, gapSkin.DerivedBoneAreaIndices);
            Assert.Equal("", gapSkin.DerivedHintsReason);

            // Symmetric hip-bifurcation check: pelvis ends slightly above equidistant left and right thigh tops (gap ~0.22 < 0.06*diag)
            var symHipBones = new[] {
                Bone(0, 0, 3.20, 0, 0, 4.1), // pelvis bottom at (0,0,3.20)
                Bone(0, 0, 4.1, 0, 0, 5.0),
                Bone(0, 0, 5.0, 0, 0, 5.9),
                Bone(0, 0, 5.9, 0, 0, 6.4),
                Bone(0, 0, 6.4, 0, 0, 7.3),
                // Left and right thighs start symmetrically at (-0.16, 0, 3.05) and (+0.16, 0, 3.05)
                Bone(-0.16, 0, 3.05, -0.35, 0, 1.7),
                Bone(-0.35, 0, 1.7,  -0.35, 0, 0.4),
                Bone( 0.16, 0, 3.05,  0.35, 0, 1.7),
                Bone( 0.35, 0, 1.7,   0.35, 0, 0.4),
                // Arms detached at shoulders
                Bone(-0.90, 0, 5.8, -1.5, 0, 4.8),
                Bone(-1.5,  0, 4.8, -2.0, 0, 3.8),
                Bone( 0.90, 0, 5.8,  1.5, 0, 4.8),
                Bone( 1.5,  0, 4.8,  2.0, 0, 3.8),
            };
            var symMesh = HullBoxFor(symHipBones, 3);
            var symSkin = new MeshSkinWeights(symMesh, symHipBones) { ClosedMesh = symMesh };
            Assert.True(symSkin.Compute());
            Assert.NotNull(symSkin.DerivedBoneGroups);
            Assert.Equal(0, symSkin.DerivedBoneGroups[0]);
            Assert.True(symSkin.DerivedBoneGroups[5] > 0 && symSkin.DerivedBoneGroups[7] > 0);
            Assert.NotEqual(symSkin.DerivedBoneGroups[5], symSkin.DerivedBoneGroups[7]);
        }

        public static IEnumerable<object[]> UnrecognisedCases()
        {
            yield return new object[] {
                "one pair of limbs (arms only)",
                new[] {
                    Bone(0, 0, 0, 0, 0, 1), Bone(0, 0, 1, 0, 0, 2), Bone(0, 0, 2, 0, 0, 3),
                    Bone(-0.6, 0, 2, -1.6, 0, 2), Bone(-1.6, 0, 2, -2.4, 0, 2),
                    Bone( 0.6, 0, 2,  1.6, 0, 2), Bone( 1.6, 0, 2,  2.4, 0, 2),
                }
            };
            yield return new object[] {
                "one pair of limbs (legs only)",
                new[] {
                    Bone(0, 0, 2, 0, 0, 3), Bone(0, 0, 3, 0, 0, 4), Bone(0, 0, 4, 0, 0, 5),
                    Bone(0, 0, 2, -0.5, 0, 1), Bone(-0.5, 0, 1, -0.5, 0, 0),
                    Bone(0, 0, 2,  0.5, 0, 1), Bone( 0.5, 0, 1,  0.5, 0, 0),
                }
            };
            yield return new object[] {
                "single chain (snake)",
                new[] {
                    Bone(0, 0, 0, 1, 0, 0), Bone(1, 0, 0, 2, 0, 0), Bone(2, 0, 0, 3, 0, 0),
                    Bone(3, 0, 0, 4, 0, 0), Bone(4, 0, 0, 5, 0, 0), Bone(5, 0, 0, 6, 0, 0),
                }
            };
            yield return new object[] {
                "star (hand with five fingers from one wrist)",
                new[] {
                    Bone(0, 0, -1, 0, 0, 0),
                    Bone(0, 0, 0, -1.0, 0, 0.8), Bone(-1.0, 0, 0.8, -1.6, 0, 1.4),
                    Bone(0, 0, 0, -0.5, 0, 1.2), Bone(-0.5, 0, 1.2, -0.6, 0, 2.2),
                    Bone(0, 0, 0,  0.0, 0, 1.3), Bone( 0.0, 0, 1.3,  0.0, 0, 2.4),
                    Bone(0, 0, 0,  0.5, 0, 1.2), Bone( 0.5, 0, 1.2,  0.6, 0, 2.2),
                    Bone(0, 0, 0,  1.0, 0, 0.8), Bone( 1.0, 0, 0.8,  1.6, 0, 1.4),
                }
            };
            yield return new object[] {
                "one bone",
                new[] { Bone(-1, 0, 0, 1, 0, 0) }
            };
            yield return new object[] {
                "all zero-length bones",
                new[] {
                    Bone(-1, 0, 0, -1, 0, 0), Bone(0, 0, 0, 0, 0, 0), Bone(1, 0, 0, 1, 0, 0),
                    Bone(0, -1, 0, 0, -1, 0), Bone(0, 1, 0, 0, 1, 0), Bone(0, 0, 1, 0, 0, 1),
                }
            };
        }

        [Theory]
        [MemberData(nameof(UnrecognisedCases))]
        public void UnrecognisedSkeletons_AbstainWithReasonAndMatchPlainSolveBitForBit(string name, Segment3d[] bones)
        {
            var mesh = HullBoxFor(bones, 4);
            var def = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
            var plain = new MeshSkinWeights(mesh, bones) {
                ClosedMesh = mesh,
                BoneGroups = new int[bones.Length],
                BoneAreas = new IReadOnlyList<Triangle3d>[bones.Length],
            };
            Assert.True(def.Compute(), $"{name}: {def.ResultStatus}");
            Assert.True(plain.Compute(), $"{name}: {plain.ResultStatus}");
            AssertWellFormed(def);

            Assert.Null(def.DerivedBoneGroups);
            Assert.Empty(def.DerivedBoneAreaIndices);
            Assert.False(string.IsNullOrEmpty(def.DerivedHintsReason), $"{name}: expected reason");
            Assert.Equal(plain.BoneIndex, def.BoneIndex);
            Assert.Equal(plain.Weight, def.Weight);
        }

        [Fact]
        public void DegenerateInputs_NoBonesZeroLengthAndDuplicateBones()
        {
            // (a) No bones -> InvalidInput with empty/null derived properties
            var smallBox = Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1), 2);
            var empty = new MeshSkinWeights(smallBox, Array.Empty<Segment3d>()) { ClosedMesh = smallBox };
            Assert.False(empty.Compute());
            Assert.Equal(MeshSkinWeights.Status.InvalidInput, empty.ResultStatus);
            Assert.Null(empty.DerivedBoneGroups);
            Assert.Empty(empty.DerivedBoneAreaIndices);
            Assert.Equal("", empty.DerivedHintsReason);

            // (b) Zero-length bone inside a valid biped: does not crash, biped still recognised, locator gets group 0
            var baseBones = ConnectedBridgeBiped();
            var withZero = baseBones.Concat(new[] { Bone(0, 0, 3.2, 0, 0, 3.2) }).ToArray();
            var mesh = HullBoxFor(baseBones, 3);
            var zeroSkin = new MeshSkinWeights(mesh, withZero) { ClosedMesh = mesh };
            Assert.True(zeroSkin.Compute());
            AssertWellFormed(zeroSkin);
            Assert.NotNull(zeroSkin.DerivedBoneGroups);
            Assert.Equal(0, zeroSkin.DerivedBoneGroups[baseBones.Length]);
            Assert.Equal(new[] { 0, 1, 2 }, zeroSkin.DerivedBoneAreaIndices.ToArray());

            // (c) Duplicate bones (duplicate limb bone reversed + duplicate spine bone): no cycle rejection, mirrors group & area
            var withDup = baseBones.Concat(new[] {
                new Segment3d(baseBones[15].P1, baseBones[15].P0), // duplicate left upper arm (reversed)
                baseBones[1],                                      // duplicate middle spine bone
            }).ToArray();
            var dupSkin = new MeshSkinWeights(mesh, withDup) { ClosedMesh = mesh };
            Assert.True(dupSkin.Compute());
            AssertWellFormed(dupSkin);
            Assert.NotNull(dupSkin.DerivedBoneGroups);
            Assert.Equal(dupSkin.DerivedBoneGroups[15], dupSkin.DerivedBoneGroups[baseBones.Length]);
            Assert.True(dupSkin.DerivedBoneGroups[baseBones.Length] > 0);
            Assert.Equal(0, dupSkin.DerivedBoneGroups[baseBones.Length + 1]);
            Assert.Contains(1, dupSkin.DerivedBoneAreaIndices);
            Assert.Contains(baseBones.Length + 1, dupSkin.DerivedBoneAreaIndices);
        }

        [Fact]
        public void CallerHintsAlwaysWin_AndAllZeroBoneGroupsMatchesPlainBitForBit()
        {
            var mesh = WideBipedMesh(4);
            var bones = ConnectedBridgeBiped();
            int n = bones.Length;

            var derived = new MeshSkinWeights(mesh, bones) { SolidResolution = 40 };
            Assert.True(derived.Compute());
            Assert.NotNull(derived.DerivedBoneGroups);
            Assert.NotEmpty(derived.DerivedBoneAreaIndices);

            // (a) Passing BoneGroups = new int[n] alone matches passing both all-zero BoneGroups and all-null BoneAreas bit for bit
            var optOut = new MeshSkinWeights(mesh, bones) { SolidResolution = 40, BoneGroups = new int[n] };
            var explicitPlain = new MeshSkinWeights(mesh, bones) {
                SolidResolution = 40,
                BoneGroups = new int[n],
                BoneAreas = new IReadOnlyList<Triangle3d>[n],
            };
            Assert.True(optOut.Compute());
            Assert.True(explicitPlain.Compute());
            Assert.Null(optOut.DerivedBoneGroups);
            Assert.Empty(optOut.DerivedBoneAreaIndices);
            Assert.False(string.IsNullOrEmpty(optOut.DerivedHintsReason));
            Assert.Equal(explicitPlain.BoneIndex, optOut.BoneIndex);
            Assert.Equal(explicitPlain.Weight, optOut.Weight);
            // Confirm derived actually changed the weights relative to opt-out
            Assert.NotEqual(optOut.Weight, derived.Weight);

            // (b) Caller BoneGroups with limbs + null BoneAreas: caller groups win, trunk areas still derived
            var customGroups = new int[n];
            for (int b = 7; b <= 9; b++) customGroups[b] = 10;
            for (int b = 10; b <= 12; b++) customGroups[b] = 20;
            var groupsOnly = new MeshSkinWeights(mesh, bones) { ClosedMesh = HullBoxFor(bones, 3), BoneGroups = customGroups };
            Assert.True(groupsOnly.Compute());
            Assert.Null(groupsOnly.DerivedBoneGroups);
            Assert.NotEmpty(groupsOnly.DerivedBoneAreaIndices);
            Assert.Equal("", groupsOnly.DerivedHintsReason);
            // Input array was not mutated
            Assert.Equal(10, customGroups[7]);
            Assert.Equal(0, customGroups[15]);

            // (c) Null BoneGroups + caller BoneAreas (all nulls): groups derived, derived areas suppressed
            var areasSuppressed = new MeshSkinWeights(mesh, bones) {
                ClosedMesh = HullBoxFor(bones, 3),
                BoneAreas = new IReadOnlyList<Triangle3d>[n],
            };
            Assert.True(areasSuppressed.Compute());
            Assert.NotNull(areasSuppressed.DerivedBoneGroups);
            Assert.Empty(areasSuppressed.DerivedBoneAreaIndices);
            Assert.Equal("", areasSuppressed.DerivedHintsReason);

            // (d) Caller supplies both: neither derived, reason populated
            Assert.Null(explicitPlain.DerivedBoneGroups);
            Assert.Empty(explicitPlain.DerivedBoneAreaIndices);
            Assert.False(string.IsNullOrEmpty(explicitPlain.DerivedHintsReason));
        }

        [Fact]
        public void Determinism_OneVsFourThreads_ReuseAndCancel()
        {
            var bones = ConnectedBridgeBiped();
            var mesh = HullBoxFor(bones, 4);

            MeshSkinWeights RunWithThreads(int threads)
            {
                try {
                    gParallel.MaxThreadsOnThisThread = threads;
                    var skin = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
                    Assert.True(skin.Compute());
                    AssertWellFormed(skin);
                    return skin;
                } finally { gParallel.MaxThreadsOnThisThread = 0; }
            }

            var oneThread = RunWithThreads(1);
            var fourThreads = RunWithThreads(4);
            Assert.Equal(oneThread.DerivedBoneGroups, fourThreads.DerivedBoneGroups);
            Assert.Equal(oneThread.DerivedBoneAreaIndices, fourThreads.DerivedBoneAreaIndices);
            Assert.Equal(oneThread.BoneIndex, fourThreads.BoneIndex);
            Assert.Equal(oneThread.Weight, fourThreads.Weight);

            try {
                gParallel.SerialOnThisThread = true;
                foreach (int seed in new[] { 0, 1, 7 }) {
                    gParallel.SerialOrderOnThisThread = seed;
                    var serial = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
                    Assert.True(serial.Compute());
                    Assert.Equal(oneThread.DerivedBoneGroups, serial.DerivedBoneGroups);
                    Assert.Equal(oneThread.DerivedBoneAreaIndices, serial.DerivedBoneAreaIndices);
                    Assert.Equal(oneThread.BoneIndex, serial.BoneIndex);
                    Assert.Equal(oneThread.Weight, serial.Weight);
                }
            } finally { gParallel.SerialOnThisThread = false; gParallel.SerialOrderOnThisThread = 0; }

            // Reuse one instance across recognised -> unrecognised -> opt-out -> invalid -> cancelled -> recognised
            var chain = new[] { Bone(0, 0, 0, 1, 0, 0), Bone(1, 0, 0, 2, 0, 0), Bone(2, 0, 0, 3, 0, 0) };
            var chainMesh = HullBoxFor(chain, 3);
            var freshChain = new MeshSkinWeights(chainMesh, chain) { ClosedMesh = chainMesh };
            Assert.True(freshChain.Compute());

            var reuse = new MeshSkinWeights(mesh, bones) { ClosedMesh = mesh };
            Assert.True(reuse.Compute());
            Assert.NotNull(reuse.DerivedBoneGroups);
            Assert.NotEmpty(reuse.DerivedBoneAreaIndices);

            reuse.Mesh = chainMesh; reuse.ClosedMesh = chainMesh; reuse.Bones = chain;
            Assert.True(reuse.Compute());
            Assert.Null(reuse.DerivedBoneGroups);
            Assert.Empty(reuse.DerivedBoneAreaIndices);
            Assert.False(string.IsNullOrEmpty(reuse.DerivedHintsReason));
            Assert.Equal(freshChain.BoneIndex, reuse.BoneIndex);
            Assert.Equal(freshChain.Weight, reuse.Weight);

            reuse.Mesh = mesh; reuse.ClosedMesh = mesh; reuse.Bones = bones;
            reuse.BoneGroups = new int[bones.Length];
            Assert.True(reuse.Compute());
            Assert.Null(reuse.DerivedBoneGroups);
            Assert.Empty(reuse.DerivedBoneAreaIndices);
            Assert.False(string.IsNullOrEmpty(reuse.DerivedHintsReason));

            reuse.BoneGroups = null;
            reuse.Bones = Array.Empty<Segment3d>();
            Assert.False(reuse.Compute());
            Assert.Equal(MeshSkinWeights.Status.InvalidInput, reuse.ResultStatus);
            Assert.Null(reuse.DerivedBoneGroups);
            Assert.Empty(reuse.DerivedBoneAreaIndices);
            Assert.Equal("", reuse.DerivedHintsReason);

            reuse.Bones = bones;
            reuse.Cancel = new ProgressCancel(() => true);
            Assert.False(reuse.Compute());
            Assert.Equal(MeshSkinWeights.Status.Cancelled, reuse.ResultStatus);
            Assert.Null(reuse.DerivedBoneGroups);
            Assert.Empty(reuse.DerivedBoneAreaIndices);
            Assert.Equal("", reuse.DerivedHintsReason);

            reuse.Cancel = null;
            Assert.True(reuse.Compute());
            Assert.Equal(oneThread.DerivedBoneGroups, reuse.DerivedBoneGroups);
            Assert.Equal(oneThread.DerivedBoneAreaIndices, reuse.DerivedBoneAreaIndices);
            Assert.Equal(oneThread.BoneIndex, reuse.BoneIndex);
            Assert.Equal(oneThread.Weight, reuse.Weight);
        }
    }
}
