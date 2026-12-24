# AutoRigProbe (spike, issue #3714)

Finds the joints of a humanoid figure from its surface. Not library API.

    dotnet run -c Release -- figure.obj [figure.joints]

`figure.joints` (the known answer, `Name x y z` per line) gives the error per joint as a share of the height, next to a
baseline that only scales a human template into the bounding box. x right, y forward, z up. No meshes are committed.

## Joints found from the surface (2026-12-24): bar missed, stopped

Three fair tests on figures the code had not seen, three misses. Last one (code f7d2a2b8): 2 of 5 usable figures pass all
the limits registered on #3714 (median joint error at most 3 % of the height, none above 8 %, median at most half of the
baseline's).

Good enough as a first guess for one kind only: a figure of human proportions, arms out to the side, no extra limb and
nothing in its hands. Of the three such figures in the last test two pass; the third is 8.3 % off at one shoulder
because of long loose hair. Extra limbs, large held objects, legs that stand apart in height or depth, and animal
proportions are not handled.

## Bones from marked points (2026-12-24): works

    dotnet run -c Release -- figure.obj --marks figure.marks [figure.joints [out.rig]]

A person marks eight points in the front picture; the other side is mirrored. Shares of the figure's height, across from the
middle and up from the floor, a third number only where the depth is not the middle of the body:

    Middle 0
    NeckBase 0 0.83
    LeftShoulder -0.075 0.805
    LeftElbow -0.195 0.8
    LeftWrist -0.315 0.8
    LeftHip -0.045 0.53
    LeftKnee -0.05 0.31
    LeftAnkle -0.047 0.07
    LeftToe -0.047 0.02 0.07

`MarkedRig` makes the 17 bones, `MarkedWeights` tells the library class `MeshSkinWeights` which of them form a limb, how wide the
trunk is and which pieces are hair or sleeves. A figure takes 2 to 5 s, about half of it for the closed surface.

Limits (#3714): joints within 3 % of the height in the median and 8 % at worst; no vertex with more than 0.2 on a limb its own weights do not
name; in a recorded walk 95 % of the vertices within 4 % of the height of where the figure's own weights put them.

| Fair test | Result |
|---|---|
| Five figures, 2026-12-24 | 4 passed; the fifth had its neck 21 % too far forward. The shoulders give that depth since then |
| Ten figures of four makers, 2026-12-24 | Missed: 8 passed, but not one of every maker. An orc with one foot back failed the joints and the walk, a knight whose sleeves hide the wrists the joints; 180 vertices followed a wrong limb |
| Ten unseen figures of four makers, 2026-12-24 | Missed: 6 passed. All five of human build passed (walk 0.4 to 0.9 %). A toy with a large head, a block figure, a fruit with thin limbs and a robot in a fighting pose failed; 58 vertices followed a wrong limb |

What the second test led to: each side measures its own depth, the hand bone reaches the fingertips, and the weight rules now in
`MeshSkinWeights`. With them the walk holds on all ten (worst 2.9 %), no vertex follows a wrong limb, and the knight's wrists stay the only miss.
That is a result on known figures, not a fair test. With the figures' own joints instead of the marks the walk holds too (worst 2.8 %), and 7
vertices of two figures follow a wrong limb.

The third test is the verdict: marking works for upright figures of human build and stays a tool here, not library API. Two figures failed because
a mark missed the body: one lay in the gap between head and trunk, one beside a leg 1 % of the height thick.

A count of vertices on a wrong limb is not part of the result, because the cheap check does not find them. Comparing the strongest weight with the
nearest limb bone seen through the inside, on 19 rigs of 16 figures, flagged 441 vertices, 81 of them rightly, and found 81 of 297 wrong ones. The
nearest bone by plain distance: 135 of 925 right, 135 of 297 found.
