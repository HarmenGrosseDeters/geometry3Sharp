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

`MarkedRig` makes the 17 bones, `HeatWeights` the skin weights. On twelve free figures the worst joint is 4.8 % of the height off.
In a recorded walk 95 % of the vertices end within 3.4 % of the height of where the figure's own weights put them. Two figures
keep a few vertices between the legs that follow the wrong leg (12 in all), and hips hidden by a coat are easy to mark too low. 4 of 5
figures passed the fair test; the fifth failed on the depth of the neck, which the shoulders give since then. About 4 s per
figure, most of it for the closed surface. Tables and limits: #3714.
