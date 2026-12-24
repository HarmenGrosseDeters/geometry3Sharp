# AutoRigProbe (spike, issue #3714)

Finds the joints of a humanoid figure from its surface. Not library API.

    dotnet run -c Release -- figure.obj [figure.joints]

`figure.joints` (the known answer, `Name x y z` per line) gives the error per joint as a share of the height, next to a
baseline that only scales a human template into the bounding box. x right, y forward, z up. No meshes are committed.

## Result (2026-12-24): bar missed, stopped

Three fair tests on figures the code had not seen, three misses. Last one (code f7d2a2b8): 2 of 5 usable figures pass all
the limits registered on #3714 (median joint error at most 3 % of the height, none above 8 %, median at most half of the
baseline's).

Good enough as a first guess for one kind only: a figure of human proportions, arms out to the side, no extra limb and
nothing in its hands. Of the three such figures in the last test two pass; the third is 8.3 % off at one shoulder
because of long loose hair. Extra limbs, large held objects, legs that stand apart in height or depth, and animal
proportions are not handled.
