"""Equivalence of the guarded and saturating FloorToInt/Long branches.

Model floor by f <= x < f + 1 with an integer f. In the unguarded
interior, the legacy cast is used only on representable integers.
The .NET 9 semantics (including NaN and infinities) are a premise.
"""
from check_pilot_obligations import main, source_contract, verify

SOURCE = 'math/MathUtil.cs'
ANCHORS = [
    ('internal static int FloorToIntSaturating', 'internal static int ToIntSaturating', '2a792b81d4d689875033089f555adcd5b07f2d7a434d0f1b20479286df1ec75b'),
    ('internal static long FloorToLongSaturating', 'public static bool IsFinite(double', '2d6b99af710f421b0bbc21821fea00c0fce76aee26c90b652d4d77ded846829a'),
]
GRID = 'implicit/CachingGridImplicit3d.cs'
GRID_ANCHORS = [
    ('int x0 = MathUtil.FloorToIntSaturating(gridPt.x);', '// convert double coords to [0,1] range', '3c98443f6b39466d4494eedffc75c138b4e8f3ba7e4cb084c39edda68e64173c'),
    ('// zero outside the sampled region; on a max face', '// convert double coords to [0,1] range', 'd09317be37d7f13738eec3e82d48613968ad6a2ff1fd01643307f32666992bd8'),
    ('int i1 = Math.Min(i + 1, Grid.ni - 1);', 'if (fa == Invalid)', '407fc1927be2156d99dd1ba64018efe376d3815fc976b9c30e660f4ffe4a32bb'),
]
AXIS = 'implicit/GridImplicits3d.cs'
AXIS_ANCHORS = [
    ('internal static bool OnAxis(', 'public AxisAlignedBox3d Bounds()', '874a1102519fc9877c60287bb37932831097430807892de70505fc576fb40522'),
]

def run(timeout_ms=120000):
    source_contract(SOURCE, ANCHORS)
    source_contract(GRID, GRID_ANCHORS)
    source_contract(AXIS, AXIS_ANCHORS)
    reports = {}
    for bits in (32, 64):
        limit = 2**(bits - 1)
        upper_guard = limit - 1 if bits == 32 else limit
        model = f"""
        (declare-const x Real)
        (declare-const f Int)
        (declare-const kind Int)
        (assert (and (<= 0 kind) (<= kind 3)))
        (assert (and (<= f x) (< x (+ f 1))))
        (define-fun lo () Int (- {limit}))
        (define-fun hi () Int {limit - 1})
        (define-fun modern () Int
          (ite (= kind 1) 0 (ite (= kind 2) hi (ite (= kind 3) lo
            (ite (> f hi) hi (ite (< f lo) lo f))))))
        (define-fun legacy () Int
          (ite (= kind 1) 0 (ite (= kind 2) hi (ite (= kind 3) lo
            (ite (>= x {upper_guard}) hi (ite (<= x lo) lo f))))))
        """
        reports[str(bits)] = verify('QF_LIRA', model, [
            ('legacy_cast_out_of_range', f'(and (= kind 0) (< lo x) (< x {upper_guard}) (or (< f lo) (> f hi)))', 'unsat'),
            ('drop_upper_guard_cast_out_of_range',
             '(and (= kind 0) (> x lo) (> f hi))', 'sat'),
            ('zero_nan_branch_mutant',
             '(and (= kind 1) (distinct modern hi))', 'sat'),
            ('branches_differ', '(not (= modern legacy))', 'unsat'),
            ('negative_fraction_reachable', '(and (= kind 0) (< x 0) (> x (- 1)) (= f (- 1)))', 'sat'),
            ('nan_zero_reachable', '(and (= kind 1) (= modern 0) (= legacy 0))', 'sat'),
        ], timeout_ms)
    # The grid guard: OnAxis rejects n <= 0, then the cell is max(min(x0, n - 2), 0) and its upper sample
    # min(that + 1, n - 1). x0 is any int (the saturated conversion), so nothing may wrap.
    grid = """
    (declare-const x (_ BitVec 32))
    (declare-const n (_ BitVec 32))
    (define-fun zero () (_ BitVec 32) (_ bv0 32))
    (define-fun one () (_ BitVec 32) (_ bv1 32))
    (define-fun min32 ((a (_ BitVec 32)) (b (_ BitVec 32))) (_ BitVec 32) (ite (bvslt a b) a b))
    (define-fun max32 ((a (_ BitVec 32)) (b (_ BitVec 32))) (_ BitVec 32) (ite (bvsgt a b) a b))
    (define-fun accepted () Bool (bvsgt n zero))
    (define-fun low () (_ BitVec 32) (max32 (min32 x (bvsub n (_ bv2 32))) zero))
    (define-fun high () (_ BitVec 32) (min32 (bvadd low one) (bvsub n one)))
    (define-fun outside ((i (_ BitVec 32))) Bool (or (bvslt i zero) (bvsge i n)))
    """
    reports['grid'] = verify('QF_BV', grid, [
        ('guard_reachable', 'accepted', 'sat'),
        ('huge_coordinate_reachable', '(and accepted (= x #x7fffffff))', 'sat'),
        ('one_sample_axis_reachable', '(and accepted (= n one))', 'sat'),
        ('sample_index_out_of_range', '(and accepted (or (outside low) (outside high)))', 'unsat'),
        ('two_samples_not_neighbors', '(and accepted (bvsgt n one) (distinct high (bvadd low one)))', 'unsat'),
        ('no_upper_clamp_mutant', '(and accepted (outside (max32 x zero)))', 'sat'),
        ('no_lower_clamp_mutant', '(and accepted (outside (min32 x (bvsub n (_ bv2 32)))))', 'sat'),
        ('unclamped_upper_sample_mutant', '(and accepted (outside (bvadd low one)))', 'sat'),
        ('empty_grid_accepted_mutant', '(and (= n zero) (outside low))', 'sat'),
    ], timeout_ms)
    # The weight of the upper sample, gridCoord - cell, over the reals: g is the grid coordinate, moved onto the
    # last sample where the point is on the max face (p_on_box) and g rounded past it. Value converts g, Gradient
    # the moved coordinate. NaN is outside the model: it passes OnAxis, converts to 0 and gives a NaN value.
    axis = """
    (declare-const g Real)
    (declare-const n Int)
    (declare-const f Int)
    (declare-const h Int)
    (declare-const p_on_box Bool)
    (define-fun accepted () Bool (and (>= g 0) (> n 0) (or (<= g (- n 1)) p_on_box)))
    (define-fun moved () Real (ite (> g (- n 1)) (to_real (- n 1)) g))
    (assert (and (<= f g) (< g (+ f 1))))
    (assert (and (<= h moved) (< moved (+ h 1))))
    (define-fun cell ((x Int)) Int (ite (> (ite (< x (- n 2)) x (- n 2)) 0) (ite (< x (- n 2)) x (- n 2)) 0))
    (define-fun bad ((w Real)) Bool (or (< w 0) (> w 1)))
    """
    reports['weight'] = verify('QF_LIRA', axis, [
        ('rounded_past_face_reachable', '(and accepted (> g (- n 1)))', 'sat'),
        ('value_weight_outside_unit', '(and accepted (bad (- moved (cell f))))', 'unsat'),
        ('gradient_weight_outside_unit', '(and accepted (bad (- moved (cell h))))', 'unsat'),
        ('coordinate_not_moved_mutant', '(and accepted (bad (- g (cell f))))', 'sat'),
    ], timeout_ms)
    return dict(passed=all(r['passed'] for r in reports.values()), checks=reports)


if __name__ == '__main__':
    raise SystemExit(main(run))
