"""Boundary obligations for edge flips, winding culling and cancelled batches.

What is checked, by kind:

* ``lemma_*`` rows are real-arithmetic or finite-model facts that do not read a constant or operator from the C#
  (they hold for any threshold); they say what the argument needs, not that the code is right.
* The other rows read a constant, an operator or a guard from the pinned C# text (the model is rebuilt from the text),
  and each unsat row has a ``<name>_control_*`` row that rebuilds the model from a one-change copy of that text and
  must come out sat (the unit test enforces the pairing).
* ``source_text_check_*`` rows are source-text checks, not proofs: the arithmetic behind them is two lines (x + 1 <= K
  against x + 1 > K), and their strength is that the operator, the constant and the guarded vertices are read from the
  pinned text and that every mutated copy of the text turns the row sat.
* Pinned code that no row models (``RefCountVector.increment``, ``SortedOrder``) is pinned for drift detection only.

Assumptions not shown here: a stored vertex count is a ``short`` that FlipEdge increments once per receiving vertex
(the pinned FlipEdge text is the only link); the culling boxes enclose each triangle's exact geometry; ``SortedOrder``
returns a permutation. The cancel rows need nothing about the token or the callback over time (a yes may be followed by a no). The obligations are over the
integers and reals, the winding classification itself and the exactness of the boxes are outside the proof.
"""
import re

import z3

from check_pilot_obligations import ROOT, check_expr, normalize, read_source, report, source

SHORT_MAX = 2**15 - 1

ANCHORS = [
    ('core/RefCountVector.cs', 'public int increment(', 'public void decrement(',
     'b36a21df3cff492da1c146595d3da942feb9d6a7589e19243d23b1d2374c43b2'),
    ('mesh/DMesh3.cs', 'internal bool vertex_refs_fit(', 'public virtual void BeginUnsafeVerticesInsert',
     '4cecbeda8ed248a0a4c3c795c4190bc89a05fd769b5d579049ce9771511c5219'),
    ('mesh/DMesh3_edge_operators.cs', 'public MeshResult FlipEdge(int eab', 'void debug_fail(',
     'daf54f480c8302452324ba1f515ab2a98895e21e51d47662fb7bc759d802486a'),
    ('mesh_ops/ExactMeshArrangement.cs', 'void cull(List<AxisAlignedBox3d>[]', 'internal int CullTests',
     '349c16fc1e938b6a926d050701596313f688e7c7a9c69897d2035c294b8cfc4c'),
    ('mesh_ops/ExactMeshArrangement.cs', 'static bool overlaps(double[] b, int i', '[ThreadStatic] static int[] queryStack',
     'fbc751949850c3bf7788105abb3a983b3e9ef138fb5d273b44ac67edade4d52f'),
    ('mesh_ops/ExactMeshArrangement.cs', 'public bool Any(AxisAlignedBox3d query)', '/// <summary> call f for every box',
     '172a3efd48dbfcad1e36aa7e410c79dc7428ad939f11c57a3e0ce6c65e9255af'),
    ('spatial/MeshBatchQueries.cs', 'const int BlockSize =', 'public static BatchStatus IntersectBatch',
     '5837ed9d4679e7653d90d27a708d762cb68d3235e2dec3b03f78808e70773630'),
    ('spatial/MeshBatchQueries.cs', 'static BatchStatus Execute(', 'internal static int[] RayOrder(',
     'd9670fa8bc452e3b10175cab742d40c8e26e8c157d69d88588aea699efe6ef54'),
    ('spatial/MeshBatchQueries.cs', 'static int[] SortedOrder(', 'static double HitParameter(',
     'ad799dbb5a99231ad036db2a1052ecd3d6f311f32b5ed98cbbe57e62c1ad3640'),
]


def text_of(path, start, end):
    t = read_source(path)
    left = t.index(start)
    return t[left:t.index(end, left + len(start))]


def anchor(path, start):
    return next(a for a in ANCHORS if a[0] == path and a[1] == start)


def span(path, start):
    a = anchor(path, start)
    return text_of(path, a[1], a[2])


def source_contract():
    for a in ANCHORS:
        source(*a)


def row(name, premises, goal, expected, timeout_ms):
    result = check_expr(name, premises, goal, expected, timeout_ms)
    solver = z3.Solver()
    solver.add(*premises)
    result['assumptions_result'] = str(solver.check())
    return result


# ---------------------------------------------------------------- flip refcount capacity

def parse_fit(text):
    m = re.search(r'rawRefCount\(vid\)\s*\+\s*add\s*(<=|<)\s*short\.MaxValue(?:\s*\+\s*(\d+))?', text)
    if not m:
        raise ValueError('vertex_refs_fit: unknown form, review the model')
    return m.group(1), int(m.group(2) or 0)


def parse_flip_guards(flip_text):
    """The (vertex, add) pairs that FlipEdge tests before its first topology change; it must return Failed_HitValenceLimit."""
    head = flip_text[:flip_text.index('set_triangle(')]
    m = re.search(r'if\s*\(([^;]*?)\)\s*return MeshResult\.Failed_HitValenceLimit;', head, re.S)
    if not m:
        return set()
    return {(v, int(a)) for v, a in re.findall(r'vertex_refs_fit\((\w+),\s*(\d+)\)\s*==\s*false', m.group(1))}


def refcount_rows(timeout_ms, fit_text=None, flip_text=None, prefix=''):
    fit_text = fit_text or span('mesh/DMesh3.cs', 'internal bool vertex_refs_fit(')
    flip_text = flip_text or span('mesh/DMesh3_edge_operators.cs', 'public MeshResult FlipEdge(int eab')
    op, extra = parse_fit(fit_text)
    guards = parse_flip_guards(flip_text)
    limit = SHORT_MAX + extra
    c, d = z3.Ints('c_count d_count')
    valid = [c >= 1, c <= SHORT_MAX, d >= 1, d <= SHORT_MAX]

    def fit(v, add):
        return v + add <= limit if op == '<=' else v + add < limit

    premises = list(valid)
    for name, var in (('c', c), ('d', d)):
        if (name, 1) in guards:
            premises.append(fit(var, 1))
    # The flip gives c and d one more triangle each; a stored count above short.MaxValue wraps.
    wraps = z3.Or(c + 1 > SHORT_MAX, d + 1 > SHORT_MAX)
    return [row(prefix + 'source_text_check_flip_guards_c_and_d_at_short_max', premises, wraps, 'unsat', timeout_ms)]


def refcount_obligations(timeout_ms):
    rows = refcount_rows(timeout_ms)
    flip = span('mesh/DMesh3_edge_operators.cs', 'public MeshResult FlipEdge(int eab')
    fit = span('mesh/DMesh3.cs', 'internal bool vertex_refs_fit(')
    base = 'source_text_check_flip_guards_c_and_d_at_short_max'
    # One-change copies of the source text.
    no_d = flip.replace(' || vertex_refs_fit(d, 1) == false', '', 1)
    no_c = flip.replace('vertex_refs_fit(c, 1) == false || ', '', 1)
    loose = fit.replace('<= short.MaxValue', '<= short.MaxValue + 1', 1)
    for label, kw in (('no_guard_for_d', dict(flip_text=no_d)), ('no_guard_for_c', dict(flip_text=no_c)),
                      ('limit_one_above_short_max', dict(fit_text=loose))):
        assert (kw.get('flip_text') or kw.get('fit_text')) not in (flip, fit), label
        control = refcount_rows(timeout_ms, prefix=base + '_control_' + label + ':', **kw)[0]
        control['name'] = base + '_control_' + label
        control['expected'] = 'sat'
        rows.append(control)
    # 16-bit lemma: an increment of a positive stored short is exact unless the count is short.MaxValue.
    x = z3.BitVec('stored_count', 16)
    rows.append(row('lemma_short_increment_wraps_exactly_at_short_max', [x > 0],
                    z3.Xor(z3.SignExt(1, x + 1) != z3.SignExt(1, x) + 1, x == SHORT_MAX), 'unsat', timeout_ms))
    return rows


# ---------------------------------------------------------------- winding culling

def parse_overlap_ops(text):
    """The comparison operators of `overlaps` for each axis: (low-side test op, high-side test op)."""
    m = re.search(r'return\s*!\(\s*b\[o \+ 3\]\s*(<=|<)\s*x0\s*\|\|\s*b\[o\]\s*(>=|>)\s*x1\s*\|\|\s*'
                  r'b\[o \+ 4\]\s*(<=|<)\s*y0\s*\|\|\s*b\[o \+ 1\]\s*(>=|>)\s*y1\s*\|\|\s*'
                  r'b\[o \+ 5\]\s*(<=|<)\s*z0\s*\|\|\s*b\[o \+ 2\]\s*(>=|>)\s*z1\s*\)', text)
    if not m:
        raise ValueError('overlaps: unknown form, review the model')
    ops = m.groups()
    pairs = [(ops[i], ops[i + 1]) for i in (0, 2, 4)]
    if len(set(pairs)) != 1:
        raise ValueError('overlaps: axes differ, review the model')
    return pairs[0]


def parse_cull_ops(text):
    """The (low-side, high-side) comparison operators of `missesMeshBox` for x, y and z."""
    m = re.search(r'missesMeshBox\s*=\s*' + r'\s*\|\|\s*'.join(
        r'meshBox\.Max\.%s\s*(<=|<)\s*bx\.Min\.%s\s*\|\|\s*bx\.Max\.%s\s*(<=|<)\s*meshBox\.Min\.%s' % (ax, ax, ax, ax)
        for ax in 'xyz'), text)
    if not m:
        raise ValueError('cull: unknown missesMeshBox form, review the model')
    g = m.groups()
    return [(g[0], g[1]), (g[2], g[3]), (g[4], g[5])]


def cmp(op, a, b):
    return {'<': a < b, '<=': a <= b, '>': a > b, '>=': a >= b}[op]


def contact_rows(timeout_ms, overlaps_text=None, cull_text=None, prefix=''):
    overlaps_text = overlaps_text or span('mesh_ops/ExactMeshArrangement.cs', 'static bool overlaps(double[] b, int i')
    cull_text = cull_text or span('mesh_ops/ExactMeshArrangement.cs', 'void cull(List<AxisAlignedBox3d>[]')
    lo_op, hi_op = parse_overlap_ops(overlaps_text)
    low, high, q0, q1, p = z3.Reals('box_low box_high query_low query_high shared_point')
    # a point shared by the closed box and the closed query interval on one axis
    contact = [low <= high, q0 <= q1, low <= p, p <= high, q0 <= p, p <= q1]
    # overlaps() = !(b.max < q.min || b.min > q.max) per axis; a rejection on one axis rejects the box
    rejected = z3.Or(cmp(lo_op, high, q0), cmp(hi_op, low, q1))
    # meshBox.Max < bx.Min || bx.Max < meshBox.Min on each of x, y and z: a closed contact on all three axes must not miss
    cull_contact, miss_any = [], []
    for ax, (m_low, m_high) in zip('xyz', parse_cull_ops(cull_text)):
        b0, b1, k0, k1, pt = z3.Reals(f'bx_min_{ax} bx_max_{ax} mesh_min_{ax} mesh_max_{ax} shared_{ax}')
        cull_contact += [b0 <= b1, k0 <= k1, b0 <= pt, pt <= b1, k0 <= pt, pt <= k1]
        miss_any += [cmp(m_low, k1, b0), cmp(m_high, b1, k0)]
    meshes = z3.Or(miss_any)
    return [row(prefix + 'overlap_test_never_rejects_a_closed_contact', contact, rejected, 'unsat', timeout_ms),
            row(prefix + 'cull_mesh_box_test_never_culls_a_closed_contact', cull_contact, meshes, 'unsat', timeout_ms)]


def union_find_rows(timeout_ms, cull_text=None, prefix=''):
    """The union-find of cull(): the smaller triangle index is the root, find halves paths. Four nodes, find(3) unrolled."""
    cull_text = cull_text or span('mesh_ops/ExactMeshArrangement.cs', 'void cull(List<AxisAlignedBox3d>[]')
    m = re.search(r'while \(parent\[x\] != x\) \{\s*parent\[x\] = (parent\[parent\[x\]\]|x);', cull_text)
    link = re.search(r'if \(ra < rb\) parent\[(\w+)\] = (\w+); else parent\[(\w+)\] = (\w+);', cull_text)
    if not m or not link:
        raise ValueError('union-find: unknown form, review the model')
    halving = m.group(1)
    N = 4
    parent = z3.Array('parent', z3.IntSort(), z3.IntSort())
    valid = [z3.And(0 <= z3.Select(parent, i), z3.Select(parent, i) <= i) for i in range(N)]

    def root(arr, x):
        for _ in range(N):
            x = z3.Select(arr, x)
        return x

    def find(arr, x):
        for _ in range(N):
            px = z3.Select(arr, x)
            if halving == 'x':
                arr = z3.If(px != x, z3.Store(arr, x, x), arr)
            else:
                arr = z3.If(px != x, z3.Store(arr, x, z3.Select(arr, px)), arr)
                x = z3.If(px != x, z3.Select(arr, x), x)
        return arr, x

    x0 = z3.Int('start')
    after, r = find(parent, x0)
    pres = valid + [0 <= x0, x0 < N]
    bad_find = z3.Or(r != root(parent, x0), z3.Select(after, r) != r,
                     z3.Or([z3.Select(after, i) > i for i in range(N)]),
                     z3.Or([root(after, i) != root(parent, i) for i in range(N)]))
    # link: ra, rb distinct roots; `if (ra < rb) parent[A] = B; else parent[C] = D`
    ra, rb = z3.Ints('root_a root_b')
    pres_link = valid + [0 <= ra, ra < N, 0 <= rb, rb < N, ra != rb,
                         z3.Select(parent, ra) == ra, z3.Select(parent, rb) == rb]
    names = {'ra': ra, 'rb': rb}
    A, B, C, D = (names[g] for g in link.groups())
    linked = z3.If(ra < rb, z3.Store(parent, A, B), z3.Store(parent, C, D))
    bad_link = z3.Or(z3.Or([z3.Select(linked, i) > i for i in range(N)]),
                     root(linked, ra) != z3.If(ra < rb, ra, rb), root(linked, rb) != z3.If(ra < rb, ra, rb))
    return [row(prefix + 'path_halving_keeps_roots_and_the_smaller_index_order', pres, bad_find, 'unsat', timeout_ms),
            row(prefix + 'smaller_root_link_keeps_the_smaller_index_order', pres_link, bad_link, 'unsat', timeout_ms)]


def winding_obligations(timeout_ms):
    rows = contact_rows(timeout_ms)
    ov = span('mesh_ops/ExactMeshArrangement.cs', 'static bool overlaps(double[] b, int i')
    cull = span('mesh_ops/ExactMeshArrangement.cs', 'void cull(List<AxisAlignedBox3d>[]')
    loose_ov = ov.replace('b[o + 3] < x0', 'b[o + 3] <= x0', 1).replace('b[o + 4] < y0', 'b[o + 4] <= y0', 1) \
                 .replace('b[o + 5] < z0', 'b[o + 5] <= z0', 1)
    loose_culls = {ax: cull.replace(f'meshBox.Max.{ax} < bx.Min.{ax}', f'meshBox.Max.{ax} <= bx.Min.{ax}', 1) for ax in 'xyz'}
    assert loose_ov != ov and all(t != cull for t in loose_culls.values())
    controls = [
        ('overlap_test_never_rejects_a_closed_contact_control_touching_rejected',
         contact_rows(timeout_ms, overlaps_text=loose_ov)[0])]
    for ax, text in loose_culls.items():
        controls.append((f'cull_mesh_box_test_never_culls_a_closed_contact_control_touching_culled_on_{ax}',
                         contact_rows(timeout_ms, cull_text=text)[1]))
    for name, control in controls:
        control['name'] = name
        control['expected'] = 'sat'
        rows.append(control)
    rows += union_find_rows(timeout_ms)
    halving_x = cull.replace('parent[x] = parent[parent[x]];', 'parent[x] = x;', 1)
    swapped = cull.replace('if (ra < rb) parent[rb] = ra; else parent[ra] = rb;',
                           'if (ra < rb) parent[ra] = rb; else parent[rb] = ra;', 1)
    assert halving_x != cull and swapped != cull
    for name, text, index in (('path_halving_keeps_roots_and_the_smaller_index_order_control_halving_sets_x_to_itself',
                               halving_x, 0),
                              ('smaller_root_link_keeps_the_smaller_index_order_control_larger_root_stays',
                               swapped, 1)):
        control = union_find_rows(timeout_ms, cull_text=text)[index]
        control['name'] = name
        control['expected'] = 'sat'
        rows.append(control)
    # Real-arithmetic lemmas (no constant of the C#). Premise: each box encloses its triangle's exact geometry.
    a, b, c, u, v, p = z3.Reals('vertex_a vertex_b vertex_c bary_u bary_v point')
    low, high = z3.Reals('lemma_box_low lemma_box_high')
    triangle = [z3.And(low <= t, t <= high) for t in (a, b, c)]
    triangle += [u >= 0, v >= 0, u + v <= 1, p == (1 - u - v) * a + u * b + v * c]
    rows.append(row('lemma_triangle_point_stays_in_the_closed_coordinate_interval', triangle,
                    z3.Or(p < low, p > high), 'unsat', timeout_ms))
    q0, q1 = z3.Reals('lemma_query_low lemma_query_high')
    parent_low, parent_high = z3.Reals('lemma_parent_low lemma_parent_high')
    rows.append(row('lemma_enclosing_node_box_keeps_every_overlapping_child',
                    [parent_low <= low, low <= high, high <= parent_high, q0 <= q1, low <= q1, high >= q0],
                    z3.Or(parent_high < q0, parent_low > q1), 'unsat', timeout_ms))
    return rows


# ---------------------------------------------------------------- cancellation and result slots

EXECUTE_FORM = re.compile(
    r'staticBatchStatusExecute\(intn,BatchOptionsoptions,Func<ulong\[\]>makeKeys,Action<int>one\)\{'
    r'Func<bool>cancelF=options\.CancelF;CancellationTokencancel=options\.Cancel;'
    r'if\((?P<pre>[^;{}]*)\)returnBatchStatus\.(?P<pre_status>\w+);'
    r'int\[\]order=null;'
    r'if\(options\.SortForCoherence&&n>=MinSortCount\)\{order=SortedOrder\(n,makeKeys\);'
    r'if\((?P<post>[^;{}]*)\)returnBatchStatus\.(?P<post_status>\w+);\}'
    r'intblocks=\(int\)\(\(\(long\)n\+BlockSize-1\)/BlockSize\);intcancelled=0;'
    r'Action<int,int>block=\(b,unused\)=>\{'
    r'if\((?P<entry>[^;{}]*)\)\{(?P<entry_body>[^{}]*)\}'
    r'intstart=b\*BlockSize;intend=\(int\)Math\.Min\(\(long\)n,\(\(long\)b\+1\)\*BlockSize\);'
    r'for\(inti=start;i<end;\+\+i\)\{'
    r'if\((?P<inner>[^;{}]*)\)\{(?P<inner_body>[^{}]*)\}'
    r'one\(order!=null\?order\[i\]:i\);\}\};'
    r'if\(options\.Parallel&&blocks>1\)gParallel\.ForRange\(blocks,\(\)=>0,\(b,local\)=>block\(b,local\)\);'
    r'elsefor\(intb=0;b<blocks;\+\+b\)block\(b,0\);'
    r'return(?P<final>[^;{}?]*)\?BatchStatus\.(?P<final_yes>\w+):BatchStatus\.(?P<final_no>\w+);\}')
EXIT_BODIES = {'Volatile.Write(refcancelled,1);return;': (True, True), 'return;': (False, True),
               'Volatile.Write(refcancelled,1);': (True, False)}
CONDITION_TOKENS = re.compile(r'\(i&(\d+)\)==0|Volatile\.Read\(refcancelled\)(!=|==)0|cancel\.IsCancellationRequested'
                              r'|cancelF!=null|cancelF\(\)|i>start|&&|\|\||\(|\)')


def parse_execute(text):
    """The checks of Execute, what they do and what they return. Any other statement or order is refused."""
    m = EXECUTE_FORM.fullmatch(normalize(text))
    if not m:
        raise ValueError('Execute: unknown form, review the model')
    form = m.groupdict()
    for body in ('entry_body', 'inner_body'):
        if form[body] not in EXIT_BODIES:
            raise ValueError(f'Execute: unknown {body}, review the model')
    for status in ('pre_status', 'post_status', 'final_yes', 'final_no'):
        if form[status] not in ('Ok', 'Cancelled'):
            raise ValueError(f'Execute: unknown {status}, review the model')
    return form


class Check:
    """One evaluation of a cancel condition, built from its C# text. What it reads is free: the token, the callback's answer and the
    shared flag are fresh for each evaluation, so a callback that says yes only once and any order of the threads are covered."""

    def __init__(self, text, name, has_callback, flag=None, i=None, start=None):
        self.token = z3.Bool(name + '_token_is_cancelled')
        self.answer = z3.Bool(name + '_callback_says_yes')
        self.flag = z3.Bool(name + '_flag_is_set') if flag is None else flag
        self.has_callback, self.i, self.start = has_callback, i, start
        self.heard = []             # when C# reads a yes from the token or the callback
        self.null_calls = []        # when the callback is called although there is none
        self.tokens, at = [], 0
        while at < len(text):
            m = CONDITION_TOKENS.match(text, at)
            if not m:
                raise ValueError(f'Execute: unknown cancel condition {text[at:]!r}, review the model')
            self.tokens.append(m)
            at = m.end()
        self.at = 0
        self.true = self.either(z3.BoolVal(True))
        if self.at != len(self.tokens):
            raise ValueError(f'Execute: unknown cancel condition {text!r}, review the model')
        self.asked_yes = z3.Or(self.token, z3.And(has_callback, self.answer))

    def next_is(self, symbol):
        if self.at < len(self.tokens) and self.tokens[self.at].group() == symbol:
            self.at += 1
            return True
        return False

    # reached: when C# evaluates this operand (&& and || stop early)
    def either(self, reached):
        value = self.both(reached)
        while self.next_is('||'):
            value = z3.Or(value, self.both(z3.And(reached, z3.Not(value))))
        return value

    def both(self, reached):
        value = self.atom(reached)
        while self.next_is('&&'):
            value = z3.And(value, self.atom(z3.And(reached, value)))
        return value

    def atom(self, reached):
        if self.next_is('('):
            value = self.either(reached)
            if not self.next_is(')'):
                raise ValueError('Execute: unknown cancel condition, review the model')
            return value
        m = self.tokens[self.at] if self.at < len(self.tokens) else None
        self.at += 1
        text = m.group() if m else ''
        if text == 'cancel.IsCancellationRequested':
            self.heard.append(z3.And(reached, self.token))
            return self.token
        if text == 'cancelF!=null':
            return self.has_callback
        if text == 'cancelF()':
            self.null_calls.append(z3.And(reached, z3.Not(self.has_callback)))
            self.heard.append(z3.And(reached, self.has_callback, self.answer))
            return self.answer
        if text.startswith('Volatile.Read'):
            return self.flag if m.group(2) == '!=' else z3.Not(self.flag)
        if self.i is not None and text == 'i>start':
            return self.i > self.start
        if self.i is not None and m and m.group(1):
            mask = int(m.group(1))
            if mask & (mask + 1):
                raise ValueError(f'Execute: the mask {mask} is not 2^k - 1, review the model')
            return self.i % (mask + 1) == 0
        raise ValueError(f'Execute: unknown cancel condition at {text!r}, review the model')


class BlockRun:
    """An arbitrary block [start, end) of Execute. stop_at is the first index of the loop whose check says yes, if any does (stops)."""

    def __init__(self, form, name, has_callback):
        self.start, self.end, self.stop_at = z3.Ints(f'{name}_start {name}_end {name}_stop_at')
        self.stops = z3.Bool(name + '_loop_check_says_yes')
        self.entry = Check(form['entry'], name + '_entry', has_callback)
        self.inner = Check(form['inner'], name + '_loop', has_callback, i=self.stop_at, start=self.start)
        entry_writes, entry_returns = EXIT_BODIES[form['entry_body']]
        inner_writes, inner_returns = EXIT_BODIES[form['inner_body']]
        self.enters = z3.Not(z3.And(self.entry.true, entry_returns))
        self.premises = [0 <= self.start, self.start < self.end,
                         z3.Implies(self.stops, z3.And(self.enters, self.start <= self.stop_at, self.stop_at < self.end, self.inner.true))]
        self.writes_flag = z3.Or(z3.And(self.entry.true, entry_writes), z3.And(self.stops, inner_writes))
        self.saw_cancel = z3.Or(self.entry.true, self.stops)
        self.returns_at_stop = inner_returns

    def answers(self, i):
        return z3.And(self.enters, self.start <= i, i < self.end, z3.Not(z3.And(self.stops, self.returns_at_stop, self.stop_at <= i)))


class ExecuteRun:
    """A call of Execute with the given blocks written out; all other blocks only appear as the flag that they may set."""

    def __init__(self, form, names=('block',)):
        self.has_callback, sorts, others = z3.Bools('callback_given queries_are_sorted another_block_sets_the_flag')
        self.others = others
        self.pre = Check(form['pre'], 'before_the_sort', self.has_callback)
        self.post = Check(form['post'], 'after_the_sort', self.has_callback)
        self.blocks = [BlockRun(form, name, self.has_callback) for name in names]
        post_stops = z3.And(sorts, self.post.true)
        self.starts = z3.Not(z3.Or(self.pre.true, post_stops))
        # read after all blocks have ended, so it sees every write
        flag = z3.Or(others, *[b.writes_flag for b in self.blocks])
        self.final = Check(form['final'], 'final', self.has_callback, flag=flag)

        def says_ok(status):
            return z3.BoolVal(form[status] == 'Ok')
        self.ok = z3.If(self.pre.true, says_ok('pre_status'), z3.If(post_stops, says_ok('post_status'),
                        z3.If(self.final.true, says_ok('final_yes'), says_ok('final_no'))))
        self.saw_cancel = z3.Or(self.pre.true, post_stops, z3.And(self.starts, z3.Or(*[b.saw_cancel for b in self.blocks])))
        self.premises = [p for b in self.blocks for p in b.premises]

    def answers(self, block, i):
        return z3.And(self.starts, block.answers(i))


def cancellation_rows(timeout_ms, execute_text=None):
    """The obligations for an arbitrary block of an arbitrary call. No premise on the token or the callback over time."""
    run = ExecuteRun(parse_execute(execute_text or span('spatial/MeshBatchQueries.cs', 'static BatchStatus Execute(')))
    block, i = run.blocks[0], z3.Int('query')
    checks = [run.pre, run.post, block.entry, block.inner]
    all_checks = checks + [run.final]
    in_block = run.premises + [block.start <= i, i < block.end]
    return {r['name']: r for r in (
        row('ok_status_means_every_block_wrote_its_slots', in_block, z3.And(run.ok, z3.Not(run.answers(block, i))), 'unsat', timeout_ms),
        row('a_cancel_that_a_check_saw_is_never_reported_as_ok', run.premises, z3.And(run.ok, run.saw_cancel), 'unsat', timeout_ms),
        row('no_query_is_answered_after_its_block_saw_a_cancel', in_block,
            z3.And(run.answers(block, i), z3.Or(block.entry.true, z3.And(block.stops, block.stop_at <= i))), 'unsat', timeout_ms),
        # the first write finds the flag unset, so it needs a yes: without one no block sets the flag
        row('the_flag_is_first_set_only_after_a_yes',
            run.premises + [z3.Not(c.flag) for c in checks] + [z3.Not(c.asked_yes) for c in checks], block.writes_flag, 'unsat', timeout_ms),
        row('without_a_cancel_the_status_is_ok',
            run.premises + [z3.Not(run.others)] + [z3.Not(c.flag) for c in checks] + [z3.Not(c.asked_yes) for c in all_checks], z3.Not(run.ok), 'unsat', timeout_ms),
        row('a_yes_that_a_check_read_is_never_dropped', run.premises, z3.Or(*[z3.And(h, z3.Not(c.true)) for c in all_checks for h in c.heard]), 'unsat', timeout_ms),
        row('a_missing_callback_is_never_called', run.premises, z3.Or(*[call for c in all_checks for call in c.null_calls]), 'unsat', timeout_ms))}


# one change of the text each, and the obligation that must then have a counterexample
EXECUTE_CONTROLS = [
    ('ok_status_means_every_block_wrote_its_slots', 'entry_skip_not_recorded',
     ' {\n                    Volatile.Write(ref cancelled, 1);\n                    return;', ' {\n                    return;'),
    ('ok_status_means_every_block_wrote_its_slots', 'loop_stop_not_recorded',
     ' {\n                        Volatile.Write(ref cancelled, 1);\n                        return;', ' {\n                        return;'),
    ('ok_status_means_every_block_wrote_its_slots', 'cancel_after_the_sort_returns_ok',
     'order = SortedOrder(n, makeKeys);\n                if (cancel.IsCancellationRequested || (cancelF != null && cancelF()))\n'
     '                    return BatchStatus.Cancelled;',
     'order = SortedOrder(n, makeKeys);\n                if (cancel.IsCancellationRequested || (cancelF != null && cancelF()))\n'
     '                    return BatchStatus.Ok;'),
    ('ok_status_means_every_block_wrote_its_slots', 'status_ignores_the_flag',
     '? BatchStatus.Cancelled : BatchStatus.Ok', '? BatchStatus.Ok : BatchStatus.Ok'),
    ('a_cancel_that_a_check_saw_is_never_reported_as_ok', 'loop_stop_not_recorded',
     ' {\n                        Volatile.Write(ref cancelled, 1);\n                        return;', ' {\n                        return;'),
    ('no_query_is_answered_after_its_block_saw_a_cancel', 'loop_goes_on',
     ' {\n                        Volatile.Write(ref cancelled, 1);\n                        return;',
     ' {\n                        Volatile.Write(ref cancelled, 1);'),
    ('the_flag_is_first_set_only_after_a_yes', 'loop_stops_while_the_flag_is_unset',
     'cancelF != null && (Volatile.Read(ref cancelled) != 0', 'cancelF != null && (Volatile.Read(ref cancelled) == 0'),
    ('a_missing_callback_is_never_called', 'loop_does_not_ask_for_null',
     '(i & 63) == 0 && cancelF != null && (', '(i & 63) == 0 && ('),
    ('a_missing_callback_is_never_called', 'status_asks_without_a_null_test',
     'return Volatile.Read(ref cancelled) != 0 ?', 'return Volatile.Read(ref cancelled) != 0 || cancelF() ?'),
    ('without_a_cancel_the_status_is_ok', 'any_callback_cancels_before_the_sort',
     'CancellationToken cancel = options.Cancel;\n            if (cancel.IsCancellationRequested || (cancelF != null && cancelF()))',
     'CancellationToken cancel = options.Cancel;\n            if (cancel.IsCancellationRequested || cancelF != null)'),
    ('without_a_cancel_the_status_is_ok', 'any_callback_cancels_after_the_sort',
     'order = SortedOrder(n, makeKeys);\n                if (cancel.IsCancellationRequested || (cancelF != null && cancelF()))',
     'order = SortedOrder(n, makeKeys);\n                if (cancel.IsCancellationRequested || cancelF != null)'),
    ('without_a_cancel_the_status_is_ok', 'any_callback_cancels_the_status',
     'return Volatile.Read(ref cancelled) != 0 ?', 'return Volatile.Read(ref cancelled) != 0 || cancelF != null ?'),
    ('a_yes_that_a_check_read_is_never_dropped', 'loop_needs_the_flag_too',
     '(Volatile.Read(ref cancelled) != 0 || cancelF())) {\n                        ', '(cancelF() && Volatile.Read(ref cancelled) != 0)) {\n                        '),
    ('a_yes_that_a_check_read_is_never_dropped', 'entry_needs_the_token_too',
     'cancel.IsCancellationRequested || (cancelF != null && cancelF())) {\n                    Volatile',
     '(cancelF != null && cancelF() && cancel.IsCancellationRequested)) {\n                    Volatile'),
]


def cancellation_obligations(timeout_ms):
    execute = span('spatial/MeshBatchQueries.cs', 'static BatchStatus Execute(')
    rows = list(cancellation_rows(timeout_ms).values())
    for base, label, before, after in EXECUTE_CONTROLS:
        if execute.count(before) != 1:
            raise ValueError(f'Execute: control {label} does not fit the text, review the model')
        control = cancellation_rows(timeout_ms, execute_text=execute.replace(before, after))[base]
        control['name'] = f'{base}_control_{label}'
        control['expected'] = 'sat'
        rows.append(control)
    # Reachability in the same model, with two blocks written out.
    run = ExecuteRun(parse_execute(execute), ('first_block', 'second_block'))
    first, second = run.blocks
    i, j = z3.Ints('query other_query')
    size = int(re.search(r'const int BlockSize = (\d+);', span('spatial/MeshBatchQueries.cs', 'const int BlockSize =')).group(1))
    two = run.premises + [first.start == 0, first.end == size, second.start == size, second.end == size + 1, run.starts]
    rows.append(row('reachable_ok_status_with_the_last_query_answered', two, z3.And(run.ok, run.answers(second, second.start)), 'sat', timeout_ms))
    rows.append(row('reachable_second_block_skip_leaves_the_first_block_written',
                    two + [z3.Not(first.saw_cancel), second.entry.token, z3.Not(second.enters)],
                    z3.And(z3.Not(run.ok), run.answers(first, first.end - 1)), 'sat', timeout_ms))
    # a callback that says yes once, inside the first block: part of that block is written, the second block is complete, and the status tells
    rows.append(row('reachable_single_yes_in_a_block_leaves_it_partly_written_and_cancelled',
                    two + [run.has_callback, first.stops, first.inner.answer, z3.Not(first.inner.flag), z3.Not(second.saw_cancel)],
                    z3.And(z3.Not(run.ok), run.answers(first, i), first.start <= j, j < first.end, z3.Not(run.answers(first, j)),
                           run.answers(second, second.start)), 'sat', timeout_ms))
    # Index lemma under the permutation premise on SortedOrder (pinned for drift detection only).
    i, j = z3.Ints('admitted_index other_index')
    order = z3.Array('order', z3.IntSort(), z3.IntSort())
    inverse = z3.Array('inverse_order', z3.IntSort(), z3.IntSort())
    perm = [z3.Select(inverse, z3.Select(order, i)) == i, z3.Select(inverse, z3.Select(order, j)) == j]
    rows.append(row('lemma_distinct_indices_write_distinct_slots_under_a_permutation', perm + [i != j],
                    z3.Select(order, i) == z3.Select(order, j), 'unsat', timeout_ms))
    return rows


def run(timeout_ms=120000):
    source_contract()
    pilots = {}
    for name, spec in (('refcounts', refcount_obligations), ('winding_geometry', winding_obligations),
                       ('cancellation', cancellation_obligations)):
        pilots[name] = report(spec(timeout_ms))
    return dict(z3=z3.get_version_string(), passed=all(p['passed'] for p in pilots.values()), pilots=pilots,
                assumptions=['stored vertex counts are shorts that FlipEdge increments once for each of c and d',
                             'the culling boxes enclose each triangle exactly',
                             'SortedOrder returns a permutation (pinned for drift detection only)',
                             'gParallel.ForRange runs every block once and returns after the last one has ended',
                             'RefCountVector.increment is pinned for drift detection only'])
