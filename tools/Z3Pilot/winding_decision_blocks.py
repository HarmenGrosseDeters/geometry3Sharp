"""SMT checks of the boolean's decision loop in blocks (ExactMeshBoolean.classify_decisions, #4570).

The loop over the pieces runs in blocks on several threads; each block has its own winding numbers and flags, the flags are merged
afterwards and the inside-out pieces are replayed serially. What is shown: every result of the blocks is the one of the serial loop.
`topology_winding_morton.py` has the decision at one piece (the sparse numbers, `inside`); this module has what the blocks add:
the partition into blocks, the slots written by two blocks, what a piece reads and starts with, the merge of the flags, the replay.

The models read the C# text: the arithmetic and the conditions are translated (`translate`), a missing statement (a reset, a merge
line, a store) is missing in the model. Every row is about arbitrary pieces, blocks and meshes and any number of them; nothing is
unrolled. A `__mutant_*` row plants its fault in the C# text, not in the model, reads that text again and must be `sat`. A text the
reader does not know is refused (ValueError). A fault that the serial loop has too (a wrong `keep`) is seen by no row;
`DECISION_ANCHORS` pins the whole method, so it is a drift detector for the rest.

Assumed: `ForBlocks` (pinned, `GROUPS_ANCHORS`) runs every block once and returns after the last one (or throws, then no result is read); a thread sees what was
written before the loop, and the merge sees what the blocks wrote; the methods in `READ_ONLY` change nothing a second thread reads
(`same_plane_normal_dot_sign` may fill the plane of a triangle, `compute_planes`: every thread stores the same values);
no winding number overflows int32 (also a premise of topology_winding_morton.py).
"""
import ast
import re

import z3 as z

from check_pilot_obligations import ROOT, check_expr, read_source, report, source_contract

BOOLEAN = 'mesh_ops/ExactMeshBoolean.cs'
GROUPS = 'mesh_ops/ExactMeshEdgeGroups.cs'
DECISION_ANCHORS = [
    ('static void dec_add(int[] winding,', '// The label of the cell in front of and behind every representative piece',
     '65b1974df91742c1031bc3a36aec6715d5a84baa047511a19cff52382bd64070'),
    ('internal int same_plane_normal_dot_sign(', 'internal struct BigVec3',
     '0cf21ecd273db768f0a8f934216093fb0216c5f3fbbad861632349026c425043'),
]
GROUPS_ANCHORS = [
    ('internal static void ForBlocks(', '/// <summary>\n        /// the undirected edges of n triangles',
     'c1093636f7e8401972146595e58b5bc3be3d1c99b479da5dadf95008c6f15ee9'),
]
MAX_INT = 2**31 - 1
# the edge keys of the pieces are one array of 3 n entries (ExactMeshEdgeGroups.GroupEdges), made before the decisions
MAX_PIECES = MAX_INT // 3
READ_ONLY = {'inside', 'WeightOf', 'region_listed_before', 'same_plane_normal_dot_sign', 'Contains', 'Clone', 'Min'}
# the only shared arrays that a block may write to, at its pieces and at its number
OF_PIECE = {'keep', 'flip', 'front'}
OF_BLOCK = {'blkOutside', 'blkMatters', 'blkEffect', 'blkAlone', 'blkInsideOut'}
# what the decision at a piece may read beside its own variables: the inputs of the loop, which no block writes, and the thread's own objects, whose
# state at the start of a piece the rows on it model. Not here: the block (b, lo, hi, parallel, blocks, per) and the flags, which have fixed places
INPUTS = {'representative', 'output', 'patchWinding', 'piecePatch', 'openWinding', 'sheetFront', 'sheetBack', 'sheetRole', 'nm', 'recordFront',
          'RecordCertificate', 'stack', 'ExactWinding', 'askInsideOut', 'hasOpenInputs', 'openInputs', 'arr', 'RegionClipping'}
OWN = {'winding', 'isTouched', 'touched', 'negative', 'given', 'mine', 'zeroFront'}
WORDS = {'if', 'else', 'for', 'foreach', 'in', 'int', 'bool', 'var', 'continue', 'true', 'false', 'null'}
FLAGS = dict(outsideZeroOne='bOutside', matters='bMatters', effect='bEffect', alone='bAlone')


# ---- reading the C# text ---------------------------------------------------------------------------------------

def clean(text):
    return re.sub(r'\s+', ' ', re.sub(r'//[^\n]*', '', text))


def between(text, start, end):
    """The text from start (its first occurrence) up to the next end."""
    left = text.find(start)
    right = text.find(end, left + len(start)) if left >= 0 else -1
    if right < 0:
        raise ValueError(f'unknown form: {start} ... {end}')
    return text[left:right]


def one(pattern, text):
    found = re.findall(pattern, text)
    if len(found) != 1:
        raise ValueError(f'unknown form: {len(found)} matches of {pattern}')
    return found[0]


def braces(text, at):
    """The end of the block that opens at the first brace from `at` on."""
    depth = 0
    for k in range(text.index('{', at), len(text)):
        depth += (text[k] == '{') - (text[k] == '}')
        if depth == 0:
            return k + 1
    raise ValueError('unknown form: a block without its end')


def translate(text, names):
    """A C# expression of ints and bools as a solver term. `names` maps the text of a variable, an element or a test to its term."""
    text = clean(text).strip()
    holes = {}
    for k, name in enumerate(sorted(names, key=len, reverse=True)):
        text = re.sub(r'(?<![\w.\]])' + re.escape(name) + r'(?![\w\[(])', f'_h{k}_', text)
        holes[f'_h{k}_'] = names[name]
    text = re.sub(r'!(?!=)', ' not ', text.replace('Math.', '').replace('&&', ' and ').replace('||', ' or '))
    text = re.sub(r'\bfalse\b', 'False', re.sub(r'\btrue\b', 'True', text))
    ternary = re.fullmatch(r'(.*?) \? (.*) : (.*)', text)
    if ternary:
        text = f'({ternary[2]}) if ({ternary[1]}) else ({ternary[3]})'
    compare = {ast.Lt: lambda a, b: a < b, ast.LtE: lambda a, b: a <= b, ast.Gt: lambda a, b: a > b, ast.GtE: lambda a, b: a >= b,
               ast.Eq: lambda a, b: a == b, ast.NotEq: lambda a, b: a != b}
    # (z3 divides ints toward minus infinity for a positive divisor, C# toward zero: equal for the counts here, which are not negative)
    binary = {ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b, ast.Mult: lambda a, b: a * b, ast.Div: lambda a, b: a / b}
    call = {'Min': lambda a, b: z.If(a < b, a, b), 'Max': lambda a, b: z.If(a > b, a, b)}

    def term(node):
        if isinstance(node, ast.Name) and node.id in holes:
            return holes[node.id]
        if isinstance(node, ast.Constant) and isinstance(node.value, bool):
            return z.BoolVal(node.value)
        if isinstance(node, ast.Constant) and isinstance(node.value, int):
            return z.IntVal(node.value)
        if isinstance(node, ast.BoolOp):
            return (z.And if isinstance(node.op, ast.And) else z.Or)(*map(term, node.values))
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.Not):
            return z.Not(term(node.operand))
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
            return -term(node.operand)
        if isinstance(node, ast.BinOp) and type(node.op) in binary:
            return binary[type(node.op)](term(node.left), term(node.right))
        if isinstance(node, ast.Compare) and len(node.ops) == 1 and type(node.ops[0]) in compare:
            return compare[type(node.ops[0])](term(node.left), term(node.comparators[0]))
        if isinstance(node, ast.IfExp):
            return z.If(term(node.test), term(node.body), term(node.orelse))
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in call and len(node.args) == 2:
            return call[node.func.id](*map(term, node.args))
        raise ValueError(f'unknown form: {text}')

    try:
        return term(ast.parse(text.strip(), mode='eval').body)
    except SyntaxError:
        raise ValueError(f'unknown form: {text}') from None


def constants(text):
    found = {}
    for name in ('ParallelFrom', 'BlockSize'):
        a, b = one(rf'internal static int {name} = (\d+) << (\d+);', text)
        found[name] = int(a) << int(b)
    return found


def read_code(root=ROOT):
    code = clean(read_source(BOOLEAN, root))
    groups = clean(read_source(GROUPS, root))
    return dict(constants=constants(groups),
                helpers=between(code, 'static void dec_add(int[] winding,', 'void classify_decisions('),
                method=between(code, 'void classify_decisions(', 'void label_sheets('),
                sign=between(code, 'internal int same_plane_normal_dot_sign(', 'internal struct BigVec3'),
                groups=between(groups, 'internal static int Blocks(', 'internal static void GroupEdges('))


class Code:
    """What the rows need from the text."""

    def __init__(self, code):
        self.code = code
        method = code['method']
        at = method.index('ExactMeshEdgeGroups.ForBlocks(blocks,')
        end = braces(method, at)
        self.before, self.worker, self.after = method[:at], method[at:end], method[end:]
        self.replay = between(self.after, 'if (anyIo) {', 'classifiedWithoutEffect =')
        self.lists_made = one(r'var blkInsideOut = (.*?) \? new List<int>\[blocks\] : null;', self.before)
        self.blocks_of = one(r'internal static int Blocks\(int count\) \{ return ([^;]*); \}', code['groups'])
        self.per_of = one(r'internal static int Per\(int count, int blocks\) \{ return ([^;]*); \}', code['groups'])
        self.blocks = one(r'int blocks = ([^;]*);', self.before)
        self.lo, self.hi = one(r'int lo = ([^;]*?), hi = ([^;]*);', self.worker)
        self.loop = one(r'for \(int i = lo; ([^;]*); \+\+i\) \{', self.worker)
        one(r'int per = ExactMeshEdgeGroups\.Per\(n, blocks\);', self.before)
        one(r'bool parallel = blocks > 1;', self.before)
        start = self.worker.index('for (int i = lo;')
        self.piece = self.worker[start:braces(self.worker, start)]
        # the blocks store their flags and lists, the merge and the replay read them: nothing else stands there
        stores = re.fullmatch(r' if \(parallel\) \{ ((?:blk\w+\[\w+\] = \w+; )*)(if \(blkInsideOut != null\) blkInsideOut\[b\] = bInsideOut; )?\} \}',
                              self.worker[braces(self.worker, start):])
        merge = re.match(r'\); if \(parallel\) \{ for \(int b = ([^;]*); ([^;]*); \+\+b\) \{ bool\[\] ((?:\w+ = \w+\[b\](?:, |; ))+)'
                         r'for \(int m = 0; m < nm; \+\+m\) \{ ((?:if \(\w+\[m\]\) \w+\[m\] = true; )*)\} \} '
                         r'if \(blkInsideOut != null\) \{ bool anyIo = false; for \(int b = ([^;]*); ([^;]*); \+\+b\) '
                         r'if \(blkInsideOut\[b\] != null\) \{ anyIo = true; break; \} if \(anyIo\) \{', self.after)
        if stores is None or merge is None:
            raise ValueError('unknown form: the merge of the blocks')
        self.stores, self.stores_list = stores[1], stores[2] is not None
        self.merge_bounds, self.merge_reads, self.merge_lines, self.any_bounds = (merge[1], merge[2]), merge[3], merge[4], (merge[5], merge[6])

    def helper(self, name):
        text = self.code['helpers']
        at = text.index(f' {name}(')
        return text[at:braces(text, at)]

    # the bounds of block b, as the code computes them
    def range_of(self, b, n, per):
        lo = translate(self.lo, {'b': b, 'n': n, 'per': per})
        return lo, translate(self.hi, {'b': b, 'n': n, 'per': per, 'lo': lo})

    def visits(self, b, i, n, per):
        lo, hi = self.range_of(b, n, per)
        return z.And(lo <= i, translate(self.loop, {'i': i, 'hi': hi}))


# ---- the blocks ------------------------------------------------------------------------------------------------

class Partition:
    """n pieces in `blocks` blocks (any number: the block size is a test hook) of `per` pieces; quotient and remainder of the division of Per."""

    def __init__(self, code):
        self.n, self.blocks, self.per = z.Ints('pieces blocks per')
        self.premises = [0 <= self.n, 1 <= self.blocks, self.per == translate(code.per_of, {'count': self.n, 'blocks': self.blocks})]

    def block_of(self, i, tag):
        """The block that has piece i, as a quotient: b * per + rest = i."""
        b, rest = z.Ints(f'block_of_{tag} rest_of_{tag}')
        return b, [i == b * self.per + rest, 0 <= rest, rest < self.per]


def a_piece_without_block(code):
    p = Partition(code)
    i = z.Int('piece')
    b, quotient = p.block_of(i, 'piece')
    return p.premises + [0 <= i, i < p.n] + quotient, z.Not(z.And(0 <= b, b < p.blocks, code.visits(b, i, p.n, p.per)))


def two_blocks_with_one_piece(code):
    p = Partition(code)
    i, b, c = z.Ints('piece first_block second_block')
    return p.premises + [0 <= b, b < c, c < p.blocks, code.visits(b, i, p.n, p.per)], code.visits(c, i, p.n, p.per)


def a_block_leaves_the_pieces(code):
    p = Partition(code)
    i, b = z.Ints('piece block')
    return p.premises + [0 <= b, b < p.blocks, code.visits(b, i, p.n, p.per)], z.Or(i < 0, i >= p.n)


def block_bounds_overflow(code):
    """The count of Blocks (with its own constants) and every sum and product up to `lo + per`."""
    n, blocks, counted = count_of_blocks(code)
    b, per = z.Ints('block per')
    lo, _ = code.range_of(b, n, per)
    premises = counted + [0 <= b, b < blocks, per == translate(code.per_of, {'count': n, 'blocks': blocks})]
    return premises, z.Or(n + code.code['constants']['BlockSize'] - 1 > MAX_INT, n + blocks - 1 > MAX_INT, lo < 0, lo + per > MAX_INT)


def count_of_blocks(code):
    n, blocks = z.Ints('pieces blocks')
    names = {'count': n, **{name: z.IntVal(value) for name, value in code.code['constants'].items()}}
    return n, blocks, [0 <= n, n <= MAX_PIECES, blocks == translate(code.blocks_of, names)]


def no_block_at_all(code):
    _, blocks, premises = count_of_blocks(code)
    return premises, blocks < 1


def predicate_on_several_threads(code):
    """The caller's WindingPredicate is called on the caller's thread only: with one, there is one block."""
    is_null, many = z.Bool('predicate_is_null'), z.Int('blocks_of_n')
    text = code.blocks.replace('ExactMeshEdgeGroups.Blocks(n)', 'many')
    blocks = translate(text, {'WindingPredicate is null': is_null, 'many': many})
    return [many >= 1], z.And(z.Not(is_null), blocks != 1)


# ---- who writes what -------------------------------------------------------------------------------------------

def shared_writes(code):
    """The writes of a parallel block to anything but its own objects, as (name, index text). The serial branch is taken out."""
    worker = code.worker.replace(code.piece, without_the_parallel_branch(code.piece))
    head = 'ExactMeshEdgeGroups.ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {'
    if not worker.startswith(head):
        raise ValueError('unknown form: the head of the block body')
    worker = worker[len(head):]
    own, scalars = set(), {'b'}
    for _, body in re.findall(r'\b(int|bool) (\w+ = [^;]*);', worker):
        scalars |= set(re.findall(r'(?:^|, )(\w+) = ', body))
    scalars |= set(re.findall(r'foreach \(int (\w+) in ', worker))
    locals_ = {}
    for name, init in re.findall(r'(?:int\[\]|bool\[\]|List<int>|var) (\w+) = ([^;]*);', worker):
        # (in a parallel run; `x ? new ... : null` is an own object or none)
        init = init.replace('(!parallel && askInsideOut) ? new int[nm] : null', 'null')
        fresh = re.fullmatch(r'null|(?:parallel \? )?new [^:?]*(?: : \w+)?|(?:hasOpenInputs|askInsideOut) \? new [^:?]* : null', init)
        if fresh and (init.startswith(('parallel', 'null')) or ' : ' not in init or init.endswith(': null')):
            own.add(name)
        locals_[name] = init
    writes = []
    element = r'(?:\[(?:[^\[\]]|\[[^\[\]]*\])*\])*'
    target = rf'(?<![\w.])(\w+)({element})(?:\.\w+{element})* (?:[-+|*&^/%]|<<|>>|\?\?)?=(?![=>])'
    if re.search(r'\b(?:ref|out|fixed|unsafe|goto)\b', worker):
        raise ValueError('unknown form: a reference in the block')
    calls = re.findall(rf'(?<![\w.])(\w+)({element})(?:\.\w+{element})*\.(?!Contains|Clone|WeightOf|Min)\w+\(', worker)
    writes += [(name, '*') for name, _ in calls if name not in own]     # (also through a local name of a shared list)
    for name, index in re.findall(target, worker) + re.findall(r'(\w+)((?:\[[^\]]*\])*)(?:\+\+|--)', worker) \
            + re.findall(r'(?:\+\+|--)(\w+)((?:\[[^\]]*\])*)', worker):
        if name in own or (index == '' and (name in scalars or name in locals_)):
            continue
        writes.append((name, index[1:-1] if name in OF_PIECE | OF_BLOCK and index.count('[') == 1 else '*'))
    for name, args in re.findall(r'\b(\w+)\(((?:[^()]|\([^()]*\))*)\)', re.sub(r'\b(?:if|for|foreach|while|return)\b', ';', worker)):
        if name.startswith('dec_'):         # (a helper writes to its own parameters only, checked below)
            writes += [(a, '*') for a in re.findall(r'(?:^|, )(\w+)(?=,|$)', args) if a not in own | scalars and not a.isdigit()]
    known = READ_ONLY | {'Add', 'Clear', 'List', 'if', 'for', 'foreach', 'dec_add', 'dec_inside_with', 'dec_inside_turned', 'dec_note_alone'}
    writes += [(name + '()', '*') for name in re.findall(r'(\w+)(?:<\w+>)?\(', worker) if name not in known]
    for name in ('dec_add', 'dec_inside_with', 'dec_inside_turned', 'dec_note_alone'):
        body = code.helper(name)
        known = set(re.findall(r'(?:int\[\]|bool\[\]|List<int>|int|bool) (\w+)', body))
        writes += [(a, '*') for a in re.findall(r'(\w+)(?:\[[^\]]*\])? (?:[-+|]?=)(?!=)', body) if a not in known]
    return sorted(set(writes))


def two_blocks_write_one_slot(code):
    p = Partition(code)
    i, j, b, c = z.Ints('first_piece second_piece first_block second_block')
    clashes = []
    for k, (name, index) in enumerate(shared_writes(code)):
        slots = []
        for piece, block, side in ((i, b, 'first'), (j, c, 'second')):
            try:
                slots.append(translate(index, {'i': piece, 'b': block}))
            except ValueError:
                slots.append(z.Int(f'{side}_slot_{k}'))     # (any slot)
        clashes.append(slots[0] == slots[1])
        if name in OF_PIECE:                                # (and the result of a piece goes to its own slot)
            clashes.append(slots[0] != i)
    return p.premises + [0 <= b, b < c, c < p.blocks, code.visits(b, i, p.n, p.per), code.visits(c, j, p.n, p.per)], z.Or(*clashes)


# ---- the winding numbers of one thread, one arbitrary mesh -----------------------------------------------------

class Sparse:
    """The entry of one mesh: its number, its flag, how often it is in the list `touched`; `ok` between two calls of dec_add."""

    def __init__(self, tag=''):
        self.value, self.count = z.Ints(f'number{tag} listed{tag}')
        self.flag = z.Bool(f'flag{tag}')

    def ok(self):
        return sparse_ok(self.value, self.flag, self.count)


def sparse_ok(value, flag, count):
    return z.And(z.Implies(z.Not(flag), value == 0), count == z.If(flag, 1, 0))


def dec_add(code, state, delta):
    """dec_add on the mesh of the entry; a statement that the text lacks is not done."""
    body = one(r'^ dec_add\([^)]*\) \{ (.*) \}$', code.helper('dec_add'))
    guarded = re.match(r'if \(isTouched\[m\] == false\) \{ (.*?) \}', body)
    if guarded is None:
        raise ValueError('unknown form: dec_add')
    value, flag, count = state
    first = z.Not(flag)
    if 'touched.Add(m);' in guarded[1]:
        count = z.If(first, count + 1, count)
    if 'isTouched[m] = true;' in guarded[1]:
        flag = z.BoolVal(True)
    return value + delta if body.endswith('winding[m] += d;') else value, flag, count


def tests_around(body, at):
    """The tests that the statement at `at` of a loop body stands under, outside in (the loop itself is left out)."""
    if body[:at].rstrip()[-1] not in ';{}':
        raise ValueError('unknown form: a statement under a condition without braces')
    opened = []
    for k, c in enumerate(body[:at]):
        if c == '{':
            opened.append(re.split(r'[;{}]', body[:k])[-1].strip())
        elif c == '}':
            opened.pop()
    heads = [re.fullmatch(r'if \((.*)\)', head) for head in opened[1:]]
    if None in heads:
        raise ValueError('unknown form: a statement in an inner loop')
    return [head[1] for head in heads]


def without_the_parallel_branch(text):
    """The piece without `if (parallel) { ... } else { ... }`, the one place where it may ask how the loop runs."""
    head = 'if (parallel) { (bInsideOut ?? (bInsideOut = new List<int>())).Add(i); } else {'
    at = text.find(head)
    if at < 0:
        raise ValueError('unknown form: the branch of the inside-out pieces')
    return text[:at] + text[braces(text, at + len(head) - 1):]


def piece_depends_on_its_block(code):
    """The rows on the merge and on the start of a piece take what a piece sets as a function of the piece. So the decision reads only `INPUTS`, `OWN` and its
    own variables: not the block, no flag beside its own update, no result of another piece."""
    body = without_the_parallel_branch(code.piece)
    body = body[body.index('{'):]
    for known in (r'bOutside\[m\] = true;', r'bEffect\[m\] = true;', r'&& bMatters\[m\] == false\) bMatters\[m\] =',
                  r'(?<=dec_note_alone\(winding, isTouched, touched, negative, )bAlone,'):
        body = re.sub(known, ' ', body)
    slots = re.findall(r'\b(?:keep|flip|front)\b(\[i\])?', body)
    body = re.sub(r'\b(?:keep|flip|front)\[i\]', ' ', body)
    declared = {'i'} | set(re.findall(r'\b(?:int|bool|var|int\[\]) (\w+)(?= = | in )', body))
    names = set(re.findall(r'(?<![\w.])[A-Za-z_]\w*', body))
    helpers = READ_ONLY | {'dec_add', 'dec_inside_with', 'dec_inside_turned', 'dec_note_alone'}
    alone = all(slots) and names <= INPUTS | OWN | WORDS | declared | helpers
    here, there = z.Ints('set_in_this_block set_in_another_block')
    return [z.Implies(alone, here == there)], here != there


def results_depend_on_the_blocks(code):
    """Before the loop and after the replay the code is the serial loop's too: how the loop runs (`blocks`, `parallel`, `per`, the arrays of the blocks) is asked
    only in the known declarations, so what a block is given and what is published do not depend on it."""
    before = code.before
    for known in ('int blocks = ' + code.blocks + ';', 'int per = ExactMeshEdgeGroups.Per(n, blocks);', 'bool parallel = blocks > 1;',
                  *(f'var blk{name} = new bool[blocks][];' for name in ('Outside', 'Matters', 'Effect', 'Alone')),
                  f'var blkInsideOut = {code.lists_made} ? new List<int>[blocks] : null;'):
        if before.count(known) != 1:
            raise ValueError(f'unknown form: {known}')
        before = before.replace(known, ' ')
    published = code.after[code.after.index('classifiedWithoutEffect ='):]
    alone = not re.search(r'\b(?:blocks|parallel|per|blk\w*|ExactMeshEdgeGroups|gParallel)\b', before + published)
    here, there = z.Ints('result_with_one_block result_with_several')
    return [z.Implies(alone, here == there)], here != there


def last_piece_is_remembered(code):
    """The other objects that live as long as the block: `mine` and `zeroFront` are set for every open input before they are read, `given` is only the
    scratch of dec_inside_turned. A new one is refused."""
    head = code.worker[:code.worker.index('for (int i = lo;')]
    objects = set(re.findall(r'(?:\[\]|List<int>|var) (\w+) = ', head))
    if objects != OWN | set(FLAGS.values()) | {'changeFront', 'changeBack', 'bInsideOut'}:
        raise ValueError(f'unknown form: the objects of a block {sorted(objects)}')
    body = code.piece[code.piece.index('{'):]
    sets = re.search(r'if \(hasOpenInputs\) \{ foreach \(int m in openInputs\) \{ mine\[m\] = ([^;]*); if \(stack\[i\] != null\) foreach \(int ti in stack\[i\]\) '
                     r'mine\[m\] \|= ([^;]*); zeroFront\[m\] = ([^;]*);', body)
    fresh = sets is not None and not re.search(r'\b(?:mine|zeroFront)\b', body[:sets.start()] + ''.join(sets.groups())) \
        and tests_around(body, sets.start()) == []
    scratch = len(re.findall(r'\bgiven\b', body)) == len(re.findall(r'dec_inside_turned\(winding, touched, negative, given\)', body))
    now, before = z.Ints('read_at_a_piece read_after_another_piece')
    return [z.Implies(fresh and scratch, now == before)], now != before


def piece_starts_with_other_numbers(code, text, first_piece):
    """At the start of a piece all numbers are 0, whichever piece ran before it on the thread (or none). So a piece's decision does not depend on the
    block it is in, and the serial loop makes the same one."""
    loop = text.index(first_piece)
    fresh = all(s in text[:loop] for s in ('int[] winding = new int[nm];', 'bool[] isTouched = new bool[nm];', 'var touched = new List<int>();'))
    body = text[loop:braces(text, loop)]
    # (the `continue`s of the loop over the stack's triangles stay in the piece)
    rest = body[body.index('dec_add('):]
    while 'foreach (int ti in stack[i]) {' in rest:
        inner = rest.index('foreach (int ti in stack[i]) {')
        rest = rest[:inner] + rest[braces(rest, inner):]
    if re.search(r'\b(?:continue|break|return|goto|throw)\b', rest):
        raise ValueError('unknown form: a piece left early')
    reset = re.search(r'foreach \(int m in touched\) \{ ((?:winding\[m\] = 0; )?)((?:isTouched\[m\] = false; )?)\} ((?:touched\.Clear\(\); )?)\}$', body)
    before, dirty = Sparse('_before'), Sparse('_unknown')
    first, negative_left = z.Bools('first_piece_of_the_block input_left_in_negative')
    value, flag, count = before.value, before.flag, before.count
    if reset is not None:
        value = z.If(z.And(count > 0, bool(reset[1])), 0, value)
        flag = z.And(flag, z.Not(z.And(count > 0, bool(reset[2]))))
        count = z.IntVal(0) if reset[3] else count
    start = (z.If(first, 0 if fresh else dirty.value, value), z.If(first, False if fresh else dirty.flag, flag),
             z.If(first, 0 if fresh else dirty.count, count))
    # (the list of the inputs with a negative number: cleared where it is not empty)
    at = body.find('negative.Clear();')
    tests = tests_around(body, at) if at >= 0 else ['false']
    cleared = z.And(*(translate(t, {'askInsideOut': z.BoolVal(True), 'negative.Count': z.IntVal(1)}) for t in tests)) \
        if set(tests) <= {'false', 'askInsideOut && negative.Count > 0'} else z.Bool('cleared_sometimes')
    if reset is not None and tests_around(body, reset.start()):
        raise ValueError('unknown form: a reset under a condition')
    return [before.ok()], z.Or(start[0] != 0, start[1], start[2] != 0, z.And(z.Not(first), negative_left, z.Not(cleared)))


def dec_add_breaks_the_list(code):
    s, d = Sparse(), z.Int('delta')
    value, flag, count = dec_add(code, (s.value, s.flag, s.count), d)
    return [s.ok()], z.Or(value != s.value + d, z.Not(sparse_ok(value, flag, count)))


def question_changes_the_numbers(code):
    """dec_inside_with: `inside` counts the asked number of the mesh, and afterwards the numbers are what they were."""
    body = code.helper('dec_inside_with')
    s, asked = Sparse(), z.Int('asked')
    state = (s.value, s.flag, s.count)
    if 'dec_add(winding, isTouched, touched, m, 0);' in body:
        state = dec_add(code, state, 0)
    one(r'int saved = winding\[m\]; winding\[m\] = value; bool result = inside\(winding, touched\);', body)
    counted = z.If(z.And(state[2] > 0, asked > 0), 1, 0)
    after = state[0] if 'winding[m] = saved;' in body else asked
    return [s.ok()], z.Or(counted != z.If(asked > 0, 1, 0), after != s.value, z.Not(sparse_ok(after, state[1], state[2])))


def turning_changes_the_numbers(code, text):
    """dec_inside_turned: `inside` sees the absolute value of a listed number, and afterwards the numbers are what they were. A mesh that is
    listed twice would keep its absolute value."""
    body = code.helper('dec_inside_turned')
    one(r'foreach \(int m in negative\) \{ given\[m\] = winding\[m\]; winding\[m\] = Math\.Abs\(winding\[m\]\); \} bool result = ', body)
    value, times = z.Ints('number times_listed')
    guard = text.count('negative.Add(m);') == len(re.findall(r'negative\.Contains\(m\) == false\) negative\.Add\(m\);', text)) == 2
    size = z.If(value < 0, -value, value)
    given = z.If(times <= 1, value, size)
    after = z.If(times == 0, value, given if 'foreach (int m in negative) winding[m] = given[m];' in body else size)
    return [times >= 0, times <= (1 if guard else 2)], after != value


# ---- the flags of the blocks -----------------------------------------------------------------------------------

def merged_flag_differs(code, flag):
    """The merged flag of a mesh is the serial one: true where at least one piece sets it. `sets` is any property of a piece; a flag that is true
    has a piece (a block) that set it, and those witnesses are the only instances needed."""
    p = Partition(code)
    sets, of_block, setter = z.Function('sets', z.IntSort(), z.BoolSort()), z.Function('flag_of_block', z.IntSort(), z.BoolSort()), \
        z.Function('piece_that_set', z.IntSort(), z.IntSort())
    serial, merged = z.Bools('serial_flag merged_flag')
    piece, block = z.Ints('piece_of_serial block_of_merged')
    own = FLAGS[flag]
    stored = re.findall(r'(blk\w+)\[b\] = ' + own + ';', code.stores)
    slot = stored[0] if len(stored) == 1 else None
    first, bound = code.merge_bounds
    read = re.search(r'\b(\w+) = ' + slot + r'\[b\]', code.merge_reads) if slot else None
    writers = re.findall(rf'if \((\w+)\[m\]\) {flag}\[m\] = true;', code.merge_lines)
    done = read is not None and writers == [read[1]]

    def read_by_merge(b):
        return z.And(translate(first, {'blocks': p.blocks}) <= b, translate(bound, {'b': b, 'blocks': p.blocks}))

    home, quotient = p.block_of(piece, 'serial')
    premises = p.premises + quotient + [
        z.Implies(serial, z.And(0 <= piece, piece < p.n, sets(piece))),
        z.Implies(z.And(sets(piece), 0 <= home, home < p.blocks, code.visits(home, piece, p.n, p.per)), of_block(home)),
        z.Implies(of_block(block), z.And(code.visits(block, setter(block), p.n, p.per), sets(setter(block)))),
        z.Implies(z.And(sets(setter(block)), 0 <= setter(block), setter(block) < p.n), serial)]
    if done:
        premises += [z.Implies(merged, z.And(0 <= block, block < p.blocks, read_by_merge(block), of_block(block))),
                     z.Implies(z.And(read_by_merge(home), of_block(home)), merged)]
    else:
        premises += [z.Not(merged)]
    return premises, merged != serial


def flag_is_lost_in_a_block(code, flag):
    """One piece leaves a flag that is true, and sets it where its own test says so. (`matters` and `alone` skip or repeat the test once the flag is
    true, and where that happens depends on the block.)"""
    before, asks, own = z.Bools('flag_before piece_asks piece_sets')
    if flag == 'matters':
        lines = re.findall(r'if \(([^()]*)\) bMatters\[m\] = ([^;]*);', code.piece)
        if len(lines) != 2 or code.piece.count('bMatters[m] =') != 2 + code.piece.count('bMatters[m] == false'):
            raise ValueError('unknown form: bMatters')
        after = before
        parts = [z.If(translate(cond, {'mine[m]': asks, 'bMatters[m]': before}), own, before) for cond, _ in lines]
        return [], z.Or(*(part != z.Or(before, z.And(asks, own)) for part in parts))
    if flag == 'alone':
        value = one(r'alone\[m\] = ((?:alone\[m\] \|\| )?)\(winding\[m\] < 0 && ', code.helper('dec_note_alone'))
        after = z.Or(before, own) if value else own
    else:
        lines = re.findall(re.escape(FLAGS[flag]) + r'\[m\] = ([^;]*);', code.piece)
        if not lines:
            raise ValueError(f'unknown form: {flag}')
        after = z.And(*(z.If(own, translate(value, {}), before) for value in lines))
    return [], after != z.Or(before, own)


# ---- the replay of the inside-out pieces -----------------------------------------------------------------------

def replay_order_differs(code):
    """The replay runs if a piece is listed, in the order of the serial loop, each piece once: for two of them i < j, i comes first. A block appends its pieces
    in ascending order; its list is read from the start."""
    p = Partition(code)
    i, j = z.Ints('first_piece second_piece')
    b, quotient_b = p.block_of(i, 'first')
    c, quotient_c = p.block_of(j, 'second')
    stored = code.stores_list
    made = translate(code.lists_made, {'blocks': p.blocks, 'askInsideOut': z.BoolVal(True)})
    outer = one(r'for \(int b = ([^;]*); ([^;]*); (\+\+b|--b)\) \{ List<int> list = blkInsideOut\[b\];', code.replay)
    inner = one(r'for \(int li = ([^;]*); ([^;]*); (\+\+li|--li)\) \{ int i = list\[li\];', code.replay)
    if inner[:2] not in (('0', 'li < list.Count'), ('list.Count - 1', 'li >= 0')):
        raise ValueError(f'unknown form: {inner}')

    def read(block):
        start, up = translate(outer[0], {'blocks': p.blocks}), outer[2] == '++b'
        return z.And(stored, start <= block if up else block <= start, translate(outer[1], {'b': block, 'blocks': p.blocks}))

    def asked(block):
        return z.And(translate(code.any_bounds[0], {'blocks': p.blocks}) <= block, translate(code.any_bounds[1], {'b': block, 'blocks': p.blocks}))

    blocks_in_order = b < c if outer[2] == '++b' else b > c
    in_list = i < j if inner[2] == '++li' else i > j
    # (one listed piece alone must start the replay too: each of them, not only the first)
    return p.premises + [p.blocks > 1, 0 <= i, i < j, j < p.n] + quotient_b + quotient_c, \
        z.Not(z.And(made, asked(b), asked(c), read(b), read(c), z.Or(blocks_in_order, z.And(b == c, in_list))))


def replayed_text(code):
    """The replay's body as it follows from the block's: without the results, the flags and the questions about the open inputs, with the serial branch. The tests
    for a negative number are left to replay_lists_other_inputs."""
    text = code.piece[code.piece.index('{') + 1:-1]
    collect = 'foreach (int m in touched) COLLECT'

    def drop(pattern, count, put=''):
        nonlocal text
        text, found = re.subn(pattern, put, text)
        if found != count:
            raise ValueError(f'unknown form: {found} matches of {pattern}')
    drop(r'if \(representative\[i\] == false\) continue; ', 1)
    drop(r'if \(recordFront [^;]*\) front\[i\] = [^;]*; ', 1)
    drop(r'foreach \(int m in touched\) if \([^;{}]*\) \{ bOutside\[m\] = \w+; if \([^;{}]*\) negative\.Add\(m\); \}', 2, collect)
    drop(r'askInsideOut \? negative\.Count : 0', 1, 'negative.Count')
    drop(r'if \(\w+ != \w+\) dec_note_alone\([^;]*\); ', 2)
    drop(r'keep\[i\] = [^;]*; flip\[i\] = [^;]*; ', 1)
    for _ in range(2):
        at = text.find('if (hasOpenInputs) {')
        if at < 0:
            raise ValueError('unknown form: the questions about the open inputs')
        text = text[:at] + text[braces(text, at) + 1:]
    # the three blocks around the serial branch are opened; its own flags of `alone` are the shared ones there
    for head in ('if (askInsideOut && negative.Count > 0) {', 'if (frontTurned != inFront || backTurned != inBack) {'):
        at = text.find(head)
        if at < 0:
            raise ValueError(f'unknown form: {head}')
        end = braces(text, at)
        text = text[:at] + text[at + len(head) + 1:end - 1] + text[end + 1:]
    head = 'if (parallel) { (bInsideOut ?? (bInsideOut = new List<int>())).Add(i); } else {'
    at = text.find(head)
    if at < 0:
        raise ValueError('unknown form: the branch of the inside-out pieces')
    end = braces(text, at + len(head) - 1)
    text = text[:at] + text[at + len(head) + 1:end - 1] + text[end + 1:]
    return text.replace('bAlone', 'alone').strip()


def replay_numbers_differ(code):
    """The replay does for a listed piece what the serial loop does: its whole body is compared as text with the block's (replayed_text); then the report gets the
    same function of the same numbers. Its objects are made before the first piece."""
    start = code.replay.index('for (int li = ')
    body = code.replay[code.replay.index('{', start) + 1:braces(code.replay, start) - 1]
    body, found = re.subn(r'foreach \(int m in touched\) if \([^;{}]*\) negative\.Add\(m\);', 'foreach (int m in touched) COLLECT', body)
    before = re.sub(r'(?:int\[\]|bool\[\]|var) \w+ = new [^;]*;', '', code.replay[:code.replay.index('for (int b = ')])
    after = code.replay[braces(code.replay, start):]
    same = found == 2 and body.replace('int i = list[li];', '', 1).strip() == replayed_text(code) \
        and before.split() == ['if', '(anyIo)', '{'] and set(after) <= set('} ')
    number, other = z.Ints('number_in_the_block number_in_the_replay')
    return [z.Implies(same, number == other)], number != other


def replay_lists_other_inputs(code):
    """The inputs with a negative number, collected on each side: the block's test (inside its test for numbers outside 0 and 1) and the replay's."""
    outer = re.findall(r'foreach \(int m in touched\) if \((.*?)\) \{ bOutside\[m\] = true; if \((.*?)\) negative\.Add\(m\); \}', code.piece)
    inner = re.findall(r'foreach \(int m in touched\) if \((.*?)\) negative\.Add\(m\);', code.replay)
    if len(outer) != 2 or len(inner) != 2:
        raise ValueError('unknown form: the inputs with a negative number')
    number, listed, closed = z.Int('number'), z.Bool('already_listed'), z.Bool('closed_input')
    names = {'ExactWinding[m]': closed, 'winding[m]': number, 'negative.Contains(m)': listed, 'askInsideOut': z.BoolVal(True)}
    return [], z.Or(*(z.And(translate(a, names), translate(b, names)) != translate(c, names) for (a, b), c in zip(outer, inner)))


def order_of_closed_inputs_differs(code):
    """The replay does not ask the questions about the open inputs, and a block skips some of them once a flag is true. They can put an open input into
    `touched` earlier; the order of two closed inputs, which is the order of the changes in the report, stays."""
    asks = one(r'for \(int m = 0; m < nm; \+\+m\) if \(([^{};]*)\) openInputs\.Add\(m\);', code.before)
    x, y, asked, x_at, y_at, asked_at = z.Ints('first_input second_input asked_input first_touch second_touch question')
    closed = z.Function('closed', z.IntSort(), z.BoolSort())
    names = {'ExactWinding[m]': closed(asked), 'sheetRole == null': z.Bool('no_sheets'), 'sheetRole[m]': z.Bool('is_a_sheet')}

    def touched_at(mesh, at):
        return z.If(z.And(mesh == asked, asked_at < at), asked_at, at)
    return [closed(x), closed(y), x != y, translate(asks, names), x_at < y_at, x_at != asked_at, y_at != asked_at], \
        touched_at(x, x_at) >= touched_at(y, y_at)


# ---- the sign of two normals in one plane ----------------------------------------------------------------------

def same_plane_sign_differs(code):
    """same_plane_normal_dot_sign: N' = f N with f != 0 (one plane), Axis a component that is not 0 and Sign its sign: the product of the signs is the
    sign of N . N'. That equal keys mean one plane, and what Axis and Sign are, are premises (ExactMeshArrangement)."""
    guard = one(r'if \((arr\.CanonicalPlane\(4 \* si\) == arr\.CanonicalPlane\(4 \* sj\)(?: && Ti\.Axis == Tj\.Axis)?)\) return Ti\.Sign \* Tj\.Sign; '
                r'return ExactLimbSigns\.Dot\(Ti\.NX, Ti\.NY, Ti\.NZ, Tj\.NX, Tj\.NY, Tj\.NZ\);', code.code['sign'])
    normal, factor = z.Reals('nx ny nz'), z.Real('factor')
    axis, other_axis = z.Ints('axis other_axis')

    def sign(v):
        return z.If(v > 0, 1, z.If(v < 0, -1, 0))

    def component(a, scale):
        return z.If(a == 0, scale * normal[0], z.If(a == 1, scale * normal[1], scale * normal[2]))
    first, second = component(axis, 1), component(other_axis, factor)
    squares = z.Sum([v * v for v in normal])
    premises = [factor != 0, 0 <= axis, axis <= 2, 0 <= other_axis, other_axis <= 2, first != 0, second != 0]
    if 'Axis' in guard:
        premises.append(axis == other_axis)
    # N . N' = f |N|^2
    return premises, z.Or(z.And(factor * squares > 0, sign(first) * sign(second) != 1), z.And(factor * squares < 0, sign(first) * sign(second) != -1),
                          factor * squares == 0)


# ---- the rows --------------------------------------------------------------------------------------------------

BLOCK_START, REPLAY_START = 'for (int i = lo;', 'for (int li = 0;'
RESET = 'foreach (int m in touched) { winding[m] = 0; isTouched[m] = false; } touched.Clear(); }'
CONTAINS = ' && negative.Contains(m) == false) negative.Add(m);'


def last(text, before, after):
    """Plant a fault at the last place: the replay's copy of a line."""
    at = text.rindex(before)
    return text[:at] + after + text[at + len(before):]


# name: (model, [(label of the fault, part of the text, before, after)]); `last:` plants at the last occurrence, else at the first
ROWS = {
    'a_piece_is_in_no_block': (a_piece_without_block, [
        ('per_rounded_down', 'groups', '(count + blocks - 1) / blocks', 'count / blocks'),
        ('last_piece_dropped', 'method', 'Math.Min(n, lo + per)', 'Math.Min(n - 1, lo + per)')]),
    'a_piece_is_in_two_blocks': (two_blocks_with_one_piece, [
        ('block_end_included', 'method', 'for (int i = lo; i < hi;', 'for (int i = lo; i <= hi;'),
        ('block_starts_one_early', 'method', 'int lo = b * per,', 'int lo = Math.Max(0, b * per - 1),')]),
    'a_block_visits_no_piece': (a_block_leaves_the_pieces, [
        ('end_not_capped', 'method', 'Math.Min(n, lo + per)', 'lo + per')]),
    'block_bounds_overflow_int32': (block_bounds_overflow, [
        ('start_too_far', 'method', 'int lo = b * per,', 'int lo = b * per * 4,')]),
    'a_count_has_no_block': (no_block_at_all, [
        ('small_count_without_block', 'groups', '(count < ParallelFrom) ? 1 :', '(count < ParallelFrom) ? 0 :')]),
    'winding_predicate_runs_in_several_blocks': (predicate_on_several_threads, [
        ('predicate_in_parallel', 'method', '(WindingPredicate is null) ? ExactMeshEdgeGroups.Blocks(n) : 1', 'ExactMeshEdgeGroups.Blocks(n)')]),
    'two_blocks_write_one_slot': (two_blocks_write_one_slot, [
        ('shared_flags', 'method', 'bool[] bMatters = parallel ? new bool[nm] : matters;', 'bool[] bMatters = matters;'),
        ('flag_written_directly', 'method', 'bEffect[m] = true;', 'effect[m] = true;'),
        ('shared_numbers', 'method', 'int[] winding = new int[nm]; bool[] isTouched', 'winding = shared; bool[] isTouched'),
        ('wrong_piece', 'method', 'flip[i] = inFront;', 'flip[i + 1] = inFront;'),
        ('wrong_block', 'method', 'blkEffect[b] = bEffect;', 'blkEffect[0] = bEffect;'),
        ('shared_list_by_another_name', 'method', 'flip[i] = inFront;', 'flip[i] = inFront; var q = openInputs; q.Add(i);'),
        ('effect_noted_in_the_block', 'method', 'flip[i] = inFront;', 'flip[i] = inFront; add_inside_out_effect(ot, stack[i], given, given, negative, bAlone);')]),
    'a_result_depends_on_the_number_of_blocks': (results_depend_on_the_blocks, [
        ('open_inputs_not_asked', 'method', 'bool hasOpenInputs = openInputs.Count > 0;', 'bool hasOpenInputs = blocks == 1 && openInputs.Count > 0;'),
        ('certificate_dropped', 'method', 'CertificateFront = front;', 'CertificateFront = parallel ? null : front;'),
        ('flags_cleared_after_the_merge', 'method', 'classifiedWithoutEffect = new List<int>();',
         'classifiedWithoutEffect = new List<int>(); if (blocks > 1) Array.Clear(effect, 0, nm);')]),
    'touched_list_misses_a_number': (dec_add_breaks_the_list, [
        ('flag_not_set', 'helpers', 'isTouched[m] = true; ', ''),
        ('not_listed', 'helpers', 'touched.Add(m); ', '')]),
    'a_piece_starts_with_other_numbers': (lambda c: piece_starts_with_other_numbers(c, c.worker, BLOCK_START), [
        ('number_not_reset', 'method', RESET, RESET.replace('winding[m] = 0; ', '')),
        ('flag_not_reset', 'method', RESET, RESET.replace('isTouched[m] = false; ', '')),
        ('list_not_cleared', 'method', RESET, RESET.replace('touched.Clear(); ', '')),
        ('negative_not_cleared', 'method', 'negative.Clear(); ', ''),
        ('negative_cleared_only_with_an_effect', 'method', ' } } negative.Clear(); }', ' } negative.Clear(); } }'),
        ('numbers_made_once_for_all_blocks', 'method', 'int[] winding = new int[nm]; bool[] isTouched', 'bool[] isTouched')]),
    'a_piece_depends_on_its_block': (piece_depends_on_its_block, [
        ('kept_by_the_way_it_runs', 'method', 'keep[i] = inFront != inBack;', 'keep[i] = parallel ? inFront : inFront != inBack;'),
        ('effect_not_in_the_first_block', 'method', 'if ((zeroFront[m] != zeroBack) != keep[i])', 'if (b > 0 && (zeroFront[m] != zeroBack) != keep[i])'),
        ('front_only_in_a_serial_run', 'method', 'if (recordFront && (', 'if (recordFront && !parallel && ('),
        ('first_piece_skipped', 'method', 'if (representative[i] == false)', 'if (representative[i] == false || i == lo)'),
        ('last_result_read', 'method', 'flip[i] = inFront;', 'flip[i] = i > 0 && keep[i - 1];'),
        ('flag_read', 'method', 'flip[i] = inFront;', 'flip[i] = inFront != bEffect[0];')]),
    'a_piece_reads_what_the_last_one_left': (last_piece_is_remembered, [
        ('mine_kept', 'method', 'mine[m] = ot.Mesh == m;', 'mine[m] |= ot.Mesh == m;'),
        ('zero_front_set_sometimes', 'method', 'zeroFront[m] = winding[m] > 0 ?', 'if (stack[i] == null) zeroFront[m] = winding[m] > 0 ?')]),
    'a_replayed_piece_starts_with_other_numbers': (lambda c: piece_starts_with_other_numbers(c, c.replay, REPLAY_START), [
        ('number_not_reset', 'last:method', RESET, RESET.replace('winding[m] = 0; ', '')),
        ('flag_not_reset', 'last:method', RESET, RESET.replace('isTouched[m] = false; ', '')),
        ('list_not_cleared', 'last:method', RESET, RESET.replace('touched.Clear(); ', '')),
        ('negative_not_cleared', 'last:method', 'negative.Clear(); ', '')]),
    'asking_about_an_input_changes_the_numbers': (question_changes_the_numbers, [
        ('not_restored', 'helpers', 'winding[m] = saved; ', ''),
        ('input_not_listed', 'helpers', 'dec_add(winding, isTouched, touched, m, 0); ', '')]),
    'asking_for_absolute_values_changes_the_numbers': (lambda c: turning_changes_the_numbers(c, c.piece), [
        ('not_restored', 'helpers', 'foreach (int m in negative) winding[m] = given[m]; ', ''),
        ('input_listed_twice', 'method', CONTAINS, ') negative.Add(m);')]),
    'asking_for_absolute_values_changes_the_replayed_numbers': (lambda c: turning_changes_the_numbers(c, c.replay), [
        ('input_listed_twice', 'last:method', CONTAINS, ') negative.Add(m);')]),
    'replay_order_differs_from_serial': (replay_order_differs, [
        ('blocks_reversed', 'method', 'for (int b = 0; b < blocks; ++b) { List<int> list', 'for (int b = blocks - 1; b >= 0; --b) { List<int> list'),
        ('first_block_skipped', 'method', 'for (int b = 0; b < blocks; ++b) { List<int> list', 'for (int b = 1; b < blocks; ++b) { List<int> list'),
        ('list_reversed', 'method', 'for (int li = 0; li < list.Count; ++li)', 'for (int li = list.Count - 1; li >= 0; --li)'),
        ('replay_not_started_for_the_first_block', 'method', 'for (int b = 0; b < blocks; ++b) if (blkInsideOut[b]', 'for (int b = 1; b < blocks; ++b) if (blkInsideOut[b]'),
        ('lists_only_from_three_blocks', 'method', '(blocks > 1 && askInsideOut) ?', '(blocks > 2 && askInsideOut) ?'),
        ('list_not_stored', 'method', 'if (blkInsideOut != null) blkInsideOut[b] = bInsideOut; ', '')]),
    'replay_adds_other_numbers': (replay_numbers_differ, [
        ('open_inputs_left_out', 'last:method', 'if (openWinding != null) {', 'if (false && openWinding != null) {'),
        ('region_rule_left_out', 'last:method', 'if (RegionClipping && region_listed_before(stack[i], ti)) continue; ', ''),
        ('sheets_left_out', 'last:method', 'if (sheetFront[m] != null && sheetFront[m][i] != 0)', 'if (false)'),
        ('front_count_zero', 'last:method', 'int negativeInFront = negative.Count;', 'int negativeInFront = 0;'),
        ('other_piece', 'last:method', 'var ot = output[i];', 'var ot = output[li];'),
        ('sides_exchanged', 'last:method', 'changeFront, changeBack, negative, alone', 'changeBack, changeFront, negative, alone'),
        ('stack_left_out', 'last:method', 'add_inside_out_effect(ot, stack[i],', 'add_inside_out_effect(ot, null,'),
        ('other_flags', 'last:method', 'changeBack, negative, alone);', 'changeBack, negative, matters);'),
        ('inputs_reversed', 'last:method', 'bool inBack = inside(', 'negative.Reverse(); bool inBack = inside('),
        ('back_asked_without_turning', 'last:method', 'bool backTurned = dec_inside_turned(winding, touched, negative, given);', 'bool backTurned = inBack;'),
        ('other_change', 'last:method', 'k < negativeInFront ? changedFront : 0', 'changedFront')]),
    'replay_lists_other_inputs': (replay_lists_other_inputs, [
        ('zero_listed', 'last:method', 'winding[m] < 0 && negative', 'winding[m] <= 0 && negative'),
        ('open_input_listed', 'last:method', 'if (ExactWinding[m] && winding[m] < 0', 'if (winding[m] < 0')]),
    'questions_about_open_inputs_reorder_closed_ones': (order_of_closed_inputs_differs, [
        ('closed_input_asked', 'method', 'if (ExactWinding[m] == false && (sheetRole', 'if ((sheetRole')]),
    'sign_of_normals_in_one_plane_differs': (same_plane_sign_differs, [
        ('other_axis', 'sign', ' && Ti.Axis == Tj.Axis', '')]),
}
for _flag, _own in FLAGS.items():
    _short = dict(outsideZeroOne='bo', matters='bm', effect='be', alone='ba')[_flag]
    _slot = dict(outsideZeroOne='blkOutside', matters='blkMatters', effect='blkEffect', alone='blkAlone')[_flag]
    ROWS[f'merged_{_flag}_differs_from_serial'] = (lambda c, f=_flag: merged_flag_differs(c, f), [
        ('not_merged', 'method', f'if ({_short}[m]) {_flag}[m] = true; ', ''),
        ('not_stored', 'method', f'{_slot}[b] = {_own}; ', ''),
        ('first_block_skipped', 'method', 'for (int b = 0; b < blocks; ++b) { bool[]', 'for (int b = 1; b < blocks; ++b) { bool[]'),
        ('last_block_skipped', 'method', 'for (int b = 0; b < blocks; ++b) { bool[]', 'for (int b = 0; b < blocks - 1; ++b) { bool[]')])
    ROWS[f'a_piece_drops_{_flag}'] = (lambda c, f=_flag: flag_is_lost_in_a_block(c, f), [dict(
        outsideZeroOne=('set_to_false', 'method', 'bOutside[m] = true;', 'bOutside[m] = false;'),
        matters=('overwritten', 'method', 'if (mine[m] && bMatters[m] == false)', 'if (mine[m])'),
        effect=('set_to_false', 'method', 'bEffect[m] = true;', 'bEffect[m] = false;'),
        alone=('overwritten', 'helpers', 'alone[m] = alone[m] || (', 'alone[m] = ('))[_flag]])


def plant(code, part, before, after):
    place = part.split(':')[-1]
    if before not in code[place]:
        raise ValueError(f'unknown form: no place for the fault {before}')
    changed = last(code[place], before, after) if part.startswith('last:') else code[place].replace(before, after, 1)
    return {**code, place: changed}


def decision_rows(code, timeout_ms, names=None, faults=True):
    """The rows on the given text: each obligation (unsat), its premises (sat) and its planted faults (sat)."""
    rows = []
    for name, (model, planted) in ROWS.items():
        if names is not None and name not in names:
            continue
        premises, goal = model(Code(code))
        row = check_expr(name, premises, goal, 'unsat', timeout_ms)
        row['has_premises'] = bool(premises)
        rows.append(row)
        if premises:
            rows.append(check_expr(f'premises_satisfiable__{name}', [], z.And(*premises), 'sat', timeout_ms))
        for label, *fault in planted if faults else ():
            premises, goal = model(Code(plant(code, *fault)))
            rows.append(check_expr(f'{name}__mutant_{label}', premises, goal, 'sat', timeout_ms))
    return rows


def decision_blocks(timeout_ms):
    source_contract(BOOLEAN, DECISION_ANCHORS)
    source_contract(GROUPS, GROUPS_ANCHORS)
    return report(decision_rows(read_code(), timeout_ms))
