import { strict as assert } from 'node:assert';
import { test } from 'node:test';
import { probeFailed, caseProblems } from './probe-result.mjs';

test('recognizes failed probe results with and without browser timing', () => {
    for (const result of ['Bad | failed | input=x', '[17 ms] Bad | failed | input=x',
        '[4 ms] EXCEPTION InvalidOperationException: failure', 'unknown demo xyz'])
        assert.equal(probeFailed(result), true, result);
    for (const result of ['[1 ms] Good | succeeded | input=x', '[3 ms] Warn | warning | input=x',
        '[3 ms] Good | text contains Bad | input=x'])
        assert.equal(probeFailed(result), false, result);
});

test('a case with expectContains passes on the documented refusal and fails when the text is missing', () => {
    const refused = '[5 ms] Bad | Refused / failed: OpenInput | input=abc | SolidBooleanPipeline.Error=InputRepair is Refuse';
    const refusal = { name: 'x', expectedInputHash: 'abc', expectContains: ['OpenInput', 'InputRepair is Refuse'] };
    assert.deepEqual(caseProblems(refusal, refused), []);
    assert.equal(caseProblems({ ...refusal, expectContains: ['Success'] }, refused).length, 1);
    assert.equal(caseProblems({ ...refusal, expectedInputHash: 'zzz' }, refused).length, 1);
    // without expectContains a failure is still a problem
    assert.equal(caseProblems({ name: 'y', expectedInputHash: 'abc' }, refused).length, 1);
    assert.deepEqual(caseProblems({ name: 'y', expectedInputHash: 'abc' }, '[5 ms] Good | ok | input=abc'), []);
});
