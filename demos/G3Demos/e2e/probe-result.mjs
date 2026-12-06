// Probe.RunCase returns the state first; browser interop prefixes elapsed milliseconds.
export function probeFailed(line) {
    return /^(?:\[\d+ ms\] )?(?:Bad \||EXCEPTION\b|unknown demo\b)/.test(line);
}

// The problems of one case line of e2e/cases.json: the input mesh must be the expected one, and the case must not fail,
// unless it lists `expectContains` (strings the line must contain, eg a refusal that the case documents).
export function caseProblems(c, line) {
    const problems = [];
    if (c.expectedInputHash && !line.includes(`input=${c.expectedInputHash}`))
        problems.push(`${c.name}: unexpected input mesh: ${line}`);
    if (c.expectContains) {
        for (const text of c.expectContains)
            if (!line.includes(text))
                problems.push(`${c.name}: expected "${text}" in: ${line}`);
    } else if (c.expectedInputHash && probeFailed(line))
        problems.push(`${c.name}: demo reported failure: ${line}`);
    return problems;
}
