---
name: brutal-review
description: Runs an adversarial review of the assistant's own claims, numbers, plots, tests and conclusions before they are presented, and lists what is wrong, unverified or missing. Use when the user asks "what's left / what's wrong", "be brutally honest", "don't hallucinate", "check everything", asks for a reviewer or devil's-advocate agent, or before delivering a report, figure, paper section or analysis result.
---

# Brutal review

Assume the work is wrong until the evidence says otherwise. The goal is to
find the error before the user or a reviewer does.

## Checklist: copy it and fill in every line

```
Review:
- [ ] Every number traced to a file, command output or measurement in this session (name it)
- [ ] Every number re-derived or re-read, not recalled from memory
- [ ] Measured vs derived vs assumed vs unknown labelled for each claim
- [ ] Counts re-counted from the source (runs, samples, files, pages)
- [ ] Denominators checked: is the percentage diluted by items that could never fail?
- [ ] Plots: axes, units, n, error bars, cherry-picked range, colour legibility, figure matches the text
- [ ] Tests: did they run in this session and pass? Would they fail if the bug were present?
- [ ] Gates and thresholds: does a clean or good input pass? Does a known-bad one fail?
- [ ] Conclusions: does the evidence support this claim, or only a weaker one?
- [ ] Held-out or sealed data: was it used to choose anything?
- [ ] Contradictions with earlier statements, docs or memory in this project
- [ ] Anything claimed as done that was not actually executed
```

## Output

**Wrong** (fix before presenting), **Unverified** (state as such), and
**Missing** (what a reviewer will ask for), ranked most-severe first. Give
each item one line: the claim, the evidence, the consequence. Omit empty
sections, and say "nothing survived" when nothing did. Never pad the list.

If the user asks for a separate reviewer agent, spawn one with this checklist
and the artefact paths. Do not spawn one otherwise.
