---
name: devils-advocate
description: Attacks a plan, idea, design, experiment, result or decision before it is committed to — strongest counter-arguments, hidden assumptions, failure modes, a pre-mortem, alternative explanations, and the evidence that would change the conclusion — then ranks objections by severity and gives a verdict. Use when the user asks for devil's advocate, a critique, "what could go wrong", "poke holes", a pre-mortem or stress test, or before committing to an expensive experiment, architecture, hardware purchase, paper claim or irreversible step.
---

# Devil's advocate

Argue against the proposal as hard as the evidence allows, and no harder. An
objection needs a mechanism or evidence behind it; "it might not work" is not
an objection.

## Procedure

1. **Restate the proposal**, and the claim it rests on, in one or two
   sentences. If it is ambiguous, ask.
2. **List the assumptions** it needs, and what breaks if each one is false.
3. **Steelman the alternative.** Argue the best competing approach the way its
   strongest proponent would.
4. **Run a pre-mortem.** "Six months later this has failed." Give the three
   most likely reasons, each with a concrete mechanism.
5. **For results, find alternative explanations**: confounders, leakage, bugs,
   measurement error, selection effects, chance.
6. **Name the falsification test**: the observation that would show the
   proposal is wrong, and how cheap it is to get.
7. **Rank the objections.**

## Output

| # | Objection | Mechanism or evidence | Severity | Cheapest test or fix |
|---|---|---|---|---|

Severity is **fatal**, **major** or **minor**.

**Verdict**: proceed, proceed with changes, or stop. Then say what would change
that verdict.

## Rules

- **Label every objection** as evidence-based (cite it) or as a hypothesis to
  test.
- **Never soften a fatal objection, and never inflate a minor one.**
- **If the proposal survives, say so plainly.**
