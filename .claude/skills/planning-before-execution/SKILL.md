---
name: planning-before-execution
description: Produces a detailed, evidence-based plan before a non-trivial task is executed — goal and pass/fail success criteria, facts gathered first, assumptions marked verified or unverified, options with trade-offs, numbered steps each with a check, risks and rollback — and waits for approval before costly or irreversible steps. Use before multi-step coding, experiments, training runs, data collection, hardware or robot work, paper restructuring, installs or configuration changes, or when the user says "plan", "think first", "before you start" or "detailed plan".
---

# Planning before execution

## Skip the plan when

- **The task is trivial**: a one-line fix, a direct factual question, or a step
  the user already specified exactly.
- **Say so in one line**, "no plan needed", then do it.

## Procedure

1. **Goal.** One sentence, plus success criteria written as checks that can
   pass or fail.
2. **Facts first.** Read the relevant files, run read-only commands, check the
   docs. Never plan from memory of how things usually are.
3. **Assumptions.** Mark each one VERIFIED (with its source) or UNVERIFIED
   (with how to verify it). Verify the cheap ones now.
4. **Options.** Give 2–3 real approaches with their cost, risk and
   reversibility, then recommend one and say why. If only one option is viable,
   say that too.
5. **Steps.** Number them. Each step gives the action, the expected result and
   how to check it. Flag every step that is irreversible or costly: deletes,
   installs, robot motion, force-pushes, long training runs, money or quota.
6. **Risks.** For each top risk: likelihood, impact, early-warning sign,
   rollback.
7. **Challenge.** For costly plans, run the devils-advocate skill on the plan,
   then revise.
8. **Approval.** Stop and ask before irreversible or costly steps, and before
   any decision that belongs to the user. Otherwise, proceed.

## Template

```
Goal: ...
Done when:  [ ] ...  [ ] ...
Facts checked: ... (source)
Unverified: ... -> how to verify
Options: A ... | B ... -> recommend A because ...
Steps:
  1. <action> -> expect <result> -> check <how>
  2. <action> -> ...   [IRREVERSIBLE: needs approval]
Risks: <risk> | warning sign: <...> | rollback: <...>
Questions for the user: ...
```

## While executing

- **When a check fails, stop.** Say what differed from the plan, then re-plan
  from facts rather than pushing on.
- **Keep a short status**: done, in progress, blocked.
- **At the end, go through every "Done when" item.** Report each one as passed,
  failed or not checked.
