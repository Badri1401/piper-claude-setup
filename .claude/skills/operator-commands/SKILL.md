---
name: operator-commands
description: Hands shell work to the user as numbered, copy-pasteable steps with expected output and a failure branch, for commands the user runs themselves. Use when the user says "give me the commands", "I will run it", or when the work needs sudo, physical hardware (Raspberry Pi, Cubie, SD cards, robots, cameras, serial devices), or another machine the assistant cannot reach.
---

# Handing commands to the operator

The user runs these commands; the assistant only reads what they paste back.
Never describe a result the user has not pasted.

## Format for every step

````
**Step N — <what this checks or changes, in five words>**
```bash
<one command, copy-pasteable, no placeholders left unexplained>
```
Expected: <the exact line or pattern that means success>
If instead you see <specific failure text> → <what it means> → go to step N.x / stop and paste it.
````

- **One command per step.** Chain with `&&` only when the steps must never
  run separately.
- **Say which machine each step runs on**: `[PC]`, `[ROBOT]`, `[PI]`, and so
  on.
- **Read-only diagnostics come first.** Anything that writes, flashes,
  formats, reboots or uses `sudo` gets its own step. Name exactly what it will
  change.
- **Destructive steps require a device check first.** For `dd`, flashing or
  `mkfs`, a step before must show `lsblk` output; ask the user to confirm the
  device name before the write.
- **Never leave a shell in a waiting state.** Mark long-running commands, and
  say how to stop them (Ctrl-C) and what their output should look like.
- **A timing-dependent echo cannot prove silence.** When the check is "does
  this topic publish", capture for a fixed window (`timeout 10 ...`) while
  the input is held.
- **End with "Paste the output of steps X–Y."** Diagnose from that output
  alone.

## When the user pastes output

1. **Quote the line that decides the question.**
2. **Mark the step VERIFIED, BROKEN or UNTESTED.** UNTESTED is not working.
3. **Give the next steps in the same format.** Do not re-issue steps that
   already passed.
4. **If the user asks to keep logs**, save them under a dated name
   (`<topic>_YYYY-MM-DD_HHMM.txt`) in the folder they named.
