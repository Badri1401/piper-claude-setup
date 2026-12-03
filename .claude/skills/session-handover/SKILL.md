---
name: session-handover
description: Writes a concise session handover so work continues cleanly in a new chat — goal, what was done, decisions and why, key numbers with sources, files and commands, open problems and the exact next step. Use when the user says "handover", "new chat", "switch chats", "wrap up", "save progress" or "continue later", when the question-budget hook asks for one, or before a long chat is cleared or compacted.
---

# Session handover

## Where it goes

- **In this repo (laptop or Jetson)**: overwrite `HANDOVER.md` at the repo root, and tick the finished boxes
  in `TODO.md`. If the laptop's question-budget hook gave a path, also save it there.
- **claude.ai, or no file access**: output it as a block titled **Handover**,
  for the user to paste into the new chat.

## Template (under 40 lines)

```
# Handover — <topic> — <YYYY-MM-DD>
## Goal
## Done so far            (verified results only)
## Decisions and why
## Key numbers            (value — source)
## Files and commands     (exact paths changed; commands to re-run)
## Open problems          (what was tried, what is unknown)
## Exact next step
```

## Rules

- **Include only what was verified in this chat**, and label anything
  unverified.
- **Give exact, copy-pasteable paths and commands.**
- **No pleasantries and no full logs.** Point to files instead.
- **Follow-ups after the last question count as part of it.** Update the same
  handover file instead of starting a new one.
- **After saving, tell the user in one line** to type `/clear` for a new chat,
  and to start the next chat with "read HANDOVER.md and TODO.md".
