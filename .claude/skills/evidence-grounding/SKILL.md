---
name: evidence-grounding
description: Keeps answers free of hallucination and speculation — every factual claim traced to a source actually checked in the conversation (file and line, command output, documentation, datasheet, paper page, measurement) or explicitly labelled as inference or unknown, with APIs, command flags, specs, citations and numbers verified before use. Use for technical facts, library or API usage, command-line flags and config keys, hardware or sensor specifications, research claims and citations, numbers and statistics, recent or version-specific information, and whenever the user says "no hallucination", "no speculation", "verify" or "are you sure".
---

# Evidence grounding

## Label every non-trivial claim

| Label | Meaning |
|---|---|
| **Verified** | Checked in this conversation. Name the source: path:line, command and output line, URL, paper section or page, measurement |
| **Derived** | Calculated from verified facts. Show the arithmetic |
| **Inference** | Reasoned, without direct evidence. Say so, and give the check that would confirm it |
| **Unknown** | Say "I don't know", and how to find out |

Never present an inference or a recollection as verified.

## Before stating a fact

- **APIs, function signatures, CLI flags, config keys**: read the source, run
  `--help`, or open the current docs. Never write a flag from memory.
- **Library behaviour**: check the installed version first.
- **Numbers**: re-read or recompute from the source. Never recall, round or
  interpolate silently.
- **Citations**: only papers confirmed to exist, with details copied from the
  paper or the publisher's page.
- **Recent or changing facts** (releases, prices, product features): search,
  and give the source's date.
- **Hardware and robot specs**: take them from a measurement on the device or
  from its datasheet, and say which.
- **What code does**: read it or run it. "Should work" is not evidence.

## When evidence is missing

- **Say what is unknown**, why it matters, and the cheapest way to find out.
  Offer to run that check.
- **Ask the user** when only they can know: their setup, their intent, what
  they observed.
- **Never fill a gap** with a plausible value, a typical default or "usually".

## Before sending

```
- [ ] Every factual claim sourced or labelled
- [ ] No invented APIs, flags, paths, citations or numbers
- [ ] Uncertainty stated where it exists
- [ ] Every action claimed was actually performed, with its output
```
