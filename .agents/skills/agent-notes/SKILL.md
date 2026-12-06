---
name: agent-notes
description: Use when a change is more than mechanical and needs a decision recorded, when deciding whether an idea is a proposal or a shipped decision, when a change reverses or replaces an earlier decision, or when adding, editing, or deleting an Agent Note in this repository.
---

# Agent Notes

A note records one decision: the problem, what was decided, what lost, and what it cost. `.agents/notes/README.md` owns the rules and the exact sections; this file is how to apply them.

## Decide whether a note is owed

A note is owed when the change alters behavior, a public interface, a promise that spans files, a feature or dependency choice, the test strategy, or a documented format.

No note: a typo, a reformat, a pinned-dependency bump, one more case in an existing test, or any edit that only makes the code say what it already said.

When in doubt, write the short note. It is a paragraph, and the alternative is the next person re-deriving the argument from nothing.

## Pick the folder from the state of the work

- Built, or being built in this change — `implemented/`.
- Argued for, not built, no one has started — `proposed/`.
- Considered and declined — `rejected/`, with the reason on the `Status:` line.

The date in the filename is the day the topic came up, and the name says the subject rather than the fix.

## Search first

Before writing, search the lifecycle folders for a note on the same decision. One note per decision: edit the owner rather than adding a sibling. If the new decision reverses the old one, write the new note, say what changed and why, and cross-link both. Neither note is edited into the other's opposite.

## Write it in this order

1. `## Problem` — why the code as it stands is wrong or insufficient, before any solution. Written so it stands without the decision.
2. `## Decision` (or `## Proposal`) — what is true now (or what is intended), present tense for a shipped decision.
3. Anything bespoke the subject needs: a table, a wire format, a package split.
4. `## Alternatives considered` — each real alternative and why it lost. Do not invent one; an empty section is better than a fabricated argument.
5. `## Consequences` (or `## Acceptance criteria` and `## Risks`) — what the choice cost, what it bought, and what a reader must watch for.

State facts that link to their owner rather than restating code or a test. The note is the only place the reasoning lives; everything it describes has a home elsewhere.

## Check it by reading

Nothing enforces the format, so before committing a note confirm:

- The filename is `yyyy-mm-dd-hyphenated-topic.md` and the date is when the topic came up.
- The first three lines are the title, a blank line, and a `Status:` line that matches the folder.
- `## Problem` is the first section, `## Alternatives considered` is present, and the lifecycle's required sections are all there.
- An `implemented/` note has no `## Proposal`, `## Plan`, `## Acceptance criteria`, or `## Risks`.
- Every relative link you added resolves from the note's own folder, and the file ends in one newline.

Passing all of that still does not make the note true. Reading it does.

## Delete rather than maintain

A note nobody would consult again is worth less than the space it takes to look at. Delete it. Keep a rejected note only while its reasoning stops a plausible mistake.
