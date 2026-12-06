# Agent Notes

An Agent Note is a short record of one decision: the problem that forced it, what was decided, what lost, and what the choice cost. It is written for whoever next wants to change the same thing and would otherwise have to guess, or change it back.

## Layout and naming

A note lives at `.agents/notes/{lifecycle}/yyyy-mm-dd-topic-title.md`, where the folder is the note's status and the date is the day the topic was first raised. Use lowercase words joined by hyphens for the topic, and name the subject rather than the fix: `2026-12-06-agent-instructions-and-decision-notes.md`, not `2026-12-06-add-agents-md.md`.

The tree is flat below the lifecycle folder. A kind axis (`architecture`, `testing`, `bug-fix`) is not worth its six empty folders at this size; the title says which kind of decision it is. Split the tree by kind once there are more than about twenty active notes and the titles stop being enough to find one.

There is no index file and no archive tree. The folder itself is the inventory, and a search finds a note faster than a list that must be maintained. Notes that stop being worth reading are deleted outright, which keeps the cost of keeping one honest.

## The three lifecycles

- **`proposed/`** — a decision worth making that is not built, or only partly built. It argues for the change and states what would mean it worked.
- **`implemented/`** — the decision shipped. The note describes the code as it is now, and is updated in the same change that moves, renames, or re-defaults what it describes. Update the facts; never rewrite the note into the opposite decision.
- **`rejected/`** — the idea was considered and declined. Keep it while the reasoning still stops someone repeating a tempting mistake. Otherwise delete it, English file and all.

## When to write one

Write one for a change that alters behavior, a public interface, a promise shared across files, a feature or dependency choice, the test strategy, or a documented format. That covers most changes that are not mechanical.

These are exempt: fixing a typo, reformatting, bumping a pinned dependency, adding a case to an existing test, or any edit that only makes the code say what it already said.

A proposal for work nobody has built starts in `proposed/`. A decision already carried out starts in `implemented/`. If you cannot tell which, it is not yet a decision worth writing down.

## Before you write

Search the tree for a note that already owns this decision. One note per decision: update the owner instead of adding a sibling. If the new decision reverses the old one, write the new note, state in it what changed and why, and leave the old note cross-linked. A reversal is a new decision, not an edit.

## The file format

The parts below are stated so a reader can check a note against them; nothing enforces them mechanically.

The first three lines are exactly:

```markdown
# Agent Note: <title>

Status: <status>
```

The status is `proposed`, `implemented`, or `rejected — <reason in one line>`, and it must agree with the folder. The one exception to the "no status text" rule is the rejection reason, because a rejected note's verdict is the only thing a reader comes for.

After the header, the body opens with `## Problem`, and the section names below are the ones the checker knows. A note may add sections of its own between them where the subject needs it — a matrix layout, a feature table, a worked example.

### `proposed/`

```markdown
## Problem
## Proposal
## Alternatives considered
## Acceptance criteria
## Risks
```

The proposal may speak in the future tense: steps, open questions, and what is still unsolved belong here. `## Acceptance criteria` says what observable state means done — a check, a number, a behavior — not a task list. `## Risks` covers what could go wrong and what the change knowingly gives up.

### `implemented/`

```markdown
## Problem
## Decision
## Alternatives considered
## Consequences
```

`## Decision` describes what the code does now, in the present tense. Proposal-era headings are rejected here: `## Proposal`, `## Plan`, `## Acceptance criteria`, and `## Risks` all describe work that is finished, so an implemented note states the result instead. `## Consequences` records what the decision cost and what it bought, including the parts that are worse.

### `rejected/`

The proposal, frozen as it was argued, plus the reason on the status line. Keep `## Proposal` and whatever sections it had.

### `## Alternatives considered` is required everywhere

Every note names each real alternative and why it lost, one short paragraph each. This is the section that keeps a decision decided: without it, the next person reopens the argument from the beginning. Alternatives that were never considered do not go here — an empty or invented list is worse than an honest account of what was weighed.

## One home per fact

A note states the decision and its reasoning. It links to the code, the test, or the document that carries the behavior rather than restating it; a restatement is a second copy that drifts. When two notes need the same fact, one of them owns it.
