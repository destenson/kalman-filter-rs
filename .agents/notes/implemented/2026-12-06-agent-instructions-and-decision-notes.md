# Agent Note: Instructions and decision records for this repository

Status: implemented

## Problem

Decisions in this crate were recorded in three places, and none of them reached the next person who had to change the code.

Some decisions were kept in a working note outside version control. Nobody else could read it, nothing versioned it, and no reader of the repository could check what it said against the code. A decision kept that way leaves with the machine it was written on.

`docs/VALIDATION.md` was a validation report frozen at "Phase 2 status: substantially complete", with per-suite test counts that no longer matched the tests and a list of open issues that had since been fixed or tracked elsewhere. Its subject was status, which a committed document cannot hold without eventually lying.

An issue tracker holds work items and their state. It does not hold the reasoning behind an interface choice in a form that the next person editing that interface will find.

There were also no instructions. A model starting work here had no file saying which promises must not break, where a decision record goes, or which checks to run before pushing, so it would either re-derive them from the code or break them silently.

## Decision

Four things exist, each with one home, and none of them is checked by a program.

Root `AGENTS.md` holds standing orders only: the layout, where work lives, the promises that named tests pin, code conventions, and links for writing and for checks. `CLAUDE.md` is a symlink to it, so a second tool reads the same file. Each rule is one or two lines and links the file that explains it.

`.agents/notes/` holds Agent Notes under the rules in `.agents/notes/README.md`: `proposed/`, `implemented/`, and `rejected/`, flat below each lifecycle, with a fixed header block and `## Alternatives considered` required in every note. There is no index and no archive.

`.agents/skills/` holds three skills: [agent-notes](../../skills/agent-notes/SKILL.md), [check-before-push](../../skills/check-before-push/SKILL.md), and [prose-standard](../../skills/prose-standard/SKILL.md). The harness that runs this repository discovers skills under `.agents/skills` in a project root, so they load with no install step.

`docs/postmortem/` holds incident write-ups, with the bar for writing one stated in its README.

## Alternatives considered

**Keep `docs/VALIDATION.md` and correct its numbers.** Rejected because its subject was status. The durable content, the tolerances and the properties worth checking, was already in the tests that enforce it; the numbers were a second copy that had drifted.

**Keep the handoff convention.** Rejected because a file outside git is invisible to everyone else and unversioned, so nothing catches it drifting. A decision worth keeping belongs where the code is.

**Track decisions as issues in an external tracker, or mirror notes into them.** Rejected because they answer different questions. A decision is not a task: a close comment reaches the people watching that issue, while a note reaches whoever edits the code later. Notes own the reasoning; the tracker owns the queue.

**Split the note tree by kind from the start.** Rejected because six folders for one note costs more than it explains. The title carries the kind until there are enough notes that a search stops finding them.

**Add a program that checks note format, links, and document length.** Rejected because the program cannot run without wiring it into the build: a workspace member in the crate's manifest and a job in the workflow, to police one note. It would also put the format rules in two places, the README and the code, which drift apart the first time a rule changes. The rules are read instead, and a checker is worth building when the notes outgrow reading.

## Consequences

A change that is not mechanical now owes a paragraph in `implemented/`. Nothing checks the shape of a note, or that a link still resolves, so review carries that as well as the harder question of whether the note is true.

Two documents were deleted. `docs/VALIDATION.md` went away, with the open items it listed and nothing else tracked added to `TODO.md`. A handoff note that had never been in version control was deleted too, and the work it was holding that had no other record now appears in `TODO.md`.

The note corpus has no archive, so it grows until someone deletes from it. That is deliberate: an unread note is a cost, and deleting one loses less than maintaining a frozen copy nobody consults.

Each skill is loaded into context when its description matches the work, so a skill that grows into a manual gets loaded for work that does not need it. They are kept short for that reason.
