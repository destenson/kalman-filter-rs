# AGENTS.md — Agent Notes

An Agent Note records a decision: what was decided, what was rejected, and what it cost. It exists because the code says what happens and the tests say that it holds, but neither says why the other obvious design lost. That answer belongs here, in the repository, next to the code it governs.

The rules — where a note goes, when one is required, and the sections it must carry — are in [README.md](README.md). Nothing checks the format mechanically, so read a new note against those rules before you commit it.

## What does not belong in a note

- Anything true of the current code can live in a doc comment or in `README.md`; a note is for what those cannot carry.
- Work items and their state. A note records a decision, not a task.
- A status report on how far along something is. Record the decision, and let the tests carry whether it holds.
- A bug's post-mortem. That has its own home: [docs/postmortem/](../../docs/postmortem/README.md).

## Keep notes short

A note that restates the code is a second copy that will drift. State the problem in a few paragraphs, the decision, the alternatives that lost and why, and the consequences — including what the choice gives up. One page is usually enough, and a note nobody reads protects nothing.
