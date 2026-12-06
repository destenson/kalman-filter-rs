---
name: prose-standard
description: Use when writing or reviewing any prose in this repository — README, doc comments, Agent Notes, commit messages, error messages, test comments — to keep it plain, current, and free of narration about how the change was made.
---

# Prose standard

Write enough to carry the fact, then stop. The failures this prevents are specific: a term the reader has to decode, a history lesson in a current-state document, a comment narrating what the code already says, and a justification aimed at a reviewer who has left.

## Use words the reader already has

- Do not name an idea. Say the idea. A borrowed term is allowed when it is standard in the field and you can define it in one sentence of ordinary words, in that same sentence.
- State units, scale, and tolerance explicitly: "relative to each diagonal entry of S", not "scale-aware". A numerical claim without its scale is not a claim.
- Prefer the exact subject to the metaphor. Write "the innovation covariance", not "the measurement space"; "the response fields", not "the response shape".
- Before sending a document, list the terms in it that you coined or borrowed, and either define or delete each one. This step catches what rereading does not.

## Describe the state, not the change

Durable prose says what is true now. It does not say "previously", "now", "no longer", "used to", "was renamed", "still to do", "phase 2", or "✅ implemented". A reader arriving today has no access to the history those words refer to.

History has homes: the commit message, the Agent Note, the post-mortem. Link there when a reader genuinely needs the reasoning; do not narrate it in place.

## Keep one home per fact

The same fact stated in two places drifts. A doc comment states the contract; the README states what a user gets; a test states what is enforced; an Agent Note states why. When a document needs something another one owns, link to it.

## Point only at what a reader can find

A committed file may cite only what lives in this repository: a path, a test name, a type, a document. Never a file outside version control, a branch that no longer exists, or a note from a conversation. When the thing being cited cannot be reached, say the fact in words and cite whatever part of the repository still stands behind it — the test, the value, the behavior.

An id from a tracker that only some readers can open may accompany a fact but never stand in for it. A reference a reader cannot follow is worse than no reference, because it looks like evidence.

The same goes for a claim, not just a citation: if the only thing that supports a statement is a file outside the repository, the statement does not go into a committed document, however true it is. A reader cannot check it, so it reads as opinion wearing the clothes of a finding.

## Comments state contracts, not narration

A comment earns its place by saying something the code cannot: a precondition, an invariant, the failure a branch handles, an ownership rule, units, a timing constraint, or why the obvious alternative is wrong.

Delete a comment that restates the next line. Delete a walkthrough of the change. Delete a defense of the design addressed to a reviewer. Keep a comment local: explain what the reader can see, not a distant mechanism.

## Markdown

- One physical line per paragraph; let the editor soft-wrap. Code blocks, tables, and list items keep their own formatting.
- Bulleted lists unless the order carries meaning. A numbered list implies a sequence, so do not number a list that has none.
- No emphasis inflation. Bold, capitals, and "critically" mean nothing when everything has them; emphasize the one clause that changes behavior.
- Every file ends in exactly one newline.

## Say what a result means

A status report answers, in this order: what changed, what was verified and how, what remains unverified, and what the reader must decide. "All checks pass" is false when part of the work was never checked. Keep apart what ran and passed, what ran and failed, and what was never run.
