# Post-mortems

An incident write-up: a bug reached a release, a user, or a published result, and the interesting part is why every safety net missed it rather than what the fix was.

A post-mortem is not an [Agent Note](../../.agents/notes/README.md). A note records a deliberate decision and what it rejected. A post-mortem is retrospective: what broke, the mechanism, why the tests, the tooling, and the review let it through, and what now makes the same class of failure loud.

## When one is owed

Write one when all three hold:

- The mechanism is non-obvious. A careful engineer would have to work it out the hard way.
- It escaped for a reason that generalizes. The gap is in the tests, the tooling, or a rule, not in one line of arithmetic.
- Rediscovering it would be expensive. It cost real time once and would cost it again.

A wrong sign caught by the test suite in five minutes is not a post-mortem. It is a test that worked.

## What one contains

Open with an `## Executive summary`: one paragraph a busy reader can absorb in thirty seconds — what broke, the cause in plain terms, why it escaped, and the durable lesson.

After that, `## Mechanism`, `## Why it escaped`, `## Guardrails`, and `## Open questions` carry the detail. `## Guardrails` names the tests, rules, and checks that now catch this, and links them; a guardrail that exists only as an intention is not a guardrail.

State the mechanism exactly. The units, the scale, the order of operations, the value that was actually wrong — a post-mortem without them is an anecdote.

## Entries

| # | Title |
|---|---|
| — | none yet |
