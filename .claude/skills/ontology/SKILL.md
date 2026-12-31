---
name: ontology
description: Build, query and maintain the shared ontology of a company or project (its entities, relationships, rules and permitted actions), kept in an ontology/ folder and reasoned over with Retex. Use when the user asks to add or update an ontology, model a domain, or map a company or codebase; when a question is about who owns, depends on or is affected by something; and before taking an action that the ontology defines. Also use whenever a repository contains ontology/schema.json.
---

# Ontology

The ontology is the shared model of this company or project: what exists, what the words
mean, how things connect, which rules apply and who may do what. A Rete network infers what
follows from the recorded facts, so ask it instead of reasoning over documents yourself.

Use the `ontology_*` MCP tools when you have them. Otherwise run the `onto` command, which
has the same operations: `onto overview`, `onto describe X`, `onto what-if ...` (`onto help`
lists all). If there is neither, tell the user to install `onto`; don't edit the files to
get around it.

## Answering questions

1. `overview` once, to learn the vocabulary. Use its names exactly.
2. `describe` for one entity, `query` for anything that spans several.
3. `explain` when the answer is surprising or matters. Give the user the source.

No match means "not recorded", not "no". Say so, and look in the original system.

"What happens if ...?" is `what_if`: it shows consequences without saving.

## Before acting

If the overview lists an action for what you're about to do, call `can` first, with the
person you act for as `actor`.

- **ALLOWED**: go ahead, following `How`. Then record the effects with `assert`.
- **NEEDS APPROVAL**: stop and ask the named approver. The user's general go-ahead is not it,
  unless the user is that approver.
- **DENIED**: don't do it, and don't change facts, rules or the actor to get a different
  answer. Pass on the reasons.

## Recording what you learn

`assert` facts that will still matter next month, each with a `source` someone can check
(`lib/checkout.ex:12`, a URL, "Ana, 3 March"). Record what the source says, not what seems
likely. If you are guessing, ask.

- New entity: give its `is_a` in the same call.
- Changed value: `replace: true`. No longer true: `retract`.
- Refused because it doesn't fit the model: the fact is wrong, or the model is. Work out
  which. Don't loosen the model just to get a fact in.
- Refused by a rule: show the user. Only use `accept_violations` once they agree that the
  fact is true and should be on record.
- Never record secrets, or personal data the user didn't ask for.

## Creating an ontology

Read `references/modeling.md` first: it has the schema format and the modeling advice.

1. `onto init "Name"` if there is no `ontology/` folder.
2. Agree with the user on three to five questions it must answer or actions it must guard.
   These decide what belongs in it. Leave everything else out.
3. Read the material: code, docs, configuration, org charts.
4. `define` the classes and properties those questions need, and show the user the draft
   before you load many facts.
5. `assert` facts in batches, one source per batch.
6. Add rules and actions. Confirm each one with the user: they are policy, not description.
7. Run `validate`, then answer the questions from step 2 with `query`. Fix what fails.
