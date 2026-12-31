# Modeling reference

## Files

- `ontology/schema.json`: the model. Change it with `define`.
- `ontology/facts.jsonl`: one fact per line, `{"s": "checkout", "p": "depends_on", "o": "payments", "source": "..."}`.

Both belong in git. Inferred facts are not stored.

## Classes

```json
{"Service": {"is_a": "Component", "description": "Something we deploy", "disjoint_with": "Person",
             "source_of_truth": "the deploy repo"}}
```

A class is a kind of thing with several instances (`Service`). One particular thing is an
entity (`checkout`), recorded with `["checkout", "is_a", "Service"]`. If two teams use one
word for different things, make two classes and say in each description how they differ.

## Properties

```json
{"depends_on": {"domain": "Service", "range": "Service", "transitive": true, "inverse_of": "needed_by"},
 "tier":       {"domain": "Service", "range": "integer", "max": 1, "required": true},
 "status":     {"domain": "Service", "range": {"enum": ["live", "down"]}, "max": 1}}
```

| Key | Effect |
|---|---|
| `domain` | Class (or list) the subject must have |
| `range` | Class (or list), `string`, `number`, `integer`, `boolean`, `date`, or `{"enum": [...]}` |
| `max` | Most values allowed. `1` makes `replace` work |
| `required` | Missing values show as warnings |
| `inverse_of` | Infers the other direction. The other property must be defined too |
| `transitive` | a→b and b→c gives a→c |
| `symmetric` | a→b gives b→a |
| `sub_property_of` | Every use also counts as the wider property |

With `transitive`, direct and indirect links look the same. When the difference matters,
use two properties: `calls`, and `depends_on` that is transitive, with `calls` as its
`sub_property_of`.

Built in: `is_a`, `description`, and `known_as` for ids in other systems
(`["acme-corp", "known_as", "salesforce:0015g"]`), so that one entity is found by any of them.

## Conditions

Used in rules, actions and queries. All must hold.

```json
["?s", "depends_on", "?d"]         a fact
["?s", "tier", "<=", 1]            a fact whose value compares (= != < <= > >=)
["?a", "!=", "?b"]                 two bound values
["not", "?s", "owned_by", "_"]     no such fact; _ is anything
```

## Rules

A rule either derives facts or reports a violation.

```json
[{"id": "outage-spreads",
  "if": [["?s", "depends_on", "?d"], ["?d", "status", "down"]],
  "then": [["?s", "impaired", true]]},
 {"id": "tier1-needs-owner", "severity": "error",
  "if": [["?s", "is_a", "Service"], ["?s", "tier", 1], ["not", "?s", "owned_by", "_"]],
  "violation": "?s is tier 1 but nobody owns it"}]
```

`not` is only allowed with `violation`. To derive something from an absence, record the
absence as a fact (`["checkout", "has_runbook", false]`).

## Actions

What may be done, by whom, and with what effect. `?target` and `?actor` are given; every
param is available as `?name`.

```json
{"deploy": {
   "on": "Service",
   "params": {"version": "string"},
   "who": [["?actor", "member_of", "?team"], ["?target", "owned_by", "?team"]],
   "requires": [["?target", "status", "live"]],
   "forbidden": [{"if": [["?target", "frozen", true]], "because": "?target is in a change freeze"}],
   "approval": [{"if": [["?target", "tier", 1]], "from": "the owning team's lead"}],
   "effects": [["?target", "version", "?version"]],
   "how": "bin/deploy ?target ?version"}}
```

`who` and `requires` are lists of conditions that must hold together. An action whose effects
would break the model or an `error` rule is denied automatically.

## Judging a model

- Every class and property helps to answer one of the agreed questions.
- Names are the ones people here already use.
- Relations are verbs that read as a sentence: `checkout depends_on payments`.
- Prefer a relation to an entity over a string: `owned_by` a `Team`, not `"owner": "Payments team"`.
- `validate` is clean, or each remaining warning is a gap the user knows about.
