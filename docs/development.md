# Working on the package

For people changing ExMujoco itself. Using it needs none of this — `README.md` and the API
reference cover that.

## The shape of the repository

|                                   |                                                                           |
| --------------------------------- | ------------------------------------------------------------------------- |
| `lib/ex_mujoco.ex`                | the curated API, hand-written                                             |
| `lib/ex_mujoco/`                  | `Model`, `Data`, `Api`, `Native` and `Types/*` — **generated**, committed |
| `c_src/ex_mujoco_nif.cpp`         | the hand-written half of the NIF: loading, state, contacts, rendering     |
| `c_src/spec.cpp`                  | `mjSpec`: the spec resource, the element field tables, add and edit       |
| `c_src/renderer.cpp`, `.hpp`      | `mjv_*`/`mjr_*` in a resource: scene, options, context, three passes      |
| `c_src/gl.cpp`, `.hpp`            | the offscreen OpenGL context: CGL on macOS, EGL on Linux, `dlopen` only   |
| `lib/ex_mujoco/renderer.ex`       | `ExMujoco.Renderer`, hand-written                                         |
| `c_src/api.json`                  | MuJoCo's functions as metadata — signatures from clang, prose from the text; **generated** by `mix ex_mujoco.scan`, committed |
| `c_src/overrides.json`            | the hand-edited exceptions: bound by hand, held back, worth a note        |
| `scripts/scan_headers.py`         | the libclang scan, run under `uv` by `mix ex_mujoco.scan`                 |
| `c_src/generated/`                | `fields.inc` and `functions.inc` — **generated**, committed               |
| `scripts/prepare_mujoco.exs`      | fills one MuJoCo directory, from a release, source, or yours              |
| `scripts/tag_and_push_version.sh` | tags the version and lets the release workflow publish                    |

## How the bindings are made

MuJoCo generates its own Python bindings by reading its headers. This package does the same,
in two steps that need different tools:

  * `mix ex_mujoco.scan` reads the *signatures* through libclang — `scripts/scan_headers.py`
    is a `uv run` script and brings its own dependency — and writes them, with the prose and
    the heading the header text carries, to `c_src/api.json`. It runs on a developer's machine
    only: it needs `uv` and a clang with its builtin headers.
  * `mix ex_mujoco.gen` reads the committed `c_src/api.json`, the struct members (with their
    extents from `mjxmacro.h`) and the enums, and writes the C++ that Fine registers and the
    Elixir that calls it. It needs neither clang nor Python, so CI runs `--check` on every
    push: a hand-edited generated file, or a MuJoCo bump without a scan, fails the build
    rather than drifting.

Nothing is named to be bound. Each entry in `c_src/api.json` carries its return type and
parameters twice — as the header spells them (`mjtNum`, `mjfLogHandler`) and as clang resolves
them (`double`, `void (*)(const struct mjLogMessage_ *)`) — because a typedef is where a
callback or a struct passed by value hides. `kind` is read off the canonical type, and re-read
from it every time the file is read rather than taken from the line: what a pointer is is the
rule's decision, so changing the rule reaches the metadata at the next generation. The rule
over the metadata is what binds: a function is bound 1:1 when a NIF can carry its signature,
which is to say it is not variadic, returns nothing or a number or a string, and every parameter
is a number, a string, a resource handle, or a `const` buffer
whose declaration states its extent (so the wrapper can check the binary's length before the NIF
reads it), and whose answer is one thing: a message a function returns *beside* buffers it
writes stays out. The resource table in `ExMujoco.Gen.Api` is what a struct is: `mjModel`,
`mjData`, `mjSpec`, `mjVFS` and a camera or a perturbation the caller owns; and `mjCache`, an
`mjvScene`, an `mjvOption` and an `mjrContext` borrowed from MuJoCo or from a renderer —
`Renderer.scene/1`, `option/1` and `context/1` hand one out, the handle keeps the renderer alive
and frees nothing.
A struct whose row says `gl: true` draws through an OpenGL context, so its binding holds a
`gl::Session` for the length of the call: no thread has a current context outside one. Writing
the
metadata out and reading it back is on purpose: what is bound is a function of the JSON, and a
hand edit to it changes the bindings.

An element of a spec — `mjsElement` or any of the 27 element structs — crosses as a reference of
its own, holding the `mjSpec` it was obtained from so the handle keeps the spec alive. The
struct the handle carries is the one it was obtained as: `mjs_findBody/2` and `mjs_addGeom/2`
answer one, `mjs_asBody/1` casts a base element and raises an `ArgumentError` naming both types
when it is not one, and a function asking for an `mjsBody*` casts the handle the same way before
the call. A parameter MuJoCo's documentation calls nullable — the spec `mjs_addGeom/2` takes, a
parent in `mjs_attach` — also accepts `nil`, which passes the null pointer. `mjs_delete/2` frees
the element a handle points at and does not clear the handle; MuJoCo's own Python bindings hand
out the same borrowed pointer.

A struct MuJoCo takes or answers by value crosses as the tuple of its fields, in the order the C
struct declares them — `mjrRect` is `{left, bottom, width, height}`, and the generated doc of a
function that takes or answers one says so. A struct is in that table (`@by_value` in
`ExMujoco.Gen.Api`) only with the C++ helpers that cross between the tuple and the struct
(`exmujoco::rect_of`, `exmujoco::rect_tuple`), and a length in `lengths` may name a field of one:
`mjr_readPixels` sizes its two buffers `viewport.width * viewport.height * 3` and
`viewport.width * viewport.height`. `mjr_rectangle` draws through the current OpenGL context
without being handed one, so it is named in `Api.draws_without_context?/1` and takes its
`gl::Session` from there.

A buffer is bindable when its length is known: an extent the declaration states
(`const mjtNum vec[3]`) or one `c_src/overrides.json` gives in `lengths` as an
arithmetic expression over the function's own `int` parameters — `mju_eye`'s
`mat` is `n*n` — or over a count of a struct the function is handed — `mj_rne`'s
result is `m.nv`, `mj_constraintUpdate`'s jar is `d.nefc`. The wrapper checks a
binary handed in against that expression,
and the NIF allocates the buffers the C function writes and answers with them: a
binary when the call returns `void` and there is one, a tuple of the return
value (when there is one) and the buffers otherwise. A writable buffer the
function also reads — `mju_addTo`'s `res = res + vec`, `mju_cholFactor`'s matrix
— is named in `reads` and stays an argument: the caller's value is copied in,
updated, and handed back. A `double[n]` argument that MuJoCo only reads is named
in `inputs`, as `"optional"` when C lets it be a null pointer:
`mjs_setToPosition` takes a damping value or a damping ratio and never both, and
`nil` is the one left out. An input is the caller's binary, not an allocation of
the wrapper's, and the answer says nothing about it. The generator raises when a length names something
that is not a buffer, not an `int` parameter of that function and not a count
field of a model or data it is given, and when a read names something that is
no buffer.

A function that *answers* a pointer to one of those structs is bound where `c_src/overrides.json`
says so in `returns`, with why: `mj_loadModel` answers a model the caller owns, `mj_getCache`
borrows MuJoCo's one static cache. Which of the two a pointer is cannot be read off a signature —
`mj_copyModel` answers the destination it was given — so the rest of them stay out, each a
decision of its own, and the reference the answer becomes states which ownership it carries.

A declaration inside a preprocessor branch this build does not take is in the header text and
in no build — `mj__markStack`, under `mjUSEASAN`. The scan is what says so: it is skipped,
named on the console, and absent from the metadata.

The exceptions are the one hand-edited file, `c_src/overrides.json`. `hand_written` names the
functions bound by hand, each with the C function it translates (`c:`), because
`docs/coverage.md` needs it: a hand-bound function is covered, and must not be offered there as
something still to bind. `except` holds back a function the rule would bind, and says why —
freeing a resource its handle still points at, or clearing the error handler the preloader
installs. `notes` are the sentences `docs/coverage.md` prints under _Decisions worth naming_, and
`returns` names the functions whose pointer answer crosses as a reference, each with what the
handle owns — `docs/coverage.md` prints those under _Answered as a reference_.
The generator raises when a `c:` name is not one MuJoCo declares, when `except` holds back a
function the rule leaves out anyway (that is a `notes` entry — the reason is the rule, not a
decision), when one C function is both translated and held back, and when `returns` names a
function MuJoCo does not declare, a function a hand-written NIF translates, one `except` holds
back, one the rule binds anyway, or one whose answer is not a pointer to a struct of the resource
table its parameters are fine for.

`docs/coverage.md` is generated from the same reading, and answers _can the package do this?_
with names rather than counts: what is bound, what a name in the manifest would add — under the
heading MuJoCo's header gives each block of functions — and, per area, what cannot be bound
from a signature at all. Its rows are one decomposition of the same list, so they add up.

`mix ex_mujoco.coverage` is the other reading of the same headers: what a caller can reach, not
only what is named. It reads the headers through `clang -Xclang -ast-dump=json`, so a typedef'd
callback and a struct passed by value are seen for what they are, and judges the compiled
modules against them: which C functions a NIF can carry, which fields have a getter, which
`mjData` members are writable through `put_state/3`'s `mjtState` elements, and which structs are
reachable at all. From those it names what a caller can then do — driving actuators and applying
a force are reachable through `put_state/3`; reading simulation options or editing a model in
memory is not — and a cross-check says where clang's types and the generator's expressibility
rule disagree. `--json` prints the report and the cross-check as one document, and `--out FILE`
writes it to a file without Mix's compile note in front. It is a judgement, not a generator:
every rule is named beside its verdict, and `test/ex_mujoco/coverage_test.exs` fixes the rules
by hand.

A change to a template in `lib/ex_mujoco/gen/` can emit C++ the compiler rejects, and
`mix ex_mujoco.gen` compiles the project before it runs — a deadlock. Make the edit to
`c_src/generated/*.inc` by hand first, compile, then generate.

## Rendering

A renderer is MuJoCo's own three-part job — an abstract scene, the visualisation options, and an
`mjrContext` with an offscreen framebuffer attached to a current OpenGL context. Nuances that
are easy to get wrong, and are pinned by `test/ex_mujoco/renderer_test.exs`:

- **The context is this package's, and nothing links OpenGL.** `c_src/gl.cpp` reaches the
  platform library through `dlopen` (CGL, EGL) or `LoadLibraryW` and `GetProcAddress` (WGL), so
  a machine without GL still loads the package. MuJoCo's glad loader then finds the same
  library by itself. The Windows branch makes a hidden 1×1 window because WGL creates a
  context against a device context: MuJoCo draws into an offscreen framebuffer of its own, the
  window only gives `wglCreateContext` its `HDC`. A machine with no GL — or a GDI-generic
  context without `glBindFramebuffer` — is refused by the same status check as EGL's.
- **A GL context belongs to the thread that made it current**, and the BEAM hands successive
  NIF calls to whichever scheduler is free, so `gl::Session` makes it current _and holds a lock_
  for the length of a render. Freeing a context is a session too: its GL objects are only
  deletable while it is current.
- **The depth pass converts the projection's reciprocal to metres**, in float32 coefficients and
  float64 arithmetic, exactly as MuJoCo's Python `Renderer` does — and it renders with
  `mjRND_SEGMENT`/`mjRND_IDCOLOR` set, which is MuJoCo's trick for a depth buffer accurate at
  both 5 cm and 500 m. With different precision the images differ in the last bits; a test
  compares ours with Python's byte for byte.
- **OpenGL hands pixels back bottom row first** and every reader wants the top row first, so
  each pass is flipped on the way out.
- **The image may not be larger than the model's offscreen buffer** (`<visual><global
offwidth=… offheight=…/>`), and asking for more is refused by name rather than rendered
  black.
- **A machine without OpenGL is the half of the matrix that skips**, so it stays unobserved
  unless something makes it reachable: `EX_MUJOCO_NO_GL=1` makes `gl::available` answer
  "no" (with a sentence) on a machine that could render. `EX_MUJOCO_NO_GL=1 mix test` runs
  the suite as a GL-less runner would, and `renderer_availability_test.exs` pins both
  answers wherever the suite runs.
- **A new `.cpp` in `c_src/` also belongs in `Makefile.win`.** The Unix `Makefile` globs
  `c_src/*.cpp`; Windows has no `wildcard`, so its list is written out, and 0.2.0's two new
  units were missed there until the Windows link failed on four unresolved symbols — with a
  CI job on `windows-2022` as the only thing that would have noticed. Anything platform
  specific in a shared unit has to compile where it is not implemented, too: `<dlfcn.h>` is
  included under `__APPLE__ || __linux__` for that reason.
- **A NIF that answers `bool` answers `:""` under MSVC.** Fine encodes `true` and `false`
  from atoms it fills in at load, and on Windows the encoding arrives as an atom with an
  empty name — which is truthy, so `if` takes the wrong branch and `not` raises. Build the
  atom by name (`fine::Atom(ok ? "true" : "false")`) and normalise at the Elixir boundary
  (`== true`), and keep one test that runs where the suite runs, not only where it renders:
  the renderer cases skip on a machine without OpenGL, and the refusal is exactly the path
  that had the bug.
- **MuJoCo's Linux release is built with libc++, this NIF with libstdc++.** An `mjString*`
  held by a spec is a `std::string` of _MuJoCo's_ standard library: writing through it with
  this side's layout (`**slot = value`) corrupted the heap on Linux and took `mix test` down
  with a segfault, while macOS (libc++ on both sides) and Windows (MSVC on both) hid it. Keep
  the pointer opaque and let MuJoCo read and write it — `mjs_setString` and `mjs_getString`
  in `c_src/spec.cpp`.
- **An argument error thrown in a NIF loses its class on Windows.** Fine builds the
  `ArgumentError` map from atoms it cached at load, and under MSVC those terms come back
  broken; what arrives is an `ErlangError` carrying a bare binary, so the call arrives as an
  `ExMujoco.Error` instead of an `ArgumentError`. So a NIF entry point that throws
  `std::invalid_argument` runs its body through `exmujoco::argument_errors/2`
  (`c_src/exceptions.hpp`), which raises `ArgumentError` with the atoms made for the call —
  the same rule as the `bool` bullet above.

## What the build compiles

Optimised, on every platform: `-O3` in `Makefile` (Linux and macOS), `/O2` in `Makefile.win`
(MSVC), and MuJoCo itself either as the upstream release artifact or, where there is none for
the platform, a CMake `Release` build — `scripts/prepare_mujoco.exs` is what decides, and it
never asks for a debug configuration.

A debug build is asked for by name: `EX_MUJOCO_DEBUG=1 mix compile` adds `-g -O0`. The
variable is prefixed for a reason — a bare `DEBUG` can already be set in a shell or on a
runner for reasons that have nothing to do with this package, and would then quietly turn a
release into an unoptimised one. Windows has no conditional in `Makefile.win` (nmake has no
`ifdef`): a debug build there is a change to the `/O2` on its `CPPFLAGS` line.

## Tests


`mix test` runs the suite against the pinned MuJoCo: behaviour (`step`, state round-trips,
errors), the generated fields, the tensor shape rules, the generator's own checks, and two
contracts worth knowing about —

- **the package ships what the build reads** (`test/ex_mujoco/package_test.exs`), because a
  file left out of `package: files` is a dependency that cannot compile;
- **the pin is the version the library answers**, so a build against `main` fails rather than
  reporting physics it cannot name.

`mix precommit` — when it is present — is compile with `--warnings-as-errors`, format check,
`credo --strict`, `dialyzer`, the generator check, and the suite.

## A release runs the load hook too early

Every module carrying an `@on_load` goes into a release's boot script, and `init` runs those
hooks while the kernel is still starting. A library cannot be loaded there: the preloader is a
module the hook would have to load, and module loading is the one thing that does not work yet,
so the call answers `undef`, the hook fails, and the VM dies in `on_load_function_failed` before
any application starts. That was 0.2.3 — a host's server gone in 300 ms with 44 lines of crash
report — and no test in this repository could see it, because a test VM starts applications and
never runs a boot script.

The hook now answers `:later` when the module it needs is not reachable, and the
application callback (`lib/ex_mujoco/application.ex`) loads the library when the
application starts — after the kernel is up, before any caller can reach a stub
that is not a NIF yet. `scripts/release-boot.sh` is the check: it builds a
release of this library, starts it, and asks it the library's version over
`rpc`. The `test (ubuntu)` job runs it.

## CI

`ci.yml`, on every push that touches something other than prose:

| job                         | what it proves                                                                                  |
| --------------------------- | ----------------------------------------------------------------------------------------------- |
| `lint`                      | no warnings, formatted, credo, and that `VERSION`, `mix.exs` and the README agree               |
| `gen`                       | `mix ex_mujoco.gen --check` — the committed bindings are the pinned headers                     |
| `types`                     | `mix dialyzer`                                                                                  |
| `test (ubuntu, windows)`    | compiled with each platform's toolchain, then the suite, with MuJoCo fetched fresh on every run |
| `package (ubuntu, windows)` | the tarball Hex would ship is unpacked and installed with `Mix.install/2` in an empty directory |

Nothing compiles only where it was written. `test (windows-2022)` builds the NIF through
`Makefile.win` with the MSVC the runner installs (`/W4 /WX`), and `package (windows-2022)`
builds it again from the tarball, so a `c_src` change that builds on Linux and not on Windows
reddens the run instead of the release. Both test jobs compile with `--warnings-as-errors`,
as `lint` does.

There is no macOS job: this account has no macOS runner, and a job that cannot start is
cancelled rather than failed, which reddens a run for something the build did not do. macOS is
the machine the package is developed on, and `mix hex.build` → `Mix.install` is how a release is
verified there.

### The `mujoco main` probe

`mujoco-main.yml` asks, weekly, whether upstream `main` still goes through the generator. It is
not a gate and not a release check: it is the earliest place our parser meets an API it was not
written against. A pinned build only sees the headers it was generated from, so a renamed field, a
reworked struct or an unfamiliar enum becomes a failure at the next bump; the probe buys that
warning a week at a time. Its three answers — the generator reads `main`'s headers, the NIF builds
from its output, a model steps — are a table in the run summary, a `::notice::` when yes and a
`::warning::` when no. Red means the question could not be asked: the source could not be fetched
or built, or the prepared directory was not `main`.

Reproduce a warning with `EX_MUJOCO_SOURCE_REF=<ref> mix ex_mujoco.gen`. The log names the field
or function, and the work is the expressibility rule in `lib/ex_mujoco/gen/template.ex`, an
entry in `c_src/overrides.json`, or the hand-written core. Adopting a release is that same
regeneration once `mujoco.version` and its checksums have moved.

## Docs

`mix docs` has to print nothing, and `mix hex.publish` builds the docs from the package, so the
documentation is part of a release rather than something added afterwards.

- The front page is `README.md`, and it is written for a caller: install, the pin, usage, where
  to look. Anything about working on the package belongs here, not there.
- `mix.exs` groups the modules with patterns: `Types` is a regular expression over
  `ExMujoco.Types.*` against the module name, because the alternative is every generated
  module name in a list. `Physics`, `The C API` and `Errors` are short lists; `Generating the
  bindings` is the other pattern, so the generator's modules do not sit among the API.
- Prose names an internal module by what it does ("the NIF's load hook") or by its file
  (`priv/ex_mujoco_preload.dll`). A backticked `` `ExMujoco.Native` `` in a rendered document is
  an ex_doc warning, because that module is hidden on purpose — and warnings in a docs build are
  how a stale link survives a release.
- The generated field functions carry the generator's description of the field, taken from
  MuJoCo's own header comments, so `ExMujoco.Model.geom_size/1` is documented with MuJoCo's
  documentation for `geom_size`.
- A field is filed under the heading MuJoCo's header gives its block: `// bodies` and the
  `body_` pointers under it, `// computed by mj_fwdPosition/mj_kinematics` and what that pass
  writes. The parser keeps the heading it found each declaration under and the generator writes
  it as `@doc group:`; the words are MuJoCo's, none is invented, and every field has one. So
  `geom_pos` is under `geoms`, `qpos` under `state`, `xpos` under
  `computed by mj_fwdPosition/mj_kinematics`. A heading is a title in a C comment and lands in
  an Elixir string literal, so `escape/1` in `lib/ex_mujoco/gen/template.ex` comes first.

  Earlier releases derived the heading from the name's prefix (`geom_size` → `geom`) once ten
  fields shared it. That left a third of both pages in one alphabetical heap — including the
  dimension counters and `qpos` — because MuJoCo's blocks are not always one prefix.

- The bound functions are filed the same way, and for the same reason. `mujoco.h` writes a prose
  comment above each `MJAPI` declaration and a `// ---- Main simulation ----` line above runs of
  them; the declarations themselves are read with the comments stripped, so a second pass over
  the same text keeps both, keyed by the name in the declaration (`annotations/1` in
  `lib/ex_mujoco/gen/header.ex`). `ExMujoco.Api` then carries the sentence and the heading, and
  so does the C++ — a NIF with MuJoCo's line above it is easier to review than one without.
- The enumerations are the third case. `typedef enum mjtGeom_ {  // type of geometric shape`
  describes the enumeration, and the comment after each value describes that value, so
  `enums_in/1` reads the header **with** its comments kept. A comment holding a brace would end
  the body early, so the same scan runs over the text with comments removed and the two have to
  find the same enumerations, in the same order — a drift raises instead of generating wrong
  numbers.

## Releasing

`VERSION` is the one place the version lives; `mix.exs` and the README's dependency line are
updated from it.

```console
$ ./scripts/tag_and_push_version.sh --dry-run   # what it would do
$ ./scripts/tag_and_push_version.sh             # v0.1.3, pushed
```

It refuses to tag a commit whose CI is not green, and a commit CI never saw — a docs-only push,
since the workflow ignores prose — is compared against the last run that did succeed.

The tag is what `.github/workflows/release.yml` publishes from. It checks that the tag, `VERSION`
and `mix.exs` agree; **that the build came from the pinned MuJoCo** (no override in the
environment, and the prepared library's `.provider` says `release=<pin>`);
`mix ex_mujoco.gen --check`; then `mix hex.publish` and the GitHub release.

Hex stages every publish on this account for approval — package and docs separately — so
`mix hex.publish` succeeding is not the same as being live. Check
`https://hex.pm/api/packages/ex_mujoco/releases/<version>` and the dashboard link the publish
prints.

A patch bump is the default between releases: nothing a caller wrote has to change.
