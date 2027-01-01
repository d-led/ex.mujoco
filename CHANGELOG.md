# Changelog

Every version below is a real change, but a version reaches Hex only when its
staged release is approved: 0.1.2, 0.1.3, 0.1.5, 0.1.6 and 0.1.7 were staged,
superseded by the next patch, and expired.

## 0.5.2

A model's assets can live in memory. `ExMujoco.load_xml/2`, `load_string/2`,
`ExMujoco.Spec.parse_xml/2`, `parse_string/2`, `compile/2` and `recompile/4`
take an `ExMujoco.Vfs` — the `mjVFS` the C calls take — and look in it before
the disk: the MJCF itself, the files it `<include>`s, and the meshes and
textures a compile reads can all be buffers added with
`ExMujoco.Api.mj_addBufferVFS/4`. `nil`, the default, is the disk, as before.

    vfs = ExMujoco.Vfs.new()
    0 = ExMujoco.Api.mj_addBufferVFS(vfs, "tet.stl", stl, byte_size(stl))
    {:ok, model} = ExMujoco.load_string(mjcf_naming_tet_stl, vfs)

The coverage report's _a mesh built in memory_ is a yes for the same reason: a
built-in shape through `mjs_makeMesh`, and any mesh from its own bytes through
a VFS.

`ExMujoco.xml_dependencies/1` is `mju_getXMLDependencies`: the files a model
names — itself, what it `<include>`s, the meshes, textures and height fields
its assets name — resolved against its directory. It is the list a VFS needs to
load the same model with no disk at all.

Every field of `mjModel` and `mjData` that holds a value now has a getter. A
`char` buffer is text and answers a binary: `ExMujoco.Model.names/1`, `paths/1`,
`text_data/1`, `plugin_attr/1` — the 0-terminated tables MuJoCo keeps names and
strings in. A `mjtSize` array is int64 and answers an `ExMujoco.Tensor` of `:i64`
(`Model.tex_adr/1`), and the unsigned `uint64_t` compile signature answers the
number it is, not a sign-extended one: `ExMujoco.Model.signature/1` and
`ExMujoco.Data.signature/1`. What is left without a getter is the four fields
that hold an address inside MuJoCo's own memory — `mjModel.buffer`,
`mjData.arena`, `mjData.buffer`, `mjData.plugin_data` — and the report counts
them apart, since an address is not a value.

## 0.5.1

MuJoCo's own tables are readable. `ExMujoco.plugins/0`, `plugin/1` and
`plugin_at_slot/1` are the plugin table — `mjp_pluginCount`, `mjp_getPlugin`
and `mjp_getPluginAtSlot` — and `resource_providers/0`, `resource_provider/1`
and `resource_provider_at_slot/1` the resource providers a resource name is
matched against; `encoder/2` is `mjp_findEncoder`. A plugin, a provider and an
encoder are structs of C callbacks, so a map carries their readable half: name,
slot, the attributes a plugin takes, the two flags MuJoCo reads. A stock MuJoCo
registers none of them.

`ExMujoco.load_plugin_libraries/1` is `mj_loadAllPluginLibraries`: every plugin
library a directory holds is loaded, and each is reported with the slot its
first plugin took and how many it registered — `first: -1, count: 0` for a
library that registered none. Together with `plugin/1` it is how a caller sees
what a loaded library brought. The scan is the package's own, not MuJoCo's
call: that one holds its plugin table's lock while it loads, so the error it
raises for a file that is not a library would leave the lock held for the life
of the process. On Windows `mj_loadPluginLibrary` ignores what `LoadLibraryA`
answers, so there a file that is not a library is reported as one that
registered nothing.

`ExMujoco.Renderer.info/0` and `default_info/0` are `mjr_getRendererInfo` and
`mjr_defaultRendererInfo`: the renderer's family — `"classic"` — and the
graphics backend it draws through, `"opengl"` once a context exists.

The last signatures a hand NIF can carry are bound too, each a struct read as
its fields. `ExMujoco.Spec.compiler/1` is `mjs_getCompiler`: the `mjsCompiler`
a spec is compiled with — `degree` (are its angles degrees or radians?),
`eulerseq`, the mesh and texture directories, the `LRopt` a length range is
computed with. `ExMujoco.Renderer.gl_camera/3` and `average_camera/2` are
`mjv_camera2GLCamera` and `mjv_averageCamera`: the eye, its axes and the frustum
the renderer draws through, as a map of `mjvGLCamera`. `ExMujoco.Element.to_frame/1`
is `mjs_bodyToFrame` — a body becomes a frame, and the handle answers the frame.
`ExMujoco.sdf_plugin/2` is `mjc_getSDF`, answered `nil` for the geoms of a model
without plugins rather than asked about. `ExMujoco.ui_theme_color/1` and
`ui_theme_spacing/1` are MuJoCo's UI theme constants, and
`ExMujoco.Renderer.find_rect/3` is `mjr_findRect`.

## 0.5.0

The struct-valued fields of `mjModel` and `mjData` cross as maps of their
fields, keyed by MuJoCo's own names: `ExMujoco.Model.opt/1`, `vis/1` (nested,
one map per part) and `stat/1`, and `ExMujoco.Data.contact/1`, `timer/1`,
`warning/1` and `solver/1` — one map per element of the array. A contact map
is `dist`, `pos`, `frame` (the normal is its first three entries), `friction`,
`dim` and the `geom` ids, which is the contact geometry that was not readable
before. `ExMujoco.default_options/0` and `default_visual/0` are
`mj_defaultOption` and `mj_defaultVisual`, answering the same shape.

`docs/coverage.md` counts the fields of `mjModel` and `mjData` that stay out:
the arenas, buffers and name storage MuJoCo points into.

A struct a caller writes crosses the same way — the map read, with the fields
the map names changed and MuJoCo's own defaults for the rest, and a name that
is not a field of the struct refused as an `ArgumentError` rather than left
alone. `ExMujoco.set_length_range/3` is `mj_setLengthRange`, its options a map
of `mjLROpt`'s fields as `default_length_range_options/0` (`mj_defaultLROpt`)
answers them; `ExMujoco.add_contact/2` is `mj_addContact`, its contact the map
`ExMujoco.Data.contact/1` answers; `log_config/0` and `set_log_config/1` are
`mju_getLogConfig` and `mju_setLogConfig`; `ExMujoco.Spec.resolve_orientation/3`
is `mjs_resolveOrientation` and `default_orientation/0` is
`mjs_defaultOrientation` — an orientation as MJCF's `alt` attributes spell it,
resolved to the quaternion a frame's `quat` field takes.

## 0.4.0

`ExMujoco.Spec` writes and reads the variable-length fields of a `mjSpec`: a
keyframe's `qpos`, a body's `userdata`, a flex's `node`, a texture's `data` as
raw bytes, and a list of strings (`vertbody`, `cubefiles`). A field MuJoCo has
no getter for — an int or float vector such as a mesh's `userface`, or a list of
strings — is written and refused on read with a sentence saying so.

A model in memory is the thread through the rest. `mjs_makeMesh` fills a mesh
with a built-in shape, `mj_addBufferVFS` adds a VFS file from a binary,
`mj_loadModelBuffer` loads a model from bytes and `mj_saveModel` writes one
back; `mju_writeResource` writes bytes to a path through MuJoCo's resource
provider. A `void*` buffer a function writes is a binding the generator now
makes when `c_src/overrides.json` states its extent.

The history buffers are reachable: `ExMujoco.read_sensor/4` reads a sensor at a
past time with interpolation, `ExMujoco.init_ctrl_history/4` and
`init_sensor_history/5` seed the buffers, and `ExMujoco.extract_state/4` picks
the elements of one state signature out of another.

`ExMujoco.Element` names what an element handle is: `name/1` is the element's
name, `spec/1` the spec it is in and `origin_spec/1` the spec that defined it —
a borrowed handle after an attach, which keeps its owner alive and frees
nothing. `ExMujoco.Spec.find_spec/2` finds a spec attached into another, and
`timers/1` answers the compiler's own timings.

`docs/coverage.md` says what a caller can do and what the wall is, and every
function it does not bind is one of: a signature a NIF cannot carry, one of the
calls held back on purpose, or a decision named with its reason.

## 0.3.2

A source build installs everything MuJoCo's configure step added. Upstream `main`
now installs its bundled plugins (`actuator`, `sensor`, `sdf_plugin`,
`package_uri`) beside `mujoco`, so a build that asked only for the `mujoco`
target failed at `cmake --install` with `cannot find .../libactuator.so`.
`scripts/prepare_mujoco.exs --ensure` now builds every target the configure step
left in, and `fine` is 0.2.0.

## 0.3.1

The depth pass and the segmentation pass are one draw. A segmentation pass is
MuJoCo's own flags plus `mjRND_SEGMENT` and `mjRND_IDCOLOR`, which is exactly
what a depth pass sets for the precision its buffer needs, so the scene was being
rasterised twice to answer two reads of the same frame. MuJoCo's Python renderer
draws once for the two; so does this. Measured on a 64x64 scene of four geoms,
the three passes of a step at 1 718-1 777 us became 1 460-1 657, and the bytes of
every pass are unchanged.

## 0.3.0

MuJoCo 3.13.0, which is the version Monty pins: the bindings are generated from
that release's headers, and the artifact is checked against the checksum published
beside it. A pin whose release publishes no artifact for a platform now builds
MuJoCo from source instead of refusing to build.

The colour pass draws with the flags the scene was made with. Clearing them before
`mjv_updateScene` took shadows, reflections and haze with them, and a patch came
back a constant 0.869 of MuJoCo's own renderer; the two flags a segmentation pass
sets are saved and restored around it instead, so the next colour pass is not drawn
in the previous one's id colours.

A prepared MuJoCo reached `priv/` only when the file was not already there, so a
tree that had built one pin kept that pin's library while the NIF was rebuilt
against the next pin's headers — and the loader refused the pair. Staging
overwrites now, and the CI caches are keyed on `mujoco.version` as well as
`mix.lock`, which is how that tree had come about.

## 0.2.6

Two renderers on one node draw the same picture. The offscreen buffer a render
draws into is process-wide GL state, and it was bound once in the constructor: a
renderer made afterwards rebound it, so the first renderer's next image was drawn
into the second one's buffer while its own was read back — correct to row 42 of 64
and black below that, on the first render only. A run of two parts on one node is
that shape, and it was how a divided run came to disagree with the undivided one
at step 11. The bind is now in `draw`.

## 0.2.4

A host's release boots again. It did not boot at all in 0.2.3, on any platform.

A release puts every module that carries an `@on_load` into its boot script, and
`init` runs those hooks while the kernel is still starting — where a library
cannot be loaded, because `ExMujoco.Preload` is a module the hook would have to
load and module loading is the one thing that does not work yet. The hook's call
answered `undef`, the hook failed, and the VM died in `on_load_function_failed`
before any application started: a server that starts and is gone in 300 ms, with
44 lines of crash report in the log. Nothing in this repository had ever started
the library the way a host does, so nothing here saw it; a desktop bundle did.

The hook now answers `:later` when the module it needs is not reachable, and
`ExMujoco.Application` — new in this version — loads the library when the
application starts, which is both after the kernel is up and before any caller
can reach a stub that is not a NIF yet. `ExMujoco.Native.loaded?/0` says which
happened. `scripts/release-boot.sh` builds a release of this library, starts it
and asks it the library's version over `rpc`, and CI runs it on Linux: the class
of bug a test in this repository could not have caught is a job now.

## 0.2.3

Linux renders, and rendering survives being called from several processes at
once.

A context was made current for a render and never handed back, and EGL allows a
context to be current on **one thread at a time** — so the next render, on
whichever scheduler the BEAM gave it to, could not bind it, ran with no context,
and MuJoCo reported the consequence as `Default framebuffer is not complete,
error 0x0`. macOS was unaffected because `CGLSetCurrentContext` is content to be
reset from another thread, which is why a laptop never saw it and a Linux runner
running the suite `async` saw nothing else. Eight threads making a render context
apiece reproduce it in one container; all eight succeed now that a session
releases the context when it ends.

`available?/0` was also answering a different question than the one a caller
asks: whether this package could make a context, not whether MuJoCo would take
it. It now asks MuJoCo — once, on a two-body scene built and thrown away — which
is the only answer that a renderer will not then contradict.

Two smaller repairs on the same path: the EGL configuration asks for the colour,
depth and stencil buffers MuJoCo's renderer needs rather than a bare pbuffer, and
`test (ubuntu-24.04)` installs Mesa's surfaceless EGL, having had no OpenGL at
all — which is how a renderer that only worked on a laptop stayed unnoticed there.

## 0.2.2

The Windows build links again. `Makefile.win` names its translation units one by
one, and 0.2.0 added two — `gl.cpp` and `renderer.cpp` — that the macOS and Linux
builds pick up with a wildcard and Windows did not, so the NIF came out with
`gl::available` and `exmujoco::Renderer::{Renderer,~Renderer,render}` unresolved.
`gl.cpp` also included `<dlfcn.h>` unconditionally, which MSVC does not have; the
include is now guarded, and the Windows branch — which reaches none of the CGL or
EGL code — compiles to a refusal with a sentence: `ExMujoco.Renderer.available?/0`
is `false` there, WGL having no implementation yet, and the renderer cases skip
rather than fail.

That refusal then had a Windows-only bug of its own, which is why
`Renderer.available?/0` no longer trusts the answer: a NIF typed `bool` comes
back under MSVC as `:""` — an atom whose name is empty, neither `true` nor
`false` — and a caller's `not` on it raises `ArgumentError`. The NIF builds the
atom by name, the Elixir side answers `boolean()` whatever arrives, and
`test/ex_mujoco/renderer_availability_test.exs` — the one renderer file that
does not skip — pins both on every platform.

## 0.2.1

`fine` is required as `>= 0.1.6 and < 0.3.0` rather than `~> 0.2.0`. Nothing this
package calls changed between the two, and the wider range is what lets one
application use both ExMujoco and a package that pinned `fine ~> 0.1.2` — which
there was no way to resolve otherwise. The whole suite, rendering included, passes
against 0.1.6 as well as against 0.2.0.

## 0.2.0

The package renders.

- `ExMujoco.Renderer` draws a scene offscreen through a camera in it, in three
  passes: `:rgb`, `:depth` (metres, not the projection's reciprocal) and
  `:segmentation` (geom ids, `-1` for background). One call answers one binary
  per pass, top row first.
- The images are byte-identical to MuJoCo's own Python `Renderer` for the same
  scene and camera — the depth conversion, the reverse-Z read, the vertical flip
  and the segmentation id packing are copied from it, in the same precision, and
  a test writes both to disk and compares.
- Rendering needs an OpenGL context and this package now makes one itself: CGL on
  macOS, EGL on Linux. **Nothing is linked** — the platform's library is opened
  with `dlopen` when the first renderer is asked for, so a machine with no GL
  still loads the package and steps models, and `ExMujoco.Renderer.available?/0`
  says which machine it is on. Windows has no offscreen context yet and says so.
- The four new NIFs are hand-written (`renderer_new`, `renderer_render`,
  `renderer_available`, `renderer_unavailable_reason`), are named in
  `c_src/manifest.exs` like the rest, and appear in `docs/coverage.md`.
- `Renderer.new/3` refuses an image larger than the model's own offscreen buffer
  (`<visual><global offwidth=… offheight=…/>`) by name, rather than rendering it
  black.

## 0.1.8

"Can the package do this?" now has a list for an answer.

- `docs/coverage.md` said how many MuJoCo functions are unbound and named none of the ones that
  could be bound. It now lists them — 94 names, under the heading MuJoCo's header gives each
  block, `mj_fwdPosition` and `mju_dot` where you would look for them — because adding one is a
  name in `c_src/manifest.exs` and `mix ex_mujoco.gen`, and nothing else.
- The 421 that cannot be bound from a signature are counted per area instead, so it is visible at
  a glance that nine tenths of `OpenGL rendering` is out of reach and why.
- The page's rows are one decomposition of one list, so they add up: 551 = 25 generated + 11 by
  hand + 515 unbound, and 515 = 421 + 94. They did not agree before.
- `c_src/manifest.exs` now names the C function each hand-written NIF translates (`c:`), which is
  what makes that last count exact — and the generator raises if the name is one MuJoCo does not
  declare.

## 0.1.7

The type pages say what the numbers mean.

- Every `ExMujoco.Types.*` module is one enumeration, and each value was documented as
  `mjGEOM_HFIELD is 1.` — the name and the number, nothing about the value. MuJoCo writes that
  fact next to it in the header, so the pages carry it: `mjGEOM_HFIELD is 1 — height field.`,
  `mjSTATE_QPOS is 2 — position.` Six hundred and eleven of the six hundred and twenty-seven
  values have such a comment; the other sixteen are shown as before.
- The enumeration itself now says what it is: `mjtGeom` — `type of geometric shape`, in MuJoCo's
  spelling rather than a paraphrase of it.
- The three kinds of reference page — fields, bound functions, enumerations — now follow one
  rule: what MuJoCo writes above a thing is what the page says about it.

## 0.1.6

The raw API page says what the functions do.

- `ExMujoco.Api` — MuJoCo's functions bound one for one — documented each one with its C
  signature and nothing else: `mj_kinematics` was `void mj_kinematics(mjModel* m, mjData* d)` and
  a reader had to go to MuJoCo's header to learn it runs forward kinematics. MuJoCo writes that
  sentence above each declaration, so the parser now keeps it, and the page carries it: "Run
  forward kinematics.", "Sum all body masses.", "Advance simulation in two steps: before external
  force and control is set by user."
- Those functions are filed under the heading MuJoCo's header puts above a run of declarations —
  `Main simulation`, `Initialization`, `Sub components`, `Support` — the same rule the field
  pages follow, so there is one rule for the whole reference.
- The generated C++ says it too: each NIF in `c_src/generated/functions.inc` now has MuJoCo's
  sentence above it instead of an empty comment.

## 0.1.5

Every field's heading is MuJoCo's, and every field has one.

- `ExMujoco.Model` (585 fields) and `ExMujoco.Data` (218) are now filed under the heading
  MuJoCo's header gives the block a field is declared in: `bodies`, `geoms`, `sizes needed at
mjModel construction`, `state`, `control`, and — for the fields a pass writes —
  `computed by mj_fwdPosition/mj_kinematics`, `computed by mj_makeConstraint` and the rest. The
  words are MuJoCo's own.
- This replaces the prefix rule of 0.1.4, which named a section after the field's prefix once ten
  fields shared it and left 193 fields of `Model` and 157 of `Data` in one alphabetical list. The
  flat list held the dimension counters (`nq`, `ngeom`, `ntendon`) and, in `Data`, `time`,
  `qpos`, `qvel`, `ctrl`, `xpos` and `sensordata` — the names a caller types first.
- The parser keeps the heading it found each declaration under instead of discarding comment
  lines, and the generator writes it as `@doc group:`. There is no threshold left to tune: the
  heading is whatever MuJoCo wrote above the field.

## 0.1.4

A field reference you can navigate.

- `ExMujoco.Model` and `ExMujoco.Data` group their functions the way MuJoCo names fields:
  `geom`, `body`, `jnt`, `actuator`, `tendon`, `flex`, `sensor` and the rest are sections of the
  page instead of one alphabetical wall of several hundred functions. The heading is MuJoCo's own
  prefix, and a family needs ten fields to earn one, so nothing is invented and no heading
  covers two functions.
- The rule is `@family_size` in the generator, so changing it is one edit and
  `mix ex_mujoco.gen` decides the rest — and `--check` keeps the committed bindings honest.

## 0.1.3

The documentation a caller reads, separated from the documentation a maintainer reads.

- `README.md` — which Hex publishes and HexDocs renders as the front page — is now written for
  using the package: install, the pinned MuJoCo and how to ask which one you have, the curated
  surface, errors, and a table of where each other question is answered.
- Everything about working on the package moved to `docs/development.md`: the repository's
  shape, how the bindings are generated, the tests that state contracts, the CI jobs, and
  releasing.
- The API reference is grouped the way a reader looks for things — `Physics`, `The C API`,
  `Types`, `Errors`, and `Generating the bindings` — so eighty `ExMujoco.Types.*` modules are
  one group instead of a wall, and the generator's modules are not among the API.
- `mix docs` prints no warnings: prose names an internal module by what it does, not with a
  link to a module that is hidden on purpose.

## 0.1.2

Which MuJoCo is in front of you, answerable from code.

- `ExMujoco.mujoco_version/0` answers the pin as MuJoCo spells it (`"4.0.1"`), compiled in from
  `mujoco.version`, so it answers inside a dependency. `version/0` and `header_version/0` are
  what the library and the headers say; the module doc names all three, and a test holds the pin
  to the library — a build against `main` now disagrees instead of stepping physics it cannot
  name.
- The prepared MuJoCo's `.provider` records the artifact and its checksum, not only the version:
  for a binary nobody here built, the checksum names the bytes where a commit would only name
  source.

## 0.1.1

The patch that makes the pin enforced rather than merely intended.

- The release workflow refuses to build a tag against anything but the pinned MuJoCo artifact:
  it fails if an override is set, and it reads the prepared library's `.provider` and requires
  it to name that release.
- A `mujoco main` workflow builds and steps a model against upstream `main` once a day, so a
  pin that can no longer be moved is known before somebody tries to move it.

## 0.1.0

The first release: physics, and nothing that needs a window.

- A model compiled from MJCF — `ExMujoco.load_xml/1` for a file, `ExMujoco.load_string/1` for
  memory — and `ExMujoco.data/1` for its state.
- `ExMujoco.forward/1`, `step/1`, `reset/1`, and the integration state as a binary:
  `state/1,2`, `put_state/3`, `state_size/1,2`.
- **Every field of `mjModel` and `mjData`**, one function each, generated from MuJoCo's own
  headers with the extents from `mjxmacro.h`: `ExMujoco.Model.geom_size/1`,
  `ExMujoco.Data.qpos/1`. A scalar answers a number, an array answers an
  `ExMujoco.Tensor` with its element type and shape.
- **Every enum**, resolved from the headers — including the ones C numbers implicitly and the
  ones that are an OR of their siblings: `ExMujoco.Types.Geom.box()`,
  `ExMujoco.Types.State.integration()`.
- Twenty-odd C functions bound 1:1 under their own names in `ExMujoco.Api`, and a dozen
  written by hand where the call needs a decision.
- MuJoCo's fatal error is intercepted and re-raised as `ExMujoco.Error`, so a model MuJoCo
  refuses is an exception in one process instead of a dead node.
- The library and the headers are compared on first use; a mismatch raises rather than
  stepping a different physics.
- Building: the official MuJoCo release is fetched and checksum-verified for Linux, macOS and
  Windows, or built from source at any ref (`EX_MUJOCO_SOURCE_REF=main`), or taken from a
  `MUJOCO_DIR` of your own.
- On Windows nothing has to be on `PATH`: `priv/ex_mujoco_preload.dll` puts MuJoCo in the
  process before the NIF that imports it, which is the one thing Windows will not do for a
  library on its own. MuJoCo's own Windows requirement — the Visual C++ runtime — is named
  in [`docs/building.md`](docs/building.md).

No `mjSpec` and no rendering; [`docs/plan.md`](docs/plan.md) says why they are their own
releases.
