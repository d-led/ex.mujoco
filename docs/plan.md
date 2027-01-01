# What is left

The physics, the model spec and rendering are here: a model compiled from MJCF, every field of
`mjModel` and `mjData`, the C functions whose signature a NIF can carry, the enums, the state,
an editable `mjSpec` (`ExMujoco.Spec`: add, edit, compile, recompile) and offscreen rendering
through CGL on macOS, EGL on Linux and WGL on Windows. This is the remainder.

## Beyond

* **`mj_step` on a worker.** A step is one call into MuJoCo, which is the point of the NIF —
  but on a big model it is milliseconds, and milliseconds inside a normal NIF block a
  scheduler. `step/1` is documented as such; a `step_async/1` backed by a dirty-IO NIF or a
  `Task`-per-episode pool is the next thing a caller will want.
* **A mesh of arbitrary vertices.** A built-in shape is `ExMujoco.Api.mjs_makeMesh/4`, and a
  VFS file from a binary is `mj_addBufferVFS`; `uservert` and `userface` are settable fields, but
  MuJoCo 3.13 compiles a mesh only from a file or a decoder plugin, so vertices written straight
  into the spec do not become a mesh. A decoder plugin is what would close that.
* **`Nx`.** `ExMujoco.Tensor` is `{type, shape, binary}`, which is `Nx.from_binary/2` plus a
  shape. A dependency on Nx in a physics package would be a dependency on a numerical
  ecosystem the caller may not have, so the conversion is theirs to make and one line long.
* **Batched rollouts.** `mjbatch` exists in MuJoCo 4 and is a genuine match for a BEAM process
  per environment; it is not here because it is a large API.
* **A `MuJoCo` plugin surface.** `mj_loadPluginLibrary` and the decoder plugins
  (`libstl_decoder`, `libobj_decoder`) ship with the release; loading them from a path in
  `priv/` is a small addition once someone needs a format the built-in decoder does not read.
