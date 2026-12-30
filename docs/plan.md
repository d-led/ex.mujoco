# What is left

The physics, the model spec and rendering are here: a model compiled from MJCF, every field of
`mjModel` and `mjData`, the C functions named in `c_src/manifest.exs`, the enums, the state,
an editable `mjSpec` (`ExMujoco.Spec`: add, edit, compile, recompile) and offscreen rendering
through CGL on macOS and EGL on Linux. This is the remainder, and why each part waits.

## WGL — offscreen rendering on Windows

`c_src/gl.cpp` makes an offscreen OpenGL context through CGL on macOS and EGL on Linux, both
opened with `dlopen`. Windows has no branch: WGL needs a hidden window to make a context
against, which is a platform binding this package has not written. `Renderer.available?/0`
answers false there with a sentence, and everything that does not render still runs.

## Beyond

* **`mj_step` on a worker.** A step is one call into MuJoCo, which is the point of the NIF —
  but on a big model it is milliseconds, and milliseconds inside a normal NIF block a
  scheduler. `step/1` is documented as such; a `step_async/1` backed by a dirty-IO NIF or a
  `Task`-per-episode pool is the next thing a caller will want.
* **Meshes from memory.** `ExMujoco.Spec` takes numeric and string fields and MJCF assets;
  `mjs_addMesh` with `vert`/`face` filled in, or `mj_addBufferVFS` for assets that are not
  files, is not exposed — a mesh is still a file the compilation can read.
* **Variable-length vector fields** (`mjDoubleVec*`: a keyframe's `qpos`, a body's `userdata`)
  are not settable through `ExMujoco.Spec`; the fixed-size arrays are.
* **`Nx`.** `ExMujoco.Tensor` is `{type, shape, binary}`, which is `Nx.from_binary/2` plus a
  shape. A dependency on Nx in a physics package would be a dependency on a numerical
  ecosystem the caller may not have, so the conversion is theirs to make and one line long.
* **Batched rollouts.** `mjbatch` exists in MuJoCo 4 and is a genuine match for a BEAM process
  per environment; it is not here because it is a large API.
* **A `MuJoCo` plugin surface.** `mj_loadPluginLibrary` and the decoder plugins
  (`libstl_decoder`, `libobj_decoder`) ship with the release; loading them from a path in
  `priv/` is a small addition once someone needs a format the built-in decoder does not read.
