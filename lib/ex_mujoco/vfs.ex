defmodule ExMujoco.Vfs do
  @moduledoc """
  MuJoCo's virtual file system — an `mjVFS`: the files an MJCF can name without
  their being on disk.

      vfs = ExMujoco.Vfs.new()
      0 = ExMujoco.Api.mj_addFileVFS(vfs, "path/to/dir", "mesh.stl")
      1 = ExMujoco.Api.mj_containsFileVFS(vfs, "path/to/dir", "mesh.stl")

  The reference owns the `mjVFS`. MuJoCo's `mj_defaultVFS` makes one and
  `mj_deleteVFS` frees what was added to it, so those two are this resource's
  constructor and destructor and neither is offered as a call: re-initialising a
  live one would drop the files it carries. Adding, finding, deleting and
  unmounting an entry are `ExMujoco.Api`'s, one for one with the C calls.

  A VFS is what `ExMujoco.load_xml/2`, `load_string/2` and
  `ExMujoco.Spec.parse_xml/2`, `parse_string/2`, `compile/2`, `recompile/4` are
  looked in before the disk, so an MJCF and the meshes it names can all be
  buffers:

      vfs = ExMujoco.Vfs.new()
      0 = ExMujoco.Api.mj_addBufferVFS(vfs, "tet.stl", stl, byte_size(stl))
      {:ok, model} = ExMujoco.load_string(mjcf, vfs)

  An `mjVFS` is not synchronised. Two processes may hold the same reference, and
  they must not add to it at the same time.
  """

  alias ExMujoco.{Error, Loader, Native}

  @typedoc "An `mjVFS`, owned by the caller's reference."
  @type t :: reference()

  @doc """
  An empty virtual file system.

  It is freed when the last reference to it is collected.
  """
  @spec new() :: t()
  def new do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.vfs_new() end)
  end
end
