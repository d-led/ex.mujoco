defmodule ExMujoco.Camera do
  @moduledoc """
  An `mjvCamera` of the caller's own — the abstract camera MuJoCo's `mjv_*`
  calls move, frame and read.

      camera = ExMujoco.Camera.new()
      :ok = ExMujoco.Api.mjv_moveCamera(model, action, 0.0, 0.0, camera)

  Made with `mjv_defaultCamera` and freed when the last reference to it is
  collected. A renderer draws through a camera of its own, named in
  `ExMujoco.Renderer.read/4`, so this is for the `mjv_*` calls that take one:
  `mjv_moveCamera/5`, `mjv_cameraFrame/8`, `mjv_defaultCamera/1` and
  `mjv_defaultFreeCamera/2`.
  """

  alias ExMujoco.{Error, Loader, Native}

  @typedoc "An `mjvCamera`, owned by the caller's reference."
  @type t :: reference()

  @doc """
  A camera as MuJoCo starts one: free, at 45 degrees of elevation, looking at the
  origin from four camera radii away.
  """
  @spec new() :: t()
  def new do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.camera_new() end)
  end
end
