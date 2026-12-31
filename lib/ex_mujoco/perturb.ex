defmodule ExMujoco.Perturb do
  @moduledoc """
  An `mjvPerturb` of the caller's own — MuJoCo's handle on the body a mouse drag
  pushes around.

      perturb = ExMujoco.Perturb.new()
      ExMujoco.Api.mjv_applyPerturbForce(model, data, perturb)

  Made with `mjv_defaultPerturb` and freed when the last reference to it is
  collected. Selecting a body and a point on it is `mjv_initPerturb/4`, which
  needs a scene (`ExMujoco.Renderer.scene/1`), and the force or the pose it then
  applies is `mjv_applyPerturbForce/3` and `mjv_applyPerturbPose/4`.
  """

  alias ExMujoco.{Error, Loader, Native}

  @typedoc "An `mjvPerturb`, owned by the caller's reference."
  @type t :: reference()

  @doc """
  A perturbation as MuJoCo starts one: nothing selected, no bit active.
  """
  @spec new() :: t()
  def new do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.perturb_new() end)
  end
end
