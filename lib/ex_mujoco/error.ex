defmodule ExMujoco.Error do
  @moduledoc """
  What MuJoCo says when it refuses.

  MuJoCo reports a fatal error by printing a message and not returning; inside a
  NIF that would abort the VM. `c_src/mj_call.hpp` intercepts it and re-throws it
  on the Elixir side, where it arrives as this exception — the message is
  MuJoCo's own, with the function that raised it in front of it
  (`mj_step: qpos is not finite`).

  A `RuntimeError` escaping from the NIF is the same thing before
  `ExMujoco` has re-raised it; call the typed functions instead.
  """
  defexception [:message]

  @typedoc "MuJoCo's message, with the function that raised it in front of it."
  @type t :: %__MODULE__{message: String.t()}

  @doc false
  @spec wrap((-> result)) :: result when result: term()
  def wrap(fun) do
    fun.()
  rescue
    error in RuntimeError ->
      reraise __MODULE__, [message: error.message], __STACKTRACE__

    error in ErlangError ->
      complaint(error, __STACKTRACE__)
  end

  # A NIF error that is not a MuJoCo error — `:nif_not_loaded` from a build that
  # never linked — is left alone, because that is a build problem and should look
  # like one. Whatever the NIF layer raises comes out as `ExMujoco.Error`, because
  # the message is MuJoCo's either way. A `RuntimeError` is the struct the NIF
  # runtime builds on macOS and Linux; on Windows it declines to build one and the
  # text arrives as the reason of a bare `ErlangError`. An `ErlangError` whose
  # reason is not a binary is not that — it is a fault in the binding — and is
  # left alone.
  defp complaint(%ErlangError{original: text}, stacktrace) when is_binary(text) do
    reraise __MODULE__, [message: text], stacktrace
  end

  defp complaint(error, stacktrace), do: reraise(error, stacktrace)
end
