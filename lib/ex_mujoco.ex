defmodule ExMujoco do
  # The pin, read once at compile time. `mujoco.version` is the single statement
  # of which MuJoCo this package builds against, it ships in the package, and
  # `@external_resource` makes a bump recompile this module rather than leave a
  # number behind. `mix.exs` and `scripts/prepare_mujoco.exs` read the same file
  # for the same reason.
  @mujoco_pin Path.expand("../mujoco.version", __DIR__)
  @external_resource @mujoco_pin
  @mujoco_version @mujoco_pin |> File.read!() |> String.trim()

  @moduledoc """
  MuJoCo, from Elixir.

      {:ok, model} = ExMujoco.load_xml("model/scene.xml")
      data = ExMujoco.data(model)

      ExMujoco.forward(data)
      ExMujoco.step(data)

      ExMujoco.Data.qpos(data) |> ExMujoco.Tensor.to_list()
      ExMujoco.Model.geom_size(model) |> ExMujoco.Tensor.to_list()

  A model is compiled and immutable; a data block is the state that moves. Both
  are resources, released by the garbage collector, so there is no lifetime to get
  wrong: a `Data` holds the `Model` it came from, and neither outlives its user.

  Fields are read one at a time — `ExMujoco.Model` and `ExMujoco.Data` have a
  function per field of `mjModel` and `mjData`, named as MuJoCo names them, and
  answering either a number or an `ExMujoco.Tensor`. Reading copies, so what you
  hold does not change when the next step runs.

  ## Which MuJoCo

  MuJoCo #{@mujoco_version}, and not whatever was installed. The package pins one release —
  [`mujoco.version`](https://github.com/d-led/ex.mujoco/blob/main/mujoco.version) — fetches that
  release's official artifact for the platform, checks it against the checksum MuJoCo publishes
  beside it, and generates the bindings from its headers. A version and a checksum, rather than a
  commit: for a binary nobody here built, the checksum says which bytes were used, which is the
  stronger claim.

  Three functions answer which MuJoCo is in front of you:

    * `mujoco_version/0` — the pin, as MuJoCo spells it: `"#{@mujoco_version}"`;
    * `version/0` — what the linked library says it is;
    * `header_version/0` — what the bindings were generated from.

  All three agree, or the NIF does not load. Building against something else is a deliberate
  act (`EX_MUJOCO_SOURCE_REF=main`) and is documented in `docs/building.md`.

  ## Where the code comes from

  The NIF is generated from MuJoCo's own headers: one binding per field and per
  C function whose signature a NIF can carry, taken from `c_src/api.json`, with
  `c_src/overrides.json` for the exceptions. `docs/coverage.md` says what is bound
  and what is not, and why. The hand-written half —
  [`c_src/ex_mujoco_nif.cpp`](https://github.com/d-led/ex.mujoco) — is the part
  where each call needs a decision: which buffer, whose lifetime.

  ## Pictures

  `ExMujoco.Renderer` draws the scene offscreen through a camera in it: an `:rgb`
  image, a `:depth` image in metres, and a `:segmentation` image of geom ids. It
  makes its own OpenGL context (CGL on macOS, EGL on Linux) and links nothing, so
  a machine without one still runs everything above;
  `ExMujoco.Renderer.available?/0` answers which machine it is.

  ## Building a model in memory

  `ExMujoco.Spec` is MuJoCo's `mjSpec`: parse XML into a spec, add or change an
  element by kind and name, compile it and recompile into the model and data
  already in hand. `ExMujoco.load_xml/1` remains the one-step path when nothing
  is to be edited.

  ## Errors

  MuJoCo reports a fatal error by not returning, which inside a NIF would abort
  the VM. It is intercepted and arrives as `ExMujoco.Error` with MuJoCo's own
  message, so a bad model is an exception in one process and not a dead node.
  """

  alias ExMujoco.{Data, Error, Model, Native, Tensor, Types}

  @typedoc "A compiled `mjModel`."
  @type model :: Model.t()

  @typedoc "An `mjData` and the model it belongs to."
  @type data :: Data.t()

  @doc """
  Compiles a model from an MJCF file.

  Every file it includes is resolved relative to its own directory, as MuJoCo
  does.
  """
  @spec load_xml(Path.t()) :: {:ok, model()} | {:error, Error.t()}
  def load_xml(path) when is_binary(path) do
    ensure_compatible!()
    {:ok, guarded(fn -> Native.load_xml(path) end)}
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  Compiles a model from MJCF in memory.

  `load_xml/1` is the better choice when the model can name its own files; this
  one has no directory to resolve includes against.
  """
  @spec load_string(String.t()) :: {:ok, model()} | {:error, Error.t()}
  def load_string(xml) when is_binary(xml) do
    ensure_compatible!()
    {:ok, guarded(fn -> Native.load_xml_string(xml) end)}
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  A fresh `mjData` for a model, at the model's initial state.
  """
  @spec data(model()) :: data()
  def data(model) do
    ensure_compatible!()
    guarded(fn -> Native.data(model) end)
  end

  @doc """
  Puts the data back to the model's initial state.
  """
  @spec reset(data()) :: :ok
  def reset(data), do: guarded(fn -> Native.reset(data) end)

  @doc """
  Position and velocity kinematics without stepping — `mj_forward`.

  What to call after writing `qpos`, `qvel` or `ctrl` and before reading anything
  that depends on them.
  """
  @spec forward(data()) :: :ok
  def forward(data), do: guarded(fn -> Native.forward(data) end)

  @doc """
  One simulation step — `mj_step`.
  """
  @spec step(data()) :: :ok
  def step(data), do: guarded(fn -> Native.step(data) end)

  @doc """
  The whole integration state, as a binary of float64.

  The default signature is `mjSTATE_INTEGRATION`, which is every element MuJoCo
  has a slot for; `state/2` takes any other `mjtState` combination, e.g.
  `ExMujoco.Types.State.physics()` for just the generalized coordinates.
  """
  @spec state(data(), integer()) :: binary()
  def state(data, signature \\ Types.State.integration()) do
    guarded(fn -> Native.get_state(data, signature) end)
  end

  @doc """
  Writes a state read by `state/2` back into the data.

  The binary has to be the size that signature implies; anything else is refused
  with an `ArgumentError` naming both sizes, rather than written past the end of
  it.
  """
  @spec put_state(data(), integer(), binary()) :: :ok
  def put_state(data, signature, values) when is_binary(values) do
    expected = Native.data_state_size(data, signature)
    given = byte_size(values)

    if given != expected * 8 do
      raise ArgumentError, "expected #{expected} float64 values, got #{given} bytes"
    end

    guarded(fn -> Native.set_state(data, signature, values) end)
  end

  @doc """
  How many float64 values a state signature holds.
  """
  @spec state_size(model(), integer()) :: non_neg_integer()
  def state_size(model, signature \\ Types.State.integration()) do
    guarded(fn -> Native.state_size(model, signature) end)
  end

  @doc """
  The elements of one state signature out of a state read with another —
  `mj_extractState`.

  A state is a binary of `state_size/2` float64 for the signature it was read
  with; `extract_state/4` picks the elements of `dst_signature` out of it, for a
  signature the model has since stopped or started keeping.
  """
  @spec extract_state(data(), binary(), integer(), integer()) :: binary()
  def extract_state(data, state, src_signature, dst_signature) when is_binary(state) do
    guarded(fn -> Native.extract_state(data, state, src_signature, dst_signature) end)
  end

  @doc """
  A sensor's reading at a time, from its history buffer — `mj_readSensor`.

  A sensor with `nsample` set keeps that many readings; this answers the
  sensor's `dim` numbers at `time` (the data's own clock), interpolated as
  `interp` says: `0` zero-order hold, `1` linear, `2` cubic spline, and `-1` the
  interpolation the sensor's own `interp` names. A sensor that keeps no history
  answers its current value, which is `ExMujoco.Data.sensordata/1`'s reading of
  it.
  """
  @spec read_sensor(data(), non_neg_integer(), float(), integer()) :: Tensor.t()
  def read_sensor(data, id, time, interp \\ -1) do
    bytes = guarded(fn -> Native.read_sensor(data, id, time, interp) end)

    Tensor.new(:f64, {div(byte_size(bytes), 8)}, bytes)
  end

  @doc """
  Seeds an actuator's history buffer — `mj_initCtrlHistory`.

  `times` and `values` are binaries of float64, one number per sample the
  model's `actuator_history` gives the actuator; either may be `nil`, which
  keeps what the buffer holds: no times, and the values it has. `values` holds
  one number per sample.
  """
  @spec init_ctrl_history(data(), non_neg_integer(), binary() | nil, binary() | nil) :: :ok
  def init_ctrl_history(data, id, times, values) do
    guarded(fn -> Native.init_ctrl_history(data, id, times, values) end)
  end

  @doc """
  Seeds a sensor's history buffer — `mj_initSensorHistory`.

  The same as `init_ctrl_history/4`, with `values` holding `sensor_dim` numbers
  per sample, and `phase`: the user slot, which an interval sensor reads as the
  time of its last computation.
  """
  @spec init_sensor_history(data(), non_neg_integer(), binary() | nil, binary() | nil, float()) ::
          :ok
  def init_sensor_history(data, id, times, values, phase) do
    guarded(fn -> Native.init_sensor_history(data, id, times, values, phase) end)
  end

  @doc """
  The six numbers of one contact's force, as an `ExMujoco.Tensor`.

  MuJoCo writes them into an array the caller owns, which is why this is not a
  generated binding: there is no array to hand it.
  """
  @spec contact_force(data(), non_neg_integer()) :: Tensor.t()
  def contact_force(data, index) do
    Tensor.new(:f64, {6}, guarded(fn -> Native.contact_force(data, index) end))
  end

  @doc """
  The simulation options MuJoCo starts from — `mj_defaultOption`.

  A map of `mjOption`'s fields, the shape `ExMujoco.Model.opt/1` answers: what
  a model whose MJCF names no `<option>` is compiled with.
  """
  @spec default_options() :: map()
  def default_options, do: guarded(fn -> Native.default_option() end)

  @doc """
  The visualisation options MuJoCo starts from — `mj_defaultVisual`.

  A map of `mjVisual`'s six parts, the shape `ExMujoco.Model.vis/1` answers.
  """
  @spec default_visual() :: map()
  def default_visual, do: guarded(fn -> Native.default_visual() end)

  @doc """
  The MuJoCo this package is built against, as MuJoCo spells it: `"#{@mujoco_version}"`.

  Compiled in from `mujoco.version`, so it answers in a dependency, where there
  is no build tree to read. `version/0` is what the linked library says, and
  `header_version/0` what the bindings were generated from; this is what the
  build was pinned to.
  """
  @spec mujoco_version() :: String.t()
  def mujoco_version, do: @mujoco_version

  @doc """
  The MuJoCo library's version, as MuJoCo numbers it: `4000001` is #{@mujoco_version}.
  """
  @spec version() :: non_neg_integer()
  def version, do: Native.version()

  @doc """
  The version of the headers this NIF was generated from.

  The two are compared at load; if they disagree the NIF does not load.
  """
  @spec header_version() :: non_neg_integer()
  def header_version, do: Native.header_version()

  # The library and the headers have to be one version; `ExMujoco.Loader` asks
  # once per node, on the first thing a caller does with a model.
  defp ensure_compatible!, do: ExMujoco.Loader.ensure_compatible!()

  # MuJoCo's own message, in this package's exception: see `ExMujoco.Error.wrap/1`.
  defp guarded(fun), do: Error.wrap(fun)
end
