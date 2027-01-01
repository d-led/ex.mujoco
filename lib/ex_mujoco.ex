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

  A `vfs` is looked in before the disk: the meshes and textures the MJCF names
  can live in memory, and so can the MJCF itself — `load_string/2` takes the
  same one.

      vfs = ExMujoco.Vfs.new()
      0 = ExMujoco.Api.mj_addBufferVFS(vfs, "arm.stl", stl, byte_size(stl))
      {:ok, model} = ExMujoco.load_xml("scene.xml", vfs)
  """
  @spec load_xml(Path.t(), ExMujoco.Vfs.t() | nil) :: {:ok, model()} | {:error, Error.t()}
  def load_xml(path, vfs \\ nil) when is_binary(path) do
    ensure_compatible!()
    {:ok, guarded(fn -> Native.load_xml(path, vfs) end)}
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  Compiles a model from MJCF in memory.

  `load_xml/1` is the better choice when the model can name its own files; this
  one has no directory to resolve includes against. A `vfs` is how it names a
  file all the same: what the MJCF lists is looked up there before the disk.
  """
  @spec load_string(String.t(), ExMujoco.Vfs.t() | nil) :: {:ok, model()} | {:error, Error.t()}
  def load_string(xml, vfs \\ nil) when is_binary(xml) do
    ensure_compatible!()
    {:ok, guarded(fn -> Native.load_xml_string(xml, vfs) end)}
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  The files an MJCF or URDF names — `mju_getXMLDependencies`.

  The list is the file itself, the files it `<include>`s or names as `<model>`s,
  and the meshes, textures and height fields its assets name, resolved against
  the model's directory and in the order of their own file names. It is how a
  caller sees what a model needs to be complete — and what to put into an
  `ExMujoco.Vfs` to load the same model with no disk at all.

      {:ok, files} = ExMujoco.xml_dependencies("model/scene.xml")

  A file MuJoCo cannot open or parse fails the call with MuJoCo's own message,
  as `ExMujoco.Error`.
  """
  @spec xml_dependencies(Path.t()) :: {:ok, [String.t()]} | {:error, Error.t()}
  def xml_dependencies(path) when is_binary(path) do
    ensure_compatible!()
    {:ok, guarded(fn -> Native.xml_dependencies(path) end)}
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
  The options `mj_setLengthRange` starts from — `mj_defaultLROpt`.

  A map of `mjLROpt`'s fields: `mode` which actuators to process
  (`ExMujoco.Types.LRMode`), `useexisting` to leave an actuator that already has
  a range alone, `uselimit` to take the range of a limited joint or tendon, and
  `accel`, `maxforce`, `timeconst`, `timestep`, `inttotal`, `interval` and
  `tolrange` for the simulation. `set_length_range/3` takes these for every
  field it is not given — `mode` is muscles only, so an actuator of a gear or a
  motor asks for `mode: ExMujoco.Types.LRMode.all()`.
  """
  @spec default_length_range_options() :: map()
  def default_length_range_options, do: guarded(fn -> Native.default_length_range() end)

  @doc """
  Computes one actuator's length range and writes it into the model —
  `mj_setLengthRange`.

  `index` is one actuator (`0 .. nactuator - 1`): MuJoCo has no "all of them"
  here, so a caller that wants every actuator loops over them. `options` names
  the `mjLROpt` fields that differ from `default_length_range_options/0`.

  This is the one call here that writes into a compiled model: the range lands
  in `actuator_lengthrange`, and `data` is reset and stepped while the actuator
  is simulated. `uselimit: 1` takes the range of the joint or tendon a limited
  one transmits, without simulating; otherwise MuJoCo simulates for `inttotal`
  seconds at `timestep` and takes the lengths reached. A simulation that does
  not move answers `{:error, message}` with MuJoCo's own sentence.
  """
  @spec set_length_range(data(), non_neg_integer(), map() | Enumerable.t()) ::
          :ok | {:error, String.t()}
  def set_length_range(data, index, options \\ []) do
    case guarded(fn -> Native.set_length_range(data, index, field_map(options)) end) do
      {1, _message} -> :ok
      {0, message} -> {:error, message}
    end
  end

  @doc """
  Adds one contact to the data's contact list — `mj_addContact`.

  The contact is a map of `mjContact`'s fields, the shape
  `ExMujoco.Data.contact/1` answers: `dist`, `pos` and `frame` place it,
  `geom` names the two geoms, and `solref`, `solimp`, `friction`, `adhesion`
  and `mu` are its parameters.

  Answers `:ok` when the contact was added, and `:contact_full` when the arena
  had no room for another — MuJoCo then raises its `CONTACT_FULL` warning,
  which `ExMujoco.Data.warning/1` counts. MuJoCo empties the contact list at the
  next collision pass, which `forward/1` and `mj_step1` each begin with, so a
  contact a step is to solve for is added after `mj_step1` and before
  `mj_step2`.
  """
  @spec add_contact(data(), map() | Enumerable.t()) :: :ok | :contact_full
  def add_contact(data, contact) do
    case guarded(fn -> Native.add_contact(data, field_map(contact)) end) do
      0 -> :ok
      1 -> :contact_full
    end
  end

  @doc """
  What MuJoCo's own log handler is set to write — `mju_getLogConfig`.

  A map of `mjLogConfig`'s fields: `logto_console`, `logto_file`, `logfile` (a
  path) and `topics` (`ExMujoco.Types.LogTopic`). It is MuJoCo's global, not a
  model's.
  """
  @spec log_config() :: map()
  def log_config, do: guarded(fn -> Native.get_log_config() end)

  @doc """
  Changes what MuJoCo's log handler writes — `mju_setLogConfig`.

  `changes` names the fields it sets; the rest stay as `log_config/0` answers
  them. MuJoCo's global, so the change holds for every model on the node.

      ExMujoco.set_log_config(logto_console: false, topics: 1)
  """
  @spec set_log_config(map() | Enumerable.t()) :: :ok
  def set_log_config(changes) do
    guarded(fn -> Native.set_log_config(field_map(changes)) end)
  end

  @doc """
  Every plugin registered with MuJoCo — `mjp_pluginCount` slots, one map each.

  A stock MuJoCo registers none: plugins arrive with the libraries
  `load_plugin_libraries/1` loads. A plugin is a struct of C callbacks, so the
  map is its readable half: `slot`, `name`, `nattribute`, `attributes` (the
  configuration attributes it takes) and the two flags MuJoCo reads —
  `capabilityflags` and `needstage`.

      ExMujoco.plugins()
      # [%{slot: 0, name: "mujoco.elasticity.cable", nattribute: 2,
      #    attributes: ["vmax", "dampratio"], capabilityflags: 1, needstage: 0}]
  """
  @spec plugins() :: [map()]
  def plugins do
    Enum.map(slots(0, ExMujoco.Api.mjp_pluginCount()), &plugin_at_slot/1)
  end

  @doc """
  The plugin at a slot — `mjp_getPluginAtSlot`; `nil` past the last one.

  Plugins are numbered from zero.
  """
  @spec plugin_at_slot(integer()) :: map() | nil
  def plugin_at_slot(slot) when is_integer(slot) do
    guarded(fn -> Native.plugin_at_slot(slot) end)
  end

  @doc """
  The plugin registered under a name — `mjp_getPlugin`; `nil` when there is none.

  MuJoCo matches the name without regard to case. The answer carries the `slot`
  the plugin was registered at.
  """
  @spec plugin(String.t()) :: map() | nil
  def plugin(name) when is_binary(name) do
    guarded(fn -> Native.plugin(name) end)
  end

  @doc """
  Every resource provider registered with MuJoCo, in slot order — a provider is
  its `slot` and the `prefix` a resource name is matched against.

  A stock MuJoCo registers none; a provider arrives with the plugin library
  that registers it. MuJoCo numbers them from one.
  """
  @spec resource_providers() :: [map()]
  def resource_providers do
    Enum.map(
      slots(1, ExMujoco.Api.mjp_resourceProviderCount()),
      &resource_provider_at_slot/1
    )
  end

  @doc """
  The resource provider whose `prefix` matches the scheme of a resource name —
  `mjp_getResourceProvider`: `"http"` for `"http://example.com/a.png"`.

  `nil` for a name with no scheme, or one no provider answers.
  """
  @spec resource_provider(String.t()) :: map() | nil
  def resource_provider(resource_name) when is_binary(resource_name) do
    guarded(fn -> Native.resource_provider(resource_name) end)
  end

  @doc """
  The resource provider at a slot — `mjp_getResourceProviderAtSlot`; `nil` past
  the last one. Slots count from one.
  """
  @spec resource_provider_at_slot(integer()) :: map() | nil
  def resource_provider_at_slot(slot) when is_integer(slot) do
    guarded(fn -> Native.resource_provider_at_slot(slot) end)
  end

  @doc """
  The encoder an extension or a content type names — `mjp_findEncoder`; `nil`
  when the table has none.

  A stock MuJoCo registers no encoder: they come with plugin libraries. Give at
  least one of `filename` and `content_type` — MuJoCo warns that it was given
  neither.
  """
  @spec encoder(String.t(), String.t() | nil) :: map() | nil
  def encoder(filename, content_type \\ nil) when is_binary(filename) do
    guarded(fn -> Native.encoder(filename, content_type || "") end)
  end

  @doc """
  Loads every plugin library a directory holds — what `mj_loadAllPluginLibraries`
  does.

  The directory is scanned for the platform's library suffix (`.dylib`, `.so`,
  `.dll`) and each library found is loaded, which runs the registration it
  carries. Answers one map per library, in name order: `library` its file name,
  `first` the slot of its first plugin and `count` how many it registered —
  `first: -1, count: 0` for a library that registers none. A directory holding
  no library, or one that is not there, answers `[]`.

  A file that will not load fails the call with MuJoCo's own error
  (`ExMujoco.Error`) — on macOS and Linux; on Windows MuJoCo's loader ignores
  what `LoadLibraryA` answers, so there a file that is not a library is
  reported as one that registered nothing.

  The scan is this package's rather than MuJoCo's own call: that one holds its
  plugin table's lock while it loads, and an error inside the lock is one this
  package reports as an exception without being able to release it. The same
  libraries are loaded, one `mj_loadPluginLibrary` at a time, which takes no
  lock.
  """
  @spec load_plugin_libraries(Path.t()) :: [
          %{library: String.t(), first: integer(), count: integer()}
        ]
  def load_plugin_libraries(directory) when is_binary(directory) do
    guarded(fn -> Native.load_plugin_libraries(directory) end)
  end

  @doc """
  The signed-distance-field plugin a geom carries — `mjc_getSDF`; `nil` when it
  carries none.

  A geom whose collision is a plugin's signed distance field names a plugin
  instance in the model; the answer is that instance's plugin, the map
  `plugin/1` answers. Every geom of a model with no plugins answers `nil` — and
  is answered here rather than asked about, because MuJoCo's own call reads its
  plugin table at the instance the geom holds without checking it first.
  """
  @spec sdf_plugin(model(), non_neg_integer()) :: map() | nil
  def sdf_plugin(model, geom) when is_integer(geom) do
    guarded(fn -> Native.sdf_plugin(model, geom) end)
  end

  @doc """
  One of MuJoCo's four UI themes — `mjui_themeColor`; `ind` is 0 to 3 (anything
  else is the fourth).

  MuJoCo's own interactive window draws with these: a map of colours, each an
  `[r, g, b]` triple, `master` the background and `fontactive` the text. This
  package renders offscreen through `ExMujoco.Renderer` and has no window, so
  the map is the constants the theme is.
  """
  @spec ui_theme_color(0..3) :: map()
  def ui_theme_color(ind) when is_integer(ind) do
    guarded(fn -> Native.ui_theme_color(ind) end)
  end

  @doc """
  The spacing of one of MuJoCo's two UI themes — `mjui_themeSpacing`; `ind` is 0
  or 1 (anything else is the second).

  A map of widths and gaps in pixels: `total`, `scroll`, `label`, `section`,
  the two corner radii, the four gaps a row is laid out with, `linescroll` and
  `samples`.
  """
  @spec ui_theme_spacing(0 | 1) :: map()
  def ui_theme_spacing(ind) when is_integer(ind) do
    guarded(fn -> Native.ui_theme_spacing(ind) end)
  end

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

  # The slots a table of `count` entries fills, from the number MuJoCo starts
  # counting at: plugins at zero, resource providers at one.
  defp slots(_first, 0), do: []
  defp slots(first, count), do: first..(first + count - 1)

  @doc false
  # A struct a caller writes is the map a struct read is: keyed by the field
  # names MuJoCo's headers give, as atoms. A keyword list is the same map, and a
  # name that is not an atom is refused here rather than as a decode failure
  # inside the NIF. `ExMujoco.Spec` and `ExMujoco.Renderer` write structs the
  # same way.
  def field_map(changes) do
    Map.new(changes, fn
      {field, value} when is_atom(field) ->
        {field, value}

      {field, _value} ->
        raise ArgumentError,
              "the field names of a MuJoCo struct are atoms, not #{inspect(field)}"
    end)
  end

  # MuJoCo's own message, in this package's exception: see `ExMujoco.Error.wrap/1`.
  defp guarded(fun), do: Error.wrap(fun)
end
