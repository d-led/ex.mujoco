defmodule ExMujoco.Spec do
  @moduledoc """
  A model you build and edit in memory — MuJoCo's `mjSpec`.

      {:ok, spec} = ExMujoco.Spec.parse_string(xml)
      :ok = ExMujoco.Spec.set_option(spec, timestep: 0.001, gravity: [0.0, 0.0, -9.81])
      :ok = ExMujoco.Spec.set(spec, :geom, "floor", friction: [0.9, 0.005, 0.0001])
      {:ok, model} = ExMujoco.Spec.compile(spec)

  Where `ExMujoco.load_xml/1` compiles MJCF straight to a model, a spec stays
  editable: an element is added or changed by kind and name, its numeric fields
  are set, and `compile/1` makes a model of it. `recompile/3` compiles into the
  model and data already in hand, carrying the state across — the loop for
  changing a scene between episodes.

  An element is addressed by its kind (`:body`, `:geom`, `:joint`, … — the names
  `ExMujoco.Types.Obj` uses) and its name. A pointer into the spec's tree would
  dangle at the next delete or re-parent, and the names are what the caller
  already has.

  A field is numeric — a scalar, a fixed-size array of numbers (`pos`,
  `quat`, `size`, `friction`, `range`, gains, …) or a variable-length vector of
  them (a keyframe's `qpos`, a body's `userdata`, a flex's `node`) — or text:
  one string (`target`, `objname`, `material`, `childclass`, …), a list of
  strings (`vertbody`, `cubefiles`) or raw bytes (a texture's `data`, given as a
  binary). A nested struct is refused by name rather than guessed at.
  """

  alias ExMujoco.{Error, Loader, Native, Types}

  @typedoc "An `mjSpec`, owned by the caller's reference."
  @type t :: reference()

  @typedoc "An element kind: an atom `ExMujoco.Types.Obj` knows, or its number."
  @type kind :: atom() | integer()

  @type name :: String.t() | atom()

  @typedoc "Field name to a number, a list of numbers, or a string."
  @type changes :: Enumerable.t()

  # The element kinds a spec here has tables for; anything else is refused with
  # this list in the message rather than an `mju_type2Str` number.
  @kinds [
    :body,
    :frame,
    :joint,
    :geom,
    :site,
    :camera,
    :light,
    :flex,
    :mesh,
    :hfield,
    :skin,
    :texture,
    :material,
    :pair,
    :exclude,
    :equality,
    :tendon,
    :actuator,
    :sensor,
    :numeric,
    :text,
    :tuple,
    :key,
    :plugin
  ]

  @doc "An empty spec: nothing but the world body."
  @spec new() :: t()
  def new do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.spec_new() end)
  end

  @doc """
  Parses MJCF from a file into an editable spec.

  A `vfs` is looked in before the disk — the file itself, the files it
  `<include>`s, and the meshes, textures and includes the compile after it
  reads.
  """
  @spec parse_xml(Path.t(), ExMujoco.Vfs.t() | nil) :: {:ok, t()} | {:error, Error.t()}
  def parse_xml(path, vfs \\ nil) when is_binary(path) do
    Loader.ensure_compatible!()
    {:ok, Error.wrap(fn -> Native.spec_parse_xml(path, vfs) end)}
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  Parses MJCF from a string into an editable spec.

  Includes and assets are resolved against the disk, or against `vfs` first
  when one is given — `compile/2` takes the same one.
  """
  @spec parse_string(String.t(), ExMujoco.Vfs.t() | nil) :: {:ok, t()} | {:error, Error.t()}
  def parse_string(xml, vfs \\ nil) when is_binary(xml) do
    Loader.ensure_compatible!()
    {:ok, Error.wrap(fn -> Native.spec_parse_string(xml, vfs) end)}
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  Compiles the spec into a model.

  The spec stays usable: a model is a snapshot, and a later compile makes
  another. An error is MuJoCo's own message for the spec — `mjs_getError` —
  returned as `{:error, %ExMujoco.Error{}}`.

  A `vfs` is where the compile looks for the assets the spec names — a mesh or
  a texture held in memory — before the disk:

      vfs = ExMujoco.Vfs.new()
      0 = ExMujoco.Api.mj_addBufferVFS(vfs, "arm.stl", stl, byte_size(stl))
      {:ok, spec} = ExMujoco.Spec.parse_string(mjcf)
      {:ok, model} = ExMujoco.Spec.compile(spec, vfs)
  """
  @spec compile(t(), ExMujoco.Vfs.t() | nil) :: {:ok, ExMujoco.model()} | {:error, Error.t()}
  def compile(spec, vfs \\ nil) do
    Loader.ensure_compatible!()
    {:ok, Error.wrap(fn -> Native.spec_compile(spec, vfs) end)}
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  Recompiles the spec into `model` and `data`, in place.

  MuJoCo saves the state, compiles the tree into a new model, makes the data for
  it and restores the state. The model and data references stay the ones the
  caller holds — their contents are replaced — so a recompile is the loop for
  changing a scene between episodes.

  On an error the references are dead: MuJoCo frees the model and data it was
  given whether it succeeds or fails, so a failed call leaves them empty. The
  spec is still there, and `compile/1` makes a fresh pair from it. Other `Data`
  blocks of the same model are not tracked here and must be made again.

  A `vfs` is where the compile looks for the assets the spec names, as
  `compile/2`'s is.
  """
  @spec recompile(t(), ExMujoco.model(), ExMujoco.data(), ExMujoco.Vfs.t() | nil) ::
          :ok | {:error, Error.t()}
  def recompile(spec, model, data, vfs \\ nil) do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.spec_recompile(spec, model, data, vfs) end)
  rescue
    error in Error -> {:error, error}
  end

  @doc """
  Sets fields of the element of `kind` named `name`.

  ```elixir
  ExMujoco.Spec.set(spec, :geom, "left_foot", friction: [0.9, 0.005, 0.0001])
  ExMujoco.Spec.set(spec, :body, "pelvis", mass: 3.2)
  ```

  A scalar field takes a number, a fixed-size array a list of that many
  numbers, a vector field a list of any length, a string field a string, a
  string vector a list of strings, and a field of raw bytes (a texture's
  `data`) a binary. A field that is neither numeric nor text, a wrong length, or
  a name the spec has no element for raises `ArgumentError` naming it.
  """
  @spec set(t(), kind(), name(), changes()) :: :ok
  def set(spec, kind, name, changes) do
    apply_changes(spec, object_type!(kind), element_name!(name), changes)
  end

  @doc """
  Reads one numeric field of the element of `kind` named `name`.

  A scalar answers a number, an array or a numeric vector a list of numbers.
  A string field is read with `get_string/4`; `get/4` refuses it by name. An
  integer or float vector — a mesh's `userface`, a skin's `face` — and a list of
  strings have no getter in MuJoCo, and both are refused as such.
  """
  @spec get(t(), kind(), name(), atom() | String.t()) :: number() | [number()]
  def get(spec, kind, name, field) do
    Loader.ensure_compatible!()
    type = object_type!(kind)
    name = element_name!(name)
    field = field_name!(field)

    values = Error.wrap(fn -> Native.spec_get(spec, type, name, field) end)
    single_or_list(values)
  end

  @doc "Reads one string field of the element of `kind` named `name`."
  @spec get_string(t(), kind(), name(), atom() | String.t()) :: String.t()
  def get_string(spec, kind, name, field) do
    Loader.ensure_compatible!()
    type = object_type!(kind)
    name = element_name!(name)
    field = field_name!(field)

    Error.wrap(fn -> Native.spec_get_string(spec, type, name, field) end)
  end

  @doc """
  Adds one element of `kind`, named `name`, and sets its fields.

  An element that hangs off a body — body, geom, joint, site, camera, light,
  frame — is added to the body `parent` names (`"world"` for the root); every
  other kind hangs off the spec and ignores `parent`.

      :ok = ExMujoco.Spec.add(spec, :geom, "pelvis", "payload",
              type: ExMujoco.Types.Geom.sphere(),
              size: [0.05, 0.05, 0.05],
              mass: 1.0)
  """
  @spec add(t(), kind(), name() | nil, name(), changes()) :: :ok
  def add(spec, kind, parent, name, changes \\ []) do
    Loader.ensure_compatible!()
    type = object_type!(kind)
    parent = if parent == nil, do: "", else: element_name!(parent)
    name = element_name!(name)

    Error.wrap(fn ->
      Native.spec_add(spec, type, parent, name)
      apply_changes(spec, type, name, changes)
    end)
  end

  @doc "Removes the element of `kind` named `name` from the spec."
  @spec delete(t(), kind(), name()) :: :ok
  def delete(spec, kind, name) do
    Loader.ensure_compatible!()
    type = object_type!(kind)
    name = element_name!(name)

    Error.wrap(fn -> Native.spec_delete(spec, type, name) end)
  end

  @doc """
  A spec attached into this one, by name — `mjs_findSpec`.

  An attached spec is the parent's: the handle borrows it, keeps the parent
  alive and frees nothing. `nil` when the name is not one attached here.

      child = ExMujoco.Spec.find_spec(spec, "arm_subtree")
  """
  @spec find_spec(t(), name()) :: t() | nil
  def find_spec(spec, name) do
    Loader.ensure_compatible!()
    name = element_name!(name)

    Error.wrap(fn -> Native.spec_find_spec(spec, name) end)
  end

  @doc """
  How long the last compile of the spec took, per stage — `mjs_getTimer`.

  A `ExMujoco.Tensor` of float64 seconds, one per `ExMujoco.Types.CTimer`:
  `total`, `assets`, and the asset sub-timers (`texture`, the mesh stages).
  MuJoCo resets them at every compile; a spec that has not been compiled yet
  answers zeroes.
  """
  @spec timers(t()) :: ExMujoco.Tensor.t()
  def timers(spec) do
    Loader.ensure_compatible!()
    bytes = Error.wrap(fn -> Native.spec_timer(spec) end)

    ExMujoco.Tensor.new(:f64, {div(byte_size(bytes), 8)}, bytes)
  end

  @doc """
  The settings this spec is compiled with — `mjs_getCompiler`.

  A map of `mjsCompiler`'s fields: `degree` (`1` when the angles the spec spells
  are degrees — the MJCF default — and `0` for radians, which is `<compiler
  angle="radian"/>`), `eulerseq` (the three axes an Euler orientation turns
  about), `autolimits`, the directories `meshdir` and `texturedir`, the
  inertia bounds `boundmass`, `boundinertia`, `settotalmass`, `balanceinertia`,
  `fitaabb`, `inertiafromgeom` and `inertiagrouprange`, the parser's
  `discardvisual`, `fusestatic`, `saveinertial`, `alignfree`, `conflict`,
  `usethread`, the `LRopt` a length range is computed with, and `authored` —
  the bitmask of the fields the MJCF set itself.

  `degree` is not only something to read: the spec holds the numbers a field was
  set with, and the compiler converts the angles of a joint or an orientation by
  this flag. `ExMujoco.Spec.resolve_orientation/3` takes the same flag.
  """
  @spec compiler(t()) :: map()
  def compiler(spec) do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.spec_compiler(spec) end)
  end

  @doc """
  An orientation with nothing set — `mjs_defaultOrientation`.

  A map of `mjsOrientation`'s fields: `type` (`ExMujoco.Types.Orientation`),
  which of the four alternative specifiers counts, and `axisangle` (4 numbers),
  `xyaxes` (6), `zaxis` (3) and `euler` (3). `resolve_orientation/3` takes a map
  of the fields it sets and these for the rest.
  """
  @spec default_orientation() :: map()
  def default_orientation do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.default_orientation() end)
  end

  @doc """
  The quaternion an orientation MJCF's `alt` attributes spell stands for —
  `mjs_resolveOrientation`.

  `orientation` names the fields it sets, from `default_orientation/0`; `degree`
  says whether the angles are in degrees, and `sequence` is the three axes an
  Euler orientation turns about — lower case for axes that move with the body,
  upper case for fixed ones, as MJCF's `eulerseq` is. A quarter turn about x is

      ExMujoco.Spec.resolve_orientation(
        %{type: ExMujoco.Types.Orientation.euler(), euler: [90.0, 0.0, 0.0]},
        true
      )
      # {:ok, [0.7071…, 0.7071…, 0.0, 0.0]}

  Answers `{:ok, [w, x, y, z]}` — the quaternion a frame's `quat` field takes —
  or `{:error, message}` with MuJoCo's own sentence when it cannot be resolved:
  an axis of no length, or a sequence that is not x, y and z in either case.

  An orientation of type `quat`, the type `default_orientation/0` gives, names
  no alternative for MuJoCo to resolve and answers the identity quaternion.
  """
  @spec resolve_orientation(map() | Enumerable.t(), boolean(), String.t()) ::
          {:ok, [float()]} | {:error, String.t()}
  def resolve_orientation(orientation, degree \\ false, sequence \\ "xyz") do
    Loader.ensure_compatible!()
    fields = ExMujoco.field_map(orientation)
    degree = if degree, do: 1, else: 0

    Error.wrap(fn -> Native.resolve_orientation(fields, degree, sequence) end)
  end

  @doc """
  Sets fields of the spec's physics options — the `mjOption` struct.

  ```elixir
  ExMujoco.Spec.set_option(spec, timestep: 0.001, gravity: [0.0, 0.0, -9.81])
  ```

  The field names are MuJoCo's: `timestep`, `gravity`, `integrator`, `cone`,
  `solver`, `iterations`, `tolerance`, …
  """
  @spec set_option(t(), changes()) :: :ok
  def set_option(spec, changes) do
    Loader.ensure_compatible!()

    Error.wrap(fn ->
      Enum.each(changes, &set_option_change(spec, &1))
      :ok
    end)
  end

  @doc "Reads one field of the spec's physics options — the `mjOption` struct."
  @spec get_option(t(), atom() | String.t()) :: number() | [number()]
  def get_option(spec, field) do
    Loader.ensure_compatible!()
    field = field_name!(field)

    values = Error.wrap(fn -> Native.spec_option_get(spec, field) end)
    single_or_list(values)
  end

  # ------------------------------------------------------------------ changes

  defp apply_changes(spec, type, name, changes) do
    Loader.ensure_compatible!()

    Error.wrap(fn ->
      Enum.each(changes, &set_change(spec, type, name, &1))
      :ok
    end)
  end

  defp set_change(spec, type, name, {field, value}) do
    field = field_name!(field)

    cond do
      is_number(value) ->
        Native.spec_set_number(spec, type, name, field, value * 1.0)

      is_list(value) and Enum.all?(value, &is_binary/1) ->
        Native.spec_set_strings(spec, type, name, field, value)

      is_list(value) ->
        Native.spec_set_numbers(spec, type, name, field, floats!(value, field))

      is_binary(value) ->
        Native.spec_set_string(spec, type, name, field, value)

      true ->
        raise ArgumentError,
              "field #{field} takes a number, a list of numbers, a list of strings or a string, got: #{inspect(value)}"
    end
  end

  defp set_option_change(spec, {field, value}) do
    field = field_name!(field)

    cond do
      is_number(value) ->
        Native.spec_option_set_number(spec, field, value * 1.0)

      is_list(value) ->
        Native.spec_option_set_numbers(spec, field, floats!(value, field))

      true ->
        raise ArgumentError,
              "field #{field} takes a number or a list of numbers, got: #{inspect(value)}"
    end
  end

  defp floats!(values, field) do
    Enum.map(values, fn
      value when is_number(value) -> value * 1.0
      other -> raise ArgumentError, "field #{field} takes numbers, got: #{inspect(other)}"
    end)
  end

  # ------------------------------------------------------------------ names

  defp object_type!(kind) when kind in @kinds, do: Types.Obj.to_integer(kind)
  defp object_type!(kind) when is_integer(kind), do: kind

  defp object_type!(kind) do
    known = Enum.map_join(@kinds, ", ", &inspect/1)
    raise ArgumentError, "unknown element kind #{inspect(kind)}; one of: #{known}"
  end

  defp element_name!(name) when is_binary(name), do: name
  defp element_name!(name) when is_atom(name), do: Atom.to_string(name)

  defp element_name!(name) do
    raise ArgumentError, "an element name is a string or an atom, got: #{inspect(name)}"
  end

  defp field_name!(field) when is_atom(field), do: Atom.to_string(field)
  defp field_name!(field) when is_binary(field), do: field

  defp field_name!(field) do
    raise ArgumentError, "a field name is an atom or a string, got: #{inspect(field)}"
  end

  defp single_or_list([value]), do: value
  defp single_or_list(values), do: values
end
