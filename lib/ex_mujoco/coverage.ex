defmodule ExMujoco.Coverage do
  @moduledoc """
  What of MuJoCo a caller can reach through this package.

  `docs/coverage.md` answers "is this C function bound to a name?". That is not
  the same question as "can a caller do the thing", and three judgements sit
  between the two:

    * **a function** is reachable when its name is bound *and* the signature is
      one a NIF can carry — clang's parameter types, desugared, decide the rest:
      a callback typedef, a struct passed by value, a writable buffer whose
      length nothing states;
    * **a field** is reachable when a getter exists, and writable when it is a
      `mjtState` element that `put_state/3` writes — a compiled `mjModel` has no
      writable field at all;
    * **a struct** other than `mjModel` and `mjData` has no getter of its own; it
      counts as reachable when a bound C function's signature names it, or when
      a `mjModel` or `mjData` member of that type has a getter — those cross as
      a map of the struct's fields.

  Every rule is a heuristic over two lists — what clang says the headers declare,
  and what the compiled package exports — and the report names the rule beside
  the number, so a reader can disagree with one without distrusting the rest.
  """

  alias ExMujoco.Coverage.Clang
  alias ExMujoco.Gen.Template
  alias ExMujoco.Types.State

  @numeric ~w(mjtNum double float)
  @integer_returns ~w(int mjtSize size_t uintptr_t mjtBool mjtByte)

  @scalars ~w(char mjtByte mjtBool mjtNum double float int mjtSize size_t uintptr_t
              unsigned char long)

  # `mjtState` names the element; the `mjData` member it writes is not always
  # the same word: the warmstart is `qacc_warmstart`, the plugin's is `plugin_state`.
  @state_members %{"warmstart" => "qacc_warmstart", "plugin" => "plugin_state"}

  @blocked_reasons [
    variadic: "it is variadic, and a NIF has a fixed arity",
    return: "its return type is not one a NIF can answer",
    callback: "it takes a callback",
    by_value_struct: "it takes a struct by value",
    writable_buffer: "it writes into a buffer whose length nothing states",
    opaque: "it takes a pointer a NIF cannot pass"
  ]

  @type surface :: %{
          functions: MapSet.t(String.t()),
          hand_written: MapSet.t(String.t()),
          fields: %{String.t() => MapSet.t(String.t())},
          state_elements: [String.t()],
          state_writer?: boolean(),
          enums: MapSet.t(module()),
          renderer?: boolean(),
          spec_edit?: boolean()
        }

  @doc """
  The wrapper's public surface, read from the compiled modules and the overrides.

  A field is counted as reachable only when the getter actually exists in
  `ExMujoco.Model` or `ExMujoco.Data`; a function only when `ExMujoco.Api`
  exports it or `c_src/overrides.json` says a hand-written NIF translates it.
  """
  @spec surface(Path.t()) :: surface()
  def surface(project_dir \\ File.cwd!()) do
    manifest = manifest!(project_dir)

    %{
      functions: exported(ExMujoco.Api),
      hand_written:
        manifest.hand_written |> Enum.map(& &1.c) |> Enum.reject(&is_nil/1) |> MapSet.new(),
      fields: %{
        "mjModel" => exported(ExMujoco.Model),
        "mjData" => exported(ExMujoco.Data)
      },
      state_elements: state_elements(),
      state_writer?: exported?(ExMujoco, :put_state, 3),
      enums: types_modules(),
      renderer?: exported?(ExMujoco.Renderer, :read, 4),
      spec_edit?: exported?(ExMujoco.Spec, :set, 4)
    }
  end

  @doc """
  Judges `declarations` — what the headers say — against the wrapper's surface.
  """
  @spec judge(Clang.declarations(), surface()) :: map()
  def judge(declarations, surface) do
    functions = judge_functions(declarations.functions, surface)
    fields = judge_fields(declarations.structs, surface)
    structs = judge_structs(declarations, functions, surface)
    enums = judge_enums(declarations.enums, surface)

    facts = %{
      functions: functions,
      fields: fields,
      structs: structs,
      mjs: mjs_facts(declarations.functions, functions),
      renderer: surface.renderer?,
      spec_edit: surface.spec_edit?
    }

    %{
      functions: functions,
      fields: fields,
      structs: structs,
      enums: enums,
      capabilities: capabilities(facts)
    }
  end

  @doc """
  Where clang and the metadata the bindings are generated from disagree.

  Two questions: whether the two see the same declarations — `missing` is a
  function clang sees and `c_src/api.json` does not, which is a scan not run
  since the headers moved — and whether the generator's expressibility rule
  over the metadata classifies a function the same way clang's types do. A
  function that is bound either way is left out of the second comparison — a
  hand-written NIF is how a signature no rule can bind gets covered.
  """
  @spec cross_check(Clang.declarations(), map(), list()) :: map()
  def cross_check(declarations, report, functions) do
    clang_names = MapSet.new(declarations.functions, & &1.name)
    scanned_names = MapSet.new(functions, & &1.name)
    parsed = Map.new(functions, &{&1.name, &1})

    unbound = report.functions.bindable ++ Map.keys(report.functions.blocked)

    disagreements =
      for name <- unbound,
          parsed_function = parsed[name],
          parsed_function != nil,
          clang = clang_side(access_of(report.functions, name)),
          Template.expressible?(parsed_function) != (clang == :bindable) do
        %{
          name: name,
          generator: Template.expressible?(parsed_function),
          clang: clang
        }
      end
      |> Enum.sort_by(& &1.name)

    %{
      missing: MapSet.difference(clang_names, scanned_names) |> Enum.sort(),
      extra: MapSet.difference(scanned_names, clang_names) |> Enum.sort(),
      disagreements: disagreements
    }
  end

  @doc """
  The report as Markdown.
  """
  @spec to_markdown(map(), keyword()) :: String.t()
  def to_markdown(report, opts \\ []) do
    [
      "# What a caller can reach",
      intro(),
      functions_section(report.functions),
      fields_section(report.fields),
      structs_section(report.structs),
      enums_section(report.enums),
      capabilities_section(report.capabilities),
      cross_check_section(Keyword.get(opts, :cross_check))
    ]
    |> Enum.reject(&is_nil/1)
    |> Enum.join("\n\n")
    |> Kernel.<>("\n")
  end

  # ------------------------------------------------------------------ functions

  defp judge_functions(declarations, surface) do
    classified = Enum.map(declarations, &{&1.name, classify(&1, surface)})

    names = fn access ->
      classified
      |> Enum.filter(fn {_name, verdict} -> verdict == access end)
      |> Enum.map(&elem(&1, 0))
      |> Enum.sort()
    end

    blocked = for {name, {:blocked, reason}} <- classified, into: %{}, do: {name, reason}

    %{
      total: length(declarations),
      generated: names.(:generated),
      by_hand: names.(:by_hand),
      bindable: names.(:bindable),
      blocked: blocked,
      blocked_counts: blocked |> Map.values() |> Enum.frequencies()
    }
  end

  defp classify(%{name: name} = declaration, surface) do
    cond do
      MapSet.member?(surface.functions, name) -> :generated
      MapSet.member?(surface.hand_written, name) -> :by_hand
      true -> unbound_access(declaration)
    end
  end

  defp unbound_access(%{variadic: true}), do: {:blocked, :variadic}

  defp unbound_access(%{returns: returns, parameters: parameters}) do
    if return_kind(returns) == :unsupported do
      {:blocked, :return}
    else
      kind = Enum.find_value(parameters, &blocking_kind(parameter_kind(&1)))
      if kind, do: {:blocked, kind}, else: :bindable
    end
  end

  defp blocking_kind(kind) when kind in [:callback, :by_value_struct, :writable_buffer, :opaque],
    do: kind

  defp blocking_kind(_kind), do: nil

  # What a NIF can carry for one parameter, decided from clang's type alone.
  defp parameter_kind(%{spelling: spelling, desugared: desugared} = type) do
    cond do
      callback?(desugared) -> :callback
      pointer?(spelling) -> pointer_kind(type)
      by_value_struct?(desugared) -> :by_value_struct
      base(spelling) in @numeric -> :float
      true -> :integer
    end
  end

  defp callback?(desugared), do: String.contains?(desugared, "(*")

  defp pointer?(spelling), do: String.contains?(spelling, "*")

  defp by_value_struct?(desugared),
    do: String.starts_with?(desugared, "struct ") or String.starts_with?(desugared, "union ")

  defp pointer_kind(%{spelling: spelling}) do
    name = base(spelling)
    const? = const?(spelling)
    stars = spelling |> String.graphemes() |> Enum.count(&(&1 == "*"))

    cond do
      stars > 1 -> :opaque
      name in ["mjModel", "mjData"] -> :resource
      name == "char" and const? -> :string
      name in @scalars and const? -> :buffer
      name in @scalars -> :writable_buffer
      true -> :opaque
    end
  end

  defp return_kind(%{spelling: spelling}) do
    cond do
      void_return?(spelling) -> :ok
      const_string_return?(spelling) -> :ok
      scalar_return?(spelling) -> :ok
      true -> :unsupported
    end
  end

  defp void_return?(spelling), do: base(spelling) == "void" and not pointer?(spelling)

  defp const_string_return?(spelling),
    do: base(spelling) == "char" and pointer?(spelling) and const?(spelling)

  defp scalar_return?(spelling),
    do: not pointer?(spelling) and base(spelling) in (@numeric ++ @integer_returns)

  defp const?(spelling), do: String.match?(spelling, ~r/\bconst\b/u)

  defp base(type) do
    type
    |> String.replace(~r/\b(const|struct|union|enum|volatile|restrict)\b/u, " ")
    |> String.replace("*", " ")
    |> String.replace(~r/\[[^\]]*\]/u, " ")
    |> String.replace(~r/\s+/u, " ")
    |> String.trim()
  end

  defp access_of(functions, name) do
    cond do
      name in functions.generated -> :generated
      name in functions.by_hand -> :by_hand
      Map.has_key?(functions.blocked, name) -> {:blocked, functions.blocked[name]}
      true -> :bindable
    end
  end

  # ------------------------------------------------------------------ fields

  defp judge_fields(structs, surface) do
    %{
      "mjModel" => fields_report(structs["mjModel"] || [], "mjModel", surface),
      "mjData" => fields_report(structs["mjData"] || [], "mjData", surface)
    }
  end

  defp fields_report(members, struct, surface) do
    exposed = Map.get(surface.fields, struct, MapSet.new())

    {readable, unreadable} =
      Enum.split_with(members, &MapSet.member?(exposed, elixir_name(&1.name)))

    {addresses, values} = Enum.split_with(unreadable, &address_only?/1)

    writable =
      if struct == "mjData" and surface.state_writer? do
        writable_members(members, surface.state_elements)
      else
        %{}
      end

    %{
      total: length(members),
      readable: names(readable),
      unreadable: names(values),
      # The struct is part of the name: `buffer` is a field of both.
      addresses: addresses |> Enum.map(&"#{struct}.#{&1.name}") |> Enum.sort(),
      writable: writable,
      unwritten_elements: Enum.sort(surface.state_elements -- Map.values(writable))
    }
  end

  # A field whose type is a bare address — `void*`, `uintptr_t*` — is where MuJoCo
  # keeps its own memory: the model's buffer, the data's arena and buffer, the
  # pointers a plugin holds. There is nothing in one of those to read.
  defp address_only?(%{type: %{spelling: spelling}}) do
    String.match?(String.replace(spelling, " ", ""), ~r/^(void|uintptr_t)\*+$/u)
  end

  defp address_only?(_member), do: false

  defp names(members), do: members |> Enum.map(& &1.name) |> Enum.sort()

  # The fields a `mjtState` element writes: the member of the same name when
  # there is one, the named member when the words differ, otherwise the single
  # member that starts or ends with the element's name.
  defp writable_members(members, state_elements) do
    names = MapSet.new(members, & &1.name)

    for element <- state_elements,
        member = state_member(element, names),
        member != nil,
        into: %{} do
      {member, element}
    end
  end

  defp state_member(element, names) do
    candidates =
      [element, Map.get(@state_members, element)] ++
        Enum.filter(names, &named_after?(&1, element))

    Enum.find(candidates, &(&1 != nil and MapSet.member?(names, &1)))
  end

  defp named_after?(field, element),
    do: String.starts_with?(field, element <> "_") or String.ends_with?(field, "_" <> element)

  # Elixir cannot name a function with a capital letter, so a C member that
  # starts with one (`mjData.M`, `mjModel.B_rownnz`) is downcased at the front.
  defp elixir_name(<<first::utf8, rest::binary>>), do: String.downcase(<<first::utf8>>) <> rest

  # ------------------------------------------------------------------ structs

  defp judge_structs(declarations, functions, surface) do
    bound = MapSet.new(functions.generated ++ functions.by_hand)

    bound_declarations =
      Enum.filter(declarations.functions, &MapSet.member?(bound, &1.name))

    patterns =
      Map.new(declarations.structs, fn {name, _fields} ->
        {name, ~r/\b#{Regex.escape(name)}\b/u}
      end)

    read_as_map = structs_read_as_maps(declarations.structs, surface)

    declarations.structs
    |> Map.drop(["mjModel", "mjData"])
    |> Map.new(fn {name, fields} ->
      named_by =
        bound_declarations
        |> Enum.filter(&mentions?(&1, patterns[name]))
        |> Enum.map(& &1.name)
        |> Enum.sort()

      {name,
       %{
         fields: length(fields),
         named_by: named_by,
         read_as_map: Map.get(read_as_map, name, [])
       }}
    end)
  end

  # A struct a `mjModel` or `mjData` member holds whose getter the package
  # exports crosses as a map of its fields — `Model.stat/1` answers an
  # `mjStatistic` — which is a way to read the struct even when no bound C
  # function names it.
  defp structs_read_as_maps(structs, surface) do
    for owner <- ["mjModel", "mjData"],
        member <- Map.get(structs, owner, []),
        MapSet.member?(Map.get(surface.fields, owner, MapSet.new()), elixir_name(member.name)) do
      {type_name(member.type), "#{owner}.#{elixir_name(member.name)}"}
    end
    |> Enum.group_by(&elem(&1, 0), &elem(&1, 1))
  end

  # A member's type without the spaces and stars: `mjContact *` is `mjContact`.
  defp type_name(%{spelling: spelling}), do: String.replace(spelling, ~r/[\s*]/u, "")

  defp mentions?(declaration, pattern) do
    String.match?(declaration.returns.spelling, pattern) or
      Enum.any?(declaration.parameters, &String.match?(&1.spelling, pattern))
  end

  # ------------------------------------------------------------------ enums

  defp judge_enums(enums, surface) do
    missing =
      for enum <- enums,
          not MapSet.member?(surface.enums, enum_module(enum.name)),
          do: enum.name

    %{total: length(enums), missing: missing}
  end

  defp enum_module(name) do
    Module.concat(ExMujoco.Types, name |> String.replace_prefix("mjt", "") |> Macro.camelize())
  end

  # ------------------------------------------------------------------ capabilities

  defp capabilities(facts) do
    %{
      functions: functions,
      fields: fields,
      structs: structs,
      mjs: mjs,
      renderer: renderer?,
      spec_edit: spec_edit?
    } = facts

    bound = MapSet.new(functions.generated ++ functions.by_hand)
    model = fields["mjModel"]
    data = fields["mjData"]

    [
      simulate(bound),
      state_io(bound),
      seed_state(data),
      actuator_command(model, data),
      actuator_length_range(bound),
      external_force(data),
      sensors(model, data),
      contacts(bound, data),
      contact_by_hand(bound),
      options(structs, model),
      in_memory_edit(bound, mjs, model, spec_edit?),
      spec_compiler(bound),
      orientation_resolving(bound),
      body_replaced_by_frame(bound),
      log_config(bound),
      plugins_registered(bound),
      sdf_plugin_of_geom(bound),
      plugin_libraries_loaded(bound),
      vary_by_xml(bound),
      xml_dependencies(bound),
      mesh_from_memory(bound),
      image_from_bytes(spec_edit?),
      renderer_identity(bound),
      gl_camera(bound),
      viewport_lookup(bound),
      render(bound, renderer?),
      ui_themes(bound),
      field_access(model, data)
    ]
  end

  defp simulate(bound) do
    sim = ~w(mj_step mj_forward mj_resetData)
    load = ~w(mj_loadXML mj_parseXMLString)
    missing_sim = Enum.reject(sim, &bound?(bound, &1))
    load_bound? = Enum.any?(load, &bound?(bound, &1))

    if missing_sim == [] and load_bound? do
      capability(
        "load, step, forward and reset a model",
        :yes,
        "`ExMujoco.load_xml/1`, `load_string/1`, `step/1`, `forward/1`, `reset/1`"
      )
    else
      missing = if load_bound?, do: missing_sim, else: missing_sim ++ load
      capability("load, step, forward and reset a model", :no, "not bound: #{code(missing)}")
    end
  end

  defp state_io(bound) do
    name = "save and restore the integration state"

    if bound?(bound, "mj_getState") and bound?(bound, "mj_setState") do
      capability(
        name,
        :yes,
        "`ExMujoco.state/2` and `put_state/3`, over `mj_getState` and `mj_setState` — any combination of `mjtState` elements"
      )
    else
      capability(name, :no, "`mj_getState` or `mj_setState` is not bound")
    end
  end

  defp seed_state(data) do
    fields = ~w(qpos qvel time)
    writable = Enum.filter(fields, &Map.has_key?(data.writable, &1))

    cond do
      writable == fields ->
        capability(
          "seed qpos, qvel and time",
          :yes,
          "`put_state(data, ExMujoco.Types.State.qpos(), <native float64 binary>)` writes the `mjtState` elements"
        )

      writable == [] ->
        capability(
          "seed qpos, qvel and time",
          :no,
          "no `mjtState` element is writable through the wrapper"
        )

      true ->
        capability(
          "seed qpos, qvel and time",
          :partial,
          "writable: #{code(writable)}; not writable: #{code(fields -- writable)}"
        )
    end
  end

  defp actuator_command(model, data) do
    name = "drive actuators"

    if "nu" in model.readable and Map.has_key?(data.writable, "ctrl") do
      capability(
        name,
        :yes,
        "`ExMujoco.put_state(data, ExMujoco.Types.State.ctrl(), binary)` of native float64; `Model.nu/1` says how many controls this model has"
      )
    else
      capability(
        name,
        :no,
        "`ctrl` is not a writable `mjData` field (or `nu` is not readable): #{code(["ctrl", "nu"])}"
      )
    end
  end

  defp actuator_length_range(bound) do
    name = "compute an actuator's length range"

    if bound?(bound, "mj_setLengthRange") do
      capability(
        name,
        :yes,
        "`ExMujoco.set_length_range/3` over `mj_setLengthRange`, the options a map of " <>
          "`mjLROpt`'s fields as `ExMujoco.default_length_range_options/0` answers them"
      )
    else
      capability(
        name,
        :no,
        "`mj_setLengthRange` is not bound: the length range is whatever the MJCF asked for"
      )
    end
  end

  defp external_force(data) do
    name = "apply an external Cartesian force or torque"

    if Map.has_key?(data.writable, "xfrc_applied") do
      capability(
        name,
        :yes,
        "`put_state(data, ExMujoco.Types.State.xfrc_applied(), binary)` — six floats per body, force then torque, addressed by `Model.nbody/1`"
      )
    else
      capability(name, :no, "`xfrc_applied` is not writable through the wrapper")
    end
  end

  defp sensors(model, data) do
    name = "read sensor data"

    if "sensordata" in data.readable and "nsensordata" in model.readable do
      capability(
        name,
        :yes,
        "`ExMujoco.Data.sensordata/1` with `ExMujoco.Model.nsensordata/1`; a sensor with " <>
          "`nsample` keeps a history, and `ExMujoco.read_sensor/4` reads it at any time " <>
          "the buffer holds, interpolated"
      )
    else
      capability(name, :no, "`sensordata` or `nsensordata` is not exposed")
    end
  end

  defp contacts(bound, data) do
    name = "read contacts"

    cond do
      "contact" in data.readable ->
        capability(
          name,
          :yes,
          "`ExMujoco.Data.contact/1` — one map per contact, with `dist`, `pos`, `frame` (the " <>
            "normal is its first three entries), `friction`, `dim` and the `geom` ids; " <>
            "`ExMujoco.contact_force/2` is the six force numbers the solver found"
        )

      bound?(bound, "mj_contactForce") and "ncon" in data.readable ->
        capability(
          name,
          :partial,
          "`ExMujoco.Data.ncon/1` and `ExMujoco.contact_force/2` give the count and one contact's six force numbers, but `mjData.contact` — geometry, normal, friction — is not exposed"
        )

      true ->
        capability(
          name,
          :no,
          "`mjData.contact` is not exposed and `mj_contactForce` is not bound"
        )
    end
  end

  defp contact_by_hand(bound) do
    name = "add a contact by hand"

    if bound?(bound, "mj_addContact") do
      capability(
        name,
        :yes,
        "`ExMujoco.add_contact/2` — the contact is a map of `mjContact`'s fields, the shape " <>
          "`ExMujoco.Data.contact/1` answers; `:contact_full` is the arena having no room"
      )
    else
      capability(
        name,
        :no,
        "`mj_addContact` is not bound: the contacts are the ones a step finds"
      )
    end
  end

  defp options(structs, model) do
    name = "read or set simulation options (timestep, gravity, integrator, solver)"
    option = structs["mjOption"] || %{fields: 0, named_by: []}

    cond do
      "opt" in model.readable ->
        capability(
          name,
          :yes,
          "`ExMujoco.Model.opt/1` reads the `mjOption` of a compiled model as a map of its " <>
            "fields; `ExMujoco.Spec.set_option/2` sets them on a spec, and `compile/1` or " <>
            "`recompile/3` carries them into the model"
        )

      option.named_by != [] ->
        capability(
          name,
          :partial,
          "`mjOption` is named by #{code(option.named_by)}; a write path is not part of that"
        )

      true ->
        capability(
          name,
          :no,
          "`mjOption` (#{option.fields} fields) is a member of `mjModel` by value: no getter exposes it and no bound function names it"
        )
    end
  end

  defp in_memory_edit(bound, mjs, model, spec_edit?) do
    name = "change a model parameter in memory (friction, mass, payload)"

    # What writes a field is a call over an element: `mjs_setDouble` on the
    # `mjsElement*` a `mjs_find*` answered, or a field of the element struct.
    # A NIF cannot make that pointer up, so `ExMujoco.Spec` does it its own way:
    # the field tables built from `mjspecmacro.h`, addressed by kind and name.
    cond do
      bound?(bound, "mjs_setDouble") ->
        capability(name, :yes, "`mjs_setDouble` over the `mjsElement*` a `mjs_find*` answers")

      spec_edit? ->
        capability(
          name,
          :yes,
          "`ExMujoco.Spec.set/4` — a field of an element found by kind and name, written through " <>
            "the table built from `mjspecmacro.h`: numbers, fixed arrays, variable-length vectors, " <>
            "strings and raw bytes; `ExMujoco.Spec.recompile/3` carries the change into the model " <>
            "and data in hand"
        )

      mjs.bound == [] ->
        capability(
          name,
          :no,
          "`mjModel` has #{map_size(model.writable)} writable fields and none of the #{mjs.total} `mjs_*` functions is bound"
        )

      true ->
        capability(
          name,
          :no,
          "a parameter is written by `mjs_setDouble` over an `mjsElement*` a NIF cannot make up; " <>
            "what is bound of the #{mjs.total} `mjs_*` functions is the spec's diagnostics: #{code(mjs.bound)}"
        )
    end
  end

  defp spec_compiler(bound) do
    name = "read what a spec is compiled with"

    if bound?(bound, "mjs_getCompiler") do
      capability(
        name,
        :yes,
        "`ExMujoco.Spec.compiler/1` — `mjsCompiler`'s fields as a map: `degree` (are its " <>
          "angles degrees or radians?), `eulerseq`, the mesh and texture directories, `LRopt`"
      )
    else
      capability(name, :no, "`mjs_getCompiler` is not bound")
    end
  end

  defp orientation_resolving(bound) do
    name = "resolve an MJCF orientation to a quaternion"

    if bound?(bound, "mjs_resolveOrientation") do
      capability(
        name,
        :yes,
        "`ExMujoco.Spec.resolve_orientation/3` — axis and angle, x and y axes, z axis or " <>
          "Euler angles, as MJCF's `alt` attributes spell them, into the quaternion a " <>
          "frame's `quat` field takes"
      )
    else
      capability(
        name,
        :no,
        "`mjs_resolveOrientation` is not bound: an orientation is the quaternion a spec field " <>
          "holds, or the MJCF that names one"
      )
    end
  end

  defp body_replaced_by_frame(bound) do
    name = "replace a body by a frame"

    if bound?(bound, "mjs_bodyToFrame") do
      capability(
        name,
        :yes,
        "`ExMujoco.Element.to_frame/1` — the body detaches and a frame takes its place in the " <>
          "same parent: its children, geoms and joints move with it"
      )
    else
      capability(name, :no, "`mjs_bodyToFrame` is not bound")
    end
  end

  defp log_config(bound) do
    name = "configure MuJoCo's own log handler"

    if bound?(bound, "mju_getLogConfig") and bound?(bound, "mju_setLogConfig") do
      capability(
        name,
        :yes,
        "`ExMujoco.log_config/0` and `set_log_config/1` — a map of `mjLogConfig`'s fields: " <>
          "console, file, path and topics"
      )
    else
      capability(name, :no, "`mju_getLogConfig` or `mju_setLogConfig` is not bound")
    end
  end

  defp plugins_registered(bound) do
    name = "find out which plugins are registered"

    if bound?(bound, "mjp_getPlugin") and bound?(bound, "mjp_getPluginAtSlot") do
      capability(
        name,
        :yes,
        "`ExMujoco.plugins/0` and `plugin/1` answer the readable half of a plugin — name, " <>
          "slot, attributes and flags — as a map; `resource_providers/0` and `encoder/2` " <>
          "do the same for the other two tables a plugin fills"
      )
    else
      capability(name, :no, "`mjp_getPlugin` or `mjp_getPluginAtSlot` is not bound")
    end
  end

  defp sdf_plugin_of_geom(bound) do
    name = "the signed-distance-field plugin a geom carries"

    if bound?(bound, "mjc_getSDF") do
      capability(
        name,
        :yes,
        "`ExMujoco.sdf_plugin/2` — the plugin a geom's collision is, as `plugin/1` answers it; " <>
          "`nil` for a geom whose collision MuJoCo computes itself"
      )
    else
      capability(name, :no, "`mjc_getSDF` is not bound")
    end
  end

  defp plugin_libraries_loaded(bound) do
    name = "load plugin libraries from a directory"

    if bound?(bound, "mj_loadAllPluginLibraries") do
      capability(
        name,
        :yes,
        "`ExMujoco.load_plugin_libraries/1` over `mj_loadAllPluginLibraries`, answering " <>
          "the slot and the count each library of the directory registered"
      )
    else
      capability(name, :no, "`mj_loadAllPluginLibraries` is not bound")
    end
  end

  defp renderer_identity(bound) do
    name = "know which renderer and backend draw"

    if bound?(bound, "mjr_getRendererInfo") do
      capability(
        name,
        :yes,
        "`ExMujoco.Renderer.info/0` — the renderer's family and its backend once a context " <>
          "exists, as `mjr_getRendererInfo` answers"
      )
    else
      capability(name, :no, "`mjr_getRendererInfo` is not bound")
    end
  end

  defp gl_camera(bound) do
    name = "the camera a renderer draws through"

    if bound?(bound, "mjv_camera2GLCamera") do
      capability(
        name,
        :yes,
        "`ExMujoco.Renderer.gl_camera/3` — the eye, its axes and the frustum of an " <>
          "`mjvCamera`, as a map; `ExMujoco.Renderer.average_camera/2` is the camera between two"
      )
    else
      capability(name, :no, "`mjv_camera2GLCamera` is not bound")
    end
  end

  defp mesh_from_memory(bound) do
    name = "a mesh built in memory"

    builtin =
      "a built-in shape: `ExMujoco.Api.mjs_makeMesh/4` fills the `mjsMesh` an `mjs_addMesh` " <>
        "answered with a `mjtMeshBuiltin` — sphere, hemisphere, cone, supersphere, supertorus"

    cond do
      bound?(bound, "mjs_makeMesh") and bound?(bound, "mj_compile") ->
        capability(
          name,
          :yes,
          builtin <>
            "; any mesh from its own bytes: an `ExMujoco.Vfs` holds the file, and " <>
            "`ExMujoco.Spec.compile/2` — or `ExMujoco.load_string/2` — compiles the MJCF that names it"
        )

      bound?(bound, "mjs_makeMesh") ->
        capability(
          name,
          :partial,
          builtin <>
            ", and nothing compiles a mesh file held in memory: `mj_compile` is not bound with a VFS"
        )

      true ->
        capability(name, :no, "`mjs_makeMesh` is not bound")
    end
  end

  defp image_from_bytes(spec_edit?) do
    name = "an image from raw bytes in memory"

    if spec_edit? do
      capability(
        name,
        :yes,
        "`ExMujoco.Spec.set(spec, :texture, name, data: <<bytes>>)` with `width`, `height` and " <>
          "`nchannel`: the `mjByteVec` field `data` is copied with `mjs_setBuffer` and MuJoCo " <>
          "compiles the texture from it"
      )
    else
      capability(name, :no, "no route to a texture's `data` field")
    end
  end

  defp vary_by_xml(bound) do
    name = "vary a model parameter by recompiling MJCF"

    if bound?(bound, "mj_parseXMLString") or bound?(bound, "mj_loadXML") do
      capability(
        name,
        :yes,
        "`ExMujoco.load_string/1` (or `load_xml/1`) compiles an edited MJCF into a new model"
      )
    else
      capability(name, :no, "`mj_parseXMLString` and `mj_loadXML` are not bound")
    end
  end

  defp viewport_lookup(bound) do
    name = "which viewport a point falls in"

    if bound?(bound, "mjr_findRect") do
      capability(
        name,
        :yes,
        "`ExMujoco.Renderer.find_rect/3` — the index of the viewport a point is in, or -1; " <>
          "the viewports are the `{left, bottom, width, height}` tuples the render call takes"
      )
    else
      capability(name, :no, "`mjr_findRect` is not bound")
    end
  end

  defp xml_dependencies(bound) do
    name = "know which files a model needs"

    if bound?(bound, "mju_getXMLDependencies") do
      capability(
        name,
        :yes,
        "`ExMujoco.xml_dependencies/1` — the XML itself, what it includes or names as a " <>
          "`<model>`, and the meshes, textures and height fields its assets name, resolved " <>
          "against the model's directory: what to put in an `ExMujoco.Vfs` to load it from memory"
      )
    else
      capability(name, :no, "`mju_getXMLDependencies` is not bound")
    end
  end

  defp render(bound, renderer?) do
    name = "render offscreen pictures"

    if renderer? and bound?(bound, "mjr_render") do
      capability(name, :yes, "`ExMujoco.Renderer.read/4`, over `mjr_render`")
    else
      capability(name, :no, "no `ExMujoco.Renderer.read/4`, or `mjr_render` is not bound")
    end
  end

  defp ui_themes(bound) do
    name = "the colours of MuJoCo's own UI themes"

    if bound?(bound, "mjui_themeColor") and bound?(bound, "mjui_themeSpacing") do
      capability(
        name,
        :yes,
        "`ExMujoco.ui_theme_color/1` and `ui_theme_spacing/1` — the four colour themes and the " <>
          "two spacings MuJoCo's built-in window draws with, as maps of their fields; this " <>
          "package has no window, so they are the constants they are"
      )
    else
      capability(name, :no, "`mjui_themeColor` or `mjui_themeSpacing` is not bound")
    end
  end

  defp field_access(model, data) do
    name = "read the top-level fields of `mjModel` and `mjData`"
    addresses = model.addresses ++ data.addresses

    cond do
      model.unreadable == [] and data.unreadable == [] and addresses == [] ->
        capability(name, :yes, "every field has a getter")

      model.unreadable == [] and data.unreadable == [] ->
        capability(
          name,
          :yes,
          "every field that holds a value has a getter; the #{length(addresses)} that hold an " <>
            "address inside MuJoCo's own memory are not values — #{code(addresses)}"
        )

      true ->
        capability(
          name,
          :partial,
          "`mjModel` without a getter (#{length(model.unreadable)}): #{code(model.unreadable)}; " <>
            "`mjData` without one (#{length(data.unreadable)}): #{code(data.unreadable)}"
        )
    end
  end

  defp capability(name, verdict, how), do: %{name: name, verdict: verdict, how: how}

  defp bound?(bound, name), do: MapSet.member?(bound, name)

  defp mjs_facts(declarations, functions) do
    bound = MapSet.new(functions.generated ++ functions.by_hand)
    mjs = Enum.filter(declarations, &String.starts_with?(&1.name, "mjs_"))

    %{
      total: length(mjs),
      bound: mjs |> Enum.map(& &1.name) |> Enum.filter(&MapSet.member?(bound, &1)) |> Enum.sort()
    }
  end

  # ------------------------------------------------------------------ markdown

  defp intro do
    """
    Judged by `mix ex_mujoco.coverage` from clang's AST of MuJoCo's headers and
    the functions the compiled package exports. Numbers that rest on a rule say
    which rule; the rest are counted.
    """
  end

  defp functions_section(functions) do
    blocked_total = map_size(functions.blocked)

    """
    ## Functions

    | | |
    | --- | --- |
    #{count_row("declared by MuJoCo, as clang preprocesses them", functions.total)}
    #{count_row("bound through `ExMujoco.Api`, generated 1:1", length(functions.generated))}
    #{count_row("bound by hand, from `c_src/overrides.json`", length(functions.by_hand))}
    #{count_row("bindable as generated — the signature is one a NIF can carry", length(functions.bindable))}
    #{count_row("blocked by the signature", blocked_total)}

    ### Blocked, by what the signature asks for

    | | |
    | --- | --- |
    #{blocked_counts(functions.blocked_counts)}
    """
  end

  defp blocked_counts(counts) do
    Enum.map_join(@blocked_reasons, "\n", fn {reason, sentence} ->
      "| #{sentence} | #{Map.get(counts, reason, 0)} |"
    end)
  end

  defp fields_section(fields) do
    model = fields["mjModel"]
    data = fields["mjData"]

    """
    ## Fields

    A getter in `ExMujoco.Model` or `ExMujoco.Data` is what makes a field
    readable. The only writable fields are `mjData` members that a `mjtState`
    element names, written with `ExMujoco.put_state/3`; a compiled `mjModel` is
    read-only.

    | struct | fields | readable | writable |
    | --- | --- | --- | --- |
    | `mjModel` | #{model.total} | #{length(model.readable)} | #{map_size(model.writable)} |
    | `mjData` | #{data.total} | #{length(data.readable)} | #{map_size(data.writable)} |

    #{unreadable_paragraph("mjModel", model.unreadable)}
    #{unreadable_paragraph("mjData", data.unreadable)}

    #{addresses_paragraph(model.addresses ++ data.addresses)}

    #{writable_paragraph(data)}
    """
  end

  defp unreadable_paragraph(_struct, []), do: ""

  defp unreadable_paragraph(struct, unreadable) do
    "Not exposed on `#{struct}` (#{length(unreadable)}): #{code(unreadable)}"
  end

  defp addresses_paragraph([]), do: ""

  defp addresses_paragraph(addresses) do
    "Held as an address, not read (#{length(addresses)}): #{code(addresses)} — " <>
      "where MuJoCo keeps its own memory, which is nothing a caller reads"
  end

  defp writable_paragraph(data) do
    writable =
      data.writable
      |> Enum.sort_by(&elem(&1, 0))
      |> Enum.map(fn {field, element} -> "`#{field}` (`State.#{element}()`)" end)

    paragraph =
      if writable == [] do
        "No `mjData` field is writable through the wrapper."
      else
        "Writable `mjData` fields, by the `mjtState` element that writes them: #{Enum.join(writable, ", ")}."
      end

    case data.unwritten_elements do
      [] ->
        paragraph

      elements ->
        paragraph <> "\n\n`mjtState` elements with no matching field: #{code(elements)}."
    end
  end

  defp structs_section(structs) do
    {reachable, unreachable} =
      Enum.split_with(structs, fn {_name, s} -> s.named_by != [] or s.read_as_map != [] end)

    field_count = fn entries -> entries |> Enum.map(&elem(&1, 1).fields) |> Enum.sum() end

    reachable_rows =
      reachable
      |> Enum.sort_by(&elem(&1, 0))
      |> Enum.map_join("\n", fn {name, s} ->
        "| `#{name}` | #{s.fields} | #{code(s.named_by)} | #{code(s.read_as_map)} |"
      end)

    unreachable_rows =
      unreachable
      |> Enum.sort_by(&elem(&1, 0))
      |> Enum.map(fn {name, s} -> "`#{name}` (#{s.fields})" end)

    """
    ## Other structs

    MuJoCo declares #{map_size(structs)} structs besides `mjModel` and `mjData`,
    #{field_count.(Map.to_list(structs))} fields between them. No getter reads
    one of them directly; a struct counts as reachable here when a bound C
    function's signature names it — which overstates a hand-written NIF whose
    Elixir signature carries less than its C function does — or when an
    `mjModel` or `mjData` member of that type has a getter, which answers the
    struct as a map of its fields.

    ### Reachable

    | struct | fields | named by a C function | read as a map by the field getter |
    | --- | --- | --- | --- |
    #{reachable_rows}

    ### Neither named nor read

    #{if unreachable_rows == [], do: "None.", else: Enum.join(unreachable_rows, ", ")}
    """
  end

  defp enums_section(enums) do
    exposed = enums.total - length(enums.missing)

    missing =
      case enums.missing do
        [] -> "every enum has its `ExMujoco.Types.*` module."
        names -> "missing: #{code(names)}"
      end

    "## Enums\n\n#{exposed} of #{enums.total} enums clang sees have a generated `ExMujoco.Types.*` module — #{missing}"
  end

  defp capabilities_section(capabilities) do
    rows =
      Enum.map_join(capabilities, "\n", fn capability ->
        "| #{capability.name} | #{capability.verdict} | #{capability.how} |"
      end)

    """
    ## What a caller can do

    | capability | verdict | how, or what is missing |
    | --- | --- | --- |
    #{rows}
    """
  end

  defp cross_check_section(nil), do: nil

  defp cross_check_section(check) do
    declarations =
      [
        declarations_line(check.missing, fn names ->
          "clang sees #{length(names)} function(s) that `c_src/api.json` does not: #{code(names)} — run `mix ex_mujoco.scan`"
        end),
        declarations_line(check.extra, fn names ->
          "`c_src/api.json` names #{length(names)} function(s) clang does not see: #{code(names)}"
        end)
      ]
      |> Enum.reject(&is_nil/1)
      |> Enum.join("\n\n")

    disagreements =
      case check.disagreements do
        [] ->
          "The generator's expressibility rule and clang's types agree on every unbound function."

        entries ->
          rows =
            Enum.map_join(entries, "\n", fn entry ->
              "| `#{entry.name}` | #{clang_verdict(entry.clang)} | #{entry.generator} |"
            end)

          """
          The two heuristics disagree on #{length(entries)} unbound function(s):

          | function | clang's types | generator's rule says bindable |
          | --- | --- | --- |
          #{rows}
          """
      end

    text =
      [declarations, disagreements]
      |> Enum.reject(&(&1 == ""))
      |> Enum.join("\n\n")

    if text == "" do
      nil
    else
      "## Where the two readings disagree\n\n#{text}"
    end
  end

  defp declarations_line([], _sentence), do: nil
  defp declarations_line(names, sentence), do: sentence.(names)

  defp clang_side({:blocked, reason}), do: reason
  defp clang_side(:bindable), do: :bindable

  defp clang_verdict(:bindable), do: "bindable"
  defp clang_verdict(reason), do: Keyword.get(@blocked_reasons, reason, to_string(reason))

  defp count_row(label, value), do: "| #{label} | #{value} |"

  defp code(names), do: Enum.map_join(names, ", ", &"`#{&1}`")

  # ------------------------------------------------------------------ surface

  defp exported(module) do
    if Code.ensure_loaded?(module) do
      module.__info__(:functions)
      |> Enum.map(fn {name, _arity} -> Atom.to_string(name) end)
      |> MapSet.new()
    else
      MapSet.new()
    end
  end

  defp exported?(module, function, arity) do
    Code.ensure_loaded?(module) and function_exported?(module, function, arity)
  end

  # The `mjtState` elements: the flags that are one bit, not the composite
  # values (`mjSTATE_INTEGRATION` is every bit at once).
  defp state_elements do
    State.values()
    |> Enum.filter(fn {_name, value} -> value > 0 and Bitwise.band(value, value - 1) == 0 end)
    |> Enum.map(fn {name, _value} -> to_string(name) end)
  end

  defp types_modules do
    for {module, _path, _loaded} <- :code.all_available(),
        name = List.to_string(module),
        String.starts_with?(name, "Elixir.ExMujoco.Types."),
        into: MapSet.new() do
      String.to_atom(name)
    end
  end

  defp manifest!(project_dir) do
    path = Path.join(project_dir, "c_src/overrides.json")

    unless File.exists?(path) do
      raise "c_src/overrides.json is missing, and it is what says which C functions are bound by hand"
    end

    overrides = path |> File.read!() |> JSON.decode!()

    %{
      hand_written:
        Enum.map(overrides["hand_written"], fn %{"name" => name, "c" => c} ->
          %{name: name, c: c}
        end),
      except: overrides["except"],
      notes: overrides["notes"]
    }
  end
end
