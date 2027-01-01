defmodule ExMujoco.Gen do
  @moduledoc """
  Turns MuJoCo's headers into the bindings this package ships.

  The path is extract, decide, emit:

    * `c_src/api.json` is MuJoCo's function API as data, one function a line —
      the signatures libclang read (`ExMujoco.Gen.Scan`, run by
      `mix ex_mujoco.scan`, on a developer's machine) and the prose the header
      text carries (`ExMujoco.Gen.Header`);
    * the rule is the generator's: a function whose signature a NIF can carry
      from its own declaration is bound 1:1, and the rest stay out with the
      reason. Nobody names a function to bind;
    * `c_src/overrides.json` is the one human decision on top — the C functions a
      hand-written NIF translates, the few a signature could carry but that are
      held back, and what is worth a note;
    * the shapes in `ExMujoco.Gen.Template`.

  What comes out is committed, so the package builds without a network and
  without a generator run: the C++ that Fine registers, and the Elixir that calls
  it. `mix ex_mujoco.gen --check` recomputes all of it from the committed
  metadata and the headers and compares, which is how drift is caught — the same
  rule MuJoCo applies to its own `python/mujoco/introspect` output. The bindings
  are generated from the metadata read back from its JSON, so what a reader of
  `c_src/api.json` sees is what they were made of.

  Everything the headers describe but this package does not bind is written to
  `docs/coverage.md`, with the reason. Nothing is dropped in silence.
  """

  alias ExMujoco.Gen.Api
  alias ExMujoco.Gen.Header
  alias ExMujoco.Gen.Template

  @generated_files [
    "c_src/api.json",
    "lib/ex_mujoco/native.ex",
    "lib/ex_mujoco/api.ex",
    "lib/ex_mujoco/model.ex",
    "lib/ex_mujoco/data.ex",
    "c_src/generated/fields.inc",
    "c_src/generated/functions.inc",
    "docs/coverage.md"
  ]

  @doc """
  Regenerates everything, or — with `check: true` — compares what is on disk
  against what would be generated.

  Answers `{:ok, files}` with the paths written, or `{:error, stale}` naming the
  files that disagree.
  """
  def run(project_dir, opts \\ []) do
    files = generate(project_dir)

    if Keyword.get(opts, :check, false) do
      check(project_dir, files)
    else
      Enum.each(files, fn {path, content} ->
        full = Path.join(project_dir, path)
        File.mkdir_p!(Path.dirname(full))
        File.write!(full, content)
      end)

      {:ok, Map.keys(files)}
    end
  end

  @doc """
  All generated content, as `%{path => content}`.
  """
  def generate(project_dir) do
    headers_dir = Path.join([mujoco_dir!(project_dir), "include"])
    reading = Header.read(headers_dir)

    # The signatures are the scan's, committed; the prose is what the headers
    # say today. The file is rewritten from both, so `--check` sees a moved
    # doc or a renamed function even where the signatures did not change.
    metadata =
      project_dir
      |> Api.read!()
      |> Api.merged(reading.functions)
      |> Api.to_json()

    # The bindings are made from the metadata, read back from its JSON: a field
    # the file does not carry is a field no binding knows about.
    %{functions: functions} = Api.from_json(metadata)

    overrides = overrides!(project_dir)

    # A `void*` a `lengths` entry gives an extent is a byte buffer:
    # `mj_loadModelBuffer`'s MJB bytes, `mj_addBufferVFS`'s asset, `mj_saveModel`'s
    # output. The scanner calls every `void*` opaque because the type alone says
    # nothing about length; the extent is what makes it a buffer, so the kind is
    # settled here, once, and every reader of the metadata sees the same word.
    functions = Enum.map(functions, &promote_void_buffers(&1, overrides))

    structs =
      Map.new(reading.structs, fn {name, members} -> {name, Enum.map(members, &member!/1)} end)

    verify_overrides!(functions, overrides, structs)

    generated = %{
      "c_src/api.json" => metadata,
      "lib/ex_mujoco/native.ex" => Template.native(structs, functions, overrides),
      "lib/ex_mujoco/api.ex" => Template.api(functions, overrides),
      "lib/ex_mujoco/model.ex" => Template.fields("Model", "model", structs["mjModel"]),
      "lib/ex_mujoco/data.ex" => Template.fields("Data", "data", structs["mjData"]),
      "c_src/generated/fields.inc" => Template.field_nifs(structs),
      "c_src/generated/functions.inc" => Template.function_nifs(functions, overrides),
      "docs/coverage.md" => Template.coverage(structs, functions, reading.enums, overrides)
    }

    # One module per enum, each its own file so that a reader looking for
    # `mjtGeom` finds `ExMujoco.Types.Geom` and nothing else.
    generated
    |> Map.merge(Template.enum_modules(reading.enums))
    |> Map.new(fn {path, content} -> {path, formatted(path, content)} end)
  end

  # Generated code is read and reviewed like any other, so it is formatted like
  # any other — and formatting it here is what lets `--check` compare text rather
  # than syntax: `mix format` must not be able to change a generated file. One
  # pass is not always enough — the formatter breaks a long `def …, do:` a second
  # time — so it runs until the text stops changing.
  defp formatted(path, content) do
    if String.ends_with?(path, ".ex") do
      content |> settle(0) |> Kernel.<>("\n")
    else
      content
    end
  end

  defp settle(content, passes) do
    next = content |> Code.format_string!() |> IO.iodata_to_binary()

    if next == content or passes == 4, do: next, else: settle(next, passes + 1)
  end

  @doc "The files this generator owns."
  def generated_files, do: @generated_files

  defp check(project_dir, files) do
    stale =
      files
      |> Enum.reject(fn {path, content} ->
        full = Path.join(project_dir, path)
        File.exists?(full) and File.read!(full) == content
      end)
      |> Enum.map(&elem(&1, 0))

    if stale == [] do
      {:ok, []}
    else
      {:error, stale}
    end
  end

  @doc "The MuJoCo directory this build reads: the one `scripts/prepare_mujoco.exs` filled."
  def mujoco_dir!(project_dir) do
    script = Path.join(project_dir, "scripts/prepare_mujoco.exs")
    {dir, 0} = System.cmd("elixir", [script, "--print-dir"])
    String.trim(dir)
  end

  # An override that names something MuJoCo does not declare is a mistake, not
  # something to skip; an `except` entry for a function the rule leaves out
  # anyway says the wrong thing about why it is not bound; and a function both
  # translated by a hand-written NIF and held back is a contradiction. What
  # cannot be bound from a signature is said in `notes`.
  defp verify_overrides!(functions, overrides, structs) do
    known = Map.new(functions, &{&1.name, &1})

    unknown = Enum.reject(Map.keys(overrides.except), &Map.has_key?(known, &1))

    if unknown != [] do
      raise """
      c_src/overrides.json holds back functions MuJoCo does not declare:

        #{Enum.join(Enum.sort(unknown), ", ")}

      Either the name moved, or the MuJoCo this build is against is not the one
      the overrides were written for.
      """
    end

    not_held_by_rule =
      for {name, _why} <- overrides.except,
          function = known[name],
          function != nil,
          not Template.expressible?(function, overrides) do
        "#{name} — #{Template.unexpressible_reason(function, overrides)}"
      end

    if not_held_by_rule != [] do
      raise """
      c_src/overrides.json holds back functions the rule does not bind anyway:

      #{Enum.map_join(Enum.sort(not_held_by_rule), "\n", &("  " <> &1))}

      An `except` entry is for a signature a NIF could carry; say the rest in
      `notes`.
      """
    end

    mistranslated =
      for %{name: name, c: c} <- overrides.hand_written,
          c != nil,
          not Map.has_key?(known, c) do
        "#{name} translates #{c}, which MuJoCo does not declare"
      end

    if mistranslated != [] do
      raise """
      c_src/overrides.json says a hand-written NIF translates a function MuJoCo
      does not declare:

      #{Enum.map_join(Enum.sort(mistranslated), "\n", &("  " <> &1))}

      Either the C name moved, or it was mistyped — `mix ex_mujoco.gen` cannot
      tell which, but the coverage page would be wrong either way.
      """
    end

    both =
      for %{name: name, c: c} <- overrides.hand_written,
          c != nil,
          Map.has_key?(overrides.except, c) do
        "#{name} translates #{c}, which `except` holds back"
      end

    if both != [] do
      raise """
      c_src/overrides.json both translates and holds back the same function:

      #{Enum.map_join(Enum.sort(both), "\n", &("  " <> &1))}
      """
    end

    verify_lengths!(known, overrides, structs)
    verify_reads!(known, overrides)
    verify_inputs!(known, overrides)
    verify_returns!(known, overrides)
  end

  # A `returns` entry names a function whose pointer answer crosses as a
  # reference. MuJoCo has to declare it, the declaration has to answer a pointer
  # to a struct this package holds as one — a `mjModel*`, a `mjSpec*` — and the
  # function has to be bindable on its parameters, or the entry says nothing:
  # `except` already holds a function back, and a hand-written NIF already claims
  # it.
  defp verify_returns!(known, overrides) do
    claimed = overrides.hand_written |> Enum.map(& &1.c) |> MapSet.new()

    bad =
      for {name, _why} <- overrides.returns,
          problem = return_problem(known[name], name, overrides, claimed),
          problem != nil do
        problem
      end

    if bad != [] do
      raise """
      c_src/overrides.json answers a function as a reference where it cannot:

      #{Enum.map_join(Enum.sort(bad), "\n", &("  " <> &1))}

      A `returns` entry names a function MuJoCo declares whose answer is a
      pointer to a struct this package holds as a reference, with the parameters
      a NIF can carry.
      """
    end
  end

  defp return_problem(nil, name, _overrides, _claimed),
    do: "#{name}: MuJoCo declares no such function"

  defp return_problem(function, name, overrides, claimed) do
    cond do
      Map.has_key?(overrides.except, name) ->
        "#{name}: held back in `except` and answered as a reference in `returns`"

      MapSet.member?(claimed, name) ->
        "#{name}: a hand-written NIF translates it already"

      Template.expressible?(function, %{overrides | returns: %{}}) ->
        "#{name}: the rule binds it already, so its answer is not a decision"

      not struct_pointer?(function.returns) ->
        "#{name}: its answer is not a pointer to a struct this package holds as a reference"

      not parameters_bindable?(function, overrides) ->
        "#{name}: its parameters are not ones a NIF can carry"

      true ->
        nil
    end
  end

  defp struct_pointer?(%{pointers: 1, name: name}), do: Api.resource(name) != nil
  defp struct_pointer?(_returns), do: false

  # What the rule says about the parameters alone: whether anything else keeps
  # the function out is a separate answer, judged above.
  defp parameters_bindable?(function, manifest) do
    Template.expressible?(%{function | returns: %{name: "void", pointers: 0}}, manifest)
  end

  # A length is an arithmetic expression over the function's own `int`
  # parameters — `n`, `n*n`, `rownnz` — and over counts of a struct the
  # function is handed: `m.nv` for its `mjModel`, `d.nefc` for its `mjData`. A
  # length naming a parameter the function does not take, or a parameter that is
  # not a buffer, is a typo the generator cannot talk its way out of: the wrapper
  # would check and allocate the wrong number of bytes.
  defp verify_lengths!(known, overrides, structs) do
    bad =
      for {function_name, lengths} <- overrides.lengths,
          {parameter, expression} <- lengths,
          message =
            length_problem(
              known[function_name],
              function_name,
              parameter,
              expression,
              structs,
              overrides
            ),
          message != nil do
        message
      end

    if bad != [] do
      raise """
      c_src/overrides.json gives a length that does not fit the signature:

      #{Enum.map_join(Enum.sort(bad), "\n", &("  " <> &1))}

      A length is a buffer parameter, and an expression over the `int`
      parameters of the same function, or over a count field of a model or
      data it is given.
      """
    end
  end

  defp length_problem(nil, function_name, _parameter, _expression, _structs, _overrides),
    do: "#{function_name}: MuJoCo declares no such function"

  defp length_problem(function, function_name, parameter, expression, structs, overrides) do
    buffers =
      function.parameters
      |> Enum.filter(&Template.buffer?(&1, function, overrides))
      |> Enum.map(& &1.name)

    names =
      ~r/[A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)?/u
      |> Regex.scan(expression)
      |> List.flatten()

    cond do
      parameter not in buffers ->
        "#{function_name}.#{parameter}: not a buffer parameter"

      not Enum.all?(names, &length_name?(&1, function, structs)) ->
        "#{function_name}.#{parameter}: #{inspect(expression)} names something that is not an `int` parameter, nor a count of a model or data the function is given"

      true ->
        nil
    end
  end

  defp length_name?(name, function, structs) do
    case String.split(name, ".") do
      [parameter] ->
        Enum.any?(function.parameters, &(&1.kind == :integer and &1.name == parameter))

      [parameter, field] ->
        count_field?(resource_struct(function, parameter), field, structs) or
          struct_field?(function, parameter, field)

      _ ->
        false
    end
  end

  # A field of a struct passed by value — `viewport.width` for `mjr_readPixels`,
  # whose buffers are the size of the rect it is given.
  defp struct_field?(function, parameter, field) do
    with %{kind: :struct, type: %{name: name}} <-
           Enum.find(function.parameters, &(&1.name == parameter)),
         %{fields: fields} <- Api.by_value(name) do
      field in fields
    else
      _ -> false
    end
  end

  defp resource_struct(function, parameter) do
    case Enum.find(function.parameters, &(&1.name == parameter)) do
      %{kind: :resource, type: %{name: struct}} when struct in ["mjModel", "mjData"] -> struct
      _ -> nil
    end
  end

  defp count_field?(nil, _field, _structs), do: false

  defp count_field?(struct, field, structs) do
    structs
    |> Map.get(struct, [])
    |> Enum.any?(&(&1.name == field and &1.kind == :integer and &1.dims == nil))
  end

  defp verify_reads!(known, overrides) do
    bad = Enum.reject(overrides.reads, &read_known?(known, &1))

    if bad != [] do
      raise """
      c_src/overrides.json lists buffers to read that are no buffer of a
      function MuJoCo declares:

      #{Enum.map_join(Enum.sort(bad), "\n", &("  " <> &1))}

      A read is written `function.parameter`, and the parameter is a buffer.
      """
    end
  end

  defp read_known?(known, entry) do
    with [function_name, parameter] <- String.split(entry, ".", parts: 2),
         function when not is_nil(function) <- known[function_name] do
      Enum.any?(function.parameters, &(&1.kind == :buffer and &1.name == parameter))
    else
      _ -> false
    end
  end

  # An `inputs` entry says a buffer parameter is one MuJoCo reads and never
  # fills — `mjs_setToPosition`'s damping — and whether the caller may leave it
  # out, which C spells as a null pointer. It has to name a buffer parameter of
  # a function MuJoCo declares, and it cannot be a buffer `reads` already
  # claims: a read buffer is handed back, an input is not.
  defp verify_inputs!(known, overrides) do
    bad =
      for {function_name, inputs} <- overrides.inputs,
          {parameter, mode} <- inputs,
          problem = input_problem(known[function_name], function_name, parameter, mode, overrides),
          problem != nil do
        problem
      end

    if bad != [] do
      raise """
      c_src/overrides.json lists buffer inputs that do not fit the signature:

      #{Enum.map_join(Enum.sort(bad), "\n", &("  " <> &1))}

      An input is written `function: {parameter: "optional" | "required"}`, the
      parameter is a buffer, and `reads` does not claim it.
      """
    end
  end

  defp input_problem(nil, function_name, _parameter, _mode, _overrides),
    do: "#{function_name}: MuJoCo declares no such function"

  defp input_problem(function, function_name, parameter, mode, overrides) do
    cond do
      mode not in ["optional", "required"] ->
        "#{function_name}.#{parameter}: #{inspect(mode)} is neither optional nor required"

      not Enum.any?(function.parameters, &(&1.kind == :buffer and &1.name == parameter)) ->
        "#{function_name}.#{parameter}: not a buffer parameter"

      MapSet.member?(overrides.reads, "#{function_name}.#{parameter}") ->
        "#{function_name}.#{parameter}: `reads` hands the buffer back, an input does not"

      true ->
        nil
    end
  end

  # A `void*` that `lengths` gives an extent is a byte buffer — see where it is
  # called: the kind every later rule reads is `:buffer`. `const void*` is
  # bytes read, `void*` bytes written, and the rule over written buffers says
  # which of the two it is.
  defp promote_void_buffers(function, overrides) do
    lengths = Map.get(overrides.lengths, function.name, %{})

    parameters =
      Enum.map(function.parameters, fn
        %{kind: :opaque, type: %{name: "void", pointers: 1}} = parameter ->
          if Map.has_key?(lengths, parameter.name) do
            %{parameter | kind: :buffer}
          else
            parameter
          end

        parameter ->
          parameter
      end)

    %{function | parameters: parameters}
  end

  defp overrides!(project_dir) do
    path = Path.join(project_dir, "c_src/overrides.json")

    unless File.exists?(path) do
      raise "c_src/overrides.json is missing, and it is what says what the rule is overridden on"
    end

    decoded = path |> File.read!() |> JSON.decode!()

    %{
      "hand_written" => hand_written,
      "except" => except,
      "notes" => notes,
      "lengths" => lengths,
      "reads" => reads
    } = decoded

    hand_written =
      Enum.map(hand_written, fn %{"name" => name, "c" => c, "arity" => arity, "why" => why} ->
        %{name: name, c: c, arity: arity, why: why}
      end)

    %{
      hand_written: hand_written,
      except: except,
      notes: notes,
      lengths: lengths || %{},
      reads: MapSet.new(reads || []),
      inputs: Map.get(decoded, "inputs") || %{},
      returns: Map.get(decoded, "returns") || %{}
    }
  end

  # A member arrives with its dimensions as `{d1, d2}` strings that still say
  # which struct each names (`nefc@data`), or as a bare C expression.
  defp member!(member) do
    %{
      name: member.name,
      kind: member.kind,
      dims: member.dims,
      element: Map.get(member, :element),
      struct: Map.get(member, :struct),
      c_type: member.type.name <> String.duplicate("*", member.type.pointers),
      pointers: member.type.pointers,
      doc: member.doc,
      section: Map.get(member, :section),
      reason: Map.get(member, :reason)
    }
  end
end
