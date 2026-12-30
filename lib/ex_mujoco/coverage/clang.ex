defmodule ExMujoco.Coverage.Clang do
  @moduledoc """
  MuJoCo's declarations as clang reads them.

  A translation unit that includes `mujoco/mujoco.h`, dumped as JSON by
  `clang -Xclang -ast-dump=json`, is what the headers declare after preprocessing
  — and it answers the questions a pattern over the text gets wrong: a typedef'd
  callback is a function pointer once desugared (`mjfPluginLibraryLoadCallback`
  is `void (*)(const char *, int, int)`), a struct passed by value is spelled as
  its `struct` tag, and a declaration inside `#ifdef mjUSEASAN` is absent because
  this compile does not define the sanitizer.

  Only the JSON dump is read: no libclang binding and no clang plugin, so any
  installed clang can answer.
  """

  @function_name ~r/^(mj|mjc|mjd|mjf|mjp|mjr|mjs|mju|mjv|mjui)_/u
  @record_name ~r/^mj[a-zA-Z0-9_]+$/u
  @enum_name ~r/^mj[a-zA-Z0-9_]+$/u

  @typedoc "A C type as clang spells it and, where they differ, desugared."
  @type c_type :: %{spelling: String.t(), desugared: String.t()}

  @type function_decl :: %{
          name: String.t(),
          returns: c_type(),
          parameters: [c_type()],
          variadic: boolean()
        }

  @type field :: %{name: String.t(), type: c_type()}

  @type enum :: %{name: String.t(), values: [%{name: String.t(), value: integer() | nil}]}

  @typedoc "What the headers declare, keyed for lookup by the coverage judge."
  @type declarations :: %{
          functions: [function_decl()],
          structs: %{String.t() => [field()]},
          enums: [enum()]
        }

  @doc """
  Whether `clang` — or the executable named — is on the path or at that path.
  """
  @spec available?(String.t()) :: boolean()
  def available?(clang \\ "clang"), do: System.find_executable(clang) != nil

  @doc """
  Reads the headers under `include_dir`: the `mujoco` directory that holds
  `mujoco.h`.

  Functions are the `mj*_`, `mjc_`, `mjd_`, `mjf_`, `mjp_`, `mjr_`, `mjs_`,
  `mju_`, `mjv_` and `mjui_` declarations; structs are the complete definitions
  clang sees, keyed without the trailing underscore of the `struct` tag
  (`mjModel_` is what `mjModel` names); enums are the `mjt*` ones, with the
  value clang evaluated for each constant.
  """
  @spec read(Path.t(), keyword()) :: declarations()
  def read(include_dir, opts \\ []) do
    include_dir
    |> dump!(Keyword.get(opts, :clang, "clang"))
    |> collect()
  end

  defp dump!(include_dir, clang) do
    shim =
      Path.join(
        System.tmp_dir!(),
        "ex_mujoco_coverage_#{System.unique_integer([:positive])}.c"
      )

    File.write!(shim, "#include <mujoco/mujoco.h>\n")

    try do
      args = [
        "-x",
        "c",
        "-Xclang",
        "-ast-dump=json",
        "-fsyntax-only",
        "-w",
        "-I",
        include_dir,
        shim
      ]

      # `-w` keeps warnings out of stdout; a non-zero exit is the one case where
      # the text on either stream is what a reader needs to see.
      case System.cmd(clang, args, stderr_to_stdout: true) do
        {output, 0} ->
          JSON.decode!(output)

        {output, status} ->
          raise "clang could not read #{include_dir}/mujoco/mujoco.h " <>
                  "(exit #{status}): #{String.slice(output, 0, 2000)}"
      end
    after
      File.rm(shim)
    end
  end

  defp collect(ast) do
    acc = walk(%{functions: %{}, structs: %{}, enums: %{}}, ast)

    %{
      functions: acc.functions |> Map.values() |> Enum.sort_by(& &1.name),
      structs: acc.structs,
      enums: acc.enums |> Map.values() |> Enum.sort_by(& &1.name)
    }
  end

  defp walk(acc, %{"kind" => kind} = node) do
    acc = record(acc, kind, node)

    Enum.reduce(node["inner"] || [], acc, fn child, acc -> walk(acc, child) end)
  end

  defp walk(acc, _node), do: acc

  defp record(acc, "FunctionDecl", %{"name" => name} = node) do
    if Regex.match?(@function_name, name) do
      functions = Map.put_new_lazy(acc.functions, name, fn -> declaration(node) end)
      %{acc | functions: functions}
    else
      acc
    end
  end

  defp record(acc, "RecordDecl", %{"name" => name, "completeDefinition" => true} = node) do
    struct = String.replace_suffix(name, "_", "")

    if Regex.match?(@record_name, struct) do
      %{acc | structs: Map.put_new(acc.structs, struct, fields(node))}
    else
      acc
    end
  end

  defp record(acc, "EnumDecl", %{"name" => name} = node) do
    if Regex.match?(@enum_name, name) do
      enums = Map.put_new_lazy(acc.enums, name, fn -> enumeration(node) end)
      %{acc | enums: enums}
    else
      acc
    end
  end

  defp record(acc, _kind, _node), do: acc

  defp declaration(%{"name" => name, "type" => type} = node) do
    spelling = type |> Map.get("qualType", "") |> normalize()

    %{
      name: name,
      returns: %{spelling: return_spelling(spelling), desugared: return_spelling(spelling)},
      parameters: parameters(node),
      variadic: String.contains?(spelling, "...")
    }
  end

  # `void (const mjModel *, mjData *)` — the return type is everything before
  # the parameter list opens.
  defp return_spelling(spelling) do
    spelling
    |> String.split("(", parts: 2)
    |> hd()
    |> String.trim()
  end

  defp parameters(node) do
    for %{"kind" => "ParmVarDecl", "type" => type} <- node["inner"] || [] do
      c_type(type)
    end
  end

  defp fields(node) do
    for %{"kind" => "FieldDecl", "name" => name, "type" => type} <- node["inner"] || [] do
      %{name: name, type: c_type(type)}
    end
  end

  defp c_type(type) do
    spelling = type |> Map.get("qualType", "") |> normalize()
    desugared = type |> Map.get("desugaredQualType", spelling) |> normalize()

    %{spelling: spelling, desugared: desugared}
  end

  defp enumeration(%{"name" => name, "inner" => items}) do
    values =
      for %{"kind" => "EnumConstantDecl", "name" => constant} = node <- items do
        %{name: constant, value: constant_value(node["inner"] || [])}
      end

    %{name: name, values: values}
  end

  defp enumeration(%{"name" => name}), do: %{name: name, values: []}

  defp constant_value(nodes) do
    Enum.find_value(nodes, &decoded_constant/1)
  end

  defp decoded_constant(%{"kind" => "ConstantExpr", "value" => value}) do
    case Integer.parse(value) do
      {number, ""} -> number
      _ -> nil
    end
  end

  defp decoded_constant(_node), do: nil

  defp normalize(text), do: text |> String.replace(~r/\s+/u, " ") |> String.trim()
end
