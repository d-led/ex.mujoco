defmodule ExMujoco.Gen.Api do
  @moduledoc """
  MuJoCo's function API as data: `c_src/api.json`.

  The metadata is what the headers declare and nothing this package decided —
  one entry per `MJAPI` function, with its return type, its parameters as the
  header writes them, the heading the header files it under and the sentence
  above it. Which of them is bound, which is held back and why is not recorded
  here: that is the generator's rule over this data, overridden in
  `c_src/overrides.json`.

  Committed, so a change to the API MuJoCo declares is a diff a reader can see
  before the generator turns it into bindings, and `mix ex_mujoco.gen --check`
  fails when the file disagrees with the headers.

  The file is JSON with one function per line — a line per binding is what a
  diff can read, where one long line or a pretty-printed tree of five per
  function is not.
  """

  alias ExMujoco.Gen.Header

  @kinds %{
    integer: "integer",
    float: "float",
    string: "string",
    buffer: "buffer",
    resource: "resource",
    opaque: "opaque",
    callback: "callback"
  }

  @atoms Map.new(@kinds, fn {atom, text} -> {text, atom} end)

  @doc """
  The metadata map, from what `ExMujoco.Gen.Header.read/1` gave for the headers.

  `functions` is the list, in the order the headers declare them.
  """
  @spec from_headers([Header.function_decl()]) :: %{functions: [map()]}
  def from_headers(functions) do
    %{functions: Enum.map(functions, &function_map/1)}
  end

  @doc "The metadata as the JSON text `c_src/api.json` holds."
  @spec to_json(%{functions: [map()]}) :: String.t()
  def to_json(%{functions: functions}) do
    lines = Enum.map_join(functions, ",\n", fn function -> "    " <> function_json(function) end)
    "{\n  \"functions\": [\n" <> lines <> "\n  ]\n}\n"
  end

  @doc """
  The metadata the JSON text holds, in the shape the templates take.

  Atom keys and kinds come back as the generator works with them — this is the
  reading of the committed file, so what the bindings are generated from is what
  the file says, not what a second header scan would have said.
  """
  @spec from_json(String.t()) :: %{functions: [map()]}
  def from_json(text) do
    %{"functions" => functions} = JSON.decode!(text)
    %{functions: Enum.map(functions, &function_from_map/1)}
  end

  defp function_map(function) do
    %{
      name: function.name,
      section: function.section,
      doc: function.doc,
      variadic: function.variadic,
      returns: type_map(function.returns),
      parameters: Enum.map(function.parameters, &parameter_map/1)
    }
  end

  defp parameter_map(parameter) do
    %{
      name: parameter.name,
      kind: parameter.kind,
      array: parameter.array,
      type: type_map(parameter.type)
    }
  end

  defp type_map(type), do: %{name: type.name, const: type.const, pointers: type.pointers}

  defp function_from_map(%{
         "name" => name,
         "section" => section,
         "doc" => doc,
         "variadic" => variadic,
         "returns" => returns,
         "parameters" => parameters
       }) do
    %{
      name: name,
      section: section,
      doc: doc,
      variadic: variadic,
      returns: type_from_map(returns),
      parameters: Enum.map(parameters, &parameter_from_map/1)
    }
  end

  defp parameter_from_map(%{"name" => name, "kind" => kind, "array" => array, "type" => type}) do
    %{name: name, kind: kind_atom(kind), array: array, type: type_from_map(type)}
  end

  defp type_from_map(%{"name" => name, "const" => const, "pointers" => pointers}) do
    %{name: name, const: const, pointers: pointers}
  end

  # Written here rather than through `JSON.encode!/1` on the map, so the fields
  # come out in one order and the file's diff is the function that changed.
  defp function_json(function) do
    parameters = Enum.map_join(function.parameters, ", ", &parameter_json/1)

    ~s({"name": #{quoted(function.name)}, "section": #{quoted(function.section)}, "doc": #{quoted(function.doc)}, "variadic": #{function.variadic}, "returns": #{type_json(function.returns)}, "parameters": [#{parameters}]})
  end

  defp parameter_json(parameter) do
    ~s({"name": #{quoted(parameter.name)}, "kind": #{quoted(kind_text(parameter.kind))}, "array": #{quoted(parameter.array)}, "type": #{type_json(parameter.type)}})
  end

  defp type_json(type) do
    ~s({"name": #{quoted(type.name)}, "const": #{type.const}, "pointers": #{type.pointers}})
  end

  defp quoted(nil), do: "null"
  defp quoted(text), do: JSON.encode!(text)

  defp kind_text(kind), do: Map.fetch!(@kinds, kind)

  defp kind_atom(text), do: Map.fetch!(@atoms, text)
end
