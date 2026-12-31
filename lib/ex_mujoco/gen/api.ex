defmodule ExMujoco.Gen.Api do
  @moduledoc """
  MuJoCo's function API as data: `c_src/api.json`.

  The metadata is what the headers declare and nothing this package decided —
  one entry per `MJAPI` function, with its return type, its parameters, the
  heading the header files it under and the sentence above it. Which of them is
  bound, which is held back and why is not recorded here: that is the
  generator's rule over this data, overridden in `c_src/overrides.json`.

  A type is recorded twice: as the header spells it (`mjtNum`, `mjfLogHandler`)
  and as clang resolves it (`double`, `void (*)(const struct mjLogMessage_ *)`).
  The spelling is what the file reads like; the canonical type is what `kind`
  is decided from, because a typedef is where a callback or a struct hides.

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
    struct: "struct",
    opaque: "opaque",
    callback: "callback"
  }

  @floats ~w(double float)

  # The spec's element structs: `mjsBody`, `mjsGeom`, `mjsDefault` and the base
  # `mjsElement` they all start with. Every one crosses as an `Element` handle —
  # the base pointer plus the struct it was obtained as — so a `mjsElement*`
  # parameter takes any element and a parameter of a concrete type takes one of
  # that type (`mjs_asBody/1` is how the base becomes a body).
  @elements ~w(mjsElement mjsPlugin mjsBody mjsFrame mjsJoint mjsGeom mjsSite mjsCamera
               mjsLight mjsFlex mjsMesh mjsHField mjsSkin mjsTexture mjsMaterial mjsPair
               mjsExclude mjsEquality mjsTendon mjsWrap mjsActuator mjsSensor mjsNumeric
               mjsText mjsTuple mjsKey mjsDefault)

  # The structs this package hands across the boundary as a NIF resource — a term
  # the runtime owns, freed when its last reference goes. `resource` is the C++
  # type that owns or borrows the memory, `member` the field the pointer lives
  # in: a binding reads `m->model`, `vfs->vfs`. `gl` marks a struct whose calls
  # draw through an OpenGL context, which this package makes current only inside
  # a call: the binding holds one for the length of the call. `element` marks a
  # struct of the spec's element family (see `@elements`).
  @resources Map.merge(
               %{
                 "mjModel" => %{resource: "Model", member: "model"},
                 "mjData" => %{resource: "Data", member: "data"},
                 "mjSpec" => %{resource: "Spec", member: "spec"},
                 "mjVFS" => %{resource: "Vfs", member: "vfs"},
                 "mjCache" => %{resource: "Cache", member: "cache"},
                 "mjvScene" => %{resource: "Scene", member: "scene"},
                 "mjvOption" => %{resource: "Option", member: "option"},
                 "mjrContext" => %{resource: "Context", member: "context", gl: true},
                 "mjvCamera" => %{resource: "Camera", member: "camera"},
                 "mjvPerturb" => %{resource: "Perturb", member: "perturb"}
               },
               Map.new(@elements, &{&1, %{resource: "Element", member: "element", element: true}})
             )

  @doc """
  The C++ resource a struct crosses as, or nil when it does not cross at all.

  A struct named here is passed to a binding as a `fine::ResourcePtr` and never
  as a pointer: the pointer is inside the resource, and only the resource's own
  destructor frees what it holds.
  """
  def resource(name), do: Map.get(@resources, name)

  @doc "Whether a struct is one of the spec's element family."
  def element_struct?(name), do: Map.get(@resources, name, %{}) |> Map.get(:element, false)

  # A struct MuJoCo takes or answers by value: a value with no identity, so a
  # tuple of its fields is the whole of it. `fields` is the order the C struct
  # declares them (`mjrRect` is `{left, bottom, width, height}`), `tuple` the
  # C++ type the NIF carries those fields in, and `to_c` / `from_c` the helpers
  # in `c_src/ex_mujoco_nif.cpp` that cross between the tuple and the struct.
  @by_value %{
    "mjrRect" => %{
      fields: ~w(left bottom width height),
      tuple: "std::tuple<int64_t, int64_t, int64_t, int64_t>",
      to_c: "exmujoco::rect_of",
      from_c: "exmujoco::rect_tuple"
    }
  }

  @doc """
  A struct MuJoCo passes by value, as the fields a tuple carries, or nil.
  """
  def by_value(name), do: Map.get(@by_value, name)

  @doc """
  Functions that draw through the current OpenGL context without being handed
  one: `mjr_rectangle` sets the viewport and draws quads itself, so the binding
  takes a `gl::Session` although no parameter names an `mjrContext`.
  """
  def draws_without_context?(name), do: name == "mjr_rectangle"

  # What a whole number is once clang has resolved the typedefs: `mjtNum` is a
  # `double`, `mjtSize` an `unsigned long`, `mjtBool` a `_Bool`.
  @integers [
    "int",
    "long",
    "long long",
    "short",
    "char",
    "signed char",
    "unsigned char",
    "unsigned int",
    "unsigned short",
    "unsigned long",
    "_Bool"
  ]

  @doc """
  The metadata, from the signatures clang read and the prose the text carries.

  `annotations` is what `ExMujoco.Gen.Header` read above each declaration, in
  its declaration order; `facts` is the scan's (`ExMujoco.Gen.Scan`). The
  functions come out in the annotations' order.

  A function the text declares and clang does not see is one inside a
  preprocessor branch this build does not take — `mj__markStack` under
  `mjUSEASAN` — and is named in `skipped` rather than bound. A function clang
  sees and the text does not is a prose pass that missed a declaration, which
  raises: every binding carries the sentence and heading that pass reads.
  """
  @spec from_scan([Header.annotation()], [map()]) :: %{
          functions: [map()],
          skipped: [String.t()]
        }
  def from_scan(annotations, facts) do
    unannotated =
      Enum.reject(facts, &Map.has_key?(Map.new(annotations, fn a -> {a.name, a} end), &1.name))

    if unannotated != [] do
      raise """
      clang sees functions the headers' prose was not read for:

        #{unannotated |> Enum.map(& &1.name) |> Enum.sort() |> Enum.join(", ")}

      A binding is generated with the sentence MuJoCo writes above the
      declaration and the heading it is filed under; a declaration the prose
      pass does not find would come out with neither.
      """
    end

    by_name = Map.new(facts, &{&1.name, &1})

    {functions, skipped} =
      Enum.reduce(annotations, {[], []}, fn annotation, {functions, skipped} ->
        case Map.fetch(by_name, annotation.name) do
          {:ok, fact} -> {[function_map(annotation, fact) | functions], skipped}
          :error -> {functions, [annotation.name | skipped]}
        end
      end)

    %{functions: Enum.reverse(functions), skipped: Enum.reverse(skipped)}
  end

  @doc """
  The metadata with the prose the headers carry now, over the signatures the
  committed file holds.

  A function the file names and the headers' text does not is one MuJoCo moved
  or removed since the scan, and raises. The other way round is not a
  disagreement: a declaration inside a preprocessor branch this build does not
  take is in the text and in no build — `mj__markStack` under `mjUSEASAN` — and
  the scan is what said so.
  """
  @spec merged(%{functions: [map()]}, [Header.annotation()]) :: %{functions: [map()]}
  def merged(%{functions: functions}, annotations) do
    notes = Map.new(annotations, &{&1.name, &1})
    missing = Enum.reject(functions, &Map.has_key?(notes, &1.name))

    if missing != [] do
      raise """
      c_src/api.json names functions the MuJoCo headers do not declare:

        #{missing |> Enum.map(& &1.name) |> Enum.sort() |> Enum.join(", ")}

      The headers moved or dropped them since the scan; `mix ex_mujoco.scan`
      reads them again, and `mix ex_mujoco.gen` makes the bindings.
      """
    end

    %{functions: Enum.map(functions, &Map.merge(&1, Map.take(notes[&1.name], [:doc, :section])))}
  end

  @doc """
  The committed metadata of this checkout.
  """
  @spec read!(Path.t()) :: %{functions: [map()]}
  def read!(project_dir) do
    path = Path.join(project_dir, "c_src/api.json")

    unless File.exists?(path) do
      raise """
      #{path} is missing, and it is what the bindings are generated from.

      `mix ex_mujoco.scan` reads the headers into it.
      """
    end

    path |> File.read!() |> from_json()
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

  defp function_map(annotation, fact) do
    %{
      name: fact.name,
      section: annotation.section,
      doc: annotation.doc,
      variadic: fact.variadic,
      returns: type_map(fact.returns),
      parameters:
        fact.parameters
        |> Enum.with_index()
        |> Enum.map(fn {parameter, index} -> parameter_map(parameter, index) end)
    }
  end

  defp parameter_map(parameter, index) do
    type = type_map(parameter)

    %{
      # MuJoCo names every parameter; one it did not would still have to be
      # called something in a binding, and `argument0` is the name by position.
      name: parameter.name || "argument#{index}",
      kind: kind(type, parameter.array, parameter.canonical),
      array: parameter.array,
      type: type
    }
  end

  # `const mjtNum[3]` and `const char *` both occur in a declaration; the extent
  # of an array is the parameter's own field, not part of the type's name. A
  # callback is recorded as the spelling alone — `mjfLogHandler` reads, and
  # `void (*)(const void *)` is a type, not something to take apart.
  defp type_map(%{spelling: spelling, canonical: canonical}) do
    if callback?(canonical) do
      %{name: spelling, const: false, pointers: 0, canonical: canonical}
    else
      %{
        name: base(spelling),
        const: String.starts_with?(spelling, "const "),
        pointers: spelling |> String.graphemes() |> Enum.count(&(&1 == "*")),
        canonical: canonical
      }
    end
  end

  # What a parameter is, read off clang's canonical type. A callback is a
  # function pointer whatever typedef hides it; a struct passed by value
  # (`struct mjrRect_`) is neither a number nor a buffer; an array in the
  # parameter list is a buffer whatever it holds.
  defp kind(type, array, canonical) do
    cond do
      callback?(canonical) -> :callback
      array != nil -> :buffer
      type.pointers > 0 -> pointer_kind(type, canonical)
      true -> value_kind(type.name, base_of(canonical))
    end
  end

  defp pointer_kind(type, canonical) do
    cond do
      # A pointer to a struct this package holds a reference for. Two stars is
      # not one: what C means by `mjsBody**` is a place to write a pointer into,
      # not the struct itself.
      type.pointers == 1 and Map.has_key?(@resources, type.name) -> :resource
      type.const and type.name == "char" and type.pointers == 1 -> :string
      type.pointers == 1 and element?(base_of(canonical)) -> :buffer
      true -> :opaque
    end
  end

  defp value_kind(name, base) do
    cond do
      Map.has_key?(@by_value, name) -> :struct
      base in @floats -> :float
      String.starts_with?(base, "enum ") -> :integer
      base in @integers -> :integer
      true -> :opaque
    end
  end

  defp element?(base) do
    base in @floats or base in @integers or String.starts_with?(base, "enum ")
  end

  defp callback?(canonical), do: String.contains?(canonical, "(*")

  # `const mjtNum[3]`, `const char *` — the type as a name, without the extent,
  # the stars or the qualifier.
  defp base(spelling) do
    spelling
    |> String.replace(~r/\[[^\]]*\]/u, "")
    |> String.replace("*", " ")
    |> String.replace("const ", "")
    |> String.replace(~r/\s+/u, " ")
    |> String.trim()
  end

  # `const struct mjModel_ *` — what a canonical type is once its `const` and its
  # stars are set aside.
  defp base_of(canonical) do
    canonical
    |> String.replace(~r/^\s*(const|volatile)\s+/u, "")
    |> String.replace(~r/\s*\*+\s*$/u, "")
    |> String.trim()
  end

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

  defp parameter_from_map(%{"name" => name, "array" => array, "type" => type}) do
    type = type_from_map(type)

    # The kind is the rule's answer over the recorded type, read fresh rather
    # than taken from the file: the file records what the headers declare, and
    # what a `mjSpec*` is — a resource, a handle onto memory this package owns —
    # is the rule's decision, which the next generation writes back.
    %{name: name, kind: kind(type, array, type.canonical), array: array, type: type}
  end

  defp type_from_map(%{
         "name" => name,
         "const" => const,
         "pointers" => pointers,
         "canonical" => canonical
       }) do
    %{name: name, const: const, pointers: pointers, canonical: canonical}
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
    ~s({"name": #{quoted(type.name)}, "const": #{type.const}, "pointers": #{type.pointers}, "canonical": #{quoted(type.canonical)}})
  end

  defp quoted(nil), do: "null"
  defp quoted(text), do: JSON.encode!(text)

  defp kind_text(kind), do: Map.fetch!(@kinds, kind)
end
