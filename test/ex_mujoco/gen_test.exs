defmodule ExMujoco.GenTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Gen.{Api, Header, Template}

  @project Path.expand("../..", __DIR__)

  describe "the bindings in this repository" do
    test "are what the headers say they should be" do
      # The same check CI runs: regenerate into a comparison, write nothing.
      # A hand-edited generated file, or a MuJoCo bump without a regeneration,
      # fails here rather than drifting silently.
      assert {:ok, []} = ExMujoco.Gen.run(@project, check: true)
    end
  end

  describe "the rule over the metadata" do
    test "a function keeps its parameters, in order" do
      function = function!(Enum.find(all_functions(), &(&1.name == "mj_jacSite")))

      assert function.returns.name == "void"
      assert Enum.map(function.parameters, & &1.name) == ~w(m d jacp jacr site)

      assert Enum.map(function.parameters, & &1.kind) ==
               [:resource, :resource, :buffer, :buffer, :integer]
    end

    test "a return type keeps its stars" do
      function = Enum.find(all_functions(), &(&1.name == "mj_id2name"))

      assert %{name: "char", const: true, pointers: 1} = function.returns
    end

    test "a variadic function is not expressible" do
      function = Enum.find(all_functions(), &(&1.name == "mju_error"))

      refute Template.expressible?(function)
      assert Template.unexpressible_reason(function) =~ "variadic"
    end

    test "a const buffer is expressible, a writable one is not" do
      reader = Enum.find(all_functions(), &(&1.name == "mju_dot3"))
      writer = Enum.find(all_functions(), &(&1.name == "mj_getState"))

      assert Template.expressible?(reader)

      refute Template.expressible?(writer)
      assert Template.unexpressible_reason(writer) =~ "length"
    end

    test "a buffer is expressible only when the declaration states its extent" do
      # `const mjtNum vec[3]` is a binary of 24 bytes the wrapper can check; a
      # `const mjtNum*` of unstated length is not, and neither is an array whose
      # extent is an expression.
      sized = Enum.find(all_functions(), &(&1.name == "mju_dot3"))
      unsized = Enum.find(all_functions(), &(&1.name == "mju_dot"))

      assert Template.expressible?(sized)

      refute Template.expressible?(unsized)
      assert Template.unexpressible_reason(unsized) =~ "length"
    end

    test "a struct the table carries crosses by value as its fields" do
      # `mjrRect` is four numbers: a viewport crosses as
      # `{left, bottom, width, height}`, which is what a NIF can carry of a
      # struct that has no identity of its own.
      function = Enum.find(all_functions(), &(&1.name == "mjr_rectangle"))

      assert Api.by_value("mjrRect").fields == ~w(left bottom width height)
      assert Template.expressible?(function)
    end

    test "a struct passed by value that the table does not carry stays out" do
      # `mjui_themeSpacing` answers an `mjuiThemeSpacing` struct: four integers
      # nobody here has decided to lay out as a tuple.
      function = Enum.find(all_functions(), &(&1.name == "mjui_themeSpacing"))

      assert Enum.all?(function.parameters, &(&1.kind == :integer))
      refute Template.expressible?(function)
      assert Template.unexpressible_reason(function) =~ "mjuiThemeSpacing"
    end

    test "a struct held as a reference is a resource, not a pointer to make up" do
      # `mj_containsBufferVFS` takes an `mjVFS*`: a reference the runtime owns
      # (`ExMujoco.Vfs`), which the binding reaches the pointer inside of.
      function = Enum.find(all_functions(), &(&1.name == "mj_containsBufferVFS"))

      assert Enum.map(function.parameters, & &1.kind) == [:resource, :string]
      assert Template.expressible?(function)
    end

    test "a struct no resource holds stays a pointer a NIF cannot make up" do
      # An `mjOption` lives inside a model, and nothing here hands one out: the
      # options are read and set through `ExMujoco.Spec` by field name.
      function = Enum.find(all_functions(), &(&1.name == "mj_defaultOption"))

      assert Api.resource("mjOption") == nil
      assert Enum.map(function.parameters, & &1.kind) == [:opaque]

      refute Template.expressible?(function)
      assert Template.unexpressible_reason(function) =~ "mjOption"
    end

    test "a struct handed out as a reference is a resource, whatever owns it" do
      # `mjv_cameraInModel` reads three vectors out of an `mjvScene`: a scene is
      # a reference a renderer owns and this package borrows, not a pointer a
      # caller has to have made.
      function = Enum.find(all_functions(), &(&1.name == "mjv_cameraInModel"))

      assert Enum.map(function.parameters, & &1.kind) == [:buffer, :buffer, :buffer, :resource]
      assert Template.expressible?(function)
    end

    test "a returned struct pointer is a reference only where the overrides say what it is" do
      # `mj_loadModel` answers an `mjModel*`: whether the caller owns that
      # model, or borrows it from something it was handed, is a decision per
      # function, so the rule leaves it out and `c_src/overrides.json` answers.
      function = Enum.find(all_functions(), &(&1.name == "mj_loadModel"))

      refute Template.expressible?(function)
      assert Template.unexpressible_reason(function) =~ "mjModel"

      answered = manifest(%{returns: %{"mj_loadModel" => "a model the handle owns"}})
      assert Template.expressible?(function, answered)
    end

    test "a return the overrides do not answer stays out even when the struct has a reference" do
      # The same `mjModel*`, answered by a function nobody decided about:
      # `mj_copyModel` answers the destination it was given, which the caller
      # already holds.
      function = Enum.find(all_functions(), &(&1.name == "mj_copyModel"))

      assert Api.resource("mjModel")
      refute Template.expressible?(function, manifest())
      assert Template.unexpressible_reason(function) =~ "mjModel"
    end
  end

  describe "the metadata the scan writes" do
    test "a type is kept as the header spells it and as clang resolves it" do
      function = Enum.find(all_functions(), &(&1.name == "mju_norm3"))
      [vec] = function.parameters

      assert %{name: "mjtNum", const: true, pointers: 0, canonical: "const double[3]"} = vec.type
      assert vec.array == "3"
    end

    test "a typedef'd callback is a callback, whatever typedef hides it" do
      function = Enum.find(all_functions(), &(&1.name == "mj_loadAllPluginLibraries"))

      assert Enum.map(function.parameters, & &1.kind) == [:string, :callback]
    end

    test "a struct passed by value is the struct clang names, and its own kind" do
      function = Enum.find(all_functions(), &(&1.name == "mjr_rectangle"))
      viewport = hd(function.parameters)

      assert viewport.kind == :struct
      assert viewport.type.canonical == "struct mjrRect_"
    end

    test "a declaration in a branch this build does not take is not in the metadata" do
      # `mj__markStack` is declared in mjsan.h under `#ifdef mjUSEASAN`, and the
      # NIF is not compiled with the sanitizer.
      refute Enum.any?(all_functions(), &(&1.name == "mj__markStack"))
    end

    test "a function this build does not take is skipped, with its name" do
      annotations = [
        %{name: "mj_kept", doc: "Kept.", section: "Support"},
        %{name: "mj_aside", doc: "Aside.", section: "Support"}
      ]

      assert %{functions: [%{name: "mj_kept"}], skipped: ["mj_aside"]} =
               Api.from_scan(annotations, [fact("mj_kept")])
    end

    test "a function clang sees without prose raises rather than coming out mute" do
      assert_raise RuntimeError, ~r/mj_unwritten/, fn ->
        Api.from_scan([], [fact("mj_unwritten")])
      end
    end

    test "the merge takes the prose the headers carry now" do
      metadata = %{functions: [%{name: "mj_x", doc: "Old.", section: "Old heading"}]}
      annotations = [%{name: "mj_x", doc: "New.", section: "New heading"}]

      assert %{functions: [%{doc: "New.", section: "New heading"}]} =
               Api.merged(metadata, annotations)
    end

    test "a function the metadata names and the headers do not raises" do
      metadata = %{functions: [%{name: "mj_gone", doc: "", section: nil}]}

      assert_raise RuntimeError, ~r/mj_gone/, fn -> Api.merged(metadata, []) end
    end
  end

  describe "reading a struct" do
    test "a pointer field carries the extent mjxmacro.h gives it" do
      geom_pos = Enum.find(members("mjModel"), &(&1.name == "geom_pos"))

      assert geom_pos.kind == :array
      assert geom_pos.element == {:f64, "mjtNum"}
      assert geom_pos.dims == {"ngeom", "3"}
    end

    test "a dimension that is a model member says so" do
      # `body_user` is `nbody × nuser_body`, and `nuser_body` is the model's.
      body_user = Enum.find(members("mjModel"), &(&1.name == "body_user"))

      assert body_user.dims == {"nbody", "nuser_body@model"}
    end

    test "a struct-typed member crosses as a map of its fields" do
      options = Enum.find(members("mjModel"), &(&1.name == "opt"))
      assert options.kind == :struct
      assert options.struct == "mjOption"

      contacts = Enum.find(members("mjData"), &(&1.name == "contact"))
      assert contacts.kind == :struct_array
      assert contacts.struct == "mjContact"
    end
  end

  defp all_functions, do: Api.read!(@project).functions

  # Everything the rule reads, with nothing decided: `c_src/overrides.json` as an
  # empty file would be it.
  defp manifest(overrides \\ %{}) do
    Map.merge(
      %{
        hand_written: [],
        except: %{},
        notes: %{},
        lengths: %{},
        reads: MapSet.new(),
        returns: %{}
      },
      overrides
    )
  end

  # The least a function can be: clang saw a name, a `void`, no arguments.
  defp fact(name) do
    %{
      name: name,
      variadic: false,
      returns: %{spelling: "void", canonical: "void", array: nil},
      parameters: []
    }
  end

  defp members(struct) do
    Header.struct_members!(headers(), struct)
  end

  defp headers do
    dir =
      System.cmd("elixir", [Path.join(@project, "scripts/prepare_mujoco.exs"), "--print-dir"])
      |> elem(0)
      |> String.trim()

    Path.join(dir, "include")
  end

  defp function!(function), do: function
end
