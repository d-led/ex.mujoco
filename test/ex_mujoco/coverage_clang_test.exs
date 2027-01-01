defmodule ExMujoco.CoverageClangTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Coverage
  alias ExMujoco.Coverage.Clang
  alias ExMujoco.Gen.Api

  @project Path.expand("../..", __DIR__)

  # The judgement against the headers this build fetched, with clang reading
  # them. A machine without clang still runs every other test; these say why
  # they did not run rather than failing.
  if not Clang.available?() do
    @moduletag skip: "clang is not on the path"
  end

  setup_all do
    headers = Path.join(prepared_dir(), "include")
    declarations = Clang.read(headers)
    surface = Coverage.surface(@project)
    report = Coverage.judge(declarations, surface)

    cross_check = Coverage.cross_check(declarations, report, Api.read!(@project).functions)

    %{report: report, declarations: declarations, cross_check: cross_check}
  end

  test "every function is accounted for exactly once", %{report: report} do
    functions = report.functions

    counted =
      length(functions.generated) +
        length(functions.by_hand) +
        length(functions.bindable) +
        map_size(functions.blocked)

    assert counted == functions.total
  end

  test "the state elements that write a field make that field writable", %{report: report} do
    data = report.fields["mjData"]

    assert data.writable["ctrl"] == "ctrl"
    assert data.writable["qpos"] == "qpos"
    assert data.writable["qacc_warmstart"] == "warmstart"
    assert data.unwritten_elements == []
  end

  test "a struct-valued member is a field, and the struct's own fields are its map", %{
    report: report
  } do
    assert "opt" not in report.fields["mjModel"].unreadable
    assert "vis" not in report.fields["mjModel"].unreadable
    assert "contact" not in report.fields["mjData"].unreadable

    # `mj_defaultOption` is bound and names the struct, and `Model.opt/1` reads
    # the same `mjOption` off a compiled model.
    assert "mj_defaultOption" in report.structs["mjOption"].named_by
  end

  test "the capabilities the headers support are judged yes, and the gaps no", %{report: report} do
    assert verdict(report, "drive actuators") == :yes
    assert verdict(report, "apply an external Cartesian force or torque") == :yes
    assert verdict(report, "read sensor data") == :yes
    assert verdict(report, "read contacts") == :yes

    assert verdict(
             report,
             "change a model parameter in memory (friction, mass, payload)"
           ) == :yes

    # A built-in shape is `mjs_makeMesh`; a mesh of arbitrary vertices goes
    # through a VFS the compile looks in, so both roads are bound.
    assert verdict(report, "a mesh built in memory") == :yes
    assert verdict(report, "an image from raw bytes in memory") == :yes

    assert verdict(
             report,
             "read or set simulation options (timestep, gravity, integrator, solver)"
           ) == :yes
  end

  test "the generator and clang agree on a typedef'd callback and a struct by value", %{
    cross_check: cross_check
  } do
    disagreeing = Map.new(cross_check.disagreements, &{&1.name, &1})

    # `mjfPluginLibraryLoadCallback` and `mjrRect` are things clang names outright;
    # the header scan read both as integers until its by-value fallback became
    # `:opaque`, and a binding for either would not have compiled.
    refute Map.has_key?(disagreeing, "mj_loadAllPluginLibraries")
    refute Map.has_key?(disagreeing, "mjr_rectangle")
  end

  test "where they disagree, the call is one the overrides hold back on purpose", %{
    cross_check: cross_check
  } do
    held_back =
      @project
      |> Path.join("c_src/overrides.json")
      |> File.read!()
      |> JSON.decode!()
      |> Map.fetch!("except")

    disagreeing = Enum.map(cross_check.disagreements, & &1.name)

    # Nothing is left unbound because the two readings argue: each of these the
    # generator would bind and `except` names with its reason.
    assert disagreeing != []
    assert Enum.all?(disagreeing, &Map.has_key?(held_back, &1))
  end

  test "the metadata is what clang sees, function for function", %{cross_check: cross_check} do
    assert cross_check.missing == []
    assert cross_check.extra == []
  end

  defp verdict(report, name) do
    Enum.find_value(report.capabilities, fn capability ->
      if capability.name == name, do: capability.verdict
    end)
  end

  defp prepared_dir do
    System.cmd("elixir", [Path.join(@project, "scripts/prepare_mujoco.exs"), "--print-dir"])
    |> elem(0)
    |> String.trim()
  end
end
