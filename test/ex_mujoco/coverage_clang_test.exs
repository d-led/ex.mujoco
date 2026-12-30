defmodule ExMujoco.CoverageClangTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Coverage
  alias ExMujoco.Coverage.Clang
  alias ExMujoco.Gen.Header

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

    cross_check = Coverage.cross_check(declarations, report, Header.read(headers).functions)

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

  test "a by-value struct member has no getter and mjOption is unreachable", %{report: report} do
    assert "opt" in report.fields["mjModel"].unreadable
    assert report.structs["mjOption"].named_by == []
  end

  test "the capabilities the headers support are judged yes, and the gaps no", %{report: report} do
    assert verdict(report, "drive actuators") == :yes
    assert verdict(report, "apply an external Cartesian force or torque") == :yes
    assert verdict(report, "read sensor data") == :yes
    assert verdict(report, "read contacts") == :partial

    assert verdict(
             report,
             "change a model parameter in memory (friction, mass, payload)"
           ) == :no

    assert verdict(
             report,
             "read or set simulation options (timestep, gravity, integrator, solver)"
           ) == :no
  end

  test "clang corrects the generator's rule where a typedef hides a callback or a struct", %{
    cross_check: cross_check
  } do
    disagreeing = Map.new(cross_check.disagreements, &{&1.name, &1})

    assert disagreeing["mj_loadAllPluginLibraries"].clang == :callback
    assert disagreeing["mj_loadAllPluginLibraries"].generator

    assert disagreeing["mjr_rectangle"].clang == :by_value_struct
    assert disagreeing["mjr_rectangle"].generator
  end

  test "the header scan reads declarations in a branch clang does not take", %{
    cross_check: cross_check
  } do
    assert "mj__markStack" in cross_check.header_only
    assert "mj__freeStack" in cross_check.header_only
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
