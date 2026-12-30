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

  test "where they disagree, the generator is the stricter — a buffer of unstated length", %{
    cross_check: cross_check
  } do
    disagreeing = Map.new(cross_check.disagreements, &{&1.name, &1})

    # `mju_dot(const mjtNum* vec1, const mjtNum* vec2, int n)` decays to two
    # pointers in clang's type, so clang sees nothing to check; the generator
    # leaves it out, because a binary's length cannot be checked against it.
    # `mju_dot3`'s `const mjtNum vec[3]` states its extent in the declaration,
    # and is not among the unbound at all.
    assert disagreeing["mju_dot"].generator == false
    assert disagreeing["mju_dot"].clang == :bindable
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
