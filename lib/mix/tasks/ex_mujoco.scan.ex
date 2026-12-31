defmodule Mix.Tasks.ExMujoco.Scan do
  @shortdoc "Reads MuJoCo's headers through libclang into c_src/api.json"

  @moduledoc """
  Reads the MuJoCo headers this build is against, through libclang, and writes
  the metadata the bindings are generated from to `c_src/api.json`.

      $ mix ex_mujoco.scan
      $ mix ex_mujoco.gen

  A developer's task: the scan runs `scripts/scan_headers.py` under `uv`, which
  needs Python and clang on this machine. Its output is committed, so the
  generation step — `mix ex_mujoco.gen`, and the `--check` CI runs — needs
  neither.

  Run it when the MuJoCo pin moves or when a header changes: the metadata is
  the signatures clang read, with the sentence and the heading the text pass
  finds above each declaration. `mix ex_mujoco.gen` fails if the two disagree
  about which functions exist, and says to run this.
  """
  use Mix.Task

  alias ExMujoco.Gen
  alias ExMujoco.Gen.Api
  alias ExMujoco.Gen.Header
  alias ExMujoco.Gen.Scan

  @impl Mix.Task
  def run(argv) do
    if argv != [] do
      Mix.raise("usage: mix ex_mujoco.scan")
    end

    project = File.cwd!()
    headers = Path.join([Gen.mujoco_dir!(project), "include"])

    facts = Scan.read(project, headers)
    annotations = headers |> Header.read() |> Map.fetch!(:functions)
    %{functions: functions, skipped: skipped} = Api.from_scan(annotations, facts)

    File.write!(Path.join(project, "c_src/api.json"), Api.to_json(%{functions: functions}))

    Mix.shell().info("ex_mujoco: wrote #{length(functions)} functions to c_src/api.json")

    Enum.each(skipped, fn name ->
      Mix.shell().info("  #{name}: declared in the header text, absent from this build")
    end)
  end
end
