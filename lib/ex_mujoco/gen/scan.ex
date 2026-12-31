defmodule ExMujoco.Gen.Scan do
  @moduledoc """
  MuJoCo's function declarations as libclang reads them, through `uv`.

  `scripts/scan_headers.py` is a uv script: its opening lines name the one
  dependency it has (`libclang`) and the Python it needs, so `uv run` puts both
  in a throwaway environment and nothing has to be installed for this.

  It runs on a developer's machine only. What it reads is committed as
  `c_src/api.json`, and `mix ex_mujoco.gen` — the step that turns the metadata
  into bindings, which CI runs — needs neither clang nor Python.
  """

  @doc """
  What clang sees in the headers under `include_dir`, in declaration order.

  Every function carries its name, whether it is variadic, and the return type
  and parameters as both spelled and resolved — the map `ExMujoco.Gen.Api`
  turns into the metadata.
  """
  @spec read(Path.t(), Path.t()) :: [map()]
  def read(project_dir, include_dir) do
    script = Path.join(project_dir, "scripts/scan_headers.py")

    script
    |> run(include_dir)
    |> JSON.decode!()
    |> Map.fetch!("functions")
    |> Enum.map(&function/1)
  end

  defp run(script, include_dir) do
    if System.find_executable("uv") == nil do
      raise """
      uv is not on the path.

      `mix ex_mujoco.scan` runs #{script} under it — https://docs.astral.sh/uv/
      installs one binary, and the script names its own dependencies.
      """
    end

    case System.cmd("uv", ["run", "--quiet", script, include_dir], stderr_to_stdout: true) do
      {output, 0} ->
        output

      {output, status} ->
        raise "#{Path.basename(script)} could not read #{include_dir} " <>
                "(exit #{status}):\n\n#{String.trim(output)}"
    end
  end

  defp function(fact) do
    %{
      name: fact["name"],
      variadic: fact["variadic"],
      returns: type(fact["returns"]),
      parameters: Enum.map(fact["parameters"], &parameter/1)
    }
  end

  defp parameter(fact) do
    %{
      name: fact["name"],
      array: fact["array"],
      spelling: fact["spelling"],
      canonical: fact["canonical"]
    }
  end

  defp type(fact) do
    %{spelling: fact["spelling"], canonical: fact["canonical"], array: fact["array"]}
  end
end
