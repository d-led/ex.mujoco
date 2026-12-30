defmodule Mix.Tasks.ExMujoco.Coverage do
  @shortdoc "Judges what of MuJoCo a caller can reach through this package"

  @moduledoc """
  What of MuJoCo a caller can reach through `ex_mujoco`, judged from clang's
  AST of the MuJoCo headers and from the functions the compiled package exports.

      $ mix ex_mujoco.coverage
      $ mix ex_mujoco.coverage --json
      $ mix ex_mujoco.coverage --json --out coverage.json
      $ mix ex_mujoco.coverage --clang /opt/homebrew/opt/llvm/bin/clang

  `docs/coverage.md` says which C function is bound to a name; this says whether
  the thing behind it can be done: a signature a NIF can carry, a field that is
  readable or writable, a struct that is reachable at all, and the rules behind
  each verdict. `--json` prints the report and the cross-check with the
  generator's own header scan as one JSON document.

  `--out FILE` writes the report to a file instead of stdout — Mix prints the
  compile step's own note before a task runs, so a `--json` document piped from
  stdout has that line in front of it.

  Needs `clang` on the path — the JSON AST dump, no libclang binding — and the
  headers `scripts/prepare_mujoco.exs` prepared, where the generator reads them.
  """
  use Mix.Task

  alias ExMujoco.Coverage
  alias ExMujoco.Coverage.Clang
  alias ExMujoco.Gen.Header

  @impl Mix.Task
  def run(argv) do
    {opts, rest, invalid} =
      OptionParser.parse(argv, strict: [json: :boolean, clang: :string, out: :string])

    if invalid != [] or rest != [] do
      Mix.raise("usage: mix ex_mujoco.coverage [--json] [--out FILE] [--clang PATH]")
    end

    project = File.cwd!()
    clang = Keyword.get(opts, :clang, "clang")

    unless Clang.available?(clang) do
      Mix.raise("""
      #{clang} was not found.

      The coverage judgement reads MuJoCo's declarations as clang preprocesses
      them. Install clang, or name one with --clang PATH.
      """)
    end

    headers = Path.join(mujoco_dir!(project), "include")
    declarations = Clang.read(headers, clang: clang)
    surface = Coverage.surface(project)
    report = Coverage.judge(declarations, surface)
    cross_check = Coverage.cross_check(declarations, report, Header.read(headers).functions)

    output =
      if opts[:json] do
        JSON.encode!(%{report: report, cross_check: cross_check}) <> "\n"
      else
        Coverage.to_markdown(report, cross_check: cross_check)
      end

    case opts[:out] do
      nil -> IO.write(output)
      path -> File.write!(path, output)
    end
  end

  defp mujoco_dir!(project_dir) do
    script = Path.join(project_dir, "scripts/prepare_mujoco.exs")
    {dir, 0} = System.cmd("elixir", [script, "--print-dir"])
    String.trim(dir)
  end
end
