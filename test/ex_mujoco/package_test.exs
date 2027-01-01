defmodule ExMujoco.PackageTest do
  use ExUnit.Case, async: true

  # Everything the build reads out of the package directory. `mujoco.version` was
  # the one left out, and a dependency that cannot compile is not a package.
  @read_by_the_build %{
    "the project" => "mix.exs",
    "the pin" => "mujoco.version",
    "the version" => "VERSION",
    "the unix build" => "Makefile",
    "the windows build" => "Makefile.win"
  }

  @directories_the_build_needs ~w(lib c_src scripts)

  test "the package ships every file the build reads" do
    entries = Mix.Project.config() |> Keyword.fetch!(:package) |> Keyword.fetch!(:files)

    for {what, file} <- @read_by_the_build do
      assert file in entries, "#{what} is read by the build, and #{file} is not in package files"
    end

    for directory <- @directories_the_build_needs do
      assert directory in entries, "#{directory} is built from, and it is not in package files"
    end
  end

  # `Makefile` builds `c_src/*.cpp` by glob; Windows has no glob, so
  # `Makefile.win` names every translation unit and every header by hand. A
  # file only one of the two names builds here and fails the Windows link with
  # the symbols missing — a CI round trip for a line that belongs in the diff.
  test "the Windows build names every file of c_src the Unix build compiles or includes" do
    makefile_win = Path.expand("../../Makefile.win", __DIR__) |> File.read!()

    # `preload.cpp` is a library of its own, built by its own target: it is
    # named in `Makefile.win`, and it is the one unit the NIF does not link.
    units =
      Path.wildcard(Path.expand("../../c_src/*.{cpp,hpp}", __DIR__))
      |> Enum.map(&Path.basename/1)
      |> Enum.reject(&(&1 == "preload.cpp"))

    for unit <- units do
      assert String.contains?(makefile_win, unit),
             "Makefile.win does not name #{unit}: the Windows build would omit it"
    end
  end
end
