defmodule ExMujoco.PrepareMujocoTest do
  use ExUnit.Case, async: true

  # `scripts/prepare_mujoco.exs` stages the library the NIF loads at run time, and
  # the Makefiles call it as a script. What it stages was once written only when
  # nothing was there yet, so a tree that had built one MuJoCo kept that MuJoCo's
  # library while the NIF was rebuilt against the next one's headers, and the
  # loader refused the pair.
  @script "scripts/prepare_mujoco.exs"

  setup do
    tmp = Path.join(System.tmp_dir!(), "ex_mujoco_stage_#{System.unique_integer([:positive])}")
    File.mkdir_p!(tmp)
    on_exit(fn -> File.rm_rf(tmp) end)
    {:ok, tmp: tmp}
  end

  test "a MuJoCo after another one replaces the library it left in priv", %{tmp: tmp} do
    priv = Path.join(tmp, "priv")

    stage!(prepared!(Path.join(tmp, "first"), "first"), priv)
    assert staged(priv) == "first"

    stage!(prepared!(Path.join(tmp, "second"), "second"), priv)
    assert staged(priv) == "second"
  end

  defp stage!(dir, priv) do
    {_output, 0} =
      System.cmd("elixir", [@script, "--ensure", "--priv", priv], env: [{"MUJOCO_DIR", dir}])
  end

  # What `complete?/1` accepts — `include/mujoco/mujoco.h` and a library under
  # `lib/` — in the shape each platform's `stage/2` reads. The contents say which
  # MuJoCo the files came from.
  defp prepared!(dir, contents) do
    write!(dir, "include/mujoco/mujoco.h", contents)

    case :os.type() do
      {:win32, _} ->
        write!(dir, "lib/mujoco.lib", contents)
        write!(dir, "bin/mujoco.dll", contents)

      {:unix, :darwin} ->
        write!(dir, "lib/libmujoco.9.9.9.dylib", contents)
        write!(dir, "framework/Versions/A/libmujoco.9.9.9.dylib", contents)
        File.mkdir_p!(Path.join(dir, "framework/Versions/A/Resources"))

      _ ->
        write!(dir, "lib/libmujoco.so.9.9.9", contents)
    end

    dir
  end

  defp write!(dir, path, contents) do
    file = Path.join(dir, path)
    File.mkdir_p!(Path.dirname(file))
    File.write!(file, contents)
  end

  defp staged(priv) do
    path =
      case :os.type() do
        {:win32, _} -> "mujoco.dll"
        {:unix, :darwin} -> "mujoco.framework/Versions/A/libmujoco.9.9.9.dylib"
        _ -> "libmujoco.so.9.9.9"
      end

    priv |> Path.join(path) |> File.read!()
  end
end
