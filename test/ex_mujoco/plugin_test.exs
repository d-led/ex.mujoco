defmodule ExMujoco.PluginTest do
  use ExUnit.Case, async: false

  alias ExMujoco.{Api, Error}

  # MuJoCo keeps global tables a plugin fills: plugins, resource providers and
  # encoders. A stock build fills none — the libraries that would are the
  # plugins themselves — so what a test can see here is the empty table, the
  # lookups that miss, and what loading a directory does with a library that
  # registers nothing. `async: false` because loading one is a global of the
  # library's, not of the test.

  describe "the plugin table" do
    test "a stock MuJoCo registers no plugin, and a slot or a name misses" do
      assert Api.mjp_pluginCount() == 0
      assert ExMujoco.plugins() == []
      assert ExMujoco.plugin_at_slot(0) == nil
      assert ExMujoco.plugin("mujoco.elasticity.cable") == nil
    end
  end

  describe "the resource provider table" do
    test "a stock MuJoCo registers no provider, and a slot or a scheme misses" do
      assert Api.mjp_resourceProviderCount() == 0
      assert ExMujoco.resource_providers() == []
      assert ExMujoco.resource_provider_at_slot(1) == nil
      assert ExMujoco.resource_provider("http://example.com/a.png") == nil
    end

    test "a name with no scheme in it is no provider's match" do
      assert ExMujoco.resource_provider("a.png") == nil
    end
  end

  describe "the encoder table" do
    test "a stock MuJoCo registers no encoder" do
      assert ExMujoco.encoder("model.xml", "application/xml") == nil
      assert ExMujoco.encoder("model.obj") == nil
    end
  end

  describe "loading a directory of plugin libraries" do
    setup do
      directory =
        Path.join(
          System.tmp_dir!(),
          "ex_mujoco_plugins_#{System.unique_integer([:positive])}"
        )

      File.mkdir_p!(directory)

      on_exit(fn ->
        # A library the process has loaded cannot be deleted on Windows: the
        # copy one case makes stays in the temp directory there.
        File.rm_rf(directory)
      end)

      %{directory: directory}
    end

    test "a directory with no library in it registers nothing", %{directory: directory} do
      reports = ExMujoco.load_plugin_libraries(directory)

      # MuJoCo's scan does not check the handle `FindFirstFile` answers, and a
      # failed search answers INVALID_HANDLE_VALUE rather than null: on Windows
      # one uninitialised entry is read and reported, with a name that is no
      # file. Nothing is registered either way.
      if windows?(), do: assert(length(reports) == 1), else: assert(reports == [])
      assert Enum.all?(reports, &(&1.count == 0 and &1.first == -1))
    end

    test "a directory that is not there registers nothing" do
      reports =
        ExMujoco.load_plugin_libraries(
          Path.join(System.tmp_dir!(), "ex_mujoco_no_such_directory")
        )

      assert Enum.all?(reports, &(&1.count == 0 and &1.first == -1))
    end

    test "a library that registers no plugin is reported as one that registered none",
         %{directory: directory} do
      # MuJoCo's own library is a library this process can load a second time:
      # it carries no registration, so the report is a load that added nothing.
      name = "copied" <> suffix!()
      File.cp!(mujoco_library(), Path.join(directory, name))

      assert [report] = ExMujoco.load_plugin_libraries(directory)
      assert report.library == name
      assert report.first == -1
      assert report.count == 0
    end

    test "a file that is not a library is MuJoCo's own error", %{directory: directory} do
      # All three suffixes, so the case says the same thing on every platform:
      # the scan looks for the one its loader opens.
      for suffix <- ~w(.dylib .so .dll) do
        File.write!(Path.join(directory, "notalib" <> suffix), "not a library")
      end

      if windows?() do
        # `LoadLibraryA`'s failure is not checked on Windows: the file is
        # skipped and reported as a library that registered nothing.
        reports = ExMujoco.load_plugin_libraries(directory)

        assert reports != []
        assert Enum.all?(reports, &(&1.count == 0 and &1.first == -1))
      else
        assert_raise Error, ~r/notalib/, fn ->
          ExMujoco.load_plugin_libraries(directory)
        end
      end
    end
  end

  # The platform whose loader MuJoCo's scan does not check the answers of.
  defp windows?, do: match?({:win32, _}, :os.type())

  # The suffix `mj_loadAllPluginLibraries` scans a directory for, which is the
  # one the platform's loader opens.
  defp suffix! do
    case :os.type() do
      {:unix, :darwin} -> ".dylib"
      {:win32, _} -> ".dll"
      _ -> ".so"
    end
  end

  # The MuJoCo library priv carries, under whatever name this platform's build
  # gave it: the largest file there that is not one of this package's own NIFs.
  defp mujoco_library do
    priv = :code.priv_dir(:ex_mujoco) |> to_string()

    priv
    |> File.ls!()
    |> Enum.map(&Path.join(priv, &1))
    |> Enum.filter(&(File.regular?(&1) and not String.contains?(&1, "ex_mujoco_")))
    |> Enum.max_by(&File.stat!(&1).size)
  end
end
