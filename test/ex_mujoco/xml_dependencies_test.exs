defmodule ExMujoco.XmlDependenciesTest do
  use ExUnit.Case, async: true

  setup do
    dir = Path.join(System.tmp_dir!(), "ex_mujoco_deps_#{System.unique_integer([:positive])}")
    File.mkdir_p!(dir)
    on_exit(fn -> File.rm_rf!(dir) end)
    %{dir: dir}
  end

  describe "the files a model names" do
    test "are the XML itself, what it includes and the meshes its assets name", %{dir: dir} do
      write_model(dir)

      {:ok, files} = ExMujoco.xml_dependencies(Path.join(dir, "scene.xml"))

      assert Enum.map(files, &Path.basename/1) == ["scene.xml", "shared.xml", "tet.stl"]
      assert Enum.all?(files, &String.starts_with?(&1, dir))
    end

    test "a model that names no file is alone in its list" do
      fixture = Path.join(__DIR__, "../fixtures/pendulum.xml")

      assert ExMujoco.xml_dependencies(fixture) == {:ok, [fixture]}
    end

    test "a file that is not there is MuJoCo's own error" do
      missing = Path.join(System.tmp_dir!(), "no_model_#{System.unique_integer([:positive])}.xml")

      assert {:error, error} = ExMujoco.xml_dependencies(missing)
      assert error.message =~ "Could not open"
    end

    test "are all a VFS needs to load the same model with no disk at all", %{dir: dir} do
      write_model(dir, mesh: false)
      {:ok, files} = ExMujoco.xml_dependencies(Path.join(dir, "scene.xml"))

      vfs =
        Enum.reduce(files, ExMujoco.Vfs.new(), fn file, vfs ->
          bytes = File.read!(file)
          0 = ExMujoco.Api.mj_addBufferVFS(vfs, Path.basename(file), bytes, byte_size(bytes))
          vfs
        end)

      assert {:ok, model} = ExMujoco.load_xml("scene.xml", vfs)

      # The include is in the VFS too, so its default — a geom with no contact —
      # is what the compiled model carries.
      assert ExMujoco.Tensor.to_list(ExMujoco.Model.geom_contype(model)) == [0]
    end
  end

  # A scene that includes a file and, unless told not to, names a mesh: what a
  # model with assets on disk looks like.
  defp write_model(dir, opts \\ []) do
    asset =
      if Keyword.get(opts, :mesh, true) do
        """
        <asset>
          <mesh name="tet" file="tet.stl"/>
        </asset>
        """
      else
        ""
      end

    File.write!(Path.join(dir, "shared.xml"), """
    <mujoco>
      <default>
        <geom contype="0"/>
      </default>
    </mujoco>
    """)

    File.write!(Path.join(dir, "tet.stl"), "solid tet\n")

    File.write!(Path.join(dir, "scene.xml"), """
    <mujoco>
      <include file="shared.xml"/>
    #{asset}
      <worldbody>
        <geom name="floor" type="plane" size="1 1 0.1"/>
      </worldbody>
    </mujoco>
    """)
  end
end
