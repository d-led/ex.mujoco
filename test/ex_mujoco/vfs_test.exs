defmodule ExMujoco.VfsTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Api

  setup do
    dir = Path.join(System.tmp_dir!(), "ex_mujoco_vfs_#{System.unique_integer([:positive])}")
    File.mkdir_p!(dir)
    File.write!(Path.join(dir, "mesh.stl"), "solid\n")
    on_exit(fn -> File.rm_rf!(dir) end)
    %{dir: dir}
  end

  describe "a VFS is a resource of its own" do
    test "a file added from a directory is found, and gone once deleted", %{dir: dir} do
      vfs = ExMujoco.Vfs.new()

      assert Api.mj_containsFileVFS(vfs, dir, "mesh.stl") == 0
      assert Api.mj_addFileVFS(vfs, dir, "mesh.stl") == 0

      # It is held under the file's own name, whichever directory it came from.
      assert Api.mj_containsFileVFS(vfs, dir, "mesh.stl") == 1
      assert Api.mj_containsBufferVFS(vfs, "mesh.stl") == 1

      assert Api.mj_deleteFileVFS(vfs, "mesh.stl") == 0
      assert Api.mj_containsFileVFS(vfs, dir, "mesh.stl") == 0
      assert Api.mj_containsBufferVFS(vfs, "mesh.stl") == 0
    end

    test "a name nobody added is not found" do
      assert Api.mj_containsBufferVFS(ExMujoco.Vfs.new(), "nothing.bin") == 0
    end

    test "a file added from a buffer is found, and a model loaded out of it compiles" do
      {:ok, model} = ExMujoco.load_xml(Path.join(__DIR__, "../fixtures/pendulum.xml"))
      size = Api.mj_sizeModel(model)
      bytes = Api.mj_saveModel(model, "", size)
      vfs = ExMujoco.Vfs.new()

      assert Api.mj_addBufferVFS(vfs, "pendulum.mjb", bytes, byte_size(bytes)) == 0
      assert Api.mj_containsBufferVFS(vfs, "pendulum.mjb") == 1

      loaded = Api.mj_loadModel("pendulum.mjb", vfs)
      assert ExMujoco.Model.njnt(loaded) == ExMujoco.Model.njnt(model)
    end

    test "the same name twice is MuJoCo's answer 2, not a second file" do
      vfs = ExMujoco.Vfs.new()

      assert Api.mj_addBufferVFS(vfs, "one.bin", <<1, 2, 3>>, 3) == 0
      assert Api.mj_addBufferVFS(vfs, "one.bin", <<4, 5, 6>>, 3) == 2
    end

    test "a resource written to a path lands there as the bytes given", %{dir: dir} do
      path = Path.join(dir, "written.stl")
      bytes = "solid\n"

      {written, _error} =
        Api.mju_writeResource(path, bytes, byte_size(bytes), ExMujoco.Vfs.new(), 512)

      assert written == byte_size(bytes)
      assert File.read!(path) == bytes
    end

    test "the reference lives as long as a process holds it, not the one that made it", %{
      dir: dir
    } do
      parent = self()

      {pid, ref} =
        spawn_monitor(fn ->
          send(parent, {:vfs, ExMujoco.Vfs.new()})

          receive do
            :stop -> :ok
          end
        end)

      # The handle arrives as a message from a process the suite is still
      # scheduling, so the wait is generous: what is tested is that the
      # reference outlives that process, not how fast it is scheduled.
      assert_receive {:vfs, vfs}, 5_000
      send(pid, :stop)
      assert_receive {:DOWN, ^ref, :process, ^pid, :normal}
      :erlang.garbage_collect()

      # The process that initialised the `mjVFS` is gone; the reference is not.
      assert Api.mj_addFileVFS(vfs, dir, "mesh.stl") == 0
      assert Api.mj_containsBufferVFS(vfs, "mesh.stl") == 1
    end

    test "many of them are collected with their files, without a word", %{dir: dir} do
      for _ <- 1..200 do
        vfs = ExMujoco.Vfs.new()
        0 = Api.mj_addFileVFS(vfs, dir, "mesh.stl")
        assert Api.mj_containsBufferVFS(vfs, "mesh.stl") == 1
      end

      :erlang.garbage_collect()
    end

    test "the two calls that would wipe or free a VFS are held back" do
      # `mj_defaultVFS` would drop the files the reference carries; `mj_deleteVFS`
      # would free the memory the reference still releases.
      refute function_exported?(Api, :mj_defaultVFS, 1)
      refute function_exported?(Api, :mj_deleteVFS, 1)
    end
  end

  describe "a model whose assets are in memory" do
    test "a spec naming a mesh compiles against the VFS that holds it" do
      vfs = mesh_vfs("tet.stl")
      {:ok, spec} = ExMujoco.Spec.parse_string(mesh_mjcf())

      assert {:ok, model} = ExMujoco.Spec.compile(spec, vfs)
      assert ExMujoco.Model.nmesh(model) == 1
      assert ExMujoco.Model.ngeom(model) == 1
    end

    test "the same spec without the VFS fails, naming the file it could not read" do
      {:ok, spec} = ExMujoco.Spec.parse_string(mesh_mjcf())

      assert {:error, error} = ExMujoco.Spec.compile(spec)
      assert error.message =~ "tet.stl"
    end

    test "a model compiled from MJCF in memory takes the VFS too" do
      assert {:ok, model} = ExMujoco.load_string(mesh_mjcf(), mesh_vfs("tet.stl"))

      assert ExMujoco.Model.nmesh(model) == 1
    end

    test "the MJCF itself may live in the VFS, with its mesh beside it" do
      vfs = mesh_vfs("tet.stl")
      xml = mesh_mjcf()
      0 = Api.mj_addBufferVFS(vfs, "scene.xml", xml, byte_size(xml))

      assert {:ok, model} = ExMujoco.load_xml("scene.xml", vfs)
      assert ExMujoco.Model.nmesh(model) == 1

      assert {:ok, spec} = ExMujoco.Spec.parse_xml("scene.xml", vfs)
      assert {:ok, _model} = ExMujoco.Spec.compile(spec, vfs)
    end

    test "a recompile reads the assets the spec names out of the VFS as well" do
      vfs = mesh_vfs("tet.stl")
      {:ok, spec} = ExMujoco.Spec.parse_string(mesh_mjcf())
      {:ok, model} = ExMujoco.Spec.compile(spec, vfs)
      data = ExMujoco.data(model)

      assert :ok = ExMujoco.Spec.recompile(spec, model, data, vfs)
      assert ExMujoco.Model.nmesh(model) == 1
    end
  end

  # A tetrahedron as binary STL — the flavour MuJoCo's decoder reads: a facet
  # per face, a normal, three vertices, and the two bytes of attribute.
  defp tetrahedron do
    faces = [
      {{0.0, 0.0, -1.0}, [{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0}]},
      {{0.0, -1.0, 0.0}, [{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}]},
      {{-1.0, 0.0, 0.0}, [{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}]},
      {{1.0, 1.0, 1.0}, [{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}]}
    ]

    header = String.pad_trailing("ex_mujoco tetrahedron", 80, <<0>>)

    facets =
      Enum.map(faces, fn {normal, vertices} ->
        points =
          Enum.map([normal | vertices], fn {x, y, z} ->
            <<x::float-little-32, y::float-little-32, z::float-little-32>>
          end)

        Enum.join(points) <> <<0::16>>
      end)

    header <> <<length(faces)::little-32>> <> Enum.join(facets)
  end

  defp mesh_vfs(name) do
    vfs = ExMujoco.Vfs.new()
    stl = tetrahedron()
    0 = Api.mj_addBufferVFS(vfs, name, stl, byte_size(stl))
    vfs
  end

  defp mesh_mjcf do
    """
    <mujoco>
      <asset>
        <mesh name="tet" file="tet.stl"/>
      </asset>
      <worldbody>
        <geom type="mesh" mesh="tet" pos="0 0 5"/>
      </worldbody>
    </mujoco>
    """
  end
end
