defmodule ExMujoco.ElementTest do
  # A spec's elements — `mjsBody`, `mjsGeom`, a `mjsDefault` — cross as
  # references: the handle remembers which struct it was obtained as and keeps
  # the spec alive, because the element lives in the tree that spec owns.
  use ExUnit.Case, async: true

  alias ExMujoco.{Api, Spec, Types}

  @xml """
  <mujoco>
    <worldbody>
      <body name="arm"><geom name="arm_geom" size="0.1" mass="1"/></body>
    </worldbody>
  </mujoco>
  """

  @child """
  <mujoco model="sub">
    <worldbody>
      <body name="other" pos="1 2 3">
        <frame name="f"><geom name="other_geom" size="0.1" mass="1"/></frame>
      </body>
    </worldbody>
  </mujoco>
  """

  setup do
    {:ok, spec} = Spec.parse_string(@xml)
    %{spec: spec}
  end

  describe "an element of a spec" do
    test "is found by name, and the calls take the handle", %{spec: spec} do
      arm = Api.mjs_findBody(spec, "arm")

      assert is_reference(arm)

      # `mjs_setName` takes any element: what it wants is the base pointer every
      # element struct starts with.
      assert Api.mjs_setName(arm, "limb") == 0
      assert Api.mjs_findBody(spec, "limb") != nil
      assert Api.mjs_findBody(spec, "arm") == nil
    end

    test "answers nil when no element of that name is there", %{spec: spec} do
      assert Api.mjs_findBody(spec, "nobody") == nil
    end

    test "is added to a body, with no default class", %{spec: spec} do
      arm = Api.mjs_findBody(spec, "arm")

      ball = Api.mjs_addGeom(arm, nil)
      assert Api.mjs_setName(ball, "ball") == 0

      # The walk is MuJoCo's own: `mjs_firstElement` and `mjs_nextElement`,
      # around the tree the spec owns.
      assert length(geoms(spec)) == 2
    end

    test "has the default class it is given", %{spec: spec} do
      arm = Api.mjs_findBody(spec, "arm")

      ball = Api.mjs_addGeom(arm, Api.mjs_getSpecDefault(spec))
      assert is_reference(ball)
    end

    test "a base element becomes a concrete one through the cast that names it", %{spec: spec} do
      base = Api.mjs_findElement(spec, Types.Obj.body(), "arm")

      assert Api.mjs_asBody(base) != nil
      assert Api.mjs_asGeom(base) == nil
    end

    test "an element of another type is refused, naming both", %{spec: spec} do
      geom = Api.mjs_findElement(spec, Types.Obj.geom(), "arm_geom")

      error = assert_raise ArgumentError, fn -> Api.mjs_addGeom(geom, nil) end

      assert error.message =~ "mjsBody"
      assert error.message =~ "mjsElement"
    end

    test "a name already taken by its own kind is refused", %{spec: spec} do
      arm = Api.mjs_findBody(spec, "arm")
      second = Api.mjs_addGeom(arm, nil)

      # A geom may share its name with a body; it may not with a geom.
      assert Api.mjs_setName(second, "arm") == 0
      assert Api.mjs_setName(second, "arm_geom") == -1
    end

    test "is deleted by the spec it belongs to", %{spec: spec} do
      geom = Api.mjs_findElement(spec, Types.Obj.geom(), "arm_geom")

      assert Api.mjs_delete(spec, geom) == 0

      {:ok, model} = Spec.compile(spec)
      assert ExMujoco.Model.ngeom(model) == 0
    end

    test "a mesh filled in memory with a built-in shape compiles into one", %{spec: spec} do
      mesh = Api.mjs_addMesh(spec, nil)
      assert Api.mjs_setName(mesh, "ball") == 0

      # `mjs_makeMesh` fills the mesh with a `mjtMeshBuiltin` and its parameters:
      # a sphere takes the subdivision level, and nothing else.
      assert Api.mjs_makeMesh(
               mesh,
               Types.MeshBuiltin.builtin_sphere(),
               <<2.0::float-64-native>>,
               1
             ) == 0

      {:ok, model} = Spec.compile(spec)
      assert ExMujoco.Model.nmesh(model) == 1
      assert ExMujoco.Model.mesh_vertnum(model) |> ExMujoco.Tensor.to_list() == [162]
      assert ExMujoco.Model.mesh_facenum(model) |> ExMujoco.Tensor.to_list() == [320]
    end

    test "the handle keeps the spec alive after the caller drops it" do
      parent = self()

      {pid, ref} =
        spawn_monitor(fn ->
          {:ok, spec} = Spec.parse_string(@xml)
          send(parent, {:body, Api.mjs_findBody(spec, "arm")})
        end)

      # The value crosses as a message from a process the suite is still
      # scheduling, so the wait is generous.
      assert_receive {:body, arm}, 5_000
      assert_receive {:DOWN, ^ref, :process, ^pid, :normal}
      :erlang.garbage_collect()

      # The process that made the spec is gone; the element it named is not.
      assert Api.mjs_getParent(arm) != nil
    end
  end

  describe "an element's place in the tree" do
    test "the name it was found by is the name it answers", %{spec: spec} do
      arm = Api.mjs_findBody(spec, "arm")

      assert ExMujoco.Element.name(arm) == "arm"
    end

    test "the spec it is in is the handle it was found through", %{spec: spec} do
      arm = Api.mjs_findBody(spec, "arm")

      assert ExMujoco.Element.spec(arm) == spec
    end

    test "an attached element is in the parent's spec, and comes from the child's" do
      parent = spec!(@xml)
      {:ok, child} = Spec.parse_string(@child)
      frame = Api.mjs_findElement(child, Types.Obj.frame(), "f")
      arm = Api.mjs_findBody(parent, "arm")

      attached = Api.mjs_attach(arm, frame, "sub_", "")

      # MuJoCo moved the frame into the parent's tree under its new name, so the
      # origin spec is the one that defined it, not the one that holds it now.
      assert ExMujoco.Element.name(attached) == "sub_f"
      assert ExMujoco.Element.spec(attached) == parent

      origin = ExMujoco.Element.origin_spec(attached)

      refute origin == parent
      assert Spec.get(origin, :body, "other", :pos) == [1.0, 2.0, 3.0]
    end
  end

  describe "a body turned into a frame" do
    @nested """
    <mujoco>
      <worldbody>
        <body name="holder" pos="0 0 1">
          <geom name="holder_geom" size="0.1" mass="1"/>
          <body name="arm">
            <joint name="hinge" type="hinge"/>
            <geom name="arm_geom" size="0.1" mass="1"/>
          </body>
        </body>
      </worldbody>
    </mujoco>
    """

    test "the body is out of the tree and its children are the frame's" do
      spec = spec!(@nested)

      frame = ExMujoco.Element.to_frame(Api.mjs_findBody(spec, "arm"))

      # The frame has no name — the body's went with the body — and the body
      # itself is one MuJoCo detached.
      assert ExMujoco.Element.name(frame) == ""
      assert Api.mjs_findBody(spec, "arm") == nil

      {:ok, model} = Spec.compile(spec)

      # The world and the holder are the bodies left; the joint and both geoms
      # are still there, the arm's now under the frame.
      assert ExMujoco.Model.nbody(model) == 2
      assert ExMujoco.Model.njnt(model) == 1
      assert ExMujoco.Model.ngeom(model) == 2
    end

    test "the world body has no parent for a frame to hang off", %{spec: spec} do
      assert_raise ArgumentError, "the world body cannot become a frame: it has no parent", fn ->
        ExMujoco.Element.to_frame(Api.mjs_findBody(spec, "world"))
      end
    end

    test "an element that is not a body is refused by its type", %{spec: spec} do
      # A geom found by name comes as the base `mjsElement`, as every generic
      # finder answers: not a body, and the sentence names what came.
      geom = Api.mjs_findElement(spec, Types.Obj.geom(), "arm_geom")

      assert_raise ArgumentError, "expected a mjsBody, got a mjsElement", fn ->
        ExMujoco.Element.to_frame(geom)
      end
    end
  end

  defp spec!(xml) do
    {:ok, spec} = Spec.parse_string(xml)
    spec
  end

  defp geoms(spec), do: walk(spec, Api.mjs_firstElement(spec, Types.Obj.geom()))

  defp walk(_spec, nil), do: []
  defp walk(spec, element), do: [element | walk(spec, Api.mjs_nextElement(spec, element))]
end
