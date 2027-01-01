defmodule ExMujoco.SpecTest do
  use ExUnit.Case, async: true

  alias ExMujoco.{Data, Model, Spec, Tensor, Types}

  @fixture Path.join(__DIR__, "../fixtures/pendulum.xml")

  @box """
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 0.1"/>
      <body name="box" pos="0 0 1">
        <freejoint name="box_free"/>
        <geom name="box_geom" type="box" size="0.1 0.1 0.1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  """

  @hinge """
  <mujoco>
    <worldbody>
      <body name="arm" pos="0 0 0">
        <joint name="j" type="hinge" axis="0 1 0"/>
        <geom name="arm_geom" size="0.1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  """

  defp spec!(xml \\ @box) do
    {:ok, spec} = Spec.parse_string(xml)
    spec
  end

  defp step(model, steps) do
    data = ExMujoco.data(model)
    for _ <- 1..steps, do: ExMujoco.step(data)
    data
  end

  describe "a spec parsed from MJCF" do
    test "compiles into a model that steps" do
      spec = spec!()
      assert {:ok, model} = Spec.compile(spec)

      data = ExMujoco.data(model)
      before = Data.qpos(data) |> Tensor.to_list()
      for _ <- 1..10, do: ExMujoco.step(data)

      refute Data.qpos(data) |> Tensor.to_list() == before
    end

    test "answers MuJoCo's message when the file is not there" do
      assert {:error, %ExMujoco.Error{message: message}} = Spec.parse_xml("/nope.xml")
      assert message =~ "Error opening file"
    end
  end

  describe "options" do
    test "are what the spec reads back, element by element" do
      spec = spec!()

      :ok = Spec.set_option(spec, timestep: 0.004, gravity: [0.0, 0.0, -3.0])

      assert Spec.get_option(spec, :timestep) == 0.004
      assert Spec.get_option(spec, :gravity) == [0.0, 0.0, -3.0]
    end

    test "are the physics the compiled model steps with" do
      spec = spec!()
      :ok = Spec.set_option(spec, timestep: 0.004, gravity: [0.0, 0.0, 0.0])

      {:ok, model} = Spec.compile(spec)
      data = step(model, 10)

      assert_in_delta Data.time(data), 0.04, 1.0e-9
    end

    test "an array of the wrong length is refused, with the length it wants" do
      spec = spec!()

      assert_raise ArgumentError, ~r/holds 3 number/, fn ->
        Spec.set_option(spec, gravity: [0.0, 0.0])
      end
    end
  end

  describe "a field" do
    test "set on an element is what the compiled model carries" do
      spec = spec!()
      :ok = Spec.set(spec, :geom, "floor", friction: [0.7, 0.02, 0.001])

      assert Spec.get(spec, :geom, "floor", :friction) == [0.7, 0.02, 0.001]

      {:ok, model} = Spec.compile(spec)
      assert Model.geom_friction(model) |> Tensor.to_list() |> hd() == [0.7, 0.02, 0.001]
    end

    test "answers a number for a scalar and a list for an array" do
      spec = spec!()
      :ok = Spec.set(spec, :geom, "floor", priority: 2)

      assert Spec.get(spec, :geom, "floor", :priority) == 2.0
      assert is_list(Spec.get(spec, :geom, "floor", :size))
    end

    test "of a geom is the mass the compiled body carries" do
      spec = spec!()
      :ok = Spec.set(spec, :geom, "box_geom", mass: 3.5)

      {:ok, model} = Spec.compile(spec)
      assert Model.body_mass(model) |> Tensor.to_list() |> Enum.at(1) == 3.5
    end

    test "a string field is set and read as a string" do
      spec = spec!(@hinge)
      :ok = Spec.set(spec, :body, "arm", childclass: "main")
      assert Spec.get_string(spec, :body, "arm", :childclass) == "main"
    end

    test "a numeric read of a string field, and a string write of a numeric one, are refused" do
      spec = spec!(@hinge)

      assert_raise ArgumentError, ~r/not a numeric field/, fn ->
        Spec.get(spec, :body, "arm", :childclass)
      end

      assert_raise ArgumentError, ~r/not a string field/, fn ->
        Spec.set(spec, :body, "arm", mass: "heavy")
      end
    end
  end

  describe "a vector field" do
    test "a keyframe's qpos is a list of as many numbers as the model has degrees of freedom" do
      spec = spec!()
      :ok = Spec.add(spec, :key, nil, "home")

      :ok = Spec.set(spec, :key, "home", qpos: [0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0])

      assert Spec.get(spec, :key, "home", :qpos) == [0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0]

      {:ok, model} = Spec.compile(spec)
      assert Model.key_qpos(model) |> Tensor.to_list() == [[0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0]]
    end

    test "a body's userdata is a list of any length" do
      spec = spec!()
      :ok = Spec.set(spec, :body, "box", userdata: [1.5, -2.5, 3.5])

      assert Spec.get(spec, :body, "box", :userdata) == [1.5, -2.5, 3.5]
    end

    test "a texture's data is raw bytes, and MuJoCo compiles a picture out of them" do
      spec = Spec.new()

      :ok =
        Spec.add(spec, :texture, nil, "pixels",
          type: Types.Texture.mjtexture_2d(),
          width: 2,
          height: 2,
          nchannel: 3,
          data: <<255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255>>
        )

      {:ok, model} = Spec.compile(spec)
      assert Model.ntex(model) == 1
      assert Model.tex_width(model) |> Tensor.to_list() == [2]
    end

    test "a vector MuJoCo offers no getter for is written, and refused by name on read" do
      spec = spec!()
      :ok = Spec.add(spec, :mesh, nil, "ball")
      :ok = Spec.set(spec, :mesh, "ball", userface: [0, 1, 2])

      assert_raise ArgumentError,
                   ~r/'userface' of a mesh is a vector MuJoCo offers no getter for/,
                   fn ->
                     Spec.get(spec, :mesh, "ball", :userface)
                   end
    end

    test "a list of strings is written, and neither read nor given one string" do
      spec = spec!()
      :ok = Spec.add(spec, :flex, "world", "soft")
      :ok = Spec.set(spec, :flex, "soft", nodebody: ["a", "b"])

      assert_raise ArgumentError,
                   ~r/is a list of strings, and MuJoCo offers no getter for it/,
                   fn ->
                     Spec.get_string(spec, :flex, "soft", :nodebody)
                   end

      assert_raise ArgumentError, ~r/is a list of strings, not one string/, fn ->
        Spec.set(spec, :flex, "soft", nodebody: "a")
      end
    end
  end

  describe "adding and deleting" do
    test "a body and a geom are in the next compiled model" do
      spec = spec!()
      {:ok, model} = Spec.compile(spec)
      before = Model.nbody(model)

      :ok = Spec.add(spec, :body, "box", "tip", pos: [0.0, 0.0, 0.5], mass: 0.5)

      :ok =
        Spec.add(spec, :geom, "tip", "tip_geom",
          type: Types.Geom.sphere(),
          size: [0.05, 0.05, 0.05],
          mass: 0.1
        )

      assert Spec.get(spec, :body, "tip", :mass) == 0.5

      {:ok, model2} = Spec.compile(spec)
      assert Model.nbody(model2) == before + 1
    end

    test "a joint added to a body adds its degree of freedom" do
      {:ok, spec} = Spec.parse_xml(@fixture)
      {:ok, model} = Spec.compile(spec)

      :ok =
        Spec.add(spec, :joint, "arm", "second_hinge",
          type: Types.Joint.hinge(),
          axis: [1.0, 0.0, 0.0]
        )

      {:ok, model2} = Spec.compile(spec)
      assert Model.nv(model2) == Model.nv(model) + 1
    end

    test "an actuator and a sensor added to a spec drive and read the model" do
      spec = spec!(@hinge)

      :ok =
        Spec.add(spec, :actuator, nil, "motor",
          trntype: Types.Trn.joint(),
          gainprm: List.replace_at(List.duplicate(0.0, 10), 0, 10.0),
          ctrlrange: [-1.0, 1.0],
          forcelimited: 1,
          forcerange: [-10.0, 10.0],
          target: "j"
        )

      :ok =
        Spec.add(spec, :sensor, nil, "angle",
          type: Types.Sensor.jointpos(),
          objtype: Types.Obj.joint(),
          objname: "j"
        )

      assert Spec.get_string(spec, :actuator, "motor", :target) == "j"

      {:ok, model} = Spec.compile(spec)
      assert Model.nu(model) == 1
      assert Model.nsensordata(model) == 1

      data = ExMujoco.data(model)
      :ok = ExMujoco.put_state(data, Types.State.ctrl(), <<1.0::float-native-64>>)
      for _ <- 1..10, do: ExMujoco.step(data)

      assert [angle] = Data.sensordata(data) |> Tensor.to_list()
      assert angle > 0.0
    end

    test "a geom deleted from a spec is not in the next compiled model" do
      spec = spec!()
      {:ok, model} = Spec.compile(spec)

      :ok = Spec.delete(spec, :geom, "floor")

      {:ok, model2} = Spec.compile(spec)
      assert Model.ngeom(model2) == Model.ngeom(model) - 1
    end
  end

  describe "recompiling" do
    test "keeps the state across and steps with the spec's new option" do
      spec = spec!()
      {:ok, model} = Spec.compile(spec)
      data = ExMujoco.data(model)
      for _ <- 1..20, do: ExMujoco.step(data)

      time = Data.time(data)
      qpos = Data.qpos(data) |> Tensor.to_list()

      :ok = Spec.set_option(spec, timestep: 0.005)
      assert :ok = Spec.recompile(spec, model, data)

      assert Data.time(data) == time
      assert Data.qpos(data) |> Tensor.to_list() == qpos

      for _ <- 1..10, do: ExMujoco.step(data)
      assert_in_delta Data.time(data) - time, 0.05, 1.0e-9
    end

    test "brings a field change into the model already in hand" do
      spec = spec!()
      {:ok, model} = Spec.compile(spec)
      data = ExMujoco.data(model)

      :ok = Spec.set(spec, :geom, "floor", friction: [0.5, 0.01, 0.001])
      :ok = Spec.recompile(spec, model, data)

      assert Model.geom_friction(model) |> Tensor.to_list() |> hd() == [0.5, 0.01, 0.001]
    end

    test "refuses data that was not made from the model it is given with" do
      spec = spec!()
      {:ok, model} = Spec.compile(spec)
      {:ok, other} = Spec.compile(spec)
      other_data = ExMujoco.data(other)

      assert_raise ArgumentError, ~r/not made from this model/, fn ->
        Spec.recompile(spec, model, other_data)
      end
    end

    test "answers MuJoCo's message when the spec no longer compiles, and the spec still compiles again" do
      spec = spec!()
      {:ok, model} = Spec.compile(spec)
      data = ExMujoco.data(model)

      :ok = Spec.add(spec, :geom, "box", "broken", type: Types.Geom.mesh())

      assert {:error, %ExMujoco.Error{message: message}} = Spec.recompile(spec, model, data)
      assert message =~ "mesh"

      :ok = Spec.delete(spec, :geom, "broken")
      assert {:ok, _fresh} = Spec.compile(spec)
    end
  end

  describe "a spec built from nothing" do
    test "holds the body and geom it is given and falls under gravity" do
      spec = Spec.new()

      :ok = Spec.set_option(spec, timestep: 0.01, gravity: [0.0, 0.0, -9.81])
      :ok = Spec.add(spec, :body, "world", "box", pos: [0.0, 0.0, 1.0])

      :ok =
        Spec.add(spec, :geom, "box", "box_geom",
          type: Types.Geom.box(),
          size: [0.1, 0.1, 0.1],
          mass: 1.0
        )

      :ok = Spec.add(spec, :joint, "box", "box_free", type: Types.Joint.free())

      {:ok, model} = Spec.compile(spec)
      assert Model.nbody(model) == 2

      data = step(model, 10)
      assert [z | _] = Data.qpos(data) |> Tensor.to_list()
      assert z < 1.0
    end
  end

  describe "a name that is not in the spec" do
    test "is refused by kind and name" do
      spec = spec!()

      assert_raise ArgumentError, ~r/no geom named 'nope'/, fn ->
        Spec.set(spec, :geom, "nope", priority: 1)
      end
    end

    test "a field the kind does not have is refused, naming the fields it has" do
      spec = spec!()

      assert_raise ArgumentError, ~r/a geom has no field 'nonsense'/, fn ->
        Spec.set(spec, :geom, "floor", nonsense: 1)
      end
    end

    test "a kind that is not a spec element is refused, naming the kinds there are" do
      spec = spec!()

      assert_raise ArgumentError, ~r/unknown element kind :default/, fn ->
        Spec.set(spec, :default, "x", mass: 1.0)
      end
    end
  end

  describe "a spec attached into another" do
    @child """
    <mujoco model="sub">
      <worldbody>
        <body name="other" pos="1 2 3">
          <frame name="f"><geom name="other_geom" size="0.1" mass="1"/></frame>
        </body>
      </worldbody>
    </mujoco>
    """

    test "is found by the model name it carries" do
      spec = spec!()
      {:ok, child} = Spec.parse_string(@child)

      :ok = attach(spec, child)

      found = Spec.find_spec(spec, "sub")
      assert Spec.get(found, :body, "other", :pos) == [1.0, 2.0, 3.0]
    end

    test "a name no spec attached here carries is nil" do
      assert Spec.find_spec(spec!(), "nothing") == nil
    end
  end

  describe "the compiler's timers" do
    test "are zero before a compile and seconds after one" do
      spec = spec!()

      assert Spec.timers(spec) |> Tensor.to_list() ==
               List.duplicate(0.0, Types.CTimer.mjnctimer())

      {:ok, _model} = Spec.compile(spec)

      assert [total | _] = Spec.timers(spec) |> Tensor.to_list()
      assert total > 0.0
    end
  end

  describe "the compiler" do
    test "the defaults are degrees, the xyz sequence and the default length range" do
      compiler = Spec.compiler(spec!())

      assert compiler.degree == 1
      assert compiler.eulerseq == "xyz"
      assert compiler.autolimits == 1
      assert compiler.meshdir == ""
      assert compiler.texturedir == ""
      assert Map.get(compiler, :LRopt) == ExMujoco.default_length_range_options()
    end

    test "what the MJCF's compiler element says is what it compiles with" do
      compiler =
        Spec.compiler(
          spec!("""
          <mujoco>
            <compiler angle="radian" eulerseq="ZYX"/>
            <worldbody><geom name="floor" type="plane" size="1 1 0.1"/></worldbody>
          </mujoco>
          """)
        )

      assert compiler.degree == 0
      assert compiler.eulerseq == "ZYX"
    end
  end

  describe "an orientation" do
    test "nothing set is type quat with every axis zero" do
      assert Spec.default_orientation() == %{
               type: Types.Orientation.quat(),
               axisangle: [0.0, 0.0, 0.0, 0.0],
               xyaxes: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
               zaxis: [0.0, 0.0, 0.0],
               euler: [0.0, 0.0, 0.0]
             }
    end

    test "a quarter turn about x as Euler angles is the quaternion of that turn" do
      {:ok, [w, x, y, z]} =
        Spec.resolve_orientation(
          %{type: Types.Orientation.euler(), euler: [90.0, 0.0, 0.0]},
          true
        )

      assert_in_delta w, :math.cos(:math.pi() / 4), 1.0e-12
      assert_in_delta x, :math.sin(:math.pi() / 4), 1.0e-12
      assert y == 0.0 and z == 0.0
    end

    test "an axis and an angle is the same turn the same way round" do
      {:ok, euler} =
        Spec.resolve_orientation(
          %{type: Types.Orientation.euler(), euler: [0.0, 90.0, 0.0]},
          true
        )

      {:ok, axisangle} =
        Spec.resolve_orientation(
          %{type: Types.Orientation.axisangle(), axisangle: [0.0, 1.0, 0.0, 90.0]},
          true
        )

      assert Enum.all?(Enum.zip(euler, axisangle), fn {a, b} -> abs(a - b) < 1.0e-12 end)
    end

    test "the angles are radians unless degree says otherwise" do
      orientation = %{type: Types.Orientation.euler(), euler: [:math.pi() / 2, 0.0, 0.0]}

      assert {:ok, radians} = Spec.resolve_orientation(orientation)

      assert {:ok, degrees} =
               Spec.resolve_orientation(%{orientation | euler: [90.0, 0.0, 0.0]}, true)

      assert Enum.all?(Enum.zip(radians, degrees), fn {a, b} -> abs(a - b) < 1.0e-12 end)
    end

    test "a z axis of unit length is no turn at all" do
      assert {:ok, quat} =
               Spec.resolve_orientation(%{
                 type: Types.Orientation.zaxis(),
                 zaxis: [0.0, 0.0, 1.0]
               })

      assert quat == [1.0, 0.0, 0.0, 0.0]
    end

    test "an orientation of type quat names no alternative to resolve" do
      assert {:ok, [1.0, 0.0, 0.0, 0.0]} == Spec.resolve_orientation(%{})
    end

    test "an axis of no length is MuJoCo's own answer" do
      assert {:error, "axisangle too small"} ==
               Spec.resolve_orientation(%{
                 type: Types.Orientation.axisangle(),
                 axisangle: [0.0, 0.0, 0.0, 90.0]
               })
    end

    test "a sequence that is not x, y and z is MuJoCo's own answer" do
      assert {:error, "euler sequence can only contain x, y, z, X, Y, Z"} ==
               Spec.resolve_orientation(
                 %{type: Types.Orientation.euler(), euler: [90.0, 0.0, 0.0]},
                 true,
                 "abc"
               )
    end

    test "a sequence of another length than three axes is an argument error" do
      assert_raise ArgumentError, ~r/three axes/, fn ->
        Spec.resolve_orientation(%{}, false, "xy")
      end
    end

    test "a name that is not a field of mjsOrientation is an argument error" do
      assert_raise ArgumentError, "mjsOrientation has no field eulr", fn ->
        Spec.resolve_orientation(%{eulr: [90.0, 0.0, 0.0]})
      end
    end

    test "an axis array of another length is an argument error" do
      assert_raise ArgumentError, "euler holds 3 numbers, not 2", fn ->
        Spec.resolve_orientation(%{
          type: Types.Orientation.euler(),
          euler: [90.0, 0.0]
        })
      end
    end
  end

  # Attaches the child spec's frame into the spec's box body, which is how a
  # child spec becomes attached: `mjs_attach` takes a frame, and registers the
  # spec it came from.
  defp attach(spec, child) do
    frame = ExMujoco.Api.mjs_findElement(child, Types.Obj.frame(), "f")
    box = ExMujoco.Api.mjs_findBody(spec, "box")

    assert ExMujoco.Api.mjs_attach(box, frame, "sub_", "") != nil
    :ok
  end
end
