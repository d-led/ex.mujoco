defmodule ExMujoco.FieldsTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Types

  @fixture Path.join(__DIR__, "../fixtures/pendulum.xml")

  setup do
    {:ok, model} = ExMujoco.load_xml(@fixture)
    %{model: model, data: ExMujoco.data(model)}
  end

  describe "a scalar field" do
    test "answers the number MuJoCo holds", %{model: model} do
      assert ExMujoco.Model.nq(model) == 1
      assert ExMujoco.Model.nbody(model) == 2
      assert ExMujoco.Model.ngeom(model) == 2
    end

    test "a data scalar is read from the data, not the model", %{data: data} do
      # `nefc` is mjData's: zero constraints before a forward pass on a free arm.
      assert ExMujoco.Data.nefc(data) == 0
      assert ExMujoco.Data.ncon(data) == 0
    end
  end

  describe "an array field" do
    test "carries its shape and its element type", %{model: model} do
      geom_size = ExMujoco.Model.geom_size(model)

      assert geom_size.type == :f64
      assert geom_size.shape == {2, 3}
      assert ExMujoco.Tensor.to_list(geom_size) == [[5.0, 5.0, 0.1], [0.05, 0.05, 0.5]]
    end

    test "an n × 1 array is a vector, not a matrix", %{data: data} do
      qpos = ExMujoco.Data.qpos(data)

      assert qpos.shape == {1}
      assert ExMujoco.Tensor.to_list(qpos) == [0.0]
    end

    test "an int array is int32", %{model: model} do
      parent = ExMujoco.Model.body_parentid(model)

      assert parent.type == :i32
      assert ExMujoco.Tensor.to_list(parent) == [0, 0]
    end

    test "a data array dimensioned by the model finds the model's size", %{data: data} do
      # `xpos` is `nbody × 3`, and `nbody` is the model's.
      assert ExMujoco.Data.xpos(data).shape == {2, 3}
      assert ExMujoco.Data.qvel(data).shape == {1}
    end

    test "reading copies, so the value does not change under the reader",
         %{data: data} do
      ExMujoco.forward(data)
      held = ExMujoco.Data.qpos(data)
      [start] = ExMujoco.Tensor.to_list(held)

      for _ <- 1..50, do: ExMujoco.step(data)

      assert ExMujoco.Tensor.to_list(held) == [start]
      refute ExMujoco.Tensor.to_list(ExMujoco.Data.qpos(data)) == [start]
    end

    test "an int64 array is i64", %{model: model} do
      tex_adr = ExMujoco.Model.tex_adr(model)

      assert tex_adr.type == :i64
      assert tex_adr.shape == {ExMujoco.Model.ntex(model)}
    end
  end

  describe "a char buffer" do
    test "answers the names MuJoCo wrote, one binary of 0-terminated strings", %{model: model} do
      names = ExMujoco.Model.names(model)

      assert byte_size(names) == ExMujoco.Model.nnames(model)
      assert "pendulum" in String.split(names, <<0>>, trim: true)
    end

    test "an empty table is an empty binary", %{model: model} do
      assert byte_size(ExMujoco.Model.text_data(model)) == ExMujoco.Model.ntextdata(model)
      assert ExMujoco.Model.text_data(model) == <<>>
    end
  end

  describe "a 64-bit unsigned field" do
    test "answers the hash the compile left, the same on the model and its data", %{
      model: model,
      data: data
    } do
      signature = ExMujoco.Model.signature(model)

      # A `uint64_t`: an unsigned number, so the answer is never negative.
      assert signature >= 0 and signature < 0x1_0000_0000_0000_0000
      assert ExMujoco.Data.signature(data) == signature
    end
  end

  describe "a struct-valued field" do
    test "is a map of its fields, a number or a list of them each", %{model: model} do
      opt = ExMujoco.Model.opt(model)

      assert opt.timestep == 0.002
      assert opt.gravity == [0.0, 0.0, -9.81]
      assert opt.integrator == Types.Integrator.euler()
      assert opt.o_solref == [0.02, 1.0]
    end

    test "the options a model was compiled with, not the spec's defaults", %{model: model} do
      xml = """
      <mujoco>
        <option timestep="0.01"/>
        <worldbody><geom name="floor" type="plane" size="1 1 0.1"/></worldbody>
      </mujoco>
      """

      {:ok, slow} = ExMujoco.load_string(xml)

      assert ExMujoco.Model.opt(slow).timestep == 0.01
      assert ExMujoco.Model.opt(model).timestep == 0.002
    end

    test "a nested struct is a nested map", %{model: model} do
      vis = ExMujoco.Model.vis(model)

      assert Map.keys(vis) |> Enum.sort() == [:global, :headlight, :map, :quality, :rgba, :scale]
      assert vis.headlight.active == 1
      assert length(vis.headlight.ambient) == 3
      assert is_list(vis.rgba.fog)
    end

    test "an array of structs is one map per element", %{data: data} do
      for _ <- 1..5, do: ExMujoco.step(data)

      contacts = ExMujoco.Data.contact(data)

      assert length(contacts) == ExMujoco.Data.ncon(data)
      assert Enum.all?(contacts, &(length(&1.friction) == 5))
      assert Enum.all?(contacts, &(&1.geom == [0, 1] or &1.geom == [1, 0]))
    end

    test "a contact's distance is the penetration depth the step found" do
      xml = """
      <mujoco>
        <worldbody>
          <geom name="floor" type="plane" size="5 5 0.1"/>
          <body name="ball" pos="0 0 0.05"><freejoint/>
            <geom name="ball_geom" type="sphere" size="0.1" mass="1"/>
          </body>
        </worldbody>
      </mujoco>
      """

      {:ok, ball} = ExMujoco.load_string(xml)
      data = ExMujoco.data(ball)
      ExMujoco.forward(data)

      assert [contact] = ExMujoco.Data.contact(data)
      assert_in_delta contact.dist, -0.05, 1.0e-9
      assert contact.dim == 3

      # The force `contact_force/2` answers is the one the contact names.
      assert ExMujoco.contact_force(data, 0)
             |> ExMujoco.Tensor.to_list()
             |> Enum.any?(&(&1 != 0.0))
    end

    test "the data's timers count the steps, one map per mjtTimer", %{data: data} do
      for _ <- 1..5, do: ExMujoco.step(data)

      timers = ExMujoco.Data.timer(data)

      assert length(timers) == Types.Timer.mjntimer()
      assert Enum.at(timers, Types.Timer.step()).number >= 5
      assert is_float(Enum.at(timers, Types.Timer.step()).duration)
    end

    test "the warnings are one map per mjtWarning, zero on a quiet model", %{data: data} do
      ExMujoco.forward(data)
      warnings = ExMujoco.Data.warning(data)

      assert length(warnings) == Types.Warning.mjnwarning()
      assert Enum.all?(warnings, &(&1.number == 0))
    end

    test "the defaults MuJoCo fills in are what a model with no option in its MJCF carries" do
      xml = """
      <mujoco>
        <worldbody><geom name="floor" type="plane" size="1 1 0.1"/></worldbody>
      </mujoco>
      """

      {:ok, plain} = ExMujoco.load_string(xml)

      assert ExMujoco.Model.opt(plain) == ExMujoco.default_options()

      assert Map.keys(ExMujoco.Model.vis(plain)) |> Enum.sort() ==
               Map.keys(ExMujoco.default_visual()) |> Enum.sort()
    end
  end

  describe "a field the package does not expose" do
    test "is not a function here at all", %{model: model} do
      # `mjModel.buffer` is the arena everything else points into; MuJoCo gives
      # it no extent, so it is not a field a caller can read.
      refute function_exported?(ExMujoco.Model, :buffer, 1)
      assert is_integer(ExMujoco.Model.nbuffer(model))
    end
  end
end
