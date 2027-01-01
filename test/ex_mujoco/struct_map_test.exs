defmodule ExMujoco.StructMapTest do
  use ExUnit.Case, async: false

  # A struct a caller writes crosses as the map the same struct is read as:
  # keyed by the names MuJoCo's headers give, with the fields the map names
  # changed and MuJoCo's own defaults for the rest.

  alias ExMujoco.{Tensor, Types}

  # The joint's range is in radians, so a length range taken from it is the
  # number the model says, not a converted one.
  @arm_xml """
  <mujoco>
    <compiler angle="radian"/>
    <worldbody>
      <body name="arm">
        <joint name="hinge" type="hinge" range="-1 1"/>
        <geom type="capsule" fromto="0 0 0 0 0 1" size="0.05"/>
      </body>
    </worldbody>
    <actuator><motor name="m" joint="hinge"/></actuator>
  </mujoco>
  """

  @ball_xml """
  <mujoco>
    <worldbody>
      <geom name="floor" type="plane" size="5 5 0.1"/>
      <body name="ball" pos="0 0 0.5">
        <freejoint/>
        <geom name="ball_geom" type="sphere" size="0.1" mass="1"/>
      </body>
    </worldbody>
  </mujoco>
  """

  describe "a length range option" do
    test "the defaults are the ones mj_defaultLROpt fills in" do
      option = ExMujoco.default_length_range_options()

      assert option.mode == Types.LRMode.muscle()
      assert option.useexisting == 1
      assert option.uselimit == 0
      assert option.accel == 20.0
      assert option.maxforce == 0.0
      assert option.timeconst == 1.0
      assert option.timestep == 0.01
      assert option.inttotal == 10.0
      assert option.interval == 2.0
      assert option.tolrange == 0.05
    end

    test "the range of a limited joint is written into the actuator's" do
      {:ok, model} = ExMujoco.load_string(@arm_xml)
      data = ExMujoco.data(model)

      assert ExMujoco.Model.actuator_lengthrange(model) |> Tensor.to_list() == [[0.0, 0.0]]

      assert :ok ==
               ExMujoco.set_length_range(data, 0, mode: Types.LRMode.all(), uselimit: 1)

      assert ExMujoco.Model.actuator_lengthrange(model) |> Tensor.to_list() == [[-1.0, 1.0]]
    end

    test "the default mode processes muscles, so a motor's range is left as it was" do
      {:ok, model} = ExMujoco.load_string(@arm_xml)
      data = ExMujoco.data(model)

      assert :ok == ExMujoco.set_length_range(data, 0)

      assert ExMujoco.Model.actuator_lengthrange(model) |> Tensor.to_list() == [[0.0, 0.0]]
    end

    test "a name that is not a field of mjLROpt is an argument error" do
      {:ok, model} = ExMujoco.load_string(@arm_xml)

      assert_raise ArgumentError, "mjLROpt has no field accl", fn ->
        ExMujoco.set_length_range(ExMujoco.data(model), 0, %{accl: 20.0})
      end
    end

    test "a value of another kind than the field's is an argument error" do
      {:ok, model} = ExMujoco.load_string(@arm_xml)

      assert_raise ArgumentError, "mode is an integer field", fn ->
        ExMujoco.set_length_range(ExMujoco.data(model), 0, %{mode: 1.5})
      end
    end

    test "an index that is not an actuator is MuJoCo's own error" do
      {:ok, model} = ExMujoco.load_string(@arm_xml)

      assert_raise ExMujoco.Error, ~r/invalid actuator index/, fn ->
        ExMujoco.set_length_range(ExMujoco.data(model), 3, mode: Types.LRMode.all())
      end
    end
  end

  describe "a contact written by hand" do
    setup do
      {:ok, model} = ExMujoco.load_string(@ball_xml)
      %{data: ExMujoco.data(model)}
    end

    test "is in the data's contact list, a field at a time", %{data: data} do
      contact = %{
        dist: -0.05,
        pos: [0.0, 0.0, 0.25],
        frame: [0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        geom: [0, 1],
        dim: 3
      }

      assert ExMujoco.add_contact(data, contact) == :ok
      assert ExMujoco.Data.ncon(data) == 1

      [written] = ExMujoco.Data.contact(data)

      assert_in_delta written.dist, -0.05, 1.0e-9
      assert written.pos == [0.0, 0.0, 0.25]
      assert written.geom == [0, 1]
      assert written.dim == 3
    end

    test "is gone after the next collision pass, which fills the list itself", %{data: data} do
      assert ExMujoco.add_contact(data, %{geom: [0, 1], dim: 3}) == :ok

      assert ExMujoco.forward(data) == :ok
      assert ExMujoco.Data.ncon(data) == 0
    end

    test "a name that is not a field of mjContact is an argument error", %{data: data} do
      assert_raise ArgumentError, "mjContact has no field distance", fn ->
        ExMujoco.add_contact(data, %{distance: -0.05})
      end
    end
  end

  describe "the log configuration" do
    setup do
      # MuJoCo's global, not a model's: what this test changes, it changes for
      # every model on the node, so it is put back.
      before = ExMujoco.log_config()
      on_exit(fn -> ExMujoco.set_log_config(before) end)
      %{before: before}
    end

    test "is the one mju_getLogConfig answers", %{before: config} do
      assert config.logto_console == 1
      assert config.logto_file == 1
      assert config.logfile == "MUJOCO_LOG.TXT"
      assert config.topics == 0
    end

    test "a change keeps the fields it does not name" do
      assert ExMujoco.set_log_config(logto_file: false) == :ok

      config = ExMujoco.log_config()

      assert config.logto_file == 0
      assert config.logto_console == 1
      assert config.logfile == "MUJOCO_LOG.TXT"
    end

    test "the path is text, and one too long for the field is an argument error" do
      assert ExMujoco.set_log_config(logfile: "/tmp/ex_mujoco.log") == :ok
      assert ExMujoco.log_config().logfile == "/tmp/ex_mujoco.log"

      assert_raise ArgumentError, "logfile holds at most 1023 characters", fn ->
        ExMujoco.set_log_config(logfile: String.duplicate("x", 1024))
      end
    end

    test "a field name that is not an atom is an argument error" do
      assert_raise ArgumentError, ~r/are atoms, not "topics"/, fn ->
        ExMujoco.set_log_config(%{"topics" => 0})
      end
    end
  end
end
