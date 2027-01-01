defmodule ExMujocoTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Types.State

  @fixture Path.join(__DIR__, "fixtures/pendulum.xml")

  describe "loading a model" do
    test "a file with a hinge becomes a model with one coordinate" do
      assert {:ok, model} = ExMujoco.load_xml(@fixture)

      assert ExMujoco.Model.nq(model) == 1
      assert ExMujoco.Model.nv(model) == 1
      assert ExMujoco.Model.nbody(model) == 2
      assert ExMujoco.Model.ngeom(model) == 2
    end

    test "the same model from memory" do
      xml = File.read!(@fixture)

      assert {:ok, model} = ExMujoco.load_string(xml)
      assert ExMujoco.Model.nq(model) == 1
    end

    test "a model MuJoCo will not parse is an error naming what is wrong" do
      assert {:error, %ExMujoco.Error{message: message}} =
               ExMujoco.load_string("<mujoco><worldbody><body></worldbody></mujoco>")

      assert message =~ ~r/error|Error/
    end

    test "a file that is not there is an error, not a crash" do
      assert {:error, %ExMujoco.Error{}} = ExMujoco.load_xml("/nonexistent/model.xml")
    end
  end

  describe "stepping" do
    setup do
      {:ok, model} = ExMujoco.load_xml(@fixture)
      %{model: model, data: ExMujoco.data(model)}
    end

    test "the arm falls from its out-of-balance pose", %{data: data} do
      ExMujoco.forward(data)
      at_rest = angle(data)

      for _ <- 1..250, do: ExMujoco.step(data)

      refute_in_delta angle(data), at_rest, 0.01
    end

    test "a forward pass alone does not move the state", %{data: data} do
      ExMujoco.forward(data)
      before = ExMujoco.Data.qpos(data)

      for _ <- 1..10, do: ExMujoco.forward(data)

      assert ExMujoco.Data.qpos(data) == before
    end

    test "reset puts the arm back where the model starts", %{data: data} do
      ExMujoco.forward(data)
      start = ExMujoco.Data.qpos(data)

      for _ <- 1..50, do: ExMujoco.step(data)
      ExMujoco.reset(data)

      assert ExMujoco.Data.qpos(data) == start
    end
  end

  describe "state" do
    setup do
      {:ok, model} = ExMujoco.load_xml(@fixture)
      %{model: model, data: ExMujoco.data(model)}
    end

    test "a state read before stepping, and written back, is the same state",
         %{model: model, data: data} do
      ExMujoco.forward(data)
      saved = ExMujoco.state(data)
      angle_before = angle(data)

      for _ <- 1..50, do: ExMujoco.step(data)
      refute_in_delta angle(data), angle_before, 0.001

      :ok = ExMujoco.put_state(data, State.integration(), saved)

      assert angle(data) == angle_before
      assert byte_size(saved) == 8 * ExMujoco.state_size(model)
    end

    test "a narrower signature is a smaller state", %{model: model, data: data} do
      physics = State.physics()

      assert ExMujoco.state_size(model, physics) < ExMujoco.state_size(model)
      assert byte_size(ExMujoco.state(data, physics)) == 8 * ExMujoco.state_size(model, physics)
    end

    test "a state of the wrong length is refused", %{data: data} do
      # An argument of the wrong shape is an `ArgumentError`: nothing MuJoCo
      # said, just a binary that is not the size the signature implies.
      assert_raise ArgumentError, fn ->
        ExMujoco.put_state(data, State.integration(), <<0.0::float-64>>)
      end
    end
  end

  describe "the library" do
    test "is the version its headers are" do
      # The library and the headers that generated the bindings are the same
      # MuJoCo or the numbers on either side of the border describe different
      # physics. Which version that is, is `mujoco.version`'s statement and the
      # next test's; a literal here would be a third copy of it to keep in step,
      # and was one: this file said 4.0.1 while the branch pinned 3.13.0.
      assert ExMujoco.version() == ExMujoco.header_version()
    end

    test "is the version the pin names" do
      # MuJoCo numbers a release `major * 1_000_000 + minor * 1_000 + patch`. The
      # pin is a third statement of the version, beside the library's and the
      # headers', and a build against anything else disagrees here rather than
      # answering confidently about the wrong physics.
      [major, minor, patch] =
        ExMujoco.mujoco_version() |> String.split(".") |> Enum.map(&String.to_integer/1)

      assert ExMujoco.version() == major * 1_000_000 + minor * 1_000 + patch
    end
  end

  describe "a sensor's history" do
    @history """
    <mujoco>
      <worldbody>
        <body name="arm" pos="0 0 0">
          <joint name="j" type="hinge" axis="0 1 0"/>
          <geom name="arm_geom" pos="0.1 0 0" size="0.05" mass="1"/>
        </body>
      </worldbody>
      <sensor>
        <jointpos name="angle" joint="j" nsample="4" interp="linear"/>
      </sensor>
    </mujoco>
    """

    setup do
      {:ok, model} = ExMujoco.load_string(@history)
      %{model: model, data: ExMujoco.data(model)}
    end

    test "a time between two samples is their linear interpolation", %{data: data} do
      samples =
        for _ <- 1..6 do
          # A step reads the sensors at the time it starts from and then
          # advances the clock, so the sample belongs to the time before it.
          sample = {ExMujoco.Data.time(data), angle(data)}
          ExMujoco.step(data)
          sample
        end

      [{t0, v0}, {t1, v1}] = Enum.take(samples, -2)

      assert [between] =
               ExMujoco.read_sensor(data, 0, (t0 + t1) / 2, 1) |> ExMujoco.Tensor.to_list()

      assert_in_delta between, (v0 + v1) / 2, 1.0e-12
    end

    test "the interpolation the sensor names is what -1 asks for", %{data: data} do
      for _ <- 1..6, do: ExMujoco.step(data)

      time = ExMujoco.Data.time(data) - 0.001

      assert ExMujoco.read_sensor(data, 0, time, -1) == ExMujoco.read_sensor(data, 0, time, 1)
    end

    test "a sensor that keeps no history answers its current reading", %{model: model} do
      xml = String.replace(@history, ~s( nsample="4" interp="linear"), "")
      {:ok, plain} = ExMujoco.load_string(xml)
      data = ExMujoco.data(plain)

      for _ <- 1..6, do: ExMujoco.step(data)

      current = ExMujoco.Data.sensordata(data) |> ExMujoco.Tensor.to_list()

      assert ExMujoco.read_sensor(data, 0, ExMujoco.Data.time(data), 1)
             |> ExMujoco.Tensor.to_list() == current

      assert ExMujoco.Model.sensor_history(model) |> ExMujoco.Tensor.to_list() == [[4, 1]]
    end

    test "a sensor the model does not have is refused, naming the count", %{data: data} do
      error = assert_raise ArgumentError, fn -> ExMujoco.read_sensor(data, 7, 0.0, 1) end

      assert error.message =~ "sensor 7 is not in this model: it has 1 sensor(s)"
    end
  end

  describe "seeding a history buffer" do
    @seeded """
    <mujoco>
      <worldbody>
        <body name="arm" pos="0 0 0">
          <joint name="j" type="hinge" axis="0 1 0"/>
          <geom name="arm_geom" size="0.1" mass="1"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="motor" joint="j" nsample="4" interp="linear"/>
      </actuator>
      <sensor>
        <jointpos name="angle" joint="j" nsample="4" interp="linear"/>
      </sensor>
    </mujoco>
    """

    @times [0.0, 0.01, 0.02, 0.03]
    @values [1.0, 2.0, 3.0, 4.0]

    setup do
      {:ok, model} = ExMujoco.load_string(@seeded)
      %{model: model, data: ExMujoco.data(model)}
    end

    test "an actuator's control history is what the samples say", %{model: model, data: data} do
      :ok = ExMujoco.init_ctrl_history(data, 0, binary(@times), binary(@values))

      assert ExMujoco.Api.mj_readCtrl(model, data, 0, 0.015, 1) == 2.5
    end

    test "a sensor's history is what the samples say", %{data: data} do
      :ok = ExMujoco.init_sensor_history(data, 0, binary(@times), binary(@values), 0.0)

      assert ExMujoco.read_sensor(data, 0, 0.015, 1) |> ExMujoco.Tensor.to_list() == [2.5]
    end

    test "a sample array of another length is refused, by the count the model states", %{
      data: data
    } do
      error =
        assert_raise ArgumentError, fn ->
          ExMujoco.init_ctrl_history(data, 0, nil, binary([1.0, 2.0]))
        end

      assert error.message =~ "expected 4 float64 values, got 16 bytes"
    end

    test "no times keeps the times the buffer holds", %{model: model, data: data} do
      :ok = ExMujoco.init_ctrl_history(data, 0, binary(@times), binary(@values))
      :ok = ExMujoco.init_ctrl_history(data, 0, nil, binary([5.0, 6.0, 7.0, 8.0]))

      assert ExMujoco.Api.mj_readCtrl(model, data, 0, 0.015, 1) == 6.5
    end

    test "a buffer the model does not have is refused, naming what is missing" do
      xml = String.replace(@seeded, ~s( nsample="4" interp="linear"), "")
      {:ok, plain} = ExMujoco.load_string(xml)

      error =
        assert_raise ArgumentError, fn ->
          ExMujoco.init_ctrl_history(ExMujoco.data(plain), 0, nil, binary(@values))
        end

      assert error.message =~ "actuator 0 has no history buffer"
    end
  end

  describe "a state of another signature" do
    setup do
      {:ok, model} = ExMujoco.load_xml(@fixture)
      %{model: model, data: ExMujoco.data(model)}
    end

    test "is the elements the signature names out of a wider one", %{data: data} do
      ExMujoco.forward(data)
      whole = ExMujoco.state(data, State.integration())

      extracted = ExMujoco.extract_state(data, whole, State.integration(), State.physics())

      assert extracted == ExMujoco.state(data, State.physics())
    end

    test "a state of another length is refused", %{data: data} do
      assert_raise ArgumentError, fn ->
        ExMujoco.extract_state(data, <<0.0::float-64>>, State.integration(), State.physics())
      end
    end
  end

  defp binary(numbers), do: for(value <- numbers, into: <<>>, do: <<value::float-64-native>>)

  defp angle(data) do
    data |> ExMujoco.Data.qpos() |> ExMujoco.Tensor.to_list() |> hd()
  end
end
