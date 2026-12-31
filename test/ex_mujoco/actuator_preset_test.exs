defmodule ExMujoco.ActuatorPresetTest do
  # MuJoCo's `mjs_setTo*` calls configure an actuator from its kind and
  # parameters: they answer the message of what is wrong, `""` when nothing is,
  # and the damping arguments are optional in C — a null pointer is "not given",
  # which `nil` stands for here.
  use ExUnit.Case, async: true

  alias ExMujoco.{Api, Model, Spec, Tensor, Types}

  @xml """
  <mujoco>
    <worldbody>
      <body name="arm"><joint name="hinge" type="hinge"/><geom size="0.1" mass="1"/></body>
    </worldbody>
    <actuator>
      <motor name="engine" joint="hinge"/>
    </actuator>
  </mujoco>
  """

  setup do
    {:ok, spec} = Spec.parse_string(@xml)
    element = Api.mjs_findElement(spec, Types.Obj.actuator(), "engine")

    %{spec: spec, actuator: Api.mjs_asActuator(element)}
  end

  # A binary of doubles, as a `double[n]` argument crosses.
  defp doubles(values) do
    for value <- values, into: <<>>, do: <<value::float-native-size(64)>>
  end

  describe "a position servo" do
    test "takes the stiffness it is given, and nothing else", %{spec: spec, actuator: actuator} do
      assert Api.mjs_setToPosition(actuator, 20.0, nil, nil, nil, 0.0) == ""

      {:ok, model} = Spec.compile(spec)
      [gainprm] = Model.actuator_gainprm(model) |> Tensor.to_list()
      [biasprm] = Model.actuator_biasprm(model) |> Tensor.to_list()

      assert Enum.take(gainprm, 1) == [20.0]
      assert Enum.take(biasprm, 3) == [0.0, -20.0, 0.0]
    end

    test "takes damping as a value the caller hands in", %{spec: spec, actuator: actuator} do
      assert Api.mjs_setToPosition(actuator, 20.0, doubles([0.5]), nil, nil, 0.0) == ""

      {:ok, model} = Spec.compile(spec)
      [biasprm] = Model.actuator_biasprm(model) |> Tensor.to_list()

      assert Enum.at(biasprm, 2) == -0.5
    end

    test "is told that a damping value and a damping ratio are one or the other", %{
      actuator: actuator
    } do
      assert Api.mjs_setToPosition(actuator, 20.0, doubles([0.5]), doubles([1.0]), nil, 0.0) ==
               "kv and dampratio cannot both be defined"
    end

    test "answers MuJoCo's own message when a value is not one it takes", %{actuator: actuator} do
      assert Api.mjs_setToPosition(actuator, 20.0, doubles([-1.0]), nil, nil, 0.0) =~
               "kv cannot be negative"
    end

    test "refuses a damping value of the wrong size by name", %{actuator: actuator} do
      error =
        assert_raise ArgumentError, fn ->
          Api.mjs_setToPosition(actuator, 20.0, <<1.0::float-native-size(32)>>, nil, nil, 0.0)
        end

      assert error.message =~ "kv: double[1]"
      assert error.message =~ "8 bytes"
    end
  end

  describe "a DC motor" do
    test "needs a positive motor constant", %{actuator: actuator} do
      assert dc_motor(actuator, []) =~ "motor constant K must be positive"
    end

    test "takes its terms as the numbers they are", %{spec: spec, actuator: actuator} do
      assert dc_motor(actuator, motorconst: doubles([1.0, 1.0])) == ""

      [gainprm] = compiled(spec, &Model.actuator_gainprm/1)

      # The factory's gain terms: the resistance the call was given, then the
      # motor constant out of the term.
      assert Enum.take(gainprm, 2) == [1.0, 1.0]
    end

    test "takes cogging as its three numbers", %{spec: spec, actuator: actuator} do
      assert dc_motor(actuator,
               motorconst: doubles([1.0, 1.0]),
               cogging: doubles([0.2, 6.0, 1.5])
             ) == ""

      [biasprm] = compiled(spec, &Model.actuator_biasprm/1)

      assert Enum.take(biasprm, 3) == [0.2, 6.0, 1.5]
    end
  end

  # `mjs_setToDCMotor` with resistance 1 and whatever terms the case names; every
  # other term is `nil`, the null pointer C reads as "not given".
  defp dc_motor(actuator, terms) do
    terms = Map.new(terms)

    Api.mjs_setToDCMotor(
      actuator,
      terms[:motorconst],
      1.0,
      terms[:nominal],
      terms[:saturation],
      terms[:inductance],
      terms[:cogging],
      terms[:controller],
      terms[:thermal],
      terms[:lugre],
      Types.CtrlInput.vel()
    )
  end

  defp compiled(spec, field) do
    {:ok, model} = Spec.compile(spec)
    field.(model) |> Tensor.to_list()
  end
end
