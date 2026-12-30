defmodule ExMujoco.ApiTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Api

  # `ExMujoco.Api` is generated: a binding for every function whose signature a
  # NIF can carry from the declaration alone. These pin the two ends of that
  # rule — a function of numbers, and a buffer the declaration sizes, which the
  # wrapper checks before the NIF reads it.

  describe "a function of numbers" do
    test "is the C function, one for one" do
      assert Api.mju_clip(2.0, 0.0, 1.0) == 1.0
      assert Api.mju_max(2.0, 3.0) == 3.0
    end

    test "a function the rule leaves out is not here at all" do
      # `mju_dot` reads two `const mjtNum*` of unstated length: a binary it
      # received could not be checked, so the rule leaves it alone.
      refute function_exported?(ExMujoco.Api, :mju_dot, 3)
    end
  end

  describe "a buffer the declaration sizes" do
    test "is a binary of that many values" do
      x = <<1.0::float-native-64, 0.0::float-native-64, 0.0::float-native-64>>
      y = <<0.0::float-native-64, 1.0::float-native-64, 0.0::float-native-64>>

      assert Api.mju_dot3(x, y) == 0.0
      assert Api.mju_norm3(x) == 1.0
    end

    test "of any other length is refused, by name, before the NIF is called" do
      error =
        assert_raise ArgumentError, fn ->
          Api.mju_dot3(<<1.0::float-native-64>>, <<1.0::float-native-64>>)
        end

      assert error.message =~ "vec1: mjtNum[3]"
      assert error.message =~ "takes 24 bytes, got 8"
    end
  end
end
