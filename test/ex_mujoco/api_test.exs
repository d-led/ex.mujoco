defmodule ExMujoco.ApiTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Api

  # `ExMujoco.Api` is generated: a binding for every function whose signature a
  # NIF can carry from the declaration alone. These pin the ends of that rule —
  # a function of numbers, a buffer the declaration sizes, and the buffers whose
  # length comes from an `int` parameter (and from `c_src/overrides.json` when
  # the declaration does not say).

  describe "a function of numbers" do
    test "is the C function, one for one" do
      assert Api.mju_clip(2.0, 0.0, 1.0) == 1.0
      assert Api.mju_max(2.0, 3.0) == 3.0
    end

    test "a function the rule leaves out is not here at all" do
      # `mju_printMat` prints `const mjtNum* mat` of `nrow × ncol`: nothing in
      # the signature or the overrides states that, so the rule leaves it alone.
      refute function_exported?(ExMujoco.Api, :mju_printMat, 3)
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

    test "a writable array of that size comes back as a binary" do
      # `mju_copy3` writes `mjtNum res[3]`; the caller hands in only the source.
      assert values(Api.mju_copy3(vector([10.0, 20.0, 30.0]))) == [10.0, 20.0, 30.0]
    end
  end

  describe "a buffer whose length an int parameter gives" do
    test "an output buffer is allocated and answered" do
      assert values(Api.mju_zero(3)) == [0.0, 0.0, 0.0]

      assert values(Api.mju_add(vector([1.0, 2.0, 3.0]), vector([10.0, 20.0, 30.0]), 3)) ==
               [11.0, 22.0, 33.0]
    end

    test "a length expression over the parameters is what is allocated" do
      # `mju_eye`'s `mat` is `n*n` — the table in `c_src/overrides.json` says so.
      assert values(Api.mju_eye(2)) == [1.0, 0.0, 0.0, 1.0]
    end

    test "a read-only buffer is checked against that length" do
      assert Api.mju_dot(vector([1.0, 2.0, 3.0]), vector([10.0, 20.0, 30.0]), 3) == 140.0
    end

    test "a buffer the function reads as well is an argument, updated and answered" do
      updated = Api.mju_addTo(vector([1.0, 1.0]), vector([10.0, 20.0]), 2)

      assert values(updated) == [11.0, 21.0]
    end

    test "a return value and a buffer answer as a tuple" do
      # `mju_normalize` normalizes in place and answers the length it divided by.
      {length, normalized} = Api.mju_normalize(vector([3.0, 4.0]), 2)

      assert length == 5.0
      assert Enum.map(values(normalized), &Float.round(&1, 6)) == [0.6, 0.8]
    end

    test "an in-place factorization fills the matrix it was given" do
      {rank, factor} = Api.mju_cholFactor(vector([4.0, 2.0, 2.0, 3.0]), 2, 1.0e-6)

      assert rank == 2
      assert Enum.map(values(factor), &Float.round(&1, 6)) == [2.0, 2.0, 1.0, 1.414214]
    end

    test "an in-place array is updated from the value handed in" do
      # `mju_addTo3` writes `res = res + vec`; the caller's `res` is an argument
      # because `c_src/overrides.json` names it in `reads`.
      assert values(Api.mju_addTo3(vector([1.0, 2.0, 3.0]), vector([10.0, 20.0, 30.0]))) ==
               [11.0, 22.0, 33.0]

      {length, normalized} = Api.mju_normalize3(vector([0.0, 3.0, 4.0]))
      assert length == 5.0
      assert Enum.map(values(normalized), &Float.round(&1, 6)) == [0.0, 0.6, 0.8]
    end

    test "a binary of the wrong length is refused, by name" do
      error =
        assert_raise ArgumentError, fn ->
          Api.mju_add(vector([1.0, 2.0, 3.0]), vector([1.0]), 3)
        end

      assert error.message =~ "vec2: mjtNum[n]"
      assert error.message =~ "takes 24 bytes, got 8"
    end
  end

  defp vector(values), do: for(value <- values, into: <<>>, do: <<value::float-native-64>>)
  defp values(binary), do: for(<<value::float-native-64 <- binary>>, do: value)
end
