defmodule ExMujoco.ApiTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Api
  alias ExMujoco.Types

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
      # `mj_initCtrlHistory`'s `times` is as long as `m->actuator_history[2*id]`
      # says — a field indexed by a parameter, which no expression over the
      # parameters names — so the rule leaves the function alone.
      refute function_exported?(ExMujoco.Api, :mj_initCtrlHistory, 5)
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

  describe "a buffer whose length a product of int parameters gives" do
    test "a matrix shaped by its two counts" do
      # The transpose of a 2×3 is the 3×2, and the answer comes back 3×2.
      assert values(Api.mju_transpose(vector([1.0, 2.0, 3.0, 4.0, 5.0, 6.0]), 2, 3)) ==
               [1.0, 4.0, 2.0, 5.0, 3.0, 6.0]
    end

    test "a product is checked, by name, byte for byte" do
      error =
        assert_raise ArgumentError, fn ->
          Api.mju_transpose(vector([1.0, 2.0, 3.0]), 2, 3)
        end

      assert error.message =~ "mat: mjtNum[nr*nc]"
      assert error.message =~ "takes 48 bytes, got 24"
    end

    test "a matrix times a vector is sized by the row count" do
      mat = vector([1.0, 2.0, 3.0, 4.0, 5.0, 6.0])

      assert values(Api.mju_mulMatVec(mat, vector([1.0, 0.0, 1.0]), 2, 3)) == [4.0, 10.0]
    end

    test "a sum of products sizes a banded matrix, and the pair inverts" do
      # `(ntotal - ndense)*nband + ndense*ntotal` is 7 at (3, 2, 1), and the
      # two directions of the conversion are each other's inverse.
      dense = vector([1.0, 0.0, 2.0, 0.0, 3.0, 0.0, 4.0, 0.0, 5.0])
      band = Api.mju_dense2Band(dense, 3, 2, 1)

      assert byte_size(band) == 7 * 8

      assert values(Api.mju_band2Dense(band, 3, 2, 1, 0)) ==
               [1.0, 0.0, 0.0, 0.0, 3.0, 0.0, 4.0, 0.0, 5.0]
    end

    test "a contact force goes into the pyramid frame and comes back" do
      # `mju_encodePyramid` writes 2*(dim-1) slots of the 2*dim it is given, so
      # the tail reads as zeros rather than as the allocator had.
      mu = vector([0.5, 0.5])
      pyramid = Api.mju_encodePyramid(vector([1.0, 0.25, 0.0]), mu, 2)

      assert values(pyramid) == [0.75, 0.25, 0.0, 0.0]
      assert values(Api.mju_decodePyramid(pyramid, mu, 2)) == [1.0, 0.25, 0.0]
    end

    test "the sparse copy answers that the buffers were large enough" do
      # `mju_dense2sparse` answers 1 when `nnz` cannot hold the matrix and 0
      # when it did write the whole of it.
      dense = vector([1.0, 0.0, 2.0, 0.0, 3.0, 0.0, 4.0, 0.0, 5.0])

      {too_small, _res, _rownnz, _rowadr, _colind} = Api.mju_dense2sparse(dense, 3, 3, 3)
      {fits, res, rownnz, rowadr, colind} = Api.mju_dense2sparse(dense, 3, 3, 5)

      assert too_small == 1
      assert fits == 0
      assert values(res) == [1.0, 2.0, 3.0, 4.0, 5.0]
      assert ints(rownnz) == [2, 1, 2]
      assert ints(rowadr) == [0, 2, 3]
      assert ints(colind) == [0, 2, 1, 0, 2]
    end
  end

  describe "a spec is a resource of its own" do
    test "a failed compile leaves the compiler's own sentence in the spec" do
      {:ok, spec} =
        ExMujoco.Spec.parse_string(
          "<mujoco><worldbody><geom name='g' size='0.1' material='nope'/></worldbody></mujoco>"
        )

      assert {:error, %ExMujoco.Error{}} = ExMujoco.Spec.compile(spec)
      assert Api.mjs_getError(spec) =~ "material 'nope' not found in geom 0"
    end

    test "a clean spec has no error and no warnings, and an index past them is nil" do
      {:ok, spec} = ExMujoco.Spec.parse_string("<mujoco><worldbody/></mujoco>")

      assert Api.mjs_getError(spec) == ""
      assert Api.mjs_numWarnings(spec) == 0
      assert Api.mjs_isWarning(spec) == 0
      assert Api.mjs_getWarning(spec, 0) == nil
    end

    test "deep copy is a switch the spec answers 0 to" do
      {:ok, spec} = ExMujoco.Spec.parse_string("<mujoco><worldbody/></mujoco>")

      assert Api.mjs_setDeepCopy(spec, 1) == 0
    end

    test "the two calls that would free or wipe the spec are not offered" do
      # The reference owns the `mjSpec`: `mj_deleteSpec` frees memory the
      # resource still releases, and `mjs_defaultSpec` memsets the struct the
      # spec's element lists hang from.
      refute function_exported?(Api, :mj_deleteSpec, 1)
      refute function_exported?(Api, :mjs_defaultSpec, 1)
    end
  end

  describe "a pointer a function answers is the reference it is" do
    @fixture Path.join(__DIR__, "../fixtures/pendulum.xml")

    test "a spec copied out of another is a spec of its own" do
      xml = """
      <mujoco>
        <worldbody>
          <body name="arm"><geom name="arm_geom" size="0.1" mass="1"/></body>
        </worldbody>
      </mujoco>
      """

      {:ok, original} = ExMujoco.Spec.parse_string(xml)
      copy = Api.mj_copySpec(original)

      :ok =
        ExMujoco.Spec.add(copy, :geom, "arm", "ball",
          type: Types.Geom.sphere(),
          size: [0.1, 0.1, 0.1]
        )

      {:ok, copied} = ExMujoco.Spec.compile(copy)
      {:ok, kept} = ExMujoco.Spec.compile(original)

      assert ExMujoco.Model.ngeom(copied) == 2
      assert ExMujoco.Model.ngeom(kept) == 1
    end

    test "a spec parsed from a file is the reference the caller holds" do
      vfs = ExMujoco.Vfs.new()

      {spec, error} = Api.mj_parse(@fixture, "text/xml", vfs, 512)

      assert is_reference(spec)
      assert error == <<0::size(512 * 8)>>

      {:ok, model} = ExMujoco.Spec.compile(spec)
      assert ExMujoco.Model.njnt(model) == 1
    end

    test "a file that is not there is nil and MuJoCo's message in the buffer it was given" do
      vfs = ExMujoco.Vfs.new()

      {spec, error} = Api.mj_parse("/nope.xml", "text/xml", vfs, 512)

      assert spec == nil
      assert error =~ "Error opening file"
      assert byte_size(error) == 512
    end

    test "a model that is not a binary file is nil, not an exception" do
      assert Api.mj_loadModel(@fixture, ExMujoco.Vfs.new()) == nil
    end
  end

  describe "a model in a binary buffer" do
    setup do
      {:ok, model} = ExMujoco.load_xml(Path.join(__DIR__, "../fixtures/pendulum.xml"))
      %{model: model}
    end

    test "saved with a buffer to write into, it loads back as the model it was", %{model: model} do
      # The filename is unused when a buffer is given: the bytes that come back
      # are a model, and `mj_sizeModel` is how many there are.
      saved = Api.mj_saveModel(model, "", Api.mj_sizeModel(model))

      loaded = Api.mj_loadModelBuffer(saved, byte_size(saved))

      assert ExMujoco.Model.njnt(loaded) == ExMujoco.Model.njnt(model)
      assert bodies(loaded) == bodies(model)
    end

    test "bytes that are not a model are nil, not an exception" do
      assert Api.mj_loadModelBuffer("not a model, just some text", 27) == nil
    end
  end

  defp bodies(model), do: ExMujoco.Model.body_mass(model) |> ExMujoco.Tensor.to_list()

  describe "a buffer whose length a model count gives" do
    setup do
      {:ok, model} = ExMujoco.load_xml(Path.join(__DIR__, "../fixtures/pendulum.xml"))
      %{model: model, data: ExMujoco.data(model)}
    end

    test "a Jacobian is three rows of nv columns, the translational and rotational apart", %{
      model: model,
      data: data
    } do
      :ok = ExMujoco.forward(data)
      {jacp, jacr} = Api.mj_jacBody(model, data, 1)

      # The pendulum's hinge turns about y, at the arm's own origin: a point
      # there does not translate and spins about y alone.
      assert values(jacp) == [0.0, 0.0, 0.0]
      assert values(jacr) == [0.0, 1.0, 0.0]
    end

    test "a buffer of any other length is refused, naming the count that sized it", %{
      model: model,
      data: data
    } do
      error =
        assert_raise ArgumentError, fn ->
          Api.mj_mulJacVec(model, data, vector([1.0, 2.0]))
        end

      assert error.message =~ "vec: mjtNum[m.nv]"
      assert error.message =~ "takes 8 bytes, got 16"
    end

    test "a position is integrated from a velocity, and read back from two positions", %{
      model: model
    } do
      integrated = Api.mj_integratePos(model, vector([0.0]), vector([1.0]), 0.5)
      assert values(integrated) == [0.5]

      assert values(Api.mj_differentiatePos(model, 1.0, vector([0.0]), vector([0.5]))) == [0.5]
    end

    test "the bias force of a still arm is the gravity torque about its hinge", %{
      model: model,
      data: data
    } do
      :ok = ExMujoco.forward(data)
      [torque] = values(Api.mj_rne(model, data, 0))

      # One kilogram at half a metre, thirty degrees off vertical — to the seven
      # digits the fixture's quaternion is written in.
      assert_in_delta torque, 9.81 * 0.5 * :math.sin(:math.pi() / 6), 1.0e-6
    end

    test "the sparse destination mj_addM is given is filled with the mass matrix", %{
      model: model,
      data: data
    } do
      :ok = ExMujoco.forward(data)
      zero = <<0::signed-native-32>>

      {dst, rownnz, rowadr, colind} = Api.mj_addM(model, data, vector([0.0]), zero, zero, zero)

      # One DOF and one non-zero: the diagonal, which is what `mj_fullM` writes
      # into its nv×nv answer.
      assert values(dst) == values(Api.mj_fullM(model, data))
      assert ints(rownnz) == [1]
      assert ints(rowadr) == [0]
      assert ints(colind) == [0]
    end
  end

  describe "a buffer whose length a data count gives" do
    setup do
      xml = """
      <mujoco>
        <worldbody>
          <geom name="floor" type="plane" size="5 5 0.1"/>
          <body name="arm" pos="0 0 1">
            <joint name="hinge" type="hinge" axis="0 1 0"/>
            <geom name="ball" type="sphere" size="0.2" mass="1"/>
          </body>
        </worldbody>
        <actuator><motor joint="hinge"/></actuator>
        <sensor><jointpos joint="hinge"/></sensor>
      </mujoco>
      """

      {:ok, model} = ExMujoco.load_string(xml)
      data = ExMujoco.data(model)
      :ok = ExMujoco.forward(data)
      %{model: model, data: data, groups: <<1, 1, 1, 1, 1, 1>>}
    end

    test "the linearised step is the shape the model's counts give", %{model: model, data: data} do
      # A is (2*nv + na)², B is (2*nv + na)*nu, C is nsensordata*(2*nv + na) and
      # D is nsensordata*nu. One DOF, one actuator, one sensor, no activation:
      # four, two, two and one numbers.
      {a, b, c, d} = Api.mjd_transitionFD(model, data, 1.0e-6, 0)

      assert Enum.map(values(a), &Float.round(&1, 6)) == [1.0, 0.002, 0.0, 1.0]
      assert length(values(b)) == 2
      # The position sensor reads the position: not the velocity, not the control.
      assert values(c) == [1.0, 0.0]
      assert values(d) == [0.0]
    end

    test "a jar as long as nefc: none here, and the cost alone comes back", %{
      model: model,
      data: data
    } do
      assert ExMujoco.Data.nefc(data) == 0
      assert values(Api.mj_constraintUpdate(model, data, <<>>, 0)) == [0.0]
    end

    test "a ray from two metres up hits the sphere half a metre down", %{
      model: model,
      data: data,
      groups: groups
    } do
      down = vector([0.0, 0.0, -1.0])

      {dist, geomid, normal} =
        Api.mj_ray(model, data, vector([0.0, 0.0, 2.0]), down, groups, 1, 0)

      # The sphere's centre is at z = 1 with radius 0.2: the ray meets it at
      # 0.8, facing the ray.
      assert_in_delta dist, 0.8, 1.0e-12
      assert ints(geomid) == [1]
      assert values(normal) == [0.0, 0.0, 1.0]
    end

    test "two rays answer two distances and a normal each", %{
      model: model,
      data: data,
      groups: groups
    } do
      down = vector([0.0, 0.0, -1.0])

      {geomid, dists, normal} =
        Api.mj_multiRay(
          model,
          data,
          vector([0.0, 0.0, 2.0]),
          down <> down,
          groups,
          1,
          0,
          2,
          100.0
        )

      assert ints(geomid) == [1, 1]
      assert Enum.map(values(dists), &Float.round(&1, 6)) == [0.8, 0.8]
      assert byte_size(normal) == 2 * 3 * 8
    end
  end

  describe "a sparse matrix taken at its dense size" do
    # The wrapper checks a buffer's length exactly, and how many non-zeros a
    # sparse matrix has is a property of the data and not of the signature — so
    # `c_src/overrides.json` gives the matrix and its column indices the dense
    # size, and MuJoCo reads the entries `rownnz`, `rowadr` and `colind` name.

    test "a sparse matrix becomes the dense one" do
      # [1 0; 0 2]: one non-zero in each row, at addresses 0 and 1.
      res =
        Api.mju_sparse2dense(
          vector([1.0, 2.0, 0.0, 0.0]),
          2,
          2,
          int_vector([1, 1]),
          int_vector([0, 1]),
          int_vector([0, 1, 0, 0])
        )

      assert values(res) == [1.0, 0.0, 0.0, 2.0]
    end

    test "a lower-triangular symmetric matrix is mirrored across the diagonal" do
      # The same matrix as above, as the triangle a symmetric one is given in:
      # row 0 holds column 0, row 1 holds columns 0 and 1.
      res =
        Api.mju_sym2dense(
          vector([1.0, 2.0, 3.0, 0.0]),
          2,
          int_vector([1, 2]),
          int_vector([0, 1]),
          int_vector([0, 0, 1, 0])
        )

      assert values(res) == [1.0, 2.0, 2.0, 3.0]
    end

    test "printing a sparse matrix answers ok" do
      assert Api.mju_printMatSparse(
               vector([1.0, 2.0, 0.0, 0.0]),
               2,
               int_vector([1, 1]),
               int_vector([0, 1]),
               int_vector([0, 1, 0, 0])
             ) == :ok
    end
  end

  describe "a spec written out with mj_encode" do
    setup do
      {:ok, spec} = ExMujoco.Spec.parse_string("<mujoco><worldbody/></mujoco>")
      {:ok, model} = ExMujoco.Spec.compile(spec)
      %{spec: spec, model: model, vfs: ExMujoco.Vfs.new()}
    end

    test "answers the bytes it wrote, and the file is there", %{
      spec: spec,
      model: model,
      vfs: vfs
    } do
      path = temp_path("xml")
      {written, error} = Api.mj_encode(spec, model, path, "text/xml", vfs, 512)

      assert written > 0
      assert error == <<0::size(512 * 8)>>
      assert File.read!(path) =~ "<mujoco"
    end

    test "a content type nobody encodes answers -1 and MuJoCo's message", %{
      spec: spec,
      model: model,
      vfs: vfs
    } do
      {written, error} =
        Api.mj_encode(spec, model, temp_path("bin"), "application/x-nothing", vfs, 512)

      assert written == -1
      assert error =~ "no encoder found"
      assert byte_size(error) == 512
    end

    defp temp_path(extension) do
      path =
        Path.join(
          System.tmp_dir!(),
          "ex_mujoco_encode_#{System.unique_integer([:positive])}.#{extension}"
        )

      on_exit(fn -> File.rm(path) end)
      path
    end
  end

  defp vector(values), do: for(value <- values, into: <<>>, do: <<value::float-native-64>>)
  defp values(binary), do: for(<<value::float-native-64 <- binary>>, do: value)
  defp ints(binary), do: for(<<value::signed-native-32 <- binary>>, do: value)
  defp int_vector(values), do: for(value <- values, into: <<>>, do: <<value::signed-native-32>>)
end
