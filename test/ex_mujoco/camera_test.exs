defmodule ExMujoco.CameraTest do
  # Neither of these needs an OpenGL context: a camera and a perturbation are
  # plain MuJoCo structs the caller's reference owns. What a camera looks at is
  # read through `mjv_cameraFrame`, which needs no scene.
  use ExUnit.Case, async: true

  alias ExMujoco.{Api, Camera, Perturb, Types}

  @scene """
  <mujoco>
    <worldbody>
      <body name="arm" pos="0 0 1"><geom name="arm_geom" size="0.1" mass="1"/></body>
    </worldbody>
  </mujoco>
  """

  setup do
    {:ok, model} = ExMujoco.load_string(@scene)
    %{model: model, data: ExMujoco.data(model)}
  end

  describe "a camera of the caller's own" do
    test "starts as MuJoCo's default: the origin, 45 degrees up, azimuth 90", %{
      data: data
    } do
      {_head, forward, up, _right} = Api.mjv_cameraFrame(data, Camera.new())

      assert numbers(forward) == [0.0, 0.707107, -0.707107]
      assert numbers(up) == [0.0, 0.707107, 0.707107]
    end

    test "is turned by mjv_moveCamera, and the frame it answers moves with it", %{
      model: model,
      data: data
    } do
      camera = Camera.new()

      {head, _forward, _up, _right} = Api.mjv_cameraFrame(data, camera)

      # A tenth of the window's width is eighteen degrees of azimuth.
      assert Api.mjv_moveCamera(model, Types.Mouse.rotate_h(), 0.1, 0.0, camera) == :ok
      {turned, _forward, _up, _right} = Api.mjv_cameraFrame(data, camera)

      refute turned == head
    end

    test "is reset to the default camera by mjv_defaultCamera", %{model: model, data: data} do
      camera = Camera.new()
      :ok = Api.mjv_moveCamera(model, Types.Mouse.rotate_h(), 0.1, 0.0, camera)

      assert Api.mjv_defaultCamera(camera) == :ok

      {_head, forward, _up, _right} = Api.mjv_cameraFrame(data, camera)
      assert numbers(forward) == [0.0, 0.707107, -0.707107]
    end

    test "answers the frustum of the model it is given", %{model: model} do
      {vertical, horizontal, clip} = Api.mjv_cameraFrustum(model, Camera.new())

      # A free camera has no lens: the vertical height is the model's field of
      # view at the near plane, the horizontal one is zero, and the clip planes
      # are the model's near and far.
      assert vertical |> floats() |> Enum.all?(&(&1 > 0.0))
      assert horizontal |> floats() |> Enum.all?(&(&1 == 0.0))

      [znear, zfar] = floats(clip)
      assert znear > 0.0 and zfar > znear
    end
  end

  describe "a perturbation of the caller's own" do
    test "is made as MuJoCo's default, and the calls take the handle", %{
      model: model,
      data: data
    } do
      perturb = Perturb.new()

      # Nothing selected and no bit active: a default perturbation applies
      # nothing and leaves the state it is given alone.
      assert Api.mjv_defaultPerturb(perturb) == :ok
      assert Api.mjv_applyPerturbPose(model, data, perturb, 0) == :ok
      assert Api.mjv_applyPerturbForce(model, data, perturb) == :ok
    end
  end

  defp numbers(binary) do
    for <<value::float-native-64 <- binary>>, do: Float.round(value, 6)
  end

  defp floats(binary), do: for(<<value::float-native-32 <- binary>>, do: value)
end
