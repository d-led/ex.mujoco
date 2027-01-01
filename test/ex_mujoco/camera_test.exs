defmodule ExMujoco.CameraTest do
  # Neither of these needs an OpenGL context: a camera and a perturbation are
  # plain MuJoCo structs the caller's reference owns. What a camera looks at is
  # read through `mjv_cameraFrame`, which needs no scene.
  use ExUnit.Case, async: true

  alias ExMujoco.{Api, Camera, Perturb, Renderer, Types}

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

  describe "the camera a renderer draws through" do
    test "its eye and axes are the frame mjv_cameraFrame answers", %{
      model: model,
      data: data
    } do
      camera = Camera.new()
      gl = Renderer.gl_camera(model, data, camera)

      {head, forward, up, _right} = Api.mjv_cameraFrame(data, camera)

      assert close?(gl.pos, numbers(head))
      assert close?(gl.forward, numbers(forward))
      assert close?(gl.up, numbers(up))
    end

    test "its frustum is the one mjv_cameraFrustum answers, read as the picture is", %{
      model: model,
      data: data
    } do
      gl = Renderer.gl_camera(model, data, Camera.new())

      {vertical, _horizontal, clip} = Api.mjv_cameraFrustum(model, Camera.new())
      [top, bottom] = floats(vertical)
      [znear, zfar] = floats(clip)

      assert_in_delta gl.frustum_top, top, 1.0e-6
      assert_in_delta gl.frustum_bottom, -bottom, 1.0e-6
      assert_in_delta gl.frustum_near, znear, 1.0e-6
      assert_in_delta gl.frustum_far, zfar, 1.0e-6
      assert gl.orthographic == 0
    end

    test "the average of a camera with itself is that camera", %{
      model: model,
      data: data
    } do
      gl = Renderer.gl_camera(model, data, Camera.new())

      assert Renderer.average_camera(gl, gl) == gl
    end

    test "a perspective and an orthographic camera have no average", %{
      model: model,
      data: data
    } do
      perspective = Renderer.gl_camera(model, data, Camera.new())
      orthographic = %{perspective | orthographic: 1}

      assert_raise ExMujoco.Error, ~r/cannot average perspective and orthographic/, fn ->
        Renderer.average_camera(perspective, orthographic)
      end
    end

    test "a name that is not a field of mjvGLCamera is an argument error", %{
      model: model,
      data: data
    } do
      gl = Renderer.gl_camera(model, data, Camera.new())

      assert_raise ArgumentError, "mjvGLCamera has no field eye", fn ->
        Renderer.average_camera(Map.put(gl, :eye, [0.0, 0.0, 0.0]), gl)
      end
    end
  end

  describe "which viewport a point is in" do
    test "is the index of the first rect that holds it, or -1" do
      viewports = [{0, 0, 10, 10}, {10, 0, 10, 10}]

      assert Renderer.find_rect(viewports, 5, 5) == 0
      assert Renderer.find_rect(viewports, 15, 5) == 1
      assert Renderer.find_rect(viewports, 99, 5) == -1
    end
  end

  defp numbers(binary) do
    for <<value::float-native-64 <- binary>>, do: Float.round(value, 6)
  end

  defp floats(binary), do: for(<<value::float-native-32 <- binary>>, do: value)

  defp close?(values, expected) do
    Enum.zip(values, expected)
    |> Enum.all?(fn {value, want} -> abs(value - want) < 1.0e-6 end)
  end
end
