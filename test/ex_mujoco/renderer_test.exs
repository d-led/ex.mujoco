defmodule ExMujoco.RendererTest do
  use ExUnit.Case, async: true

  alias ExMujoco.{Api, Renderer, Types}

  # Rendering needs an OpenGL context, which this package makes for itself on a
  # machine that has one. A machine that does not — a container without EGL, a CI
  # runner with no GL — still runs everything else, so these cases say why they
  # did not run rather than failing.
  if not Renderer.available?() do
    @moduletag skip: Renderer.unavailable_reason()
  end

  # A cube on a floor, seen from 40 cm away and 20 cm up: the cube's near face is
  # 35 cm from the camera, and it sits below the camera's axis, so it has to come
  # back in the lower half of the image.
  @scene """
  <mujoco>
    <visual>
      <global offwidth="64" offheight="64"/>
      <map znear="0.005" zfar="500"/>
      <headlight ambient="0.5 0.5 0.5" diffuse="0 0 0" specular="0 0 0"/>
    </visual>
    <option gravity="0 0 0"/>
    <worldbody>
      <light pos="0 0 0.2" diffuse="0.6 0.6 0.6" specular="0.1 0.1 0.1" directional="true"/>
      <geom name="floor" type="plane" size="1 1 0.1" rgba="0.3 0.3 0.3 1"/>
      <body name="cube" pos="0 0 0.05">
        <geom name="cube_geom" type="box" size="0.05 0.05 0.05" rgba="1 0 0 1"/>
      </body>
      <camera name="cam" pos="0 -0.4 0.2" xyaxes="1 0 0 0 0 1"/>
    </worldbody>
  </mujoco>
  """

  # The same cube, lifted clear of the floor and seen from above at an angle, so
  # the light throws its shadow on the floor where the camera can see it. The
  # cube's place is the one thing a case moves: the shadow only appears where
  # something stands between the light and the floor.
  @scene_with_a_shadow """
  <mujoco>
    <visual>
      <global offwidth="64" offheight="64"/>
      <map znear="0.005" zfar="500"/>
      <headlight ambient="0.5 0.5 0.5" diffuse="0 0 0" specular="0 0 0"/>
    </visual>
    <option gravity="0 0 0"/>
    <worldbody>
      <light pos="0 0 1" diffuse="0.6 0.6 0.6" specular="0 0 0" directional="true"/>
      <geom name="floor" type="plane" size="1 1 0.2" rgba="0.3 0.3 0.3 1"/>
      <body name="cube" pos="@PLACE@">
        <geom name="cube_geom" type="box" size="0.05 0.05 0.05" rgba="1 0 0 1"/>
      </body>
      <camera name="cam" pos="0 -0.9 1" xyaxes="1 0 0 0 0.6 0.8"/>
    </worldbody>
  </mujoco>
  """

  setup do
    {:ok, model} = ExMujoco.load_string(@scene)
    data = ExMujoco.data(model)
    :ok = ExMujoco.forward(data)

    # Segmentation answers the geom's own id, so the cube is named rather than
    # counted: the floor is declared first and is geom 0.
    cube = Api.mj_name2id(model, Types.Obj.geom(), "cube_geom")

    %{model: model, data: data, renderer: Renderer.new(model, 64, 64), cube: cube}
  end

  describe "what a pass answers" do
    test "each pass answers one image of the size it was asked for", %{
      renderer: renderer,
      data: data
    } do
      [rgb, depth, segmentation] =
        Renderer.read(renderer, data, "cam", [:rgb, :depth, :segmentation])

      assert byte_size(rgb) == 64 * 64 * 3
      assert byte_size(depth) == 64 * 64 * 4
      assert byte_size(segmentation) == 64 * 64 * 4
    end

    test "passes come back in the order they were asked for", %{renderer: renderer, data: data} do
      [depth, rgb] = Renderer.read(renderer, data, "cam", [:depth, :rgb])

      assert byte_size(depth) == 64 * 64 * 4
      assert byte_size(rgb) == 64 * 64 * 3
    end

    test "a pass answers the same bytes whether it is drawn beside another or alone", %{
      renderer: renderer,
      data: data
    } do
      # The depth and the segmentation share one draw — a segmentation pass is the
      # depth pass with two flags set — so a frame drawn for a group has to answer
      # every pass in it. A group that read a stale frame, or a pass that read
      # another's buffer, shows up here as a byte that differs from the answer of
      # the same pass asked for on its own.
      together = Renderer.read(renderer, data, "cam", [:rgb, :depth, :segmentation])

      alone =
        for pass <- [:rgb, :depth, :segmentation],
            do: hd(Renderer.read(renderer, data, "cam", [pass]))

      assert together == alone
    end
  end

  describe "what the camera sees" do
    test "the cube is in the picture, the floor around it, and nothing past them", %{
      renderer: renderer,
      data: data,
      cube: cube
    } do
      [segmentation] = Renderer.read(renderer, data, "cam", [:segmentation])

      assert segmentation |> ids() |> Enum.uniq() |> Enum.sort() == [-1, floor(), cube]
    end

    test "the cube is below the camera's axis, so it is in the lower half of the image", %{
      renderer: renderer,
      data: data,
      cube: cube
    } do
      [segmentation] = Renderer.read(renderer, data, "cam", [:segmentation])

      cube_rows = for {{row, _column}, id} <- pixels(segmentation), id == cube, do: row

      assert cube_rows != []
      assert Enum.min(cube_rows) > 32
    end

    test "the cube's pixels are the red its geom was given", %{
      renderer: renderer,
      data: data,
      cube: cube
    } do
      [rgb, segmentation] = Renderer.read(renderer, data, "cam", [:rgb, :segmentation])

      pixels =
        for {{row, column}, id} <- pixels(segmentation), id == cube do
          pixel(rgb, row, column)
        end

      assert length(pixels) > 100

      assert Enum.any?(pixels, fn {red, green, blue} -> red > 200 and green < 30 and blue < 30 end)
    end

    test "depth is the distance to the cube's near face, in metres", %{
      renderer: renderer,
      data: data
    } do
      [depth] = Renderer.read(renderer, data, "cam", [:depth])

      nearest = depth |> depths() |> Enum.min()

      # The camera is 40 cm from the cube's centre and the face is 5 cm toward it.
      assert_in_delta nearest, 0.35, 0.001
    end

    test "a pixel that hit nothing is the far plane, not a zero", %{
      renderer: renderer,
      data: data
    } do
      [depth] = Renderer.read(renderer, data, "cam", [:depth])

      assert depth |> depths() |> Enum.max() > 1.0
    end

    test "a second renderer of the same scene does not change the first one's picture", %{
      renderer: first,
      data: data,
      model: model
    } do
      # Two worlds on one node is what a run of two parts is, and the offscreen
      # buffer a render draws into is process-wide: a renderer made after this one
      # bound its own, so this one's first image went into that buffer while its
      # own was read back — black from halfway down. Making the second one before
      # the first one draws is what shows it, which is why the image is drawn here
      # rather than in the setup every case shares.
      second = Renderer.new(model, 64, 64)

      [one] = Renderer.read(first, data, "cam", [:rgb])
      [again] = Renderer.read(first, data, "cam", [:rgb])
      [twin] = Renderer.read(second, data, "cam", [:rgb])

      assert one == again
      assert twin == one
    end
  end

  describe "refusals" do
    test "an image larger than the model's offscreen buffer says so", %{model: model} do
      error = assert_raise ArgumentError, fn -> Renderer.new(model, 128, 64) end

      assert error.message =~ "offscreen buffer"
      assert error.message =~ "64"
    end

    test "a camera the model does not have says which one", %{renderer: renderer, data: data} do
      error =
        assert_raise ArgumentError, fn -> Renderer.read(renderer, data, "elsewhere", [:rgb]) end

      assert error.message =~ "elsewhere"
    end

    test "a pass that is not one of the three is refused by name", %{
      renderer: renderer,
      data: data
    } do
      error =
        assert_raise ArgumentError, fn ->
          Renderer.read(renderer, data, "cam", [:rgb, :lighting])
        end

      assert error.message =~ "lighting"
    end
  end

  describe "the machine" do
    test "says it can render, and has no reason not to" do
      assert Renderer.available?()
      assert Renderer.unavailable_reason() == ""
    end
  end

  describe "the scene, the options and the context a renderer owns" do
    # Three structs of MuJoCo's that the `mjv_*`/`mjr_*` calls take and the
    # renderer owns: `Renderer.scene/1`, `option/1` and `context/1` hand out the
    # reference a caller can pass where one is wanted.

    test "the scene handle is the renderer's own: the frame it drew is in it", %{
      renderer: renderer,
      data: data
    } do
      Renderer.read(renderer, data, "cam", [:rgb])

      assert Api.mjv_frustumHeight(Renderer.scene(renderer)) > 0.0
    end

    test "the handle keeps the renderer alive after the caller drops it", %{
      model: model,
      data: data
    } do
      scene =
        Renderer.new(model, 64, 64)
        |> tap(&Renderer.read(&1, data, "cam", [:rgb]))
        |> Renderer.scene()

      :erlang.garbage_collect()

      assert Api.mjv_frustumHeight(scene) > 0.0
    end

    test "a camera the caller owns is what a scene is framed through", %{
      model: model,
      data: data,
      renderer: renderer
    } do
      camera = ExMujoco.Camera.new()
      scene = Renderer.scene(renderer)

      :ok = Api.mjv_updateCamera(model, data, camera, scene)
      {looking_at, _forward, _up} = Api.mjv_cameraInModel(scene)

      # A tenth of the window width is eighteen degrees of azimuth.
      :ok = Api.mjv_moveCamera(model, Types.Mouse.rotate_h(), 0.1, 0.0, camera)
      :ok = Api.mjv_updateCamera(model, data, camera, scene)
      {moved, _forward, _up} = Api.mjv_cameraInModel(scene)

      refute moved == looking_at
    end

    test "the options and the context are handles the mjr_/mjv_ calls take", %{
      renderer: renderer
    } do
      assert Api.mjv_defaultOption(Renderer.option(renderer)) == :ok

      assert Api.mjr_setBuffer(Types.Framebuffer.offscreen(), Renderer.context(renderer)) ==
               :ok
    end
  end

  describe "a viewport crosses as its four numbers" do
    test "the largest viewport the context draws is its buffer's size", %{renderer: renderer} do
      context = Renderer.context(renderer)
      :ok = Api.mjr_setBuffer(Types.Framebuffer.offscreen(), context)

      assert {0, 0, 64, 64} == Api.mjr_maxViewport(context)
    end

    test "pixels come back the size the viewport names", %{renderer: renderer} do
      context = Renderer.context(renderer)
      :ok = Api.mjr_setBuffer(Types.Framebuffer.offscreen(), context)

      {rgb, depth} = Api.mjr_readPixels({0, 0, 64, 64}, context)

      assert byte_size(rgb) == 64 * 64 * 3
      assert byte_size(depth) == 64 * 64 * 4
    end

    test "a viewport of no size reads back nothing", %{renderer: renderer} do
      context = Renderer.context(renderer)

      assert {<<>>, <<>>} == Api.mjr_readPixels({0, 0, 0, 0}, context)
    end

    test "pixels are drawn from a buffer of the viewport's size", %{renderer: renderer} do
      context = Renderer.context(renderer)
      depth = :binary.copy(<<1.0::float-native-size(32)>>, 4 * 4)

      error =
        assert_raise ArgumentError, fn ->
          Api.mjr_drawPixels(<<0, 0, 0>>, depth, {0, 0, 4, 4}, context)
        end

      assert error.message =~ "rgb: unsigned char[viewport.width * viewport.height * 3]"
      assert error.message =~ "48 bytes"
    end

    test "a rectangle fills the viewport with the colour it was given", %{renderer: renderer} do
      context = Renderer.context(renderer)
      :ok = Api.mjr_setBuffer(Types.Framebuffer.offscreen(), context)

      :ok = Api.mjr_rectangle({0, 0, 64, 64}, 1.0, 0.0, 0.0, 1.0)
      {rgb, _depth} = Api.mjr_readPixels({0, 0, 64, 64}, context)

      assert <<255, 0, 0, _rest::binary>> = rgb
    end
  end

  describe "the flags a pass draws with" do
    test "a colour pass is the same picture however many passes came before it", %{
      renderer: renderer,
      data: data
    } do
      # MuJoCo's renderer reads the scene's flags itself, and a segmentation pass
      # sets two of them (`SEGMENT` and `IDCOLOR`). A pass that does not put them
      # back leaves the next colour pass drawing ids: a patch came back as
      # [1, 0, 0], the geom's number in the red byte.
      [alone] = Renderer.read(renderer, data, "cam", [:rgb])

      [_segmentation, after_segmentation] =
        Renderer.read(renderer, data, "cam", [:segmentation, :rgb])

      assert after_segmentation == alone
    end

    test "the light casts the cube's shadow on the floor" do
      # The scene's flags are MuJoCo's own: `mjv_defaultScene` sets shadows among
      # them and nothing in the engine derives them afterwards, so a renderer
      # that clears them draws without the light's shadow — and, in the textured
      # mesh scene a sensor actually sees, a constant 0.869 of the light as well.
      # A plane lit by a directional light is one colour wherever it is, so the
      # test is the same pixel with the occluder moved away: it must be brighter.
      {shaded_rgb, shaded_floor} = render_shadow(0.0)
      {lit_rgb, lit_floor} = render_shadow(0.5)

      {row, column} =
        Enum.min_by(shaded_floor, fn {row, column} -> red(shaded_rgb, row, column) end)

      assert {row, column} in lit_floor
      assert red(lit_rgb, row, column) - red(shaded_rgb, row, column) > 20
    end
  end

  # Row and column for every pixel, with the id drawn there.
  defp pixels(segmentation) do
    segmentation
    |> ids()
    |> Enum.with_index()
    |> Enum.map(fn {id, at} -> {{div(at, 64), rem(at, 64)}, id} end)
  end

  # The shadow scene with the cube at `cube_x`, and where its floor came back.
  defp render_shadow(cube_x) do
    {:ok, model} =
      ExMujoco.load_string(String.replace(@scene_with_a_shadow, "@PLACE@", "#{cube_x} 0 0.15"))

    data = ExMujoco.data(model)
    :ok = ExMujoco.forward(data)

    [rgb, segmentation] =
      Renderer.read(Renderer.new(model, 64, 64), data, "cam", [:rgb, :segmentation])

    floor = for {{row, column}, id} <- pixels(segmentation), id == floor(), do: {row, column}

    {rgb, floor}
  end

  defp red(rgb, row, column) do
    {red, _green, _blue} = pixel(rgb, row, column)
    red
  end

  # MuJoCo's id for the floor, which is the first geom the scene declares.
  defp floor, do: 0

  defp ids(segmentation) do
    for <<id::signed-little-32 <- segmentation>>, do: id
  end

  defp depths(depth) do
    for <<value::float-32-little <- depth>>, do: value
  end

  defp pixel(rgb, row, column) do
    at = (row * 64 + column) * 3
    <<_::binary-size(^at), red::8, green::8, blue::8, _::binary>> = rgb
    {red, green, blue}
  end
end
