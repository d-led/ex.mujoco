defmodule ExMujoco.Renderer do
  @moduledoc """
  Offscreen rendering: the images a scene has, through a camera in it.

  A renderer belongs to a model — it uploads the model's meshes and textures into
  OpenGL objects — so it is made once per model and kept. It also belongs to a
  *resolution*: MuJoCo's colour and depth buffers are one size, and a second size
  is a second renderer.

      {:ok, model} = ExMujoco.load_string("<mujoco>…</mujoco>")
      data = ExMujoco.data(model)
      ExMujoco.forward(data)

      renderer = ExMujoco.Renderer.new(model, 64, 64)
      [rgb, depth, segmentation] = ExMujoco.Renderer.read(renderer, data, "cam", [:rgb, :depth, :segmentation])

  ## What comes back

  One binary per pass, top row first:

  | pass | shape | holds |
  |---|---|---|
  | `:rgb` | `width * height * 3` bytes | red, green, blue, in 0..255 |
  | `:depth` | `width * height * 4` bytes | float32 metres from the camera |
  | `:segmentation` | `width * height * 4` bytes | int32 geom id, `-1` where nothing was drawn |

  `ExMujoco.Tensor` turns a binary into numbers; these are plain binaries because
  a picture is one and a tensor of 4096 values is a list of 4096 floats.

  ## Where it works

  Rendering needs an OpenGL context, and this package makes one itself: CGL on
  macOS, EGL on Linux and WGL on Windows. Nothing is linked — the platform's
  library is opened when the first renderer is asked for — so a machine without
  one still loads this package and runs everything that does not draw.
  `available?/0` answers whether this machine draws, and `unavailable_reason/0`
  says why not in words.

  ## The resolution is the model's to allow

  MuJoCo renders into an offscreen buffer whose size the *model* declares
  (`<visual><global offwidth=… offheight=…/>`, 640×480 by default). An image
  larger than that is refused here rather than rendered black.
  """

  alias ExMujoco.{Error, Native}

  @enforce_keys [:model, :resource, :width, :height]
  defstruct [:model, :resource, :width, :height]

  @typedoc """
  A renderer for one model at one resolution.

  It holds the model it was made for, so the model cannot be freed underneath a
  context that has uploaded it.
  """
  @type t :: %__MODULE__{
          model: ExMujoco.model(),
          resource: term(),
          width: pos_integer(),
          height: pos_integer()
        }

  @typedoc "A pass to draw, and the shape of the binary it answers."
  @type pass :: :rgb | :depth | :segmentation

  @doc """
  Whether this machine can render offscreen at all.

  The answer is memoised by the NIF: the platform's OpenGL library is opened once.
  """
  @spec available?() :: boolean()
  def available? do
    # `boolean()` is this function's promise, and it is kept here rather than
    # trusted: the answer comes from a NIF, and one platform has been seen to
    # encode it as an atom that is neither `true` nor `false`. Anything but
    # `true` is a machine that does not render, which is what the reason will say.
    Native.renderer_available() == true
  end

  @doc """
  Why this machine cannot render, in words — empty when it can.
  """
  @spec unavailable_reason() :: String.t()
  def unavailable_reason, do: Native.renderer_unavailable_reason()

  @doc """
  Which renderer MuJoCo is and which graphics backend it draws through —
  `mjr_getRendererInfo`.

  Two strings: `renderer` is the family — `"classic"`, this MuJoCo's own — and
  `backend` is `"opengl"` once a context has been made in this process, empty
  before that. It is MuJoCo's answer about the library, not this package's: a
  machine that cannot render still names a renderer and has no backend.
  """
  @spec info() :: %{renderer: String.t(), backend: String.t()}
  def info, do: guarded(fn -> Native.renderer_info() end)

  @doc """
  What `info/0` answers before any context exists — `mjr_defaultRendererInfo`:
  the renderer's family, and an empty backend.
  """
  @spec default_info() :: %{renderer: String.t(), backend: String.t()}
  def default_info, do: guarded(fn -> Native.default_renderer_info() end)

  @doc """
  The camera a renderer of `model` draws through for `camera` —
  `mjv_camera2GLCamera`.

  `camera` is an `ExMujoco.Camera` — free, fixed on a camera of the model, or
  tracking a body — and `data` is where its frame is read from. The answer is
  `mjvGLCamera`'s fields as a map: the eye `pos`, its axes `forward` and `up`,
  the frustum MuJoCo computed — `frustum_top`, `frustum_bottom`,
  `frustum_center`, `frustum_width`, `frustum_near`, `frustum_far` — and
  `orthographic`.

  A point's place in the image is these numbers: the eye and the axes give the
  ray, the frustum its scale. `read/4` draws through the camera it is given and
  answers pixels; this is that camera, as numbers.
  """
  @spec gl_camera(ExMujoco.model(), ExMujoco.data(), ExMujoco.Camera.t()) :: map()
  def gl_camera(model, data, camera) do
    guarded(fn -> Native.camera_gl(model, data, camera) end)
  end

  @doc """
  The camera halfway between two — `mjv_averageCamera`.

  Each is a map of `mjvGLCamera`'s fields, the shape `gl_camera/3` answers: the
  eye is the mean of the two, the axes are averaged and squared up, and each
  frustum number is the mean of its pair. A perspective camera and an
  orthographic one have no average — MuJoCo's own error.
  """
  @spec average_camera(map() | Enumerable.t(), map() | Enumerable.t()) :: map()
  def average_camera(one, two) do
    guarded(fn -> Native.average_camera(ExMujoco.field_map(one), ExMujoco.field_map(two)) end)
  end

  @doc """
  Which of `rects` the point `(x, y)` falls in — `mjr_findRect`; `-1` for none.

  The rectangles are the `{left, bottom, width, height}` tuples the viewport
  calls take, in the order the caller laid them out, and the answer is the index
  of the first one that holds the point.
  """
  @spec find_rect([{integer(), integer(), integer(), integer()}], integer(), integer()) ::
          integer()
  def find_rect(rects, x, y) do
    guarded(fn -> Native.find_rect(x, y, rects) end)
  end

  @doc """
  A renderer for `model`, drawing `width` by `height` images.

  Raises `ExMujoco.Error` when the machine has no OpenGL context, or when the
  model's offscreen buffer is smaller than the image asked for.
  """
  @spec new(ExMujoco.model(), pos_integer(), pos_integer()) :: t()
  def new(model, width, height) when is_integer(width) and is_integer(height) do
    %__MODULE__{
      model: model,
      resource: guarded(fn -> Native.renderer_new(model, width, height) end),
      width: width,
      height: height
    }
  end

  @doc """
  Draws `passes` through the camera `camera` names, and answers one binary per
  pass, in the order asked for.

  `data` has to be stepped or forwarded first: a render reads the model's
  kinematics, and what it reads is whatever `mj_forward` last computed.
  """
  @spec read(t(), ExMujoco.data(), String.t(), [pass(), ...]) :: [binary()]
  def read(%__MODULE__{resource: resource}, data, camera, passes)
      when is_binary(camera) and is_list(passes) do
    guarded(fn -> Native.renderer_render(resource, data, camera, passes) end)
  end

  @doc """
  The camera and the image size a renderer was made for.
  """
  @spec size(t()) :: {pos_integer(), pos_integer()}
  def size(%__MODULE__{width: width, height: height}), do: {width, height}

  @doc """
  The scene the renderer draws into: a borrowed `mjvScene` handle.

  The handle keeps the renderer alive and frees nothing — one renderer has one
  scene, so two handles on it are the same struct. MuJoCo's `mjv_*` calls take a
  scene (`ExMujoco.Api.mjv_updateScene/7`, `mjv_frustumHeight/1`,
  `mjv_cameraInModel/1`); the calls that would make, free or reset it are held
  back, because `read/4` draws into it at the size the renderer was made at.
  """
  @spec scene(t()) :: reference()
  def scene(%__MODULE__{resource: resource}) do
    guarded(fn -> Native.renderer_scene(resource) end)
  end

  @doc """
  The visualisation options the renderer draws with: a borrowed `mjvOption`
  handle, held alive by the renderer the same way `scene/1` is.
  """
  @spec option(t()) :: reference()
  def option(%__MODULE__{resource: resource}) do
    guarded(fn -> Native.renderer_option(resource) end)
  end

  @doc """
  The render context the renderer draws with: a borrowed `mjrContext` handle,
  held alive by the renderer the same way `scene/1` is.
  """
  @spec context(t()) :: reference()
  def context(%__MODULE__{resource: resource}) do
    guarded(fn -> Native.renderer_context(resource) end)
  end

  defp guarded(fun) do
    fun.()
  rescue
    error in RuntimeError ->
      reraise Error, [message: error.message], __STACKTRACE__

    error in ErlangError ->
      complaint(error, __STACKTRACE__)
  end

  defp complaint(%ErlangError{original: text}, stacktrace) when is_binary(text) do
    reraise Error, [message: text], stacktrace
  end

  defp complaint(error, stacktrace), do: reraise(error, stacktrace)
end
