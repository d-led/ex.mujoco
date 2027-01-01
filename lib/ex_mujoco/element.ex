defmodule ExMujoco.Element do
  @moduledoc """
  An element of a spec's tree — a `mjsBody`, a `mjsGeom`, a `mjsDefault`.

  Element handles come from `ExMujoco.Api`: `mjs_findBody/2`,
  `mjs_findElement/3` and `mjs_addGeom/2` answer one, and `mjs_firstElement/2`
  and `mjs_nextElement/2` walk the tree. The handle borrows the spec it was
  found in, which it keeps alive, and frees nothing; `ExMujoco.Spec` edits the
  same tree, addressing elements by kind and name.

      arm = ExMujoco.Api.mjs_findBody(spec, "arm")
      "arm" = ExMujoco.Element.name(arm)

  Which spec an element belongs to is a question the tree answers only after an
  attach: `spec/1` is the spec it is in now, `origin_spec/1` the one that
  defined it.
  """

  alias ExMujoco.{Error, Loader, Native, Spec}

  @typedoc "An element of a spec's tree, borrowed from the spec that owns it."
  @type t :: reference()

  @doc "The element's name — `mjs_getName`."
  @spec name(t()) :: String.t()
  def name(element) do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.element_name(element) end)
  end

  @doc """
  The spec the element is in — `mjs_getSpec`.

  After an attach into another spec that is the spec it was attached to, which
  owns the element's spec now; the handle for it is borrowed, keeping the owner
  alive and freeing nothing.
  """
  @spec spec(t()) :: Spec.t()
  def spec(element) do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.element_spec(element) end)
  end

  @doc """
  The spec that originally defined the element — `mjs_getOriginSpec`.

  After an attach into another spec that is the spec the element came from.
  """
  @spec origin_spec(t()) :: Spec.t()
  def origin_spec(element) do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.element_origin_spec(element) end)
  end

  @doc """
  Turns a body into a frame — `mjs_bodyToFrame`.

  The body's children, its pose and its place in the tree move to a frame the
  same parent now holds, and MuJoCo detaches the body element itself: the
  answer is the handle on the frame, and the body's handle is spent. A handle on
  anything but a body, and the world body — which has no parent for the frame to
  hang off — are refused with `ArgumentError`.
  """
  @spec to_frame(t()) :: t()
  def to_frame(element) do
    Loader.ensure_compatible!()
    Error.wrap(fn -> Native.body_to_frame(element) end)
  end
end
