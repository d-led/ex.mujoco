defmodule ExMujoco.UiThemeTest do
  use ExUnit.Case, async: true

  # The themes MuJoCo's own window draws with. This package renders offscreen
  # through `ExMujoco.Renderer` and has no window, so what these cases say is
  # that the two theme structs cross as the maps of their fields they are.

  describe "a UI theme's colours" do
    test "is a map of [r, g, b] triples, one per colour MuJoCo names" do
      theme = ExMujoco.ui_theme_color(0)

      assert theme.master == [0.25, 0.25, 0.25]
      assert length(Map.keys(theme)) == 28
      assert Enum.all?(Map.values(theme), &(length(&1) == 3))
    end

    test "the four themes are four different sets of colours" do
      masters = for ind <- 0..3, do: ExMujoco.ui_theme_color(ind).master

      assert length(Enum.uniq(masters)) == 4
    end

    test "an index past the fourth is the fourth, as MuJoCo's own function answers it" do
      assert ExMujoco.ui_theme_color(9) == ExMujoco.ui_theme_color(3)
    end
  end

  describe "a UI theme's spacing" do
    test "is the widths and gaps in pixels, one field each" do
      spacing = ExMujoco.ui_theme_spacing(0)

      assert spacing.total == 270
      assert spacing.label == 120
      assert spacing.samples == 4
      assert length(Map.keys(spacing)) == 13
    end

    test "the second theme is a spacing of its own" do
      refute ExMujoco.ui_theme_spacing(1) == ExMujoco.ui_theme_spacing(0)
    end

    test "an index past the second is the second" do
      assert ExMujoco.ui_theme_spacing(7) == ExMujoco.ui_theme_spacing(1)
    end
  end
end
