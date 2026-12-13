# What each of a renderer's passes costs, and what it costs to ask for two.
#
#   mix run scripts/probe_render_passes.exs [size] [runs]
#
# A depth pass and a segmentation pass are drawn with the same scene flags —
# `draw/3` sets `mjRND_SEGMENT` and `mjRND_IDCOLOR` for both — so asking for them
# in one `read/4` call draws the scene twice where once would answer both.
# Whether that is worth changing is decided by the pair below: the marginal cost
# of the second pass against the cost of the first.
#
# The scene is small and fixed; what matters is the ratio, since the real one has
# a table full of objects and the same two passes.

alias ExMujoco.Renderer

size = System.argv() |> Enum.at(0, "64") |> String.to_integer()
runs = System.argv() |> Enum.at(1, "40") |> String.to_integer()

scene = """
<mujoco>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1"/>
    <camera name="cam" pos="0 -0.6 0.4" euler="60 0 0"/>
    <body name="table" pos="0 0 0">
      <geom type="box" size="0.3 0.3 0.02" rgba="0.6 0.5 0.4 1"/>
    </body>
    <body name="object" pos="0 0 0.06">
      <geom type="cylinder" size="0.04 0.04" rgba="0.8 0.3 0.2 1"/>
    </body>
    <body name="object_two" pos="0.1 0.05 0.06">
      <geom type="sphere" size="0.03" rgba="0.2 0.5 0.8 1"/>
    </body>
  </worldbody>
</mujoco>
"""

{:ok, model} = ExMujoco.load_string(scene)
data = ExMujoco.data(model)
:ok = ExMujoco.forward(data)
renderer = Renderer.new(model, size, size)

time = fn passes ->
  # One call to load the path, then `runs` timed ones; the fastest is the answer
  # because a fresh path pays for code and GL state.
  _ = Renderer.read(renderer, data, "cam", passes)

  1..runs
  |> Enum.map(fn _ ->
    {micros, _} = :timer.tc(fn -> Renderer.read(renderer, data, "cam", passes) end)
    micros
  end)
  |> Enum.min()
end

depth = time.([:depth])
segmentation = time.([:segmentation])
rgb = time.([:rgb])
depth_and_segmentation = time.([:depth, :segmentation])
all_three = time.([:depth, :segmentation, :rgb])
two_depths = time.([:depth, :depth])

IO.puts("""
#{size}x#{size}, fastest of #{runs} µs a call
  :depth                    #{depth}
  :segmentation             #{segmentation}
  :rgb                      #{rgb}
  :depth, :segmentation     #{depth_and_segmentation}
  all three                 #{all_three}
  :depth twice              #{two_depths}

  a second identical pass     #{two_depths - depth}
  segmentation beside depth   #{depth_and_segmentation - depth}
""")

# The bytes, so the numbers can be checked against what the passes answer.
[depth_image, ids] = Renderer.read(renderer, data, "cam", [:depth, :segmentation])

near = for(<<value::float-32-little <- depth_image>>, value < 1.0, do: value) |> length()
drawn = for <<id::signed-32-little <- ids>>, id >= 0, do: id

IO.puts("  #{near} of #{size * size} pixels nearer than a metre, " <>
          "#{length(drawn)} pixels drawn")
