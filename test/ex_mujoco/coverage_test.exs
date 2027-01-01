defmodule ExMujoco.CoverageTest do
  use ExUnit.Case, async: true

  alias ExMujoco.Coverage

  @project Path.expand("../..", __DIR__)

  # The judgement is a function of two lists — the declarations clang reads and
  # the surface the compiled package exports. These cases fix both by hand, so
  # the rules are specified without needing clang or a MuJoCo build.

  describe "a function" do
    test "is covered by the generated API when ExMujoco.Api exports its name" do
      report =
        judge([declaration("mj_step", ["const mjModel *", "mjData *"])], functions: ["mj_step"])

      assert report.functions.generated == ["mj_step"]
      assert report.functions.bindable == []
    end

    test "is covered by hand when the manifest names the C function a NIF translates" do
      report =
        judge([declaration("mj_step", ["const mjModel *", "mjData *"])],
          hand_written: ["mj_step"]
        )

      assert report.functions.by_hand == ["mj_step"]
    end

    test "is bindable when the signature is values, strings and const buffers" do
      report =
        judge([
          declaration("mju_dot3", ["const mjtNum *", "const mjtNum *"], returns: "mjtNum")
        ])

      assert report.functions.bindable == ["mju_dot3"]
    end

    test "is blocked when it writes into a buffer whose length nothing states" do
      report =
        judge([
          declaration("mj_getState", ["const mjModel *", "const mjData *", "mjtNum *", "int"])
        ])

      assert report.functions.blocked == %{"mj_getState" => :writable_buffer}
    end

    test "is blocked when a parameter is a typedef'd callback, desugared to a function pointer" do
      callback = type("mjfPluginLibraryLoadCallback", "void (*)(const char *, int, int)")

      report =
        judge([
          declaration("mj_loadAllPluginLibraries", ["const char *", callback])
        ])

      assert report.functions.blocked == %{"mj_loadAllPluginLibraries" => :callback}
    end

    test "is blocked when it takes a struct by value" do
      rect = type("mjrRect", "struct mjrRect_")

      report =
        judge([declaration("mjr_rectangle", [rect, "int", "int", "int", "int"])])

      assert report.functions.blocked == %{"mjr_rectangle" => :by_value_struct}
    end

    test "is blocked when it is variadic" do
      report = judge([declaration("mju_error", ["const char *"], variadic: true)])

      assert report.functions.blocked == %{"mju_error" => :variadic}
    end

    test "is blocked when its return type is a pointer a NIF cannot answer" do
      report =
        judge([
          declaration("mj_copyData", ["mjData *", "const mjModel *", "const mjData *"],
            returns: "mjData *"
          )
        ])

      assert report.functions.blocked == %{"mj_copyData" => :return}
    end

    test "is blocked when a parameter points at a struct a NIF cannot pass" do
      report = judge([declaration("mj_defaultOption", ["mjOption *"])])

      assert report.functions.blocked == %{"mj_defaultOption" => :opaque}
    end

    test "counts each blocked function once, by the first reason its signature gives" do
      report =
        judge([
          declaration("mju_error", ["const char *"], variadic: true),
          declaration("mj_defaultOption", ["mjOption *"]),
          declaration("mj_getState", ["const mjModel *", "mjData *", "mjtNum *", "int"])
        ])

      assert report.functions.blocked_counts == %{
               variadic: 1,
               opaque: 1,
               writable_buffer: 1
             }
    end
  end

  describe "a field of mjModel or mjData" do
    test "is readable when the generated module exports its getter" do
      report =
        judge_structs(
          %{"mjModel" => ["nq", "opt"], "mjData" => []},
          fields: %{"mjModel" => ["nq"], "mjData" => []}
        )

      assert report.fields["mjModel"].readable == ["nq"]
      assert report.fields["mjModel"].unreadable == ["opt"]
    end

    test "whose C name starts with a capital is readable through the downcased getter" do
      report =
        judge_structs(%{"mjModel" => [], "mjData" => ["M"]},
          fields: %{"mjModel" => [], "mjData" => ["m"]}
        )

      assert report.fields["mjData"].readable == ["M"]
    end

    test "that holds an address is counted apart from the fields without a getter" do
      report =
        Coverage.judge(
          %{
            functions: [],
            enums: [],
            structs: %{
              "mjModel" => [field("nq", "int"), field("buffer", "void *")],
              "mjData" => [field("arena", "void *"), field("plugin_data", "uintptr_t *")]
            }
          },
          surface!(fields: %{"mjModel" => ["nq"], "mjData" => []})
        )

      assert report.fields["mjModel"].unreadable == []
      assert report.fields["mjData"].unreadable == []
      assert report.fields["mjModel"].addresses == ["mjModel.buffer"]
      assert report.fields["mjData"].addresses == ["mjData.arena", "mjData.plugin_data"]
    end

    test "and a field that holds a value is still one without a getter when it lacks one" do
      report =
        judge_structs(%{"mjModel" => ["nq", "opt"], "mjData" => []},
          fields: %{"mjModel" => ["nq"], "mjData" => []}
        )

      assert verdict(report, "read the top-level fields of `mjModel` and `mjData`") == :partial
    end

    test "every value read and only addresses left is yes, naming the addresses" do
      report =
        Coverage.judge(
          %{
            functions: [],
            enums: [],
            structs: %{
              "mjModel" => [field("nq", "int"), field("buffer", "void *")],
              "mjData" => [field("arena", "void *")]
            }
          },
          surface!(fields: %{"mjModel" => ["nq"], "mjData" => []})
        )

      assert verdict(report, "read the top-level fields of `mjModel` and `mjData`") == :yes
      assert Enum.find(report.capabilities, &(&1.name =~ "top-level")).how =~ "mjModel.buffer"
    end

    test "is writable when a mjtState element names it" do
      report =
        judge_structs(
          %{"mjModel" => [], "mjData" => ["ctrl", "qpos", "time"]},
          state_elements: ["time", "qpos", "ctrl"]
        )

      assert report.fields["mjData"].writable == %{
               "ctrl" => "ctrl",
               "qpos" => "qpos",
               "time" => "time"
             }
    end

    test "the warmstart is written through qacc_warmstart, the member of another word" do
      report =
        judge_structs(
          %{"mjModel" => [], "mjData" => ["qacc_warmstart"]},
          state_elements: ["warmstart"]
        )

      assert report.fields["mjData"].writable == %{"qacc_warmstart" => "warmstart"}
    end

    test "is not writable when the wrapper has no put_state/3" do
      report =
        judge_structs(
          %{"mjModel" => [], "mjData" => ["ctrl"]},
          state_elements: ["ctrl"],
          state_writer?: false
        )

      assert report.fields["mjData"].writable == %{}
    end

    test "of the model is never writable, even when a state element shares its name" do
      report =
        judge_structs(
          %{"mjModel" => ["qpos"], "mjData" => ["qpos"]},
          state_elements: ["qpos"]
        )

      assert report.fields["mjModel"].writable == %{}
      assert report.fields["mjData"].writable == %{"qpos" => "qpos"}
    end

    test "names the state elements that matched no field" do
      report =
        judge_structs(
          %{"mjModel" => [], "mjData" => ["ctrl"]},
          state_elements: ["ctrl", "mocap_pos"]
        )

      assert report.fields["mjData"].unwritten_elements == ["mocap_pos"]
    end
  end

  describe "a struct other than mjModel and mjData" do
    test "is reachable when a bound function's signature names it" do
      report =
        judge(
          [
            declaration("mj_contactForce", [
              "const mjModel *",
              "const mjData *",
              "int",
              "const mjContact *"
            ])
          ],
          hand_written: ["mj_contactForce"],
          structs: %{"mjContact" => ["geom", "dist"]}
        )

      assert report.structs["mjContact"].named_by == ["mj_contactForce"]
    end

    test "is unreachable when no getter and no bound function names it" do
      report = judge([], structs: %{"mjOption" => ["timestep"]})

      assert report.structs["mjOption"] == %{fields: 1, named_by: [], read_as_map: []}
    end

    test "is reachable when a member of that type has a getter, which answers a map" do
      report =
        Coverage.judge(
          %{
            functions: [],
            enums: [],
            structs: %{
              "mjModel" => [field("stat", "mjStatistic")],
              "mjData" => [],
              "mjStatistic" => [%{name: "meanmass", type: type("mjtNum")}]
            }
          },
          surface!(fields: %{"mjModel" => ["stat"], "mjData" => []})
        )

      assert report.structs["mjStatistic"].read_as_map == ["mjModel.stat"]
    end
  end

  describe "an enum" do
    test "is exposed when its Types module exists" do
      report = judge([], enums: [%{name: "mjtGeom", values: []}], types: [ExMujoco.Types.Geom])

      assert report.enums == %{total: 1, missing: []}
    end

    test "is missing when no Types module claims it" do
      report = judge([], enums: [%{name: "mjtNothing", values: []}])

      assert report.enums.missing == ["mjtNothing"]
    end
  end

  describe "what a caller can do" do
    test "driving actuators is yes when nu is readable and ctrl is writable" do
      report =
        judge_structs(%{"mjModel" => ["nu"], "mjData" => ["ctrl"]},
          fields: %{"mjModel" => ["nu"], "mjData" => ["ctrl"]},
          state_elements: ["ctrl"]
        )

      assert verdict(report, "drive actuators") == :yes
    end

    test "driving actuators is no when nothing writes ctrl" do
      report =
        judge_structs(%{"mjModel" => ["nu"], "mjData" => ["ctrl"]},
          fields: %{"mjModel" => ["nu"], "mjData" => ["ctrl"]}
        )

      assert verdict(report, "drive actuators") == :no
    end

    test "applying an external force is yes when xfrc_applied is a state element" do
      report =
        judge_structs(
          %{"mjModel" => [], "mjData" => ["xfrc_applied"]},
          state_elements: ["xfrc_applied"]
        )

      assert verdict(report, "apply an external Cartesian force or torque") == :yes
    end

    test "reading contacts is partial when contact_force is bound but the contact list is not exposed" do
      report =
        judge(
          [
            declaration("mj_contactForce", [
              "const mjModel *",
              "const mjData *",
              "int",
              "mjtNum *"
            ])
          ],
          hand_written: ["mj_contactForce"],
          structs: %{"mjModel" => [], "mjData" => ["ncon"]},
          fields: %{"mjModel" => [], "mjData" => ["ncon"]}
        )

      assert verdict(report, "read contacts") == :partial
    end

    test "reading contacts is yes when the contact array itself is exposed" do
      report =
        judge_structs(
          %{"mjModel" => [], "mjData" => ["contact"]},
          fields: %{"mjModel" => [], "mjData" => ["contact"]}
        )

      assert verdict(report, "read contacts") == :yes
    end

    test "adding a contact by hand is yes when mj_addContact is bound" do
      report =
        judge(
          [
            declaration("mj_addContact", [
              "const mjModel *",
              "mjData *",
              "const mjContact *"
            ])
          ],
          hand_written: ["mj_addContact"]
        )

      assert verdict(report, "add a contact by hand") == :yes
    end

    test "adding a contact by hand is no when only the step's own contacts exist" do
      report = judge([declaration("mj_step", ["const mjModel *", "mjData *"])])

      assert verdict(report, "add a contact by hand") == :no
    end

    test "computing a length range is yes when mj_setLengthRange is bound" do
      report =
        judge(
          [declaration("mj_setLengthRange", ["mjModel *", "mjData *", "int", "const mjLROpt *"])],
          hand_written: ["mj_setLengthRange"]
        )

      assert verdict(report, "compute an actuator's length range") == :yes
    end

    test "resolving an orientation is yes when mjs_resolveOrientation is bound" do
      report =
        judge(
          [
            declaration("mjs_resolveOrientation", ["double *", "mjtByte", "const char *"],
              returns: "const char *"
            )
          ],
          hand_written: ["mjs_resolveOrientation"]
        )

      assert verdict(report, "resolve an MJCF orientation to a quaternion") == :yes
    end

    test "finding out which plugins are registered is yes when the plugin lookups are bound" do
      report =
        judge(
          [
            declaration("mjp_getPlugin", ["const char *", "int *"], returns: "const mjpPlugin *"),
            declaration("mjp_getPluginAtSlot", ["int"], returns: "const mjpPlugin *")
          ],
          hand_written: ["mjp_getPlugin", "mjp_getPluginAtSlot"]
        )

      assert verdict(report, "find out which plugins are registered") == :yes
    end

    test "loading plugin libraries is yes when mj_loadAllPluginLibraries is bound" do
      report =
        judge(
          [
            declaration("mj_loadAllPluginLibraries", [
              "const char *",
              "mjfPluginLibraryLoadCallback"
            ])
          ],
          hand_written: ["mj_loadAllPluginLibraries"]
        )

      assert verdict(report, "load plugin libraries from a directory") == :yes
    end

    test "loading plugin libraries is no while the callback cannot be carried" do
      report =
        judge([
          declaration("mj_loadAllPluginLibraries", [
            "const char *",
            "mjfPluginLibraryLoadCallback"
          ])
        ])

      assert verdict(report, "load plugin libraries from a directory") == :no
    end

    test "the renderer's identity is yes when mjr_getRendererInfo is bound" do
      report =
        judge([declaration("mjr_getRendererInfo", ["mjrRendererInfo *"])],
          hand_written: ["mjr_getRendererInfo"]
        )

      assert verdict(report, "know which renderer and backend draw") == :yes
    end

    test "what a spec compiles with is yes when mjs_getCompiler is bound" do
      report =
        judge(
          [
            declaration("mjs_getCompiler", ["const mjsElement *"], returns: "mjsCompiler *")
          ],
          hand_written: ["mjs_getCompiler"]
        )

      assert verdict(report, "read what a spec is compiled with") == :yes
    end

    test "the camera a renderer draws through is yes when mjv_camera2GLCamera is bound" do
      report =
        judge(
          [
            declaration("mjv_camera2GLCamera", [
              "const mjModel *",
              "const mjData *",
              "const mjvCamera *"
            ])
          ],
          hand_written: ["mjv_camera2GLCamera"]
        )

      assert verdict(report, "the camera a renderer draws through") == :yes
    end

    test "replacing a body by a frame is yes when mjs_bodyToFrame is bound" do
      report =
        judge([declaration("mjs_bodyToFrame", ["mjsBody *"])],
          hand_written: ["mjs_bodyToFrame"]
        )

      assert verdict(report, "replace a body by a frame") == :yes
    end

    test "replacing a body by a frame is no when only the spec's fields are bound" do
      report =
        judge([declaration("mjs_getCompiler", ["const mjsElement *"], returns: "mjsCompiler *")],
          hand_written: ["mjs_getCompiler"]
        )

      assert verdict(report, "replace a body by a frame") == :no
    end

    test "the plugin a geom's collision is, is yes when mjc_getSDF is bound" do
      report =
        judge(
          [declaration("mjc_getSDF", ["const mjModel *", "int"], returns: "const mjpPlugin *")],
          hand_written: ["mjc_getSDF"]
        )

      assert verdict(report, "the signed-distance-field plugin a geom carries") == :yes
    end

    test "which viewport a point falls in is yes when mjr_findRect is bound" do
      report =
        judge([declaration("mjr_findRect", ["int", "int", "int", "const mjrRect *"])],
          hand_written: ["mjr_findRect"]
        )

      assert verdict(report, "which viewport a point falls in") == :yes
    end

    test "the UI themes are yes when both theme functions are bound" do
      report =
        judge(
          [
            declaration("mjui_themeColor", ["int"], returns: "mjuiThemeColor"),
            declaration("mjui_themeSpacing", ["int"], returns: "mjuiThemeSpacing")
          ],
          hand_written: ["mjui_themeColor", "mjui_themeSpacing"]
        )

      assert verdict(report, "the colours of MuJoCo's own UI themes") == :yes
    end

    test "the UI themes are no when only the colours come across" do
      report =
        judge([declaration("mjui_themeColor", ["int"], returns: "mjuiThemeColor")],
          hand_written: ["mjui_themeColor"]
        )

      assert verdict(report, "the colours of MuJoCo's own UI themes") == :no
    end

    test "a mesh in memory is yes when a built-in shape and a compile against a VFS are bound" do
      report =
        judge(
          [
            declaration("mjs_makeMesh", ["mjsMesh *"]),
            declaration("mj_compile", ["mjSpec *", "const mjVFS *"], returns: "mjModel *")
          ],
          hand_written: ["mjs_makeMesh", "mj_compile"]
        )

      assert verdict(report, "a mesh built in memory") == :yes
    end

    test "a mesh in memory is partial while only the built-in shape can be made" do
      report =
        judge([declaration("mjs_makeMesh", ["mjsMesh *"])], hand_written: ["mjs_makeMesh"])

      assert verdict(report, "a mesh built in memory") == :partial
    end

    test "the files a model needs is no, and says why: an mjStringVec cannot cross" do
      report =
        judge(
          [
            declaration("mju_getXMLDependencies", ["const char *", "mjStringVec *"])
          ],
          hand_written: ["mju_getXMLDependencies"]
        )

      assert verdict(report, "know which files a model needs") == :no

      capability = Enum.find(report.capabilities, &(&1.name =~ "files a model needs"))
      assert capability.how =~ "libc++"
    end

    test "simulation options are no when mjOption is a by-value member no function takes" do
      report =
        judge([], structs: %{"mjModel" => [], "mjData" => [], "mjOption" => ["timestep"]})

      assert verdict(
               report,
               "read or set simulation options (timestep, gravity, integrator, solver)"
             ) == :no
    end

    test "changing a model parameter in memory is no when no mjs_* function is bound" do
      report = judge([declaration("mjs_setDouble", ["mjsElement *", "int", "double"])])

      assert verdict(
               report,
               "change a model parameter in memory (friction, mass, payload)"
             ) == :no
    end

    test "changing a model parameter in memory is no while only the spec's diagnostics are bound" do
      report =
        judge([declaration("mjs_getError", ["mjSpec *"], returns: "const char *")],
          functions: ["mjs_getError"]
        )

      assert verdict(
               report,
               "change a model parameter in memory (friction, mass, payload)"
             ) == :no
    end

    test "changing a model parameter in memory is yes when the call that writes a field is bound" do
      report =
        judge([declaration("mjs_setDouble", ["mjsElement *", "int", "double"])],
          functions: ["mjs_setDouble"]
        )

      assert verdict(
               report,
               "change a model parameter in memory (friction, mass, payload)"
             ) == :yes
    end
  end

  describe "the package's own surface" do
    test "names the functions and fields the compiled modules export" do
      surface = Coverage.surface(@project)

      assert MapSet.member?(surface.functions, "mj_step1")
      refute MapSet.member?(surface.functions, "mj_step")

      assert MapSet.member?(surface.hand_written, "mj_step")

      assert MapSet.member?(surface.fields["mjModel"], "nq")
      assert MapSet.member?(surface.fields["mjModel"], "opt")
      refute MapSet.member?(surface.fields["mjModel"], "buffer")
    end

    test "names the mjtState elements, not their combinations" do
      surface = Coverage.surface(@project)

      assert "ctrl" in surface.state_elements
      assert "qpos" in surface.state_elements
      refute "integration" in surface.state_elements
    end
  end

  # ------------------------------------------------------------------ fixtures

  defp judge(functions, surface \\ []) when is_list(functions) do
    declarations = %{
      functions: functions,
      structs: structs(Keyword.get(surface, :structs, %{})),
      enums: Keyword.get(surface, :enums, [])
    }

    Coverage.judge(declarations, surface!(Keyword.drop(surface, [:structs, :enums])))
  end

  defp judge_structs(structs, surface) do
    declarations = %{
      functions: [],
      structs: structs(structs),
      enums: []
    }

    Coverage.judge(declarations, surface!(Keyword.drop(surface, [:structs, :enums])))
  end

  defp structs(fields_by_struct) do
    Map.new(fields_by_struct, fn {name, fields} -> {name, Enum.map(fields, &field/1)} end)
  end

  defp surface!(overrides) do
    base = %{
      functions: MapSet.new(),
      hand_written: MapSet.new(),
      fields: %{"mjModel" => MapSet.new(), "mjData" => MapSet.new()},
      state_elements: [],
      state_writer?: true,
      enums: MapSet.new(),
      renderer?: false,
      spec_edit?: false
    }

    Enum.reduce(overrides, base, fn
      {:functions, names}, surface -> %{surface | functions: MapSet.new(names)}
      {:hand_written, names}, surface -> %{surface | hand_written: MapSet.new(names)}
      {:fields, fields}, surface -> %{surface | fields: readable(fields)}
      {:state_elements, elements}, surface -> %{surface | state_elements: elements}
      {:state_writer?, flag}, surface -> %{surface | state_writer?: flag}
      {:types, modules}, surface -> %{surface | enums: MapSet.new(modules)}
      {:renderer?, flag}, surface -> %{surface | renderer?: flag}
      {:spec_edit?, flag}, surface -> %{surface | spec_edit?: flag}
    end)
  end

  defp readable(fields) do
    Map.new(fields, fn {struct, names} -> {struct, MapSet.new(names)} end)
  end

  defp verdict(report, name) do
    Enum.find_value(report.capabilities, fn capability ->
      if capability.name == name, do: capability.verdict
    end)
  end

  defp declaration(name, parameters, opts \\ []) do
    %{
      name: name,
      returns: type(Keyword.get(opts, :returns, "void")),
      parameters: Enum.map(parameters, &parameter/1),
      variadic: Keyword.get(opts, :variadic, false)
    }
  end

  defp parameter(%{spelling: _, desugared: _} = type), do: type
  defp parameter(spelling) when is_binary(spelling), do: type(spelling)

  defp type(%{spelling: _, desugared: _} = type), do: type
  defp type(spelling), do: type(spelling, spelling)
  defp type(spelling, desugared), do: %{spelling: spelling, desugared: desugared}

  defp field(name), do: field(name, "mjtNum *")
  defp field(name, spelling), do: %{name: name, type: type(spelling)}
end
