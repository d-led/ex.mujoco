// The hand-written half of the NIF.
//
// Everything that needs a decision per call lives here: reading a file whose
// failure is a buffer of text, making a data block from a model, stepping, and
// the state signature. Everything with a signature that speaks for itself is
// generated into `generated/functions.inc` and `generated/fields.inc`, both of
// which are in this translation unit.
//
// Note the shape of every entry point: decode arguments, then one call into
// MuJoCo through `exmujoco::call`, which is what keeps a MuJoCo error from
// aborting the VM. See `mj_call.hpp`.

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

#include <erl_nif.h>
#include <fine.hpp>
#include <mujoco/mujoco.h>

#include "exceptions.hpp"
#include "gl.hpp"
#include "handles.hpp"
#include "mj_call.hpp"
#include "out_buffer.hpp"
#include "renderer.hpp"
#include "struct_maps.hpp"

namespace exmujoco {

// ---------------------------------------------------------------------- handles

// `Model` and `Data` are defined in `handles.hpp`: a renderer holds one of the
// first, so both sides of this file need to see them.

}  // namespace exmujoco

FINE_RESOURCE(exmujoco::Model);
FINE_RESOURCE(exmujoco::Data);
FINE_RESOURCE(exmujoco::Element);
FINE_RESOURCE(exmujoco::Renderer);
FINE_RESOURCE(exmujoco::Scene);
FINE_RESOURCE(exmujoco::Option);
FINE_RESOURCE(exmujoco::Context);
FINE_RESOURCE(exmujoco::Camera);
FINE_RESOURCE(exmujoco::Perturb);
FINE_RESOURCE(exmujoco::Vfs);
FINE_RESOURCE(exmujoco::Cache);

namespace exmujoco {

// Fine stores a NIF's answer in a local, so no NIF can answer `void`. MuJoCo's
// `void` means "it worked; ask the data", which crosses as `:ok`.
//
// The atom is named at each call rather than kept in a global that Fine caches
// a term for at load: on Windows the cached term does not survive into a later
// call, and a truncated atom term is `:""` — an atom nobody meant to write.
inline fine::Atom ok() { return fine::Atom("ok"); }

// `:nil` for the same reason and made the same way: a NIF answering `nullptr`
// from a `const char*` — `mjs_getWarning` out of range — must not answer the
// `:nil` in Fine's cached table.
inline fine::Atom nil() { return fine::Atom("nil"); }

// The pointer MuJoCo answered, held as the reference it is, or `:nil` when it
// answered none. Whether the resource frees that pointer or borrows it is the
// resource's own answer, not the binding's.
template <typename Resource, typename Pointer>
std::variant<fine::ResourcePtr<Resource>, fine::Atom> hold(Pointer *pointer) {
  if (pointer == nullptr) {
    return nil();
  }
  return fine::make_resource<Resource>(pointer);
}

// The base element of any element struct: `mjsBody` and its siblings all start
// with an `mjsElement*`, and a `mjsElement*` is that base itself.
inline mjsElement *element_of(mjsElement *element) { return element; }
template <typename Pointer> mjsElement *element_of(Pointer *pointer) { return pointer->element; }

// The element MuJoCo answered, held as the reference it is — the spec the call
// was made on is kept, so the element cannot be freed underneath the handle —
// or `:nil` when MuJoCo answered no element.
template <typename Pointer>
std::variant<fine::ResourcePtr<exmujoco::Element>, fine::Atom> hold_element(
    Pointer *pointer, fine::ResourcePtr<exmujoco::Spec> spec, const char *type) {
  if (pointer == nullptr) {
    return nil();
  }
  return fine::make_resource<exmujoco::Element>(spec, element_of(pointer), pointer, type);
}

// The element a handle holds, as the concrete struct a parameter asks for. An
// element handle remembers which struct it was obtained as — `mjs_findBody`
// answers a body, `mjs_findElement` answers the base — and a parameter of a
// concrete type takes an element of that type: `mjs_asBody/1` is how a base
// becomes a body. Anything else is an argument error naming both.
template <typename Pointer>
Pointer *element_as(fine::ResourcePtr<exmujoco::Element> handle, const char *type,
                    ErlNifEnv *env) {
  // `raise_argument` throws, so there is nothing to hand back after it — and
  // nothing written after it either: MSVC sees the statement unreachable and
  // /WX takes that for an error, which is why the return is the one both paths
  // share.
  if (std::strcmp(handle->type, type) != 0) {
    raise_argument(env, std::string("expected a ") + type + ", got a " + handle->type);
  }
  return static_cast<Pointer *>(handle->typed);
}

// A parameter MuJoCo documents as nullable: an element of that type, or `nil`
// for a null pointer — `mjs_addBody/2` with no default is the body that
// inherits the class of the body it is added to.
template <typename Pointer>
Pointer *element_or_null(fine::Term term, const char *type, ErlNifEnv *env) {
  if (term == fine::Term(enif_make_atom(env, "nil"))) {
    return nullptr;
  }
  return element_as<Pointer>(
      fine::decode<fine::ResourcePtr<exmujoco::Element>>(env, term), type, env);
}

// A struct MuJoCo takes or answers by value crosses as the tuple of its fields,
// in the order the C struct declares them: `mjrRect` is
// `{left, bottom, width, height}` and nothing else, because a value has no
// identity to hold onto. `rect_of` builds the C struct from the tuple the NIF
// decoded, `rect_tuple` the other way for the one MuJoCo answers.
inline mjrRect rect_of(const std::tuple<int64_t, int64_t, int64_t, int64_t> &fields) {
  mjrRect rect;
  rect.left = static_cast<int>(std::get<0>(fields));
  rect.bottom = static_cast<int>(std::get<1>(fields));
  rect.width = static_cast<int>(std::get<2>(fields));
  rect.height = static_cast<int>(std::get<3>(fields));
  return rect;
}

inline std::tuple<int64_t, int64_t, int64_t, int64_t> rect_tuple(const mjrRect &rect) {
  return {rect.left, rect.bottom, rect.width, rect.height};
}

// An array argument the caller may leave out: `nil` is the null pointer C says
// means "not given", which is how `mjs_setToPosition` takes a damping value or
// a damping ratio and never both. The binary is the caller's own — MuJoCo reads
// it, and the binding checks its length before the call.
template <typename Number> Number *array_or_null(fine::Term term, ErlNifEnv *env) {
  if (term == fine::Term(enif_make_atom(env, "nil"))) {
    return nullptr;
  }
  return reinterpret_cast<Number *>(fine::decode<ErlNifBinary>(env, term).data);
}

namespace {

// ---------------------------------------------------------------------- helpers

// MuJoCo reports a compile failure by writing into a buffer it was given, and by
// calling mju_error for the failures that are not the file's fault. Both arrive
// here as a thrown runtime_error carrying the text.
std::runtime_error failure(const char *error,
                           const std::string &fallback) {
  return std::runtime_error(error != nullptr && error[0] != '\0' ? error
                                                                 : fallback);
}

mjModel *model_from_file(const std::string &path, const mjVFS *vfs) {
  char error[1024] = {0};

  mjModel *model = call([&] {
    return ::mj_loadXML(path.c_str(), vfs, error, sizeof(error));
  });

  if (model == nullptr) {
    throw failure(error, "MuJoCo could not read " + path);
  }

  return model;
}

mjModel *model_from_string(const std::string &xml, const mjVFS *vfs) {
  char error[1024] = {0};

  mjSpec *spec = call([&] {
    return ::mj_parseXMLString(xml.c_str(), vfs, error, sizeof(error));
  });

  if (spec == nullptr) {
    throw failure(error, "MuJoCo could not parse the model");
  }

  mjModel *model = nullptr;

  try {
    model = call([&] { return ::mj_compile(spec, vfs); });
  } catch (...) {
    mj_deleteSpec(spec);
    throw;
  }

  mj_deleteSpec(spec);

  if (model == nullptr) {
    throw failure(error, "MuJoCo could not compile the model");
  }

  return model;
}

// A float64 binary, checked against what MuJoCo is about to be told it holds.
const mjtNum *as_mjtNum(const ErlNifBinary &binary, size_t expected) {
  if (binary.size != expected * sizeof(mjtNum)) {
    throw std::invalid_argument(
        "expected " + std::to_string(expected) + " float64 values, got " +
        std::to_string(binary.size) + " bytes");
  }

  return reinterpret_cast<const mjtNum *>(binary.data);
}

// A float64 binary the caller may leave out: `nil` is the null pointer the
// signature says means "the buffer's own", and anything else is checked against
// the length the model states.
const mjtNum *optional_mjtNum(const std::variant<ErlNifBinary, fine::Atom> &argument,
                             size_t expected) {
  if (std::holds_alternative<ErlNifBinary>(argument)) {
    return as_mjtNum(std::get<ErlNifBinary>(argument), expected);
  }

  return nullptr;
}

}  // namespace
}  // namespace exmujoco

// ---------------------------------------------------------------------- model

namespace {

using exmujoco::Data;
using exmujoco::Model;
using exmujoco::Vfs;

fine::ResourcePtr<Model> load_xml(ErlNifEnv *, std::string path,
                                  std::optional<fine::ResourcePtr<Vfs>> vfs) {
  return fine::make_resource<Model>(
      exmujoco::model_from_file(path, exmujoco::vfs_or_null(vfs)));
}
FINE_NIF(load_xml, 0);

fine::ResourcePtr<Model> load_xml_string(ErlNifEnv *, std::string xml,
                                         std::optional<fine::ResourcePtr<Vfs>> vfs) {
  return fine::make_resource<Model>(
      exmujoco::model_from_string(xml, exmujoco::vfs_or_null(vfs)));
}
FINE_NIF(load_xml_string, 0);

// `mju_getXMLDependencies`: the files an MJCF or URDF names — itself, the files
// it `<include>`s, and the meshes, textures and height fields its assets name,
// resolved against the model's directory. MuJoCo fills an `mjStringVec`, which
// in C++ is a `std::vector<std::string>`, out of an unordered set: the answer is
// sorted here, by the file's own name, because the directory part is spelled two
// ways on Windows — as the caller gave it, and as MuJoCo resolved it.
fine::Term xml_dependencies(ErlNifEnv *env, std::string path) {
  std::vector<std::string> dependencies;

  exmujoco::call([&] { ::mju_getXMLDependencies(path.c_str(), &dependencies); });

  std::sort(dependencies.begin(), dependencies.end(),
            [](const std::string &left, const std::string &right) {
              const auto l = std::filesystem::path(left).filename().string();
              const auto r = std::filesystem::path(right).filename().string();
              return l == r ? left < right : l < r;
            });

  return fine::Term(fine::encode(env, dependencies));
}
FINE_NIF(xml_dependencies, 0);

// ---------------------------------------------------------------------- vfs

// An empty `mjVFS`. `mj_defaultVFS` is the resource's constructor — it fills a
// struct the caller owns — so creating one is this call and re-initialising a
// live one is not offered: that would drop the files it carries.
fine::ResourcePtr<exmujoco::Vfs> vfs_new(ErlNifEnv *) {
  return fine::make_resource<exmujoco::Vfs>();
}
FINE_NIF(vfs_new, 0);

// ---------------------------------------------------------------------- data

fine::ResourcePtr<Data> data(ErlNifEnv *, fine::ResourcePtr<Model> model) {
  return fine::make_resource<Data>(model);
}
FINE_NIF(data, 0);

fine::Atom reset(ErlNifEnv *, fine::ResourcePtr<Data> handle) {
  exmujoco::call([&] { ::mj_resetData(handle->model->model, handle->data); });
  return exmujoco::ok();
}
FINE_NIF(reset, 0);

fine::Atom forward(ErlNifEnv *, fine::ResourcePtr<Data> handle) {
  exmujoco::call([&] { ::mj_forward(handle->model->model, handle->data); });
  return exmujoco::ok();
}
FINE_NIF(forward, 0);

fine::Atom step(ErlNifEnv *, fine::ResourcePtr<Data> handle) {
  exmujoco::call([&] { ::mj_step(handle->model->model, handle->data); });
  return exmujoco::ok();
}
FINE_NIF(step, 0);

// ---------------------------------------------------------------------- state

int64_t state_size(ErlNifEnv *, fine::ResourcePtr<Model> handle, int64_t signature) {
  return exmujoco::call([&] {
    return ::mj_stateSize(handle->model, static_cast<int>(signature));
  });
}
FINE_NIF(state_size, 0);

fine::Term get_state(ErlNifEnv *env, fine::ResourcePtr<Data> handle,
                     int64_t signature) {
  int size = exmujoco::call([&] {
    return ::mj_stateSize(handle->model->model, static_cast<int>(signature));
  });

  std::vector<mjtNum> state(static_cast<size_t>(size));

  exmujoco::call([&] {
    ::mj_getState(handle->model->model, handle->data, state.data(),
                  static_cast<int>(signature));
  });

  return fine::make_new_binary(env, reinterpret_cast<const char *>(state.data()),
                               sizeof(mjtNum) * state.size());
}
FINE_NIF(get_state, 0);

fine::Atom set_state(ErlNifEnv *env, fine::ResourcePtr<Data> handle, int64_t signature,
                      ErlNifBinary values) {
  return exmujoco::argument_errors(env, [&] {
    int size = exmujoco::call([&] {
      return ::mj_stateSize(handle->model->model, static_cast<int>(signature));
    });

    const mjtNum *state = exmujoco::as_mjtNum(values, static_cast<size_t>(size));

    exmujoco::call([&] {
      ::mj_setState(handle->model->model, handle->data, state,
                    static_cast<int>(signature));
    });

    return exmujoco::ok();
  });
}
FINE_NIF(set_state, 0);

// How many float64 values `set_state` wants, so a caller can be told what it
// asked for by name before handing over a binary of another size. It takes the
// data because `set_state` does: a state signature is only meaningful together
// with the model the data belongs to.
int64_t data_state_size(ErlNifEnv *, fine::ResourcePtr<Data> handle,
                        int64_t signature) {
  return exmujoco::call([&] {
    return static_cast<int64_t>(
        ::mj_stateSize(handle->model->model, static_cast<int>(signature)));
  });
}
FINE_NIF(data_state_size, 0);

// ---------------------------------------------------------------------- contacts

// `mj_contactForce` writes six numbers into a buffer the caller owns. A NIF that
// took the buffer would be asking Elixir to guess its length, so it allocates it
// and answers the six.
fine::Term contact_force(ErlNifEnv *env, fine::ResourcePtr<Data> handle,
                         int64_t index) {
  mjtNum force[6] = {0};

  exmujoco::call([&] {
    ::mj_contactForce(handle->model->model, handle->data,
                      static_cast<int>(index), force);
  });

  return fine::make_new_binary(env, reinterpret_cast<const char *>(force),
                               sizeof(force));
}
FINE_NIF(contact_force, 0);

// ---------------------------------------------------------------------- history

// `mj_readSensor` answers a pointer, not numbers: into `sensordata` when the
// sensor keeps no history, into the history when the time is a sample it holds,
// and into a buffer it is given when it interpolates. A NIF answers one thing,
// so the buffer `sensor_dim` sizes is allocated here and the numbers are copied
// out of whichever pointer says where they are.
fine::Term read_sensor(ErlNifEnv *env, fine::ResourcePtr<Data> handle, int64_t id,
                       double time, int64_t interp) {
  return exmujoco::argument_errors(env, [&] {
    const mjModel *model = handle->model->model;
    int sensor = static_cast<int>(id);

    if (sensor < 0 || sensor >= model->nsensor) {
      throw std::invalid_argument("sensor " + std::to_string(sensor) +
                                  " is not in this model: it has " +
                                  std::to_string(model->nsensor) + " sensor(s)");
    }

    int dim = model->sensor_dim[sensor];
    std::vector<mjtNum> interpolated(static_cast<size_t>(dim), 0.0);

    const mjtNum *values = exmujoco::call([&] {
      return ::mj_readSensor(model, handle->data, sensor, time, interpolated.data(),
                             static_cast<int>(interp));
    });

    const mjtNum *answer = values != nullptr ? values : interpolated.data();

    return fine::make_new_binary(env, reinterpret_cast<const char *>(answer),
                                 sizeof(mjtNum) * static_cast<size_t>(dim));
  });
}
FINE_NIF(read_sensor, 0);

// `mj_initCtrlHistory` fills an actuator's history buffer from the samples the
// caller gives; either array may be absent, and the buffer's own is used. The
// buffer is `actuator_history[2*id]` samples long — a length only the model
// knows, which is why the NIF reads it and checks the binaries against it.
fine::Atom init_ctrl_history(ErlNifEnv *env, fine::ResourcePtr<Data> handle, int64_t id,
                             std::variant<ErlNifBinary, fine::Atom> times,
                             std::variant<ErlNifBinary, fine::Atom> values) {
  return exmujoco::argument_errors(env, [&] {
    const mjModel *model = handle->model->model;
    int actuator = static_cast<int>(id);

    if (actuator < 0 || actuator >= model->nactuator) {
      throw std::invalid_argument("actuator " + std::to_string(actuator) +
                                  " is not in this model: it has " +
                                  std::to_string(model->nactuator) + " actuator(s)");
    }

    int samples = model->actuator_history[2 * actuator];

    if (samples == 0) {
      throw std::invalid_argument("actuator " + std::to_string(actuator) +
                                  " has no history buffer");
    }

    size_t count = static_cast<size_t>(samples);
    const mjtNum *given_times = exmujoco::optional_mjtNum(times, count);
    const mjtNum *given_values = exmujoco::optional_mjtNum(values, count);

    exmujoco::call([&] {
      ::mj_initCtrlHistory(model, handle->data, actuator, given_times, given_values);
    });

    return exmujoco::ok();
  });
}
FINE_NIF(init_ctrl_history, 0);

// `mj_initSensorHistory` is the sensor's, with `dim` numbers per sample and a
// `phase` for the interval sensors: the buffer is `sensor_history[2*id]`
// samples long, so `values` holds that many `sensor_dim` numbers.
fine::Atom init_sensor_history(ErlNifEnv *env, fine::ResourcePtr<Data> handle, int64_t id,
                               std::variant<ErlNifBinary, fine::Atom> times,
                               std::variant<ErlNifBinary, fine::Atom> values,
                               double phase) {
  return exmujoco::argument_errors(env, [&] {
    const mjModel *model = handle->model->model;
    int sensor = static_cast<int>(id);

    if (sensor < 0 || sensor >= model->nsensor) {
      throw std::invalid_argument("sensor " + std::to_string(sensor) +
                                  " is not in this model: it has " +
                                  std::to_string(model->nsensor) + " sensor(s)");
    }

    int samples = model->sensor_history[2 * sensor];

    if (samples == 0) {
      throw std::invalid_argument("sensor " + std::to_string(sensor) +
                                  " has no history buffer");
    }

    const mjtNum *given_times = exmujoco::optional_mjtNum(times, static_cast<size_t>(samples));
    const mjtNum *given_values = exmujoco::optional_mjtNum(
        values, static_cast<size_t>(samples) * static_cast<size_t>(model->sensor_dim[sensor]));

    exmujoco::call([&] {
      ::mj_initSensorHistory(model, handle->data, sensor, given_times, given_values, phase);
    });

    return exmujoco::ok();
  });
}
FINE_NIF(init_sensor_history, 0);

// `mj_extractState` picks the elements of one signature out of a state read
// with another: a saved state, a state from a model that has since gained an
// element. The destination is `mj_stateSize` numbers, which the NIF allocates.
fine::Term extract_state(ErlNifEnv *env, fine::ResourcePtr<Data> handle, ErlNifBinary state,
                         int64_t src_signature, int64_t dst_signature) {
  return exmujoco::argument_errors(env, [&] {
    const mjModel *model = handle->model->model;

    int src_size = exmujoco::call([&] {
      return ::mj_stateSize(model, static_cast<int>(src_signature));
    });
    const mjtNum *source = exmujoco::as_mjtNum(state, static_cast<size_t>(src_size));

    int dst_size = exmujoco::call([&] {
      return ::mj_stateSize(model, static_cast<int>(dst_signature));
    });
    std::vector<mjtNum> extracted(static_cast<size_t>(dst_size), 0.0);

    exmujoco::call([&] {
      ::mj_extractState(model, source, static_cast<int>(src_signature), extracted.data(),
                        static_cast<int>(dst_signature));
    });

    return fine::make_new_binary(env, reinterpret_cast<const char *>(extracted.data()),
                                 sizeof(mjtNum) * extracted.size());
  });
}
FINE_NIF(extract_state, 0);

// ---------------------------------------------------------------------- rendering

// Offscreen rendering, for a machine that has it. The renderer is a resource of
// its own because it owns a GL context's worth of objects — the model's meshes
// and textures are uploaded into it — and it has to outlive every call that
// draws.
//
// `renderer_available` is the question a caller asks first: a machine with no
// OpenGL still loads this package, steps and reads models, and says so here
// rather than failing at the first frame.
//
// The answer is an atom made here by name, not a `bool`: `Encoder<bool>` hands
// back Fine's `true`/`false` atoms, and under MSVC those arrive as `:""` — an
// atom whose name is empty — which a caller's `not` then raises on.
fine::Atom renderer_available(ErlNifEnv *) {
  std::string reason;

  return fine::Atom(exmujoco::renderable(&reason) ? "true" : "false");
}
FINE_NIF(renderer_available, 0);

// Why rendering is not available, in words a person can read. Empty when it is.
std::string renderer_unavailable_reason(ErlNifEnv *) {
  std::string reason;
  exmujoco::renderable(&reason);
  return reason;
}
FINE_NIF(renderer_unavailable_reason, 0);

// The scene, the options and the render context a renderer owns, borrowed: the
// handle keeps the renderer alive and frees nothing. What one of them is asked
// to make, free or resize is held back in `c_src/overrides.json`.
fine::ResourcePtr<exmujoco::Scene> renderer_scene(ErlNifEnv *,
                                                  fine::ResourcePtr<exmujoco::Renderer> renderer) {
  return fine::make_resource<exmujoco::Scene>(renderer);
}
FINE_NIF(renderer_scene, 0);

fine::ResourcePtr<exmujoco::Option> renderer_option(ErlNifEnv *,
                                                    fine::ResourcePtr<exmujoco::Renderer> renderer) {
  return fine::make_resource<exmujoco::Option>(renderer);
}
FINE_NIF(renderer_option, 0);

fine::ResourcePtr<exmujoco::Context> renderer_context(ErlNifEnv *,
                                                      fine::ResourcePtr<exmujoco::Renderer> renderer) {
  return fine::make_resource<exmujoco::Context>(renderer);
}
FINE_NIF(renderer_context, 0);

// A camera and a perturbation of the caller's own, each made with the default
// MuJoCo fills in and freed with the reference.
fine::ResourcePtr<exmujoco::Camera> camera_new(ErlNifEnv *) {
  return fine::make_resource<exmujoco::Camera>();
}
FINE_NIF(camera_new, 0);

fine::ResourcePtr<exmujoco::Perturb> perturb_new(ErlNifEnv *) {
  return fine::make_resource<exmujoco::Perturb>();
}
FINE_NIF(perturb_new, 0);

fine::ResourcePtr<exmujoco::Renderer> renderer_new(ErlNifEnv *env,
                                                   fine::ResourcePtr<Model> model,
                                                   int64_t width, int64_t height) {
  return exmujoco::argument_errors(env, [&] {
    return fine::make_resource<exmujoco::Renderer>(model, static_cast<int>(width),
                                                   static_cast<int>(height));
  });
}
FINE_NIF(renderer_new, 0);

// One step's images: `passes` names what to draw (`[:rgb, :depth, :segmentation]`),
// and the answer is one binary per pass, in that order.
//
// The scene is updated once and drawn once per pass, which is how MuJoCo's own
// renderer is used — and the reason a caller asks for one call rather than three
// is that three calls would update the scene three times.
fine::Term renderer_render(ErlNifEnv *env, fine::ResourcePtr<exmujoco::Renderer> renderer,
                           fine::ResourcePtr<Data> data, std::string camera,
                           std::vector<fine::Atom> passes) {
  return exmujoco::argument_errors(env, [&] {
    std::vector<exmujoco::Pass> wanted;
    wanted.reserve(passes.size());

    for (const auto &pass : passes) {
      const auto name = pass.to_string();

      if (name == "rgb") {
        wanted.push_back(exmujoco::Pass::kRgb);
      } else if (name == "depth") {
        wanted.push_back(exmujoco::Pass::kDepth);
      } else if (name == "segmentation") {
        wanted.push_back(exmujoco::Pass::kSegmentation);
      } else {
        throw std::invalid_argument("there is no '" + std::string(name) +
                                    "' pass: ask for :rgb, :depth or :segmentation");
      }
    }

    std::vector<std::string> images;
    images.reserve(wanted.size());

    renderer->render(data->data, camera, wanted, images);

    std::vector<ERL_NIF_TERM> terms;
    terms.reserve(images.size());

    for (const auto &image : images) {
      terms.push_back(fine::make_new_binary(env, image.data(), image.size()));
    }

    return fine::Term(enif_make_list_from_array(env, terms.data(),
                                                static_cast<unsigned int>(terms.size())));
  });
}
FINE_NIF(renderer_render, 0);

// ------------------------------------------------- a struct the caller writes

// `mj_setLengthRange` computes one actuator's length range and writes it into
// the model — the one call here that changes a compiled model — resetting and
// stepping `d` while it measures. `index` is a single actuator: MuJoCo has no
// "all of them" to name, so a caller that wants every actuator loops.
// `options` names the `mjLROpt` fields that differ from `mj_defaultLROpt`.
//
// MuJoCo answers 1 when the range was set (including when the options said to
// skip this actuator) and 0 with a sentence in `error` when the simulation
// could not run; an index that is not an actuator is an error, not a 0.
std::tuple<int64_t, std::string> set_length_range(ErlNifEnv *env,
                                                 fine::ResourcePtr<Data> handle,
                                                 int64_t index,
                                                 exmujoco::FieldMap options) {
  return exmujoco::argument_errors(env, [&] {
    const mjLROpt option = exmujoco::length_range_option(options);

    char error[200] = {0};

    int result = exmujoco::call([&] {
      return ::mj_setLengthRange(handle->model->model, handle->data,
                                 static_cast<int>(index), &option, error,
                                 static_cast<int>(sizeof error));
    });

    return std::make_tuple(static_cast<int64_t>(result), std::string(error));
  });
}
FINE_NIF(set_length_range, 0);

// `mj_addContact` copies one contact into the data's contact list, answering 0
// when it did and 1 when the arena had no room. The contact is a map of
// mjContact's fields — the shape `ExMujoco.Data.contact/1` answers.
int64_t add_contact(ErlNifEnv *env, fine::ResourcePtr<Data> handle,
                    exmujoco::FieldMap fields) {
  return exmujoco::argument_errors(env, [&] {
    const mjContact con = exmujoco::contact(fields);

    return static_cast<int64_t>(exmujoco::call(
        [&] { return ::mj_addContact(handle->model->model, handle->data, &con); }));
  });
}
FINE_NIF(add_contact, 0);

// ----------------------------------------------------------------- log config

// `mju_getLogConfig`: what MuJoCo's own log handler is set to write, and where.
fine::Term get_log_config(ErlNifEnv *env) {
  mjLogConfig config;
  exmujoco::call([&] { config = ::mju_getLogConfig(); });
  return exmujoco::log_config_map(env, config);
}
FINE_NIF(get_log_config, 0);

// `mju_setLogConfig`: the same, with the fields the caller names changed. It is
// MuJoCo's global, not a model's: it holds for every model on the node.
fine::Atom set_log_config(ErlNifEnv *env, exmujoco::FieldMap fields) {
  return exmujoco::argument_errors(env, [&] {
    const mjLogConfig config = exmujoco::log_config(fields);
    exmujoco::call([&] { ::mju_setLogConfig(config); });
    return exmujoco::ok();
  });
}
FINE_NIF(set_log_config, 0);

// ---------------------------------------------- what is registered with MuJoCo

// `mjp_getPlugin(name, &slot)`: the plugin registered under a name — matched
// without regard to case — and the slot it was given. `nil` when nothing is
// registered under it. A plugin is a struct of callbacks; what crosses is its
// readable half, which is what a caller can do anything with.
fine::Term plugin(ErlNifEnv *env, std::string name) {
  int slot = -1;

  const mjpPlugin *found =
      exmujoco::call([&] { return ::mjp_getPlugin(name.c_str(), &slot); });

  if (found == nullptr) {
    return fine::Term(fine::encode(env, exmujoco::nil()));
  }

  return exmujoco::plugin_map(env, slot, *found);
}
FINE_NIF(plugin, 0);

// `mjp_getPluginAtSlot(slot)`: the plugin of a slot, or `nil` past the last one.
// Plugins are numbered from zero.
fine::Term plugin_at_slot(ErlNifEnv *env, int64_t slot) {
  const mjpPlugin *found = exmujoco::call(
      [&] { return ::mjp_getPluginAtSlot(static_cast<int>(slot)); });

  if (found == nullptr) {
    return fine::Term(fine::encode(env, exmujoco::nil()));
  }

  return exmujoco::plugin_map(env, slot, *found);
}
FINE_NIF(plugin_at_slot, 0);

// `mjp_getResourceProvider(resource_name)`: the provider whose prefix matches
// the scheme of a resource name — `"http"` for `"http://example.com/a.png"` —
// and the slot it was registered at. A name with no scheme answers `nil`.
fine::Term resource_provider(ErlNifEnv *env, std::string name) {
  const mjpResourceProvider *found =
      exmujoco::call([&] { return ::mjp_getResourceProvider(name.c_str()); });

  if (found == nullptr) {
    return fine::Term(fine::encode(env, exmujoco::nil()));
  }

  // The lookup answers no slot, and the slot is the number the other lookup
  // takes: the table is walked to name it. A provider's slot counts from one.
  int64_t slot = 0;
  int count = exmujoco::call([&] { return ::mjp_resourceProviderCount(); });

  for (int candidate = 1; candidate <= count; ++candidate) {
    if (::mjp_getResourceProviderAtSlot(candidate) == found) {
      slot = candidate;
      break;
    }
  }

  return exmujoco::resource_provider_map(env, slot, *found);
}
FINE_NIF(resource_provider, 0);

// `mjp_getResourceProviderAtSlot(slot)`: a provider by slot, or `nil`. MuJoCo
// numbers resource providers from one — slot 1 is the first — while plugins
// count from zero.
fine::Term resource_provider_at_slot(ErlNifEnv *env, int64_t slot) {
  const mjpResourceProvider *found = exmujoco::call(
      [&] { return ::mjp_getResourceProviderAtSlot(static_cast<int>(slot)); });

  if (found == nullptr) {
    return fine::Term(fine::encode(env, exmujoco::nil()));
  }

  return exmujoco::resource_provider_map(env, slot, *found);
}
FINE_NIF(resource_provider_at_slot, 0);

// `mjp_findEncoder(filename, content_type)`: the encoder an extension or a
// content type names. A stock MuJoCo build registers none — encoders come with
// the plugin libraries — and MuJoCo warns when neither is given.
fine::Term encoder(ErlNifEnv *env, std::string filename, std::string content_type) {
  const mjpEncoder *found = exmujoco::call([&] {
    return ::mjp_findEncoder(filename.c_str(), content_type.c_str());
  });

  if (found == nullptr) {
    return fine::Term(fine::encode(env, exmujoco::nil()));
  }

  return exmujoco::encoder_map(env, *found);
}
FINE_NIF(encoder, 0);

namespace {

// The plugin libraries a directory holds: the files whose name ends in the
// platform's suffix — `.dylib`, `.so`, `.dll` — and that are regular files once
// a symlink is followed, which is the scan `mj_loadAllPluginLibraries` makes.
// A directory that is not there holds none.
std::vector<std::string> library_files(const std::string &directory) {
#if defined(_WIN32) || defined(__CYGWIN__)
  const std::string suffix = ".dll";
#elif defined(__APPLE__)
  const std::string suffix = ".dylib";
#else
  const std::string suffix = ".so";
#endif

  std::vector<std::string> names;
  std::error_code error;

  for (const auto &entry : std::filesystem::directory_iterator(directory, error)) {
    const std::string name = entry.path().filename().string();

    if (name.size() > suffix.size() &&
        name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0 &&
        entry.is_regular_file(error)) {
      names.push_back(name);
    }
  }

  // MuJoCo reports them in whatever order the directory has them; a name order
  // is the same set, and an answer that can be read twice.
  std::sort(names.begin(), names.end());

  return names;
}

}  // namespace

// Loading every plugin library a directory holds — `mj_loadAllPluginLibraries`,
// with its scan written out here instead of called.
//
// MuJoCo's own holds the plugin table's mutex for as long as it loads, and the
// `dlopen` of a file that is not a library is a `mju_error` inside that lock.
// MuJoCo's own call cannot survive an error — it does not return — but this
// package's turns one into an exception, and the `longjmp` that does it leaves
// the mutex locked until the process ends: the next load, on another thread,
// would wait for it forever. `mj_loadPluginLibrary` takes no lock, so the scan
// is made here with `std::filesystem` and each library is loaded on its own:
// the same answer, and a library that will not load is an error a caller can
// recover from. On Windows `mj_loadPluginLibrary` ignores what `LoadLibraryA`
// answers, so there a file that is not a library is reported as one that
// registered nothing.
fine::Term load_plugin_libraries(ErlNifEnv *env, std::string directory) {
  std::vector<std::map<fine::Atom, fine::Term>> report;

  for (const std::string &name : library_files(directory)) {
    const std::string path = (std::filesystem::path(directory) / name).string();

    const int before = ::mjp_pluginCount();
    exmujoco::call([&] { ::mj_loadPluginLibrary(path.c_str()); });
    const int registered = ::mjp_pluginCount() - before;

    report.push_back({
        {fine::Atom("library"), fine::Term(fine::encode(env, name))},
        {fine::Atom("first"),
         fine::Term(fine::encode(env, static_cast<int64_t>(registered == 0 ? -1 : before)))},
        {fine::Atom("count"), fine::Term(fine::encode(env, static_cast<int64_t>(registered)))},
    });
  }

  return fine::Term(fine::encode(env, report));
}
FINE_NIF(load_plugin_libraries, 0);

// ----------------------------------------------------------- the renderer's own

// `mjr_getRendererInfo`: which renderer family this MuJoCo is and which
// graphics backend it is drawing through — "opengl" once a context has been
// made in this process, empty before that.
fine::Term renderer_info(ErlNifEnv *env) {
  mjrRendererInfo info;
  exmujoco::call([&] { ::mjr_getRendererInfo(&info); });
  return exmujoco::renderer_info_map(env, info);
}
FINE_NIF(renderer_info, 0);

// `mjr_defaultRendererInfo`: the same before any context exists — the classic
// renderer with no backend.
fine::Term default_renderer_info(ErlNifEnv *env) {
  mjrRendererInfo info;
  exmujoco::call([&] { ::mjr_defaultRendererInfo(&info); });
  return exmujoco::renderer_info_map(env, info);
}
FINE_NIF(default_renderer_info, 0);

// ------------------------------------------------- what the renderer draws with

// `mjv_camera2GLCamera(model, data, camera)`: the camera the renderer draws
// with for an `mjvCamera` — the eye, its axes and the frustum MuJoCo computed
// from the model and the data, as a map of `mjvGLCamera`. Its `pos`,
// `forward`, `up` and the six `frustum_*` numbers are what a projection needs.
fine::Term camera_gl(ErlNifEnv *env, fine::ResourcePtr<Model> model,
                     fine::ResourcePtr<Data> data,
                     fine::ResourcePtr<exmujoco::Camera> camera) {
  mjvGLCamera gl;
  exmujoco::call([&] {
    gl = ::mjv_camera2GLCamera(model->model, data->data, camera->camera);
  });

  return exmujoco::gl_camera_map(env, gl);
}
FINE_NIF(camera_gl, 0);

// `mjv_averageCamera(cam1, cam2)`: the camera between two — what a stereo pair
// is summed into. Each is a map of `mjvGLCamera`'s fields, the shape
// `camera_gl/3` answers; the answer is the same shape.
fine::Term average_camera(ErlNifEnv *env, exmujoco::FieldMap one,
                          exmujoco::FieldMap two) {
  return exmujoco::argument_errors(env, [&] {
    const mjvGLCamera first = exmujoco::gl_camera(one);
    const mjvGLCamera second = exmujoco::gl_camera(two);

    mjvGLCamera gl;
    exmujoco::call([&] { gl = ::mjv_averageCamera(&first, &second); });

    return exmujoco::gl_camera_map(env, gl);
  });
}
FINE_NIF(average_camera, 0);

// `mjr_findRect(x, y, nrect, rects)`: which of the viewports a point falls in,
// or -1 for none. The viewports are the `{left, bottom, width, height}` tuples
// the viewport calls take, in the order the caller laid them out.
int64_t find_rect(ErlNifEnv *env, int64_t x, int64_t y,
                  std::vector<std::tuple<int64_t, int64_t, int64_t, int64_t>> views) {
  std::vector<mjrRect> rects;
  rects.reserve(views.size());

  for (const auto &[left, bottom, width, height] : views) {
    rects.push_back(mjrRect{static_cast<int>(left), static_cast<int>(bottom),
                            static_cast<int>(width), static_cast<int>(height)});
  }

  return exmujoco::call([&] {
    return static_cast<int64_t>(::mjr_findRect(static_cast<int>(x), static_cast<int>(y),
                                               static_cast<int>(rects.size()),
                                               rects.data()));
  });
}
FINE_NIF(find_rect, 0);

// ------------------------------------------------------------ MuJoCo's own UI

// `mjui_themeColor(ind)`: one of the four themes MuJoCo's built-in window draws
// with, as a map of its colours. This package renders offscreen and has no
// window, so these are the constants they are.
fine::Term ui_theme_color(ErlNifEnv *env, int64_t ind) {
  mjuiThemeColor theme;
  exmujoco::call([&] { theme = ::mjui_themeColor(static_cast<int>(ind)); });
  return exmujoco::ui_theme_color_map(env, theme);
}
FINE_NIF(ui_theme_color, 0);

// `mjui_themeSpacing(ind)`: the spacing of one of its two themes.
fine::Term ui_theme_spacing(ErlNifEnv *env, int64_t ind) {
  mjuiThemeSpacing theme;
  exmujoco::call([&] { theme = ::mjui_themeSpacing(static_cast<int>(ind)); });
  return exmujoco::ui_theme_spacing_map(env, theme);
}
FINE_NIF(ui_theme_spacing, 0);

// ---------------------------------------------------------- the SDF plugin of a geom

// `mjc_getSDF(model, id)`: the signed-distance-field plugin instance a geom
// carries, as the plugin map `plugin/1` answers, or `nil` when the geom has
// none — which is every geom whose collision MuJoCo computes itself.
//
// MuJoCo's own function reads its plugin table at the instance the geom holds
// without checking it first, so a geom with no plugin is answered here rather
// than asked about.
fine::Term sdf_plugin(ErlNifEnv *env, fine::ResourcePtr<Model> model, int64_t id) {
  return exmujoco::argument_errors(env, [&] {
    const mjModel *m = model->model;
    int geom = static_cast<int>(id);

    if (geom < 0 || geom >= m->ngeom) {
      throw std::invalid_argument("geom " + std::to_string(geom) +
                                  " is not in this model: it has " +
                                  std::to_string(m->ngeom) + " geom(s)");
    }

    int instance = m->geom_plugin[geom];

    if (instance < 0) {
      return fine::Term(fine::encode(env, exmujoco::nil()));
    }

    const mjpPlugin *found =
        exmujoco::call([&] { return ::mjc_getSDF(m, geom); });

    if (found == nullptr) {
      return fine::Term(fine::encode(env, exmujoco::nil()));
    }

    return exmujoco::plugin_map(env, m->plugin[instance], *found);
  });
}
FINE_NIF(sdf_plugin, 0);

}  // namespace

// ---------------------------------------------------------------------- versions

// The library's version and the header's. They are compared when the NIF loads:
// a `priv/` that was built against one MuJoCo and is running against another
// would step different physics, quietly, and that is worse than not loading.
int64_t version(ErlNifEnv *) { return ::mj_version(); }
FINE_NIF(version, 0);

int64_t header_version(ErlNifEnv *) { return mjVERSION_HEADER; }
FINE_NIF(header_version, 0);

// ---------------------------------------------------------------------- generated

// The generated half lives in its own namespace: a NIF named `mj_step1` would
// otherwise shadow MuJoCo's `mj_step1` and every `::mj_step1(...)` in this file
// would resolve to the binding instead of the function. `FINE_NIF` registers
// under the bare name, so Elixir still calls `mj_step1`.
namespace exmujoco_generated {

#include "generated/fields.inc"
#include "generated/functions.inc"

}  // namespace exmujoco_generated

// ---------------------------------------------------------------------- init

namespace {

void load_callback(ErlNifEnv *, void **, fine::Term) {
  exmujoco::install_error_handler();
}

// Runs after the resource types exist and before the first call. Installing the
// handler at load means no call can reach MuJoCo's default one, which aborts.
auto __load_registration =
    fine::Registration::register_load(load_callback);

}  // namespace

FINE_INIT("Elixir.ExMujoco.Native");
