// The struct-valued fields of mjModel and mjData as maps — see `struct_maps.hpp`.
//
// Where MuJoCo lists a struct's fields as an X-macro (`mjxmacro.h`: `mjOption`,
// `mjStatistic` and the six parts of `mjVisual`) the macro is the list, so a
// field MuJoCo adds arrives with the next build. The four arrays of mjData
// structs have no macro, and their field lists are written out here, from
// `mjdata.h`: the names, the types and how many numbers an array member holds.

#include "struct_maps.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <mujoco/mjspecmacro.h>
#include <mujoco/mjxmacro.h>

#include "mj_call.hpp"

namespace exmujoco {
namespace {

using Fields = std::map<fine::Atom, fine::Term>;

// One number as a term: an integer for an integer field, a float for a float.
// MuJoCo's `mjt*` enums are integers here, as they are everywhere else.
template <typename T>
fine::Term number_term(ErlNifEnv *env, const T &value) {
  if constexpr (std::is_integral_v<T> || std::is_enum_v<T>) {
    return fine::Term(fine::encode(env, static_cast<int64_t>(value)));
  } else {
    return fine::Term(fine::encode(env, static_cast<double>(value)));
  }
}

// One field: a number, or a list of `Count` of them when the member is an
// array — which is what the X-macro's extent says. A `char` array is text: up
// to its NUL, and no further than its own extent — `mjLogConfig.logfile` is a
// path that ends there, `mjsCompiler.eulerseq` three characters with no
// terminator at all.
template <int Count, typename T>
fine::Term value_term(ErlNifEnv *env, const T &value) {
  if constexpr (std::is_array_v<T> && std::is_same_v<std::remove_extent_t<T>, char>) {
    const char *end = std::find(value, value + Count, '\0');
    return fine::Term(fine::encode(env, std::string(value, end)));
  } else if constexpr (std::is_array_v<T>) {
    std::vector<ERL_NIF_TERM> terms;
    terms.reserve(static_cast<size_t>(Count));

    for (int i = 0; i < Count; ++i) {
      terms.push_back(fine::encode(env, number_term(env, value[i])));
    }

    return fine::Term(
        enif_make_list_from_array(env, terms.data(), static_cast<unsigned>(terms.size())));
  } else {
    return number_term(env, value);
  }
}

// One entry of a map, in the spelling the field lists share.
#define FIELD(T, N, D) fields.emplace(fine::Atom(#N), value_term<static_cast<int>(D)>(env, value.N));

// The field lists of the four mjData structs, from `mjdata.h`. `mjtNum` and
// `int` are the only types they declare, and the array extents are the
// header's own names.
#define MJCONTACT_FIELDS       \
  FIELD(mjtNum, dist, 1)       \
  FIELD(mjtNum, pos, 3)        \
  FIELD(mjtNum, frame, 9)      \
  FIELD(mjtNum, includemargin, 1) \
  FIELD(mjtNum, friction, 5)   \
  FIELD(mjtNum, solref, mjNREF) \
  FIELD(mjtNum, solreffriction, mjNREF) \
  FIELD(mjtNum, solimp, mjNIMP) \
  FIELD(mjtNum, adhesion, 1)   \
  FIELD(mjtNum, mu, 1)         \
  FIELD(mjtNum, H, 36)         \
  FIELD(int, dim, 1)           \
  FIELD(int, geom1, 1)         \
  FIELD(int, geom2, 1)         \
  FIELD(int, geom, 2)          \
  FIELD(int, flex, 2)          \
  FIELD(int, elem, 2)          \
  FIELD(int, vert, 2)          \
  FIELD(int, exclude, 1)       \
  FIELD(int, efc_address, 1)

#define MJTIMERSTAT_FIELDS   \
  FIELD(mjtNum, duration, 1) \
  FIELD(int, number, 1)

#define MJWARNINGSTAT_FIELDS \
  FIELD(int, lastinfo, 1)    \
  FIELD(int, number, 1)

#define MJSOLVERSTAT_FIELDS    \
  FIELD(mjtNum, improvement, 1) \
  FIELD(mjtNum, gradient, 1)    \
  FIELD(mjtNum, lineslope, 1)   \
  FIELD(int, nactive, 1)        \
  FIELD(int, nchange, 1)        \
  FIELD(int, neval, 1)          \
  FIELD(int, nupdate, 1)

Fields contact_fields(ErlNifEnv *env, const mjContact &value) {
  Fields fields;
  MJCONTACT_FIELDS
  return fields;
}

Fields timer_fields(ErlNifEnv *env, const mjTimerStat &value) {
  Fields fields;
  MJTIMERSTAT_FIELDS
  return fields;
}

Fields warning_fields(ErlNifEnv *env, const mjWarningStat &value) {
  Fields fields;
  MJWARNINGSTAT_FIELDS
  return fields;
}

Fields solver_fields(ErlNifEnv *env, const mjSolverStat &value) {
  Fields fields;
  MJSOLVERSTAT_FIELDS
  return fields;
}

// `MJCONTACT_FIELDS` stays defined: `contact/1` below reads the same list the
// other way, and the two must not drift apart.
#undef MJTIMERSTAT_FIELDS
#undef MJWARNINGSTAT_FIELDS
#undef MJSOLVERSTAT_FIELDS

// mjOption's fields as MuJoCo's X-macro names them. The macro spells a field
// `X(type, name, extent)` and its arrays the same way, so `X` and `XVEC` are
// the one entry.
Fields option_fields(ErlNifEnv *env, const mjOption &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJOPTION_FIELDS
#undef X
#undef XVEC
  return fields;
}

// mjStatistic's fields: `mjstatistic`'s macro names the field and its extent,
// all of them mjtNum.
Fields statistic_fields(ErlNifEnv *env, const mjStatistic &value) {
  Fields fields;
#define X(N, D) fields.emplace(fine::Atom(#N), value_term<static_cast<int>(D)>(env, value.N));
#define XVEC(N, D) X(N, D)
  MJSTATISTIC_FIELDS
#undef X
#undef XVEC
  return fields;
}

// The six parts of mjVisual are anonymous structs — no type name to write — so
// each is a template over the part the macro reads.
template <typename Part>
Fields visual_global_fields(ErlNifEnv *env, const Part &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJVISUAL_GLOBAL_FIELDS
#undef X
#undef XVEC
  return fields;
}

template <typename Part>
Fields visual_quality_fields(ErlNifEnv *env, const Part &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJVISUAL_QUALITY_FIELDS
#undef X
#undef XVEC
  return fields;
}

template <typename Part>
Fields visual_headlight_fields(ErlNifEnv *env, const Part &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJVISUAL_HEADLIGHT_FIELDS
#undef X
#undef XVEC
  return fields;
}

template <typename Part>
Fields visual_map_fields(ErlNifEnv *env, const Part &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJVISUAL_MAP_FIELDS
#undef X
#undef XVEC
  return fields;
}

template <typename Part>
Fields visual_scale_fields(ErlNifEnv *env, const Part &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJVISUAL_SCALE_FIELDS
#undef X
#undef XVEC
  return fields;
}

template <typename Part>
Fields visual_rgba_fields(ErlNifEnv *env, const Part &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJVISUAL_RGBA_FIELDS
#undef X
#undef XVEC
  return fields;
}

// A list of the maps of an array of structs.
template <typename S, typename Fields_of>
fine::Term list_of(ErlNifEnv *env, const S *values, size_t count, Fields_of fields_of) {
  std::vector<Fields> list;
  list.reserve(count);

  for (size_t i = 0; i < count; ++i) {
    list.push_back(fields_of(env, values[i]));
  }

  return fine::Term(fine::encode(env, list));
}

}  // namespace

fine::Term option_map(ErlNifEnv *env, const mjOption &value) {
  return fine::Term(fine::encode(env, option_fields(env, value)));
}

fine::Term statistic_map(ErlNifEnv *env, const mjStatistic &value) {
  return fine::Term(fine::encode(env, statistic_fields(env, value)));
}

fine::Term visual_map(ErlNifEnv *env, const mjVisual &value) {
  Fields fields;
  fields.emplace(fine::Atom("global"),
                 fine::Term(fine::encode(env, visual_global_fields(env, value.global))));
  fields.emplace(fine::Atom("quality"),
                 fine::Term(fine::encode(env, visual_quality_fields(env, value.quality))));
  fields.emplace(fine::Atom("headlight"),
                 fine::Term(fine::encode(env, visual_headlight_fields(env, value.headlight))));
  fields.emplace(fine::Atom("map"),
                 fine::Term(fine::encode(env, visual_map_fields(env, value.map))));
  fields.emplace(fine::Atom("scale"),
                 fine::Term(fine::encode(env, visual_scale_fields(env, value.scale))));
  fields.emplace(fine::Atom("rgba"),
                 fine::Term(fine::encode(env, visual_rgba_fields(env, value.rgba))));

  return fine::Term(fine::encode(env, fields));
}

fine::Term contact_list(ErlNifEnv *env, const mjContact *values, size_t count) {
  return list_of(env, values, count, contact_fields);
}

fine::Term timer_list(ErlNifEnv *env, const mjTimerStat *values, size_t count) {
  return list_of(env, values, count, timer_fields);
}

fine::Term warning_list(ErlNifEnv *env, const mjWarningStat *values, size_t count) {
  return list_of(env, values, count, warning_fields);
}

fine::Term solver_list(ErlNifEnv *env, const mjSolverStat *values, size_t count) {
  return list_of(env, values, count, solver_fields);
}

// ------------------------------------------------------------------- defaults

// `mj_defaultOption` fills an `mjOption` the caller owns; here the caller gets
// what the fill says, as `Model.opt/1` answers a compiled model's.
fine::Term default_option(ErlNifEnv *env) {
  mjOption option;
  exmujoco::call([&] { ::mj_defaultOption(&option); });
  return option_map(env, option);
}
FINE_NIF(default_option, 0);

// `mj_defaultVisual`, the same for the visualisation options.
fine::Term default_visual(ErlNifEnv *env) {
  mjVisual visual;
  exmujoco::call([&] { ::mj_defaultVisual(&visual); });
  return visual_map(env, visual);
}
FINE_NIF(default_visual, 0);

// ------------------------------------------------- a struct the caller writes

// The field lists of the structs a caller writes, expanded by the same `FIELD`
// macro the maps above are built with: the field name and its extent, and the
// type only the direction that needs it looks at.

// mjLROpt, from `mjmodel.h`: what `mj_setLengthRange` is told about the
// computation it is about to run.
#define MJLROPT_FIELDS        \
  FIELD(int, mode, 1)         \
  FIELD(int, useexisting, 1)  \
  FIELD(int, uselimit, 1)     \
  FIELD(mjtNum, accel, 1)     \
  FIELD(mjtNum, maxforce, 1)  \
  FIELD(mjtNum, timeconst, 1) \
  FIELD(mjtNum, timestep, 1)  \
  FIELD(mjtNum, inttotal, 1)  \
  FIELD(mjtNum, interval, 1)  \
  FIELD(mjtNum, tolrange, 1)

// mjsOrientation's fields are MuJoCo's own `MJSORIENTATION_FIELDS` from
// `mjspecmacro.h`: the four ways MJCF spells a frame's orientation, of which
// `type` names the one that counts.

// mjLogConfig, from `mjtype.h`; `logfile` is a path, not a number.
#define MJLOGCONFIG_FIELDS          \
  FIELD(mjtBool, logto_console, 1)  \
  FIELD(mjtBool, logto_file, 1)     \
  FIELD(char, logfile, 1024)        \
  FIELD(int, topics, 1)

fine::Term length_range_option_map(ErlNifEnv *env, const mjLROpt &value) {
  Fields fields;
  MJLROPT_FIELDS
  return fine::Term(fine::encode(env, fields));
}

fine::Term orientation_map(ErlNifEnv *env, const mjsOrientation &value) {
  Fields fields;
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJSORIENTATION_FIELDS
#undef X
#undef XVEC
  return fine::Term(fine::encode(env, fields));
}

fine::Term log_config_map(ErlNifEnv *env, const mjLogConfig &value) {
  Fields fields;
  MJLOGCONFIG_FIELDS
  return fine::Term(fine::encode(env, fields));
}

// ------------------------------------------------- what a spec compiles with

namespace {

// A `mjString` MuJoCo owns, read through the library — its layout is the C++
// library's, not this one's. An absent one is the empty string.
fine::Term string_term(ErlNifEnv *env, const mjString *value) {
  if (value == nullptr) {
    return fine::Term(fine::encode(env, std::string()));
  }

  const char *text = exmujoco::call([&] { return ::mjs_getString(value); });
  return fine::Term(fine::encode(env, text == nullptr ? std::string() : std::string(text)));
}

}  // namespace

// `mjsCompiler`'s fields, from `mjspec.h`. MuJoCo lists them as
// `MJSCOMPILER_FIELDS` in `mjspecmacro.h`; three are read by hand here because
// the macro cannot say how — the nested `LRopt` is a map of its own, and the
// two directories are `mjString`s, not strings.
//
// `eulerseq` is three characters and no terminator; `inertiagrouprange` two
// numbers; `authored` the bitmask of the fields the MJCF wrote.
fine::Term compiler_map(ErlNifEnv *env, const mjsCompiler &value) {
  Fields fields;

  fields.emplace(fine::Atom("autolimits"), value_term<1>(env, value.autolimits));
  fields.emplace(fine::Atom("boundmass"), value_term<1>(env, value.boundmass));
  fields.emplace(fine::Atom("boundinertia"), value_term<1>(env, value.boundinertia));
  fields.emplace(fine::Atom("settotalmass"), value_term<1>(env, value.settotalmass));
  fields.emplace(fine::Atom("balanceinertia"), value_term<1>(env, value.balanceinertia));
  fields.emplace(fine::Atom("fitaabb"), value_term<1>(env, value.fitaabb));
  fields.emplace(fine::Atom("degree"), value_term<1>(env, value.degree));
  fields.emplace(fine::Atom("eulerseq"), value_term<3>(env, value.eulerseq));
  fields.emplace(fine::Atom("discardvisual"), value_term<1>(env, value.discardvisual));
  fields.emplace(fine::Atom("usethread"), value_term<1>(env, value.usethread));
  fields.emplace(fine::Atom("fusestatic"), value_term<1>(env, value.fusestatic));
  fields.emplace(fine::Atom("inertiafromgeom"), value_term<1>(env, value.inertiafromgeom));
  fields.emplace(fine::Atom("inertiagrouprange"),
                 value_term<2>(env, value.inertiagrouprange));
  fields.emplace(fine::Atom("saveinertial"), value_term<1>(env, value.saveinertial));
  fields.emplace(fine::Atom("alignfree"), value_term<1>(env, value.alignfree));
  fields.emplace(fine::Atom("conflict"), value_term<1>(env, value.conflict));
  fields.emplace(fine::Atom("LRopt"), length_range_option_map(env, value.LRopt));
  fields.emplace(fine::Atom("meshdir"), string_term(env, value.meshdir));
  fields.emplace(fine::Atom("texturedir"), string_term(env, value.texturedir));
  fields.emplace(fine::Atom("authored"),
                 fine::Term(fine::encode(env, static_cast<int64_t>(value.authored))));

  return fine::Term(fine::encode(env, fields));
}

// The camera the renderer draws through — `mjv_camera2GLCamera` and
// `mjv_averageCamera` answer this, and the two names are its two halves.

#define MJVGLCAMERA_FIELDS        \
  FIELD(float, pos, 3)            \
  FIELD(float, forward, 3)        \
  FIELD(float, up, 3)             \
  FIELD(float, frustum_center, 1) \
  FIELD(float, frustum_width, 1)  \
  FIELD(float, frustum_bottom, 1) \
  FIELD(float, frustum_top, 1)    \
  FIELD(float, frustum_near, 1)   \
  FIELD(float, frustum_far, 1)    \
  FIELD(int, orthographic, 1)

fine::Term gl_camera_map(ErlNifEnv *env, const mjvGLCamera &value) {
  Fields fields;
  MJVGLCAMERA_FIELDS
  return fine::Term(fine::encode(env, fields));
}

// ----------------------------------------------------------------- MuJoCo's UI

// What MuJoCo's own window draws with, from `mjui.h`: the theme the built-in
// interface offers, as numbers. Nothing here draws it — this package renders
// offscreen through `ExMujoco.Renderer` — so the two themes are the constants
// they are.

#define MJUITHEMECOLOR_FIELDS     \
  FIELD(float, master, 3)         \
  FIELD(float, thumb, 3)          \
  FIELD(float, secttitle, 3)      \
  FIELD(float, secttitle2, 3)     \
  FIELD(float, secttitleuncheck, 3) \
  FIELD(float, secttitleuncheck2, 3) \
  FIELD(float, secttitlecheck, 3) \
  FIELD(float, secttitlecheck2, 3) \
  FIELD(float, sectfont, 3)       \
  FIELD(float, sectsymbol, 3)     \
  FIELD(float, sectpane, 3)       \
  FIELD(float, separator, 3)      \
  FIELD(float, separator2, 3)     \
  FIELD(float, shortcut, 3)       \
  FIELD(float, fontactive, 3)     \
  FIELD(float, fontinactive, 3)   \
  FIELD(float, decorinactive, 3)  \
  FIELD(float, decorinactive2, 3) \
  FIELD(float, button, 3)         \
  FIELD(float, check, 3)          \
  FIELD(float, radio, 3)          \
  FIELD(float, select, 3)         \
  FIELD(float, select2, 3)        \
  FIELD(float, slider, 3)         \
  FIELD(float, slider2, 3)        \
  FIELD(float, edit, 3)           \
  FIELD(float, edit2, 3)          \
  FIELD(float, cursor, 3)

#define MJUITHEMESPACING_FIELDS \
  FIELD(int, total, 1)          \
  FIELD(int, scroll, 1)         \
  FIELD(int, label, 1)          \
  FIELD(int, section, 1)        \
  FIELD(int, cornersect, 1)     \
  FIELD(int, cornersep, 1)      \
  FIELD(int, itemside, 1)       \
  FIELD(int, itemmid, 1)        \
  FIELD(int, itemver, 1)        \
  FIELD(int, texthor, 1)        \
  FIELD(int, textver, 1)        \
  FIELD(int, linescroll, 1)     \
  FIELD(int, samples, 1)

fine::Term ui_theme_color_map(ErlNifEnv *env, const mjuiThemeColor &value) {
  Fields fields;
  MJUITHEMECOLOR_FIELDS
  return fine::Term(fine::encode(env, fields));
}

fine::Term ui_theme_spacing_map(ErlNifEnv *env, const mjuiThemeSpacing &value) {
  Fields fields;
  MJUITHEMESPACING_FIELDS
  return fine::Term(fine::encode(env, fields));
}

namespace {

// A member the map gives a number for, or a list of them for: the field lists
// above are read with `FIELD` building these calls, the way they build map
// entries the other way round. The shapes are the ones those lists use — a
// number, an array of them, text, an enum.

template <typename T,
          std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool>> * = nullptr>
void decode_into(const FieldReader &fields, const char *name, T &dest) {
  dest = static_cast<T>(fields.integer(name, static_cast<int>(dest)));
}

template <typename E, std::enable_if_t<std::is_enum_v<E>> * = nullptr>
void decode_into(const FieldReader &fields, const char *name, E &dest) {
  dest = static_cast<E>(fields.integer(name, static_cast<int>(dest)));
}

void decode_into(const FieldReader &fields, const char *name, double &dest) {
  dest = fields.number(name, dest);
}

void decode_into(const FieldReader &fields, const char *name, float &dest) {
  dest = static_cast<float>(fields.number(name, dest));
}

// A flag: `true` is the 1 `mjtBool` holds, and 0 is false.
void decode_into(const FieldReader &fields, const char *name, bool &dest) {
  dest = fields.integer(name, dest ? 1 : 0) != 0;
}

template <typename T, std::size_t Count,
          std::enable_if_t<std::is_floating_point_v<T>> * = nullptr>
void decode_into(const FieldReader &fields, const char *name, T (&dest)[Count]) {
  const std::vector<double> numbers =
      fields.numbers(name, std::vector<double>(dest, dest + Count));

  for (std::size_t i = 0; i < Count; ++i) {
    dest[i] = static_cast<T>(numbers[i]);
  }
}

template <typename T, std::size_t Count,
          std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, char>> * = nullptr>
void decode_into(const FieldReader &fields, const char *name, T (&dest)[Count]) {
  const std::vector<double> numbers =
      fields.numbers(name, std::vector<double>(dest, dest + Count));

  for (std::size_t i = 0; i < Count; ++i) {
    dest[i] = static_cast<T>(numbers[i]);
  }
}

template <std::size_t Count>
void decode_into(const FieldReader &fields, const char *name, char (&dest)[Count]) {
  fields.text(name, dest, Count);
}

}  // namespace

const FieldValue *FieldReader::find(const char *name) const {
  auto found = fields_.find(fine::Atom(std::string(name)));

  if (found == fields_.end()) {
    return nullptr;
  }

  read_.insert(name);
  return &found->second;
}

int FieldReader::integer(const char *name, int current) const {
  const FieldValue *value = find(name);

  if (value == nullptr) {
    return current;
  }

  if (const auto *integer = std::get_if<int64_t>(value)) {
    return static_cast<int>(*integer);
  }

  // A flag a caller writes as `true` is the 1 MuJoCo's `mjtBool` holds.
  if (const auto *flag = std::get_if<bool>(value)) {
    return *flag ? 1 : 0;
  }

  throw std::invalid_argument(std::string(name) + " is an integer field");
}

double FieldReader::number(const char *name, double current) const {
  const FieldValue *value = find(name);

  if (value == nullptr) {
    return current;
  }

  if (const auto *number = std::get_if<double>(value)) {
    return *number;
  }

  // An integer for a float field is the float it equals: `accel: 20` is 20.0.
  if (const auto *integer = std::get_if<int64_t>(value)) {
    return static_cast<double>(*integer);
  }

  throw std::invalid_argument(std::string(name) + " is a float field");
}

std::vector<double> FieldReader::numbers(const char *name,
                                         const std::vector<double> &current) const {
  const FieldValue *value = find(name);

  if (value == nullptr) {
    return current;
  }

  const auto *list = std::get_if<std::vector<FieldNumber>>(value);

  if (list == nullptr) {
    throw std::invalid_argument(std::string(name) + " is an array of numbers");
  }

  if (list->size() != current.size()) {
    throw std::invalid_argument(std::string(name) + " holds " +
                                std::to_string(current.size()) + " numbers, not " +
                                std::to_string(list->size()));
  }

  std::vector<double> numbers;
  numbers.reserve(list->size());

  for (const FieldNumber &number : *list) {
    if (const auto *real = std::get_if<double>(&number)) {
      numbers.push_back(*real);
    } else {
      numbers.push_back(static_cast<double>(std::get<int64_t>(number)));
    }
  }

  return numbers;
}

void FieldReader::text(const char *name, char *dest, std::size_t count) const {
  const FieldValue *value = find(name);

  if (value == nullptr) {
    return;
  }

  const auto *text = std::get_if<std::string>(value);

  if (text == nullptr) {
    throw std::invalid_argument(std::string(name) + " is a text field");
  }

  if (text->size() >= count) {
    throw std::invalid_argument(std::string(name) + " holds at most " +
                                std::to_string(count - 1) + " characters");
  }

  std::memcpy(dest, text->data(), text->size());
  dest[text->size()] = '\0';
}

void FieldReader::refuse_unknown(const char *structure) const {
  for (const auto &field : fields_) {
    const std::string &name = field.first.to_string();

    if (read_.count(name) == 0) {
      throw std::invalid_argument(std::string(structure) + " has no field " + name);
    }
  }
}

// ---- the structs a caller writes, from the fields its map names

// From here on the field lists are expanded with `FIELD` building the decode
// calls rather than the map entries it built above.
#undef FIELD

mjLROpt length_range_option(const FieldMap &fields) {
  mjLROpt value;
  ::mj_defaultLROpt(&value);

  FieldReader reader(fields);
#define FIELD(T, N, D) decode_into(reader, #N, value.N);
  MJLROPT_FIELDS
#undef FIELD
  reader.refuse_unknown("mjLROpt");

  return value;
}

mjsOrientation orientation(const FieldMap &fields) {
  mjsOrientation value;
  ::mjs_defaultOrientation(&value);

  FieldReader reader(fields);
#define FIELD(T, N, D) decode_into(reader, #N, value.N);
#define X(T, N, D) FIELD(T, N, D)
#define XVEC(T, N, D) FIELD(T, N, D)
  MJSORIENTATION_FIELDS
#undef X
#undef XVEC
#undef FIELD
  reader.refuse_unknown("mjsOrientation");

  return value;
}

mjLogConfig log_config(const FieldMap &fields) {
  mjLogConfig value;
  exmujoco::call([&] { value = ::mju_getLogConfig(); });

  FieldReader reader(fields);
#define FIELD(T, N, D) decode_into(reader, #N, value.N);
  MJLOGCONFIG_FIELDS
#undef FIELD
  reader.refuse_unknown("mjLogConfig");

  return value;
}

mjContact contact(const FieldMap &fields) {
  mjContact value;
  std::memset(&value, 0, sizeof value);

  FieldReader reader(fields);
#define FIELD(T, N, D) decode_into(reader, #N, value.N);
  MJCONTACT_FIELDS
#undef FIELD
  reader.refuse_unknown("mjContact");

  return value;
}

// A camera to average — `mjv_averageCamera` takes two, from zero when a map
// names nothing.
mjvGLCamera gl_camera(const FieldMap &fields) {
  mjvGLCamera value;
  std::memset(&value, 0, sizeof value);

  FieldReader reader(fields);
#define FIELD(T, N, D) decode_into(reader, #N, value.N);
  MJVGLCAMERA_FIELDS
#undef FIELD
  reader.refuse_unknown("mjvGLCamera");

  return value;
}

// `mj_defaultLROpt` fills an `mjLROpt` the caller owns; as with the option and
// the visualisation defaults, the fill is answered as a map of its fields.
fine::Term default_length_range(ErlNifEnv *env) {
  mjLROpt option;
  exmujoco::call([&] { ::mj_defaultLROpt(&option); });
  return length_range_option_map(env, option);
}
FINE_NIF(default_length_range, 0);

// ------------------------------------------- the library's own tables, as maps

namespace {

// A C string as text, with the absence of one as the empty string: an encoder
// registered by its extension alone has no content type, and a renderer before
// any context exists has no backend.
std::string text(const char *value) {
  return value == nullptr ? std::string() : std::string(value);
}

// `count` C strings — `mjpPlugin.attributes` — as a list.
fine::Term string_list(ErlNifEnv *env, const char *const *values, int count) {
  std::vector<ERL_NIF_TERM> terms;

  if (values != nullptr && count > 0) {
    terms.reserve(static_cast<size_t>(count));

    for (int i = 0; i < count; ++i) {
      terms.push_back(fine::encode(env, text(values[i])));
    }
  }

  return fine::Term(enif_make_list_from_array(env, terms.data(),
                                              static_cast<unsigned>(terms.size())));
}

}  // namespace

// A plugin's readable half: its name, the configuration attributes it takes and
// the two flags MuJoCo reads. The callbacks it is made of stay in C.
fine::Term plugin_map(ErlNifEnv *env, int64_t slot, const mjpPlugin &value) {
  Fields fields;
  fields.emplace(fine::Atom("slot"), fine::Term(fine::encode(env, slot)));
  fields.emplace(fine::Atom("name"), fine::Term(fine::encode(env, text(value.name))));
  fields.emplace(fine::Atom("nattribute"),
                 fine::Term(fine::encode(env, static_cast<int64_t>(value.nattribute))));
  fields.emplace(fine::Atom("attributes"),
                 string_list(env, value.attributes, value.nattribute));
  fields.emplace(fine::Atom("capabilityflags"),
                 fine::Term(fine::encode(env, static_cast<int64_t>(value.capabilityflags))));
  fields.emplace(fine::Atom("needstage"),
                 fine::Term(fine::encode(env, static_cast<int64_t>(value.needstage))));
  return fine::Term(fine::encode(env, fields));
}

// A resource provider is its prefix and its callbacks; the prefix is what a
// resource name is matched against.
fine::Term resource_provider_map(ErlNifEnv *env, int64_t slot,
                                 const mjpResourceProvider &value) {
  Fields fields;
  fields.emplace(fine::Atom("slot"), fine::Term(fine::encode(env, slot)));
  fields.emplace(fine::Atom("prefix"), fine::Term(fine::encode(env, text(value.prefix))));
  return fine::Term(fine::encode(env, fields));
}

fine::Term encoder_map(ErlNifEnv *env, const mjpEncoder &value) {
  Fields fields;
  fields.emplace(fine::Atom("content_type"),
                 fine::Term(fine::encode(env, text(value.content_type))));
  fields.emplace(fine::Atom("extension"),
                 fine::Term(fine::encode(env, text(value.extension))));
  return fine::Term(fine::encode(env, fields));
}

fine::Term renderer_info_map(ErlNifEnv *env, const mjrRendererInfo &value) {
  Fields fields;
  fields.emplace(fine::Atom("renderer"), fine::Term(fine::encode(env, text(value.renderer))));
  fields.emplace(fine::Atom("backend"), fine::Term(fine::encode(env, text(value.backend))));
  return fine::Term(fine::encode(env, fields));
}

#undef FIELD
#undef MJLROPT_FIELDS
#undef MJLOGCONFIG_FIELDS
#undef MJCONTACT_FIELDS
#undef MJVGLCAMERA_FIELDS
#undef MJUITHEMECOLOR_FIELDS
#undef MJUITHEMESPACING_FIELDS

}  // namespace exmujoco
