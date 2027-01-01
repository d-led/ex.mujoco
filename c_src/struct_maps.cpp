// The struct-valued fields of mjModel and mjData as maps — see `struct_maps.hpp`.
//
// Where MuJoCo lists a struct's fields as an X-macro (`mjxmacro.h`: `mjOption`,
// `mjStatistic` and the six parts of `mjVisual`) the macro is the list, so a
// field MuJoCo adds arrives with the next build. The four arrays of mjData
// structs have no macro, and their field lists are written out here, from
// `mjdata.h`: the names, the types and how many numbers an array member holds.

#include "struct_maps.hpp"

#include <cstdint>
#include <map>
#include <type_traits>
#include <vector>

#include <mujoco/mjxmacro.h>

#include "mj_call.hpp"

namespace exmujoco {
namespace {

using Fields = std::map<fine::Atom, fine::Term>;

// One number as a term: an integer for an integer field, a float for a float.
template <typename T>
fine::Term number_term(ErlNifEnv *env, const T &value) {
  if constexpr (std::is_integral_v<T>) {
    return fine::Term(fine::encode(env, static_cast<int64_t>(value)));
  } else {
    return fine::Term(fine::encode(env, static_cast<double>(value)));
  }
}

// One field: a number, or a list of `Count` of them when the member is an
// array — which is what the X-macro's extent says.
template <int Count, typename T>
fine::Term value_term(ErlNifEnv *env, const T &value) {
  if constexpr (std::is_array_v<T>) {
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

#undef MJCONTACT_FIELDS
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

#undef FIELD

}  // namespace exmujoco
