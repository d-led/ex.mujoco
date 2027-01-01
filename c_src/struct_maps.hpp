// Structs as maps: the ones mjModel and mjData hold, and the ones a caller writes.
//
// `mjOption`, `mjStatistic` and `mjVisual` are structs by value, and the
// `contact`, `timer`, `warning` and `solver` arrays of mjData are arrays of
// structs: none of them has a single number to answer with. Each crosses as a
// map keyed by the names MuJoCo's headers give — an integer for an integer
// field, a float for a float one, and a list of them for an array — and an
// array of structs as a list of such maps.
//
// The way back is the same map. `mj_setLengthRange` takes an `mjLROpt`,
// `mj_addContact` an `mjContact`, `mjs_resolveOrientation` an `mjsOrientation`
// and `mju_setLogConfig` an `mjLogConfig`; a caller names the fields it changes
// and the struct keeps MuJoCo's own default for the rest. The field lists and
// both directions are in `struct_maps.cpp`.

#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <erl_nif.h>
#include <fine.hpp>
#include <mujoco/mujoco.h>

namespace exmujoco {

fine::Term option_map(ErlNifEnv *env, const mjOption &value);
fine::Term statistic_map(ErlNifEnv *env, const mjStatistic &value);
fine::Term visual_map(ErlNifEnv *env, const mjVisual &value);

fine::Term contact_list(ErlNifEnv *env, const mjContact *values, size_t count);
fine::Term timer_list(ErlNifEnv *env, const mjTimerStat *values, size_t count);
fine::Term warning_list(ErlNifEnv *env, const mjWarningStat *values, size_t count);
fine::Term solver_list(ErlNifEnv *env, const mjSolverStat *values, size_t count);

fine::Term length_range_option_map(ErlNifEnv *env, const mjLROpt &value);
fine::Term orientation_map(ErlNifEnv *env, const mjsOrientation &value);
fine::Term log_config_map(ErlNifEnv *env, const mjLogConfig &value);

fine::Term compiler_map(ErlNifEnv *env, const mjsCompiler &value);
fine::Term gl_camera_map(ErlNifEnv *env, const mjvGLCamera &value);
fine::Term ui_theme_color_map(ErlNifEnv *env, const mjuiThemeColor &value);
fine::Term ui_theme_spacing_map(ErlNifEnv *env, const mjuiThemeSpacing &value);

// ---- the library's own tables: what is registered, and on which renderer ----

// `slot` is the slot MuJoCo gave the entry: a plugin's is counted from zero, a
// resource provider's from one, which is the numbering the lookups take back.
fine::Term plugin_map(ErlNifEnv *env, int64_t slot, const mjpPlugin &value);
fine::Term resource_provider_map(ErlNifEnv *env, int64_t slot,
                                 const mjpResourceProvider &value);
fine::Term encoder_map(ErlNifEnv *env, const mjpEncoder &value);
fine::Term renderer_info_map(ErlNifEnv *env, const mjrRendererInfo &value);

// ---- a struct the caller writes, named as a map ----

// A number the caller wrote. `accel: 20` and `accel: 20.0` are the same field
// of the same struct.
using FieldNumber = std::variant<int64_t, double>;

// A field the caller wrote: a number, a list of them, text, or a boolean.
using FieldValue =
    std::variant<int64_t, double, std::vector<FieldNumber>, std::string, bool>;

// The fields the caller wrote, keyed by the names MuJoCo's headers give them.
using FieldMap = std::map<fine::Atom, FieldValue>;

// Reads the fields a map carries into the struct they name. A field the map
// leaves out keeps the value the struct already holds, so a caller starts from
// the defaults `mj_default*` gives and names only what it changes.
//
// A name that is not a field of the struct, and a value of the wrong kind for
// one, throw `std::invalid_argument` — an ArgumentError naming the field, not a
// field quietly left alone.
class FieldReader {
 public:
  explicit FieldReader(FieldMap fields) : fields_(std::move(fields)) {}

  int integer(const char *name, int current) const;
  double number(const char *name, double current) const;

  // The numbers the map names, or the ones the struct holds. A list of another
  // length is refused with the length the field has.
  std::vector<double> numbers(const char *name, const std::vector<double> &current) const;

  // Text into `dest`, which holds `count` bytes including the terminator.
  void text(const char *name, char *dest, std::size_t count) const;

  // Throws when the map names anything that is not a field of `structure`.
  void refuse_unknown(const char *structure) const;

 private:
  const FieldValue *find(const char *name) const;

  FieldMap fields_;
  mutable std::set<std::string> read_;
};

mjLROpt length_range_option(const FieldMap &fields);   // from mj_defaultLROpt
mjsOrientation orientation(const FieldMap &fields);    // from mjs_defaultOrientation
mjLogConfig log_config(const FieldMap &fields);        // from mju_getLogConfig
mjContact contact(const FieldMap &fields);             // from zero
mjvGLCamera gl_camera(const FieldMap &fields);         // from zero

}  // namespace exmujoco
