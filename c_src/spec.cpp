// MuJoCo's model specification — `mjSpec`: a model a caller builds and edits in
// memory, rather than compiling MJCF text again for every change.
//
// Elements are addressed by `(kind, name)` and not by pointer. `mjs_addBody` and
// the rest answer a pointer into the spec's own tree, so a pointer handed to
// Elixir would dangle at the next delete or re-parent; a name is what the caller
// already has — from the MJCF it parsed, or from the name it gave the element —
// and `mjs_findElement` is MuJoCo's own lookup.
//
// A field is set through a table built at compile time from MuJoCo's own field
// lists: `mjspecmacro.h` for the element structs and `mjxmacro.h` for
// `mjOption`. Nothing here is a hand-kept list of field names, so a field
// MuJoCo adds or renames arrives with the next regeneration.
//
// A field is numeric — a scalar, a fixed-size array of numbers (`pos`, `quat`,
// `friction`, `gainprm` …) or a variable-length vector of them (a flex's
// `node`, a keyframe's `qpos`, a body's `userdata`) — or text: one string
// (`target`, `objname`, `childclass`), a list of strings (`vertbody`,
// `cubefiles`) or raw bytes (a texture's `data`). A nested struct keeps its
// entry and answers "not a numeric field" rather than guessing at what was
// meant.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <fine.hpp>
#include <mujoco/mjspecmacro.h>
#include <mujoco/mujoco.h>
#include <mujoco/mjxmacro.h>

#include "exceptions.hpp"
#include "handles.hpp"
#include "mj_call.hpp"
#include "struct_maps.hpp"

FINE_RESOURCE(exmujoco::Spec);

namespace {

using exmujoco::Data;
using exmujoco::Model;
using exmujoco::Spec;
using exmujoco::Vfs;

inline fine::Atom spec_ok() { return fine::Atom("ok"); }

// --------------------------------------------------------------------- fields

// One member of a spec struct: where it sits, how many numbers it holds, and how
// to read or write them. `dims` is the count for a fixed-size member and -1 for
// a variable-length vector one. A member that is none of these keeps its entry
// with null functions, so "this field exists and is not a number" can be told
// apart from "there is no such field".
struct Field {
  const char *name;
  std::size_t offset;
  int dims;
  bool (*write)(void *addr, int dims, const std::vector<double> &values);
  bool (*read)(const void *addr, int dims, std::vector<double> &values);
  bool (*write_string)(void *addr, const std::string &value);
  bool (*read_string)(const void *addr, std::string &value);
  bool (*write_strings)(void *addr, const std::vector<std::string> &values);
};

template <typename T>
T from_value(double value) {
  if constexpr (std::is_enum_v<T>) {
    return static_cast<T>(static_cast<int64_t>(value));
  } else {
    return static_cast<T>(value);
  }
}

template <typename T>
bool write_values(void *addr, int dims, const std::vector<double> &values) {
  T *slot = static_cast<T *>(addr);

  for (int i = 0; i < dims; ++i) {
    slot[i] = from_value<T>(values[static_cast<std::size_t>(i)]);
  }

  return true;
}

template <typename T>
bool read_values(const void *addr, int dims, std::vector<double> &values) {
  const T *slot = static_cast<const T *>(addr);
  values.resize(static_cast<std::size_t>(dims));

  for (int i = 0; i < dims; ++i) {
    values[static_cast<std::size_t>(i)] = static_cast<double>(slot[i]);
  }

  return true;
}

// A string member is an `mjString*` — a `std::string` of the standard library
// MuJoCo itself was built with, which is not always the one this NIF is: the
// official Linux release links libc++ while g++ here is libstdc++, and writing
// through the pointer with this side's layout corrupted the heap and took the
// test run down with a segfault. The pointer is therefore opaque here — never
// dereferenced — and MuJoCo's own `mjs_setString` and `mjs_getString` do the
// writing and the reading inside the library, where the layout is known.
bool set_string(void *addr, const std::string &value) {
  auto *slot = static_cast<void **>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  ::mjs_setString(static_cast<mjString *>(*slot), value.c_str());
  return true;
}

bool get_string(const void *addr, std::string &value) {
  auto *slot = static_cast<void *const *>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  const char *text = ::mjs_getString(static_cast<const mjString *>(*slot));
  value = text != nullptr ? text : "";
  return true;
}

// A variable-length member is a pointer to one of MuJoCo's vector types —
// `mjDoubleVec` is the library's own `std::vector`, with the library's own
// layout and its own standard library — so nothing here reads or writes through
// the pointer: MuJoCo's exported `mjs_set*` and `mjs_get*` do the copying, and
// this side only hands them the address the element names. `mjIntVec` and
// `mjFloatVec` are written the same way; MuJoCo exports no getter for either, so
// those are fields a caller sets and does not read back.
bool set_double_vec(void *addr, int, const std::vector<double> &values) {
  auto *slot = static_cast<mjDoubleVec **>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  ::mjs_setDouble(*slot, values.data(), static_cast<int>(values.size()));
  return true;
}

bool get_double_vec(const void *addr, int, std::vector<double> &values) {
  auto *slot = static_cast<mjDoubleVec *const *>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  int size = 0;
  const double *data = ::mjs_getDouble(*slot, &size);

  if (size > 0 && data != nullptr) {
    values.assign(data, data + size);
  } else {
    values.clear();
  }

  return true;
}

bool set_int_vec(void *addr, int, const std::vector<double> &values) {
  auto *slot = static_cast<mjIntVec **>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  std::vector<int> ints(values.size());
  std::transform(values.begin(), values.end(), ints.begin(),
                 [](double value) { return static_cast<int>(value); });
  ::mjs_setInt(*slot, ints.data(), static_cast<int>(ints.size()));
  return true;
}

bool set_float_vec(void *addr, int, const std::vector<double> &values) {
  auto *slot = static_cast<mjFloatVec **>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  std::vector<float> floats(values.size());
  std::transform(values.begin(), values.end(), floats.begin(),
                 [](double value) { return static_cast<float>(value); });
  ::mjs_setFloat(*slot, floats.data(), static_cast<int>(floats.size()));
  return true;
}

// A string vector is written and not read back: MuJoCo 3.13 exports
// `mjs_setStringVec` and `mjs_appendString` and no getter at all.
// `mjs_setStringVec` splits a text on whitespace, which is how MJCF writes one,
// and is used here only to empty the vector so that an entry may hold a space.
bool set_string_vec(void *addr, const std::vector<std::string> &values) {
  auto *slot = static_cast<mjStringVec **>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  ::mjs_setStringVec(*slot, "");

  for (const std::string &value : values) {
    ::mjs_appendString(*slot, value.c_str());
  }

  return true;
}

// A texture's pixels: raw bytes, set as one string from Elixir. MuJoCo exports
// no getter for them.
bool set_byte_vec(void *addr, const std::string &value) {
  auto *slot = static_cast<mjByteVec **>(addr);

  if (slot == nullptr || *slot == nullptr) {
    return false;
  }

  ::mjs_setBuffer(*slot, value.data(), static_cast<int>(value.size()));
  return true;
}

template <typename S, typename T>
Field field(const char *name, std::size_t offset, int dims) {
  if constexpr (std::is_arithmetic_v<T> || std::is_enum_v<T>) {
    return Field{name, offset, dims, &write_values<T>, &read_values<T>, nullptr, nullptr, nullptr};
  } else if constexpr (std::is_same_v<T, mjString *>) {
    return Field{name, offset, dims, nullptr, nullptr, &set_string, &get_string, nullptr};
  } else if constexpr (std::is_same_v<T, mjDoubleVec *>) {
    return Field{name, offset, -1, &set_double_vec, &get_double_vec, nullptr, nullptr, nullptr};
  } else if constexpr (std::is_same_v<T, mjIntVec *>) {
    return Field{name, offset, -1, &set_int_vec, nullptr, nullptr, nullptr, nullptr};
  } else if constexpr (std::is_same_v<T, mjFloatVec *>) {
    return Field{name, offset, -1, &set_float_vec, nullptr, nullptr, nullptr, nullptr};
  } else if constexpr (std::is_same_v<T, mjStringVec *>) {
    return Field{name, offset, -1, nullptr, nullptr, nullptr, nullptr, &set_string_vec};
  } else if constexpr (std::is_same_v<T, mjByteVec *>) {
    return Field{name, offset, -1, nullptr, nullptr, &set_byte_vec, nullptr, nullptr};
  } else {
    return Field{name, offset, dims, nullptr, nullptr, nullptr, nullptr, nullptr};
  }
}

// The macro lists name each field's type and extent; `S` is the struct the
// table is being built for, an alias inside the generated function.
#define X(T, N, D) t.push_back(field<S, T>(#N, offsetof(S, N), static_cast<int>(D)));
#define XVEC(T, N, D) X(T, N, D)

#define DEFINE_TABLE(NAME, STRUCT, FIELDS)  \
  const std::vector<Field> &NAME() {        \
    static const std::vector<Field> table = \
        [] {                                \
          using S = STRUCT;                 \
          std::vector<Field> t;             \
          FIELDS                            \
          return t;                         \
        }();                                \
    return table;                           \
  }

DEFINE_TABLE(body_fields, mjsBody, MJSBODY_FIELDS)
DEFINE_TABLE(frame_fields, mjsFrame, MJSFRAME_FIELDS)
DEFINE_TABLE(joint_fields, mjsJoint, MJSJOINT_FIELDS)
DEFINE_TABLE(geom_fields, mjsGeom, MJSGEOM_FIELDS)
DEFINE_TABLE(site_fields, mjsSite, MJSSITE_FIELDS)
DEFINE_TABLE(camera_fields, mjsCamera, MJSCAMERA_FIELDS)
DEFINE_TABLE(light_fields, mjsLight, MJSLIGHT_FIELDS)
DEFINE_TABLE(flex_fields, mjsFlex, MJSFLEX_FIELDS)
DEFINE_TABLE(mesh_fields, mjsMesh, MJSMESH_FIELDS)
DEFINE_TABLE(hfield_fields, mjsHField, MJSHFIELD_FIELDS)
DEFINE_TABLE(skin_fields, mjsSkin, MJSSKIN_FIELDS)
DEFINE_TABLE(texture_fields, mjsTexture, MJSTEXTURE_FIELDS)
DEFINE_TABLE(material_fields, mjsMaterial, MJSMATERIAL_FIELDS)
DEFINE_TABLE(pair_fields, mjsPair, MJSPAIR_FIELDS)
DEFINE_TABLE(exclude_fields, mjsExclude, MJSEXCLUDE_FIELDS)
DEFINE_TABLE(equality_fields, mjsEquality, MJSEQUALITY_FIELDS)
DEFINE_TABLE(tendon_fields, mjsTendon, MJSTENDON_FIELDS)
DEFINE_TABLE(actuator_fields, mjsActuator, MJSACTUATOR_FIELDS)
DEFINE_TABLE(sensor_fields, mjsSensor, MJSSENSOR_FIELDS)
DEFINE_TABLE(numeric_fields, mjsNumeric, MJSNUMERIC_FIELDS)
DEFINE_TABLE(text_fields, mjsText, MJSTEXT_FIELDS)
DEFINE_TABLE(tuple_fields, mjsTuple, MJSTUPLE_FIELDS)
DEFINE_TABLE(key_fields, mjsKey, MJSKEY_FIELDS)
DEFINE_TABLE(plugin_fields, mjsPlugin, MJSPLUGIN_FIELDS)

// `mjOption` is not an element: it is the spec's own `option` member, and its
// field list is MuJoCo's `MJOPTION_FIELDS`.
DEFINE_TABLE(option_fields, mjOption, MJOPTION_FIELDS)

#undef DEFINE_TABLE
#undef XVEC
#undef X

const Field &find_field(const std::vector<Field> &fields, const char *owner,
                        const std::string &name) {
  const auto found = std::find_if(fields.begin(), fields.end(),
                                  [&](const Field &candidate) { return name == candidate.name; });

  if (found != fields.end()) {
    return *found;
  }

  std::string names;

  for (const Field &candidate : fields) {
    if (!names.empty()) {
      names += ", ";
    }
    names += candidate.name;
  }

  throw std::invalid_argument(std::string("a ") + owner + " has no field '" + name +
                              "'; its fields are: " + names);
}

template <typename S>
void set_typed(S *element, const std::vector<Field> &fields, const char *owner,
               const std::string &name, const std::vector<double> &values) {
  const Field &member = find_field(fields, owner, name);

  if (member.write == nullptr) {
    throw std::invalid_argument("'" + name + "' of a " + owner + " is not a numeric field");
  }

  if (member.dims >= 0 && static_cast<int>(values.size()) != member.dims) {
    throw std::invalid_argument("'" + name + "' of a " + owner + " holds " +
                                std::to_string(member.dims) + " number(s), got " +
                                std::to_string(values.size()));
  }

  bool written =
      member.write(reinterpret_cast<char *>(element) + member.offset, member.dims, values);

  if (!written) {
    throw std::invalid_argument("'" + name + "' of a " + owner + " has no number storage");
  }
}

template <typename S>
std::vector<double> get_typed(const S *element, const std::vector<Field> &fields,
                              const char *owner, const std::string &name) {
  const Field &member = find_field(fields, owner, name);

  if (member.read == nullptr) {
    if (member.write != nullptr) {
      throw std::invalid_argument("'" + name + "' of a " + owner +
                                  " is a vector MuJoCo offers no getter for");
    }

    throw std::invalid_argument("'" + name + "' of a " + owner + " is not a numeric field");
  }

  std::vector<double> values;
  member.read(reinterpret_cast<const char *>(element) + member.offset, member.dims, values);

  return values;
}

template <typename S>
void set_string_typed(S *element, const std::vector<Field> &fields, const char *owner,
                      const std::string &name, const std::string &value) {
  const Field &member = find_field(fields, owner, name);

  if (member.write_string == nullptr) {
    if (member.write_strings != nullptr) {
      throw std::invalid_argument("'" + name + "' of a " + owner +
                                  " is a list of strings, not one string");
    }

    throw std::invalid_argument("'" + name + "' of a " + owner + " is not a string field");
  }

  bool written = member.write_string(reinterpret_cast<char *>(element) + member.offset, value);

  if (!written) {
    throw std::invalid_argument("'" + name + "' of a " + owner + " has no string storage");
  }
}

template <typename S>
std::string get_string_typed(const S *element, const std::vector<Field> &fields,
                             const char *owner, const std::string &name) {
  const Field &member = find_field(fields, owner, name);

  if (member.read_string == nullptr) {
    if (member.write_string != nullptr) {
      throw std::invalid_argument("'" + name + "' of a " + owner +
                                  " cannot be read back: MuJoCo offers no getter for it");
    }

    if (member.write_strings != nullptr) {
      throw std::invalid_argument("'" + name + "' of a " + owner +
                                  " is a list of strings, and MuJoCo offers no getter for it");
    }

    throw std::invalid_argument("'" + name + "' of a " + owner + " is not a string field");
  }

  std::string value;
  bool read = member.read_string(reinterpret_cast<const char *>(element) + member.offset, value);

  if (!read) {
    throw std::invalid_argument("'" + name + "' of a " + owner + " has no string storage");
  }

  return value;
}

template <typename S>
void set_strings_typed(S *element, const std::vector<Field> &fields, const char *owner,
                       const std::string &name, const std::vector<std::string> &values) {
  const Field &member = find_field(fields, owner, name);

  if (member.write_strings == nullptr) {
    throw std::invalid_argument("'" + name + "' of a " + owner + " is not a list of strings");
  }

  bool written =
      member.write_strings(reinterpret_cast<char *>(element) + member.offset, values);

  if (!written) {
    throw std::invalid_argument("'" + name + "' of a " + owner + " has no storage for strings");
  }
}

// -------------------------------------------------------------------- elements

const char *kind_name(int type) {
  const char *name = ::mju_type2Str(type);

  if (name == nullptr) {
    throw std::invalid_argument("unknown element type " + std::to_string(type));
  }

  return name;
}

mjsElement *find_element(mjSpec *spec, int type, const std::string &name) {
  mjtObj obj = static_cast<mjtObj>(type);
  const char *wanted = name.c_str();

  mjsElement *element = exmujoco::call([&] { return ::mjs_findElement(spec, obj, wanted); });

  // MuJoCo 3.13's `mjs_findElement` trusts the index the last compile left, so
  // an element added after `mj_compile` is not found by name until the next
  // compile. The element walk reads the lists as they are now, and answers;
  // it is the second attempt, not the first, because the index is faster while
  // it is right.
  if (element == nullptr) {
    element = exmujoco::call([&] {
      for (mjsElement *candidate = ::mjs_firstElement(spec, obj); candidate != nullptr;
           candidate = ::mjs_nextElement(spec, candidate)) {
        const char *candidate_name = ::mjs_getString(::mjs_getName(candidate));

        if (candidate_name != nullptr && std::strcmp(candidate_name, wanted) == 0) {
          return candidate;
        }
      }

      return static_cast<mjsElement *>(nullptr);
    });
  }

  if (element == nullptr) {
    throw std::invalid_argument(std::string("the spec has no ") + kind_name(type) + " named '" +
                                name + "'");
  }

  return element;
}

mjsBody *find_body(mjSpec *spec, const std::string &parent_name) {
  return ::mjs_asBody(find_element(spec, mjOBJ_BODY, parent_name));
}

// Every element kind with a field table: the object type, the cast from a
// `mjsElement*`, the table, and the word errors use. One list, four switches.
#define FOR_EACH_ELEMENT(F)                     \
  F(mjOBJ_BODY, mjs_asBody, body_fields, "body")             \
  F(mjOBJ_FRAME, mjs_asFrame, frame_fields, "frame")         \
  F(mjOBJ_JOINT, mjs_asJoint, joint_fields, "joint")         \
  F(mjOBJ_GEOM, mjs_asGeom, geom_fields, "geom")             \
  F(mjOBJ_SITE, mjs_asSite, site_fields, "site")             \
  F(mjOBJ_CAMERA, mjs_asCamera, camera_fields, "camera")     \
  F(mjOBJ_LIGHT, mjs_asLight, light_fields, "light")         \
  F(mjOBJ_FLEX, mjs_asFlex, flex_fields, "flex")             \
  F(mjOBJ_MESH, mjs_asMesh, mesh_fields, "mesh")             \
  F(mjOBJ_HFIELD, mjs_asHField, hfield_fields, "hfield")     \
  F(mjOBJ_SKIN, mjs_asSkin, skin_fields, "skin")             \
  F(mjOBJ_TEXTURE, mjs_asTexture, texture_fields, "texture") \
  F(mjOBJ_MATERIAL, mjs_asMaterial, material_fields, "material") \
  F(mjOBJ_PAIR, mjs_asPair, pair_fields, "pair")             \
  F(mjOBJ_EXCLUDE, mjs_asExclude, exclude_fields, "exclude") \
  F(mjOBJ_EQUALITY, mjs_asEquality, equality_fields, "equality") \
  F(mjOBJ_TENDON, mjs_asTendon, tendon_fields, "tendon")     \
  F(mjOBJ_ACTUATOR, mjs_asActuator, actuator_fields, "actuator") \
  F(mjOBJ_SENSOR, mjs_asSensor, sensor_fields, "sensor")     \
  F(mjOBJ_NUMERIC, mjs_asNumeric, numeric_fields, "numeric") \
  F(mjOBJ_TEXT, mjs_asText, text_fields, "text")             \
  F(mjOBJ_TUPLE, mjs_asTuple, tuple_fields, "tuple")         \
  F(mjOBJ_KEY, mjs_asKey, key_fields, "key")                 \
  F(mjOBJ_PLUGIN, mjs_asPlugin, plugin_fields, "plugin")

void set_element_field(mjSpec *spec, int type, const std::string &name,
                       const std::string &field_name, const std::vector<double> &values) {
  mjsElement *element = find_element(spec, type, name);

#define SET_CASE(OBJ, AS, TABLE, OWNER)                         \
  case OBJ:                                                     \
    set_typed(AS(element), TABLE(), OWNER, field_name, values); \
    break;

  switch (element->elemtype) {
    FOR_EACH_ELEMENT(SET_CASE)

    default:
      throw std::invalid_argument(std::string("a ") + kind_name(type) +
                                  " has no editable fields here");
  }

#undef SET_CASE
}

std::vector<double> get_element_field(mjSpec *spec, int type, const std::string &name,
                                      const std::string &field_name) {
  mjsElement *element = find_element(spec, type, name);

#define GET_CASE(OBJ, AS, TABLE, OWNER) \
  case OBJ:                             \
    return get_typed(AS(element), TABLE(), OWNER, field_name);

  switch (element->elemtype) {
    FOR_EACH_ELEMENT(GET_CASE)

    default:
      throw std::invalid_argument(std::string("a ") + kind_name(type) +
                                  " has no readable fields here");
  }

#undef GET_CASE
}

void set_element_string(mjSpec *spec, int type, const std::string &name,
                        const std::string &field_name, const std::string &value) {
  mjsElement *element = find_element(spec, type, name);

#define SET_STRING_CASE(OBJ, AS, TABLE, OWNER)                          \
  case OBJ:                                                             \
    set_string_typed(AS(element), TABLE(), OWNER, field_name, value);   \
    break;

  switch (element->elemtype) {
    FOR_EACH_ELEMENT(SET_STRING_CASE)

    default:
      throw std::invalid_argument(std::string("a ") + kind_name(type) +
                                  " has no editable fields here");
  }

#undef SET_STRING_CASE
}

std::string get_element_string(mjSpec *spec, int type, const std::string &name,
                               const std::string &field_name) {
  mjsElement *element = find_element(spec, type, name);

#define GET_STRING_CASE(OBJ, AS, TABLE, OWNER) \
  case OBJ:                                    \
    return get_string_typed(AS(element), TABLE(), OWNER, field_name);

  switch (element->elemtype) {
    FOR_EACH_ELEMENT(GET_STRING_CASE)

    default:
      throw std::invalid_argument(std::string("a ") + kind_name(type) +
                                  " has no readable fields here");
  }

#undef GET_STRING_CASE
}

void set_element_strings(mjSpec *spec, int type, const std::string &name,
                         const std::string &field_name, const std::vector<std::string> &values) {
  mjsElement *element = find_element(spec, type, name);

#define SET_STRINGS_CASE(OBJ, AS, TABLE, OWNER)                          \
  case OBJ:                                                              \
    set_strings_typed(AS(element), TABLE(), OWNER, field_name, values);  \
    break;

  switch (element->elemtype) {
    FOR_EACH_ELEMENT(SET_STRINGS_CASE)

    default:
      throw std::invalid_argument(std::string("a ") + kind_name(type) +
                                  " has no editable fields here");
  }

#undef SET_STRINGS_CASE
}

#undef FOR_EACH_ELEMENT

// Whether an element of this kind hangs off a body, which is the parent the
// caller names; every other kind hangs off the spec itself.
bool body_rooted(int type) {
  switch (type) {
    case mjOBJ_BODY:
    case mjOBJ_SITE:
    case mjOBJ_JOINT:
    case mjOBJ_GEOM:
    case mjOBJ_CAMERA:
    case mjOBJ_LIGHT:
    case mjOBJ_FRAME:
      return true;
    default:
      return false;
  }
}

// Adds one element and names it. The element's fields are set afterwards through
// `set_element_field`, by the name it was just given.
//
// Everything this can answer "no" to is decided before the guarded call: an
// exception thrown out of the lambda would leave the guard's jump target
// pointing at a frame that is gone.
void add_element(mjSpec *spec, int type, const std::string &parent_name,
                 const std::string &name) {
  mjsBody *parent = body_rooted(type) ? find_body(spec, parent_name) : nullptr;

  mjsElement *element = exmujoco::call([&]() -> mjsElement * {
    switch (type) {
      case mjOBJ_BODY:
        return ::mjs_addBody(parent, nullptr)->element;
      case mjOBJ_SITE:
        return ::mjs_addSite(parent, nullptr)->element;
      case mjOBJ_JOINT:
        return ::mjs_addJoint(parent, nullptr)->element;
      case mjOBJ_GEOM:
        return ::mjs_addGeom(parent, nullptr)->element;
      case mjOBJ_CAMERA:
        return ::mjs_addCamera(parent, nullptr)->element;
      case mjOBJ_LIGHT:
        return ::mjs_addLight(parent, nullptr)->element;
      case mjOBJ_FRAME:
        return ::mjs_addFrame(parent, nullptr)->element;
      case mjOBJ_ACTUATOR:
        return ::mjs_addActuator(spec, nullptr)->element;
      case mjOBJ_SENSOR:
        return ::mjs_addSensor(spec)->element;
      case mjOBJ_FLEX:
        return ::mjs_addFlex(spec)->element;
      case mjOBJ_PAIR:
        return ::mjs_addPair(spec, nullptr)->element;
      case mjOBJ_EXCLUDE:
        return ::mjs_addExclude(spec)->element;
      case mjOBJ_EQUALITY:
        return ::mjs_addEquality(spec, nullptr)->element;
      case mjOBJ_TENDON:
        return ::mjs_addTendon(spec, nullptr)->element;
      case mjOBJ_NUMERIC:
        return ::mjs_addNumeric(spec)->element;
      case mjOBJ_TEXT:
        return ::mjs_addText(spec)->element;
      case mjOBJ_TUPLE:
        return ::mjs_addTuple(spec)->element;
      case mjOBJ_KEY:
        return ::mjs_addKey(spec)->element;
      case mjOBJ_PLUGIN:
        return ::mjs_addPlugin(spec)->element;
      case mjOBJ_MESH:
        return ::mjs_addMesh(spec, nullptr)->element;
      case mjOBJ_HFIELD:
        return ::mjs_addHField(spec)->element;
      case mjOBJ_SKIN:
        return ::mjs_addSkin(spec)->element;
      case mjOBJ_TEXTURE:
        return ::mjs_addTexture(spec)->element;
      case mjOBJ_MATERIAL:
        return ::mjs_addMaterial(spec, nullptr)->element;
      default:
        return nullptr;
    }
  });

  if (element == nullptr) {
    throw std::invalid_argument(std::string("a ") + kind_name(type) +
                                " cannot be added to a spec");
  }

  int status = exmujoco::call([&] { return ::mjs_setName(element, name.c_str()); });

  if (status != 0) {
    const char *message = ::mjs_getError(spec);
    throw std::invalid_argument(message != nullptr ? message : "mjs_setName failed");
  }
}

void delete_element(mjSpec *spec, int type, const std::string &name) {
  mjsElement *element = find_element(spec, type, name);
  int status = exmujoco::call([&] { return ::mjs_delete(spec, element); });

  if (status != 0) {
    const char *message = ::mjs_getError(spec);
    throw std::invalid_argument(message != nullptr ? message : "mjs_delete failed");
  }
}

}  // namespace

// ---------------------------------------------------------------------- specs

namespace {

fine::ResourcePtr<Spec> spec_new(ErlNifEnv *) {
  mjSpec *spec = exmujoco::call([] { return ::mj_makeSpec(); });

  if (spec == nullptr) {
    throw std::runtime_error("mj_makeSpec returned nothing");
  }

  return fine::make_resource<Spec>(spec);
}
FINE_NIF(spec_new, 0);

fine::ResourcePtr<Spec> spec_parse_xml(ErlNifEnv *, std::string path,
                                       std::optional<fine::ResourcePtr<Vfs>> vfs) {
  char error[1024] = {0};

  mjSpec *spec = exmujoco::call([&] {
    return ::mj_parseXML(path.c_str(), exmujoco::vfs_or_null(vfs), error, sizeof(error));
  });

  if (spec == nullptr) {
    throw std::runtime_error(error[0] != '\0' ? error : "MuJoCo could not read " + path);
  }

  return fine::make_resource<Spec>(spec);
}
FINE_NIF(spec_parse_xml, 0);

fine::ResourcePtr<Spec> spec_parse_string(ErlNifEnv *, std::string xml,
                                          std::optional<fine::ResourcePtr<Vfs>> vfs) {
  char error[1024] = {0};

  mjSpec *spec = exmujoco::call([&] {
    return ::mj_parseXMLString(xml.c_str(), exmujoco::vfs_or_null(vfs), error, sizeof(error));
  });

  if (spec == nullptr) {
    throw std::runtime_error(error[0] != '\0' ? error : "MuJoCo could not parse the model");
  }

  return fine::make_resource<Spec>(spec);
}
FINE_NIF(spec_parse_string, 0);

fine::ResourcePtr<Model> spec_compile(ErlNifEnv *, fine::ResourcePtr<Spec> spec,
                                     std::optional<fine::ResourcePtr<Vfs>> vfs) {
  mjModel *model = exmujoco::call(
      [&] { return ::mj_compile(spec->spec, exmujoco::vfs_or_null(vfs)); });

  if (model == nullptr) {
    const char *message = ::mjs_getError(spec->spec);
    throw std::runtime_error(message != nullptr ? message : "mj_compile failed");
  }

  return fine::make_resource<Model>(model);
}
FINE_NIF(spec_compile, 0);

// Recompiles the spec into the model and data given, as MuJoCo's own
// `mj_recompile` does: the state is saved, the tree compiled into a new model,
// and the state restored into the data made for it. Both pointers are replaced,
// so the two resources let go of the old ones first — MuJoCo frees them whether
// the compile succeeds or fails, and a resource destructor that freed them again
// would be a double free. On failure the resources are left empty and the spec
// still compiles afresh with `compile/1`.
fine::Atom spec_recompile(ErlNifEnv *env, fine::ResourcePtr<Spec> spec,
                          fine::ResourcePtr<Model> model, fine::ResourcePtr<Data> data,
                          std::optional<fine::ResourcePtr<Vfs>> vfs) {
  return exmujoco::argument_errors(env, [&] {
    if (data->model.get() != model.get()) {
      throw std::invalid_argument("the data was not made from this model");
    }

    mjModel *m = model->model;
    mjData *d = data->data;

    model->model = nullptr;
    data->data = nullptr;

    int status = exmujoco::call(
        [&] { return ::mj_recompile(spec->spec, exmujoco::vfs_or_null(vfs), m, d); });

    if (status != 0) {
      const char *message = ::mjs_getError(spec->spec);
      throw std::runtime_error(message != nullptr ? message : "mj_recompile failed");
    }

    model->model = m;
    data->data = d;

    return spec_ok();
  });
}
FINE_NIF(spec_recompile, 0);

// --------------------------------------------------------------------- fields

fine::Atom spec_set_number(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                           std::string name, std::string field, double value) {
  return exmujoco::argument_errors(env, [&] {
    set_element_field(spec->spec, static_cast<int>(type), name, field, {value});
    return spec_ok();
  });
}
FINE_NIF(spec_set_number, 0);

fine::Atom spec_set_numbers(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                            std::string name, std::string field, std::vector<double> values) {
  return exmujoco::argument_errors(env, [&] {
    set_element_field(spec->spec, static_cast<int>(type), name, field, values);
    return spec_ok();
  });
}
FINE_NIF(spec_set_numbers, 0);

std::vector<double> spec_get(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                             std::string name, std::string field) {
  return exmujoco::argument_errors(env, [&] {
    return get_element_field(spec->spec, static_cast<int>(type), name, field);
  });
}
FINE_NIF(spec_get, 0);

fine::Atom spec_set_string(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                           std::string name, std::string field, std::string value) {
  return exmujoco::argument_errors(env, [&] {
    set_element_string(spec->spec, static_cast<int>(type), name, field, value);
    return spec_ok();
  });
}
FINE_NIF(spec_set_string, 0);

std::string spec_get_string(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                            std::string name, std::string field) {
  return exmujoco::argument_errors(env, [&] {
    return get_element_string(spec->spec, static_cast<int>(type), name, field);
  });
}
FINE_NIF(spec_get_string, 0);

fine::Atom spec_set_strings(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                            std::string name, std::string field,
                            std::vector<std::string> values) {
  return exmujoco::argument_errors(env, [&] {
    set_element_strings(spec->spec, static_cast<int>(type), name, field, values);
    return spec_ok();
  });
}
FINE_NIF(spec_set_strings, 0);

fine::Atom spec_option_set_number(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, std::string field,
                                  double value) {
  return exmujoco::argument_errors(env, [&] {
    set_typed(&spec->spec->option, option_fields(), "mjOption", field, {value});
    return spec_ok();
  });
}
FINE_NIF(spec_option_set_number, 0);

fine::Atom spec_option_set_numbers(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, std::string field,
                                   std::vector<double> values) {
  return exmujoco::argument_errors(env, [&] {
    set_typed(&spec->spec->option, option_fields(), "mjOption", field, values);
    return spec_ok();
  });
}
FINE_NIF(spec_option_set_numbers, 0);

std::vector<double> spec_option_get(ErlNifEnv *env, fine::ResourcePtr<Spec> spec,
                                    std::string field) {
  return exmujoco::argument_errors(env, [&] {
    return get_typed(&spec->spec->option, option_fields(), "mjOption", field);
  });
}
FINE_NIF(spec_option_get, 0);

fine::Atom spec_add(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                    std::string parent, std::string name) {
  return exmujoco::argument_errors(env, [&] {
    add_element(spec->spec, static_cast<int>(type), parent, name);
    return spec_ok();
  });
}
FINE_NIF(spec_add, 0);

fine::Atom spec_delete(ErlNifEnv *env, fine::ResourcePtr<Spec> spec, int64_t type,
                       std::string name) {
  return exmujoco::argument_errors(env, [&] {
    delete_element(spec->spec, static_cast<int>(type), name);
    return spec_ok();
  });
}
FINE_NIF(spec_delete, 0);

// --------------------------------------------------- the tree around a spec

// A spec MuJoCo answered as the handle to hold: the same handle when it is the
// spec the caller already holds, a borrowed one when it is an attached child —
// the parent owns that and frees it, so the handle keeps the parent alive and
// frees nothing.
std::variant<fine::ResourcePtr<Spec>, fine::Atom> spec_handle(
    const fine::ResourcePtr<Spec> &owner, mjSpec *answered) {
  if (answered == nullptr) {
    return fine::Atom("nil");
  }

  if (answered == owner->spec) {
    return owner;
  }

  return fine::make_resource<Spec>(owner, answered);
}

// `mjs_getSpec(element)`: the spec the element is in, which after an attach
// into another spec is the one it was attached to.
std::variant<fine::ResourcePtr<Spec>, fine::Atom> element_spec(
    ErlNifEnv *, fine::ResourcePtr<exmujoco::Element> element) {
  mjSpec *found = exmujoco::call([&] { return ::mjs_getSpec(element->element); });
  return spec_handle(element->spec, found);
}
FINE_NIF(element_spec, 0);

// `mjs_getOriginSpec(element)`: the spec that originally defined the element —
// the attached child, after an attach, which the parent owns.
std::variant<fine::ResourcePtr<Spec>, fine::Atom> element_origin_spec(
    ErlNifEnv *, fine::ResourcePtr<exmujoco::Element> element) {
  mjSpec *found = exmujoco::call([&] { return ::mjs_getOriginSpec(element->element); });
  return spec_handle(element->spec, found);
}
FINE_NIF(element_origin_spec, 0);

// `mjs_findSpec(spec, name)`: a spec attached into this one, by name.
std::variant<fine::ResourcePtr<Spec>, fine::Atom> spec_find_spec(
    ErlNifEnv *, fine::ResourcePtr<Spec> spec, std::string name) {
  mjSpec *found =
      exmujoco::call([&] { return ::mjs_findSpec(spec->spec, name.c_str()); });
  return spec_handle(spec, found);
}
FINE_NIF(spec_find_spec, 0);

// ---------------------------------------------------------- what a spec compiles with

// `mjs_getCompiler(world->element)`: the settings this spec is compiled with —
// `degree`, which says whether its angles are radians or degrees, `eulerseq`,
// the mesh and texture directories, `autolimits`, the length-range options.
//
// The compiler belongs to the model, and an element is what names the model.
// The spec's own element is the model itself, whose compiler pointer is
// nothing; the world body is the element every spec has, and its compiler
// pointer is the spec's.
fine::Term spec_compiler(ErlNifEnv *env, fine::ResourcePtr<Spec> spec) {
  const mjsCompiler *compiler = exmujoco::call([&] {
    mjsBody *world = ::mjs_findBody(spec->spec, "world");
    return world == nullptr ? nullptr : ::mjs_getCompiler(world->element);
  });

  if (compiler == nullptr) {
    throw std::runtime_error("mjs_getCompiler answered nothing for a spec");
  }

  return exmujoco::compiler_map(env, *compiler);
}
FINE_NIF(spec_compiler, 0);

namespace {

// The concrete struct an element handle holds, refused by name when it is
// another kind: `mjs_bodyToFrame` takes a body and nothing else.
mjsBody *body_of(ErlNifEnv *env, const fine::ResourcePtr<exmujoco::Element> &handle) {
  if (std::strcmp(handle->type, "mjsBody") != 0) {
    exmujoco::raise_argument(env, std::string("expected a mjsBody, got a ") + handle->type);
  }

  return static_cast<mjsBody *>(handle->typed);
}

}  // namespace

// `mjs_bodyToFrame(body)`: the body becomes a frame. Its children, its pose and
// its place in the tree move to a frame the same parent now holds, and MuJoCo
// detaches the body element itself — so the body's handle is spent, and what
// the answer is a handle on is the frame. The world body has no parent for the
// frame to hang off, and is refused.
std::variant<fine::ResourcePtr<exmujoco::Element>, fine::Atom> body_to_frame(
    ErlNifEnv *env, fine::ResourcePtr<exmujoco::Element> element) {
  mjsBody *body = body_of(env, element);

  if (body == ::mjs_findBody(element->spec->spec, "world")) {
    exmujoco::raise_argument(env, "the world body cannot become a frame: it has no parent");
  }

  mjsFrame *frame = exmujoco::call([&] { return ::mjs_bodyToFrame(&body); });

  if (frame == nullptr) {
    return fine::Atom("nil");
  }

  return fine::make_resource<exmujoco::Element>(element->spec, frame->element, frame,
                                                "mjsFrame");
}
FINE_NIF(body_to_frame, 0);

// `mjs_getName(element)`: MuJoCo answers the element's `mjString`, which is its
// own type across the library boundary, so `mjs_getString` is what reads it.
std::variant<std::string, fine::Atom> element_name(ErlNifEnv *,
                                                    fine::ResourcePtr<exmujoco::Element> element) {
  const char *name = exmujoco::call(
      [&] { return ::mjs_getString(::mjs_getName(element->element)); });

  if (name == nullptr) {
    return fine::Atom("nil");
  }

  return std::string(name);
}
FINE_NIF(element_name, 0);

// `mjs_getTimer(spec)`: how long the last compile took, per `mjtCTimer`.
fine::Term spec_timer(ErlNifEnv *env, fine::ResourcePtr<Spec> spec) {
  const double *timers = exmujoco::call([&] { return ::mjs_getTimer(spec->spec); });

  if (timers == nullptr) {
    throw std::runtime_error("mjs_getTimer answered nothing for a spec");
  }

  return fine::make_new_binary(env, reinterpret_cast<const char *>(timers),
                               sizeof(double) * mjNCTIMER);
}
FINE_NIF(spec_timer, 0);

// ---------------------------------------------------------------- orientations

// `mjs_defaultOrientation`: an `mjsOrientation` with nothing set, as
// `ExMujoco.Spec.default_orientation/0` answers it and `resolve_orientation/3`
// takes its fields from.
fine::Term default_orientation(ErlNifEnv *env) {
  mjsOrientation orientation;
  ::mjs_defaultOrientation(&orientation);
  return exmujoco::orientation_map(env, orientation);
}
FINE_NIF(default_orientation, 0);

// `mjs_resolveOrientation`: an orientation as MJCF's `alt` attributes spell it,
// resolved to the quaternion a frame's `quat` holds. MuJoCo answers the
// sentence saying why it cannot be resolved, and nothing when it can.
fine::Term resolve_orientation(ErlNifEnv *env, exmujoco::FieldMap fields,
                               int64_t degree, std::string sequence) {
  return exmujoco::argument_errors(env, [&] {
    // MuJoCo reads `sequence[0]`, `[1]` and `[2]` and knows no other length; a
    // shorter string would be read past its end.
    if (sequence.size() != 3u) {
      throw std::invalid_argument("the euler sequence is three axes, e.g. \"xyz\": " +
                                  sequence);
    }

    const mjsOrientation orientation = exmujoco::orientation(fields);

    // MuJoCo sets the quaternion for the four alternative types only: an
    // orientation of type `quat` (0) leaves it as it was, and what is here is
    // the identity.
    double quat[4] = {1, 0, 0, 0};

    const char *error = exmujoco::call([&] {
      return ::mjs_resolveOrientation(quat, static_cast<mjtByte>(degree),
                                      sequence.c_str(), &orientation);
    });

    if (error != nullptr) {
      return fine::Term(fine::encode(
          env, std::make_tuple(fine::Atom("error"), std::string(error))));
    }

    return fine::Term(fine::encode(
        env, std::make_tuple(fine::Atom("ok"), std::vector<double>(quat, quat + 4))));
  });
}
FINE_NIF(resolve_orientation, 0);

}  // namespace
