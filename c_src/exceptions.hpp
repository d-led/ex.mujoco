// Raising `ArgumentError` from a NIF without Fine's cached atoms.
//
// Fine turns a thrown `std::invalid_argument` into `ArgumentError` by building
// the exception map from atoms it made at load time — and under MSVC those
// cached terms do not survive into a later call (the same quirk `ok()` in
// `ex_mujoco_nif.cpp` works around). The class is lost and a bare binary
// arrives: an `ErlangError` on the Elixir side, which is neither the
// `ArgumentError` this package promised nor something a caller can tell from a
// MuJoCo error. So each exception this package raises by name names its atoms
// at the call, and Fine only has to pass the term through.

#pragma once

#include <stdexcept>
#include <string>

#include <fine.hpp>

namespace exmujoco {

// Raises `ArgumentError` with the message, as `throw std::invalid_argument`
// does on the platforms where Fine's own atoms work. It never returns — the
// raise is a throw through Fine — which the callers say with a `throw` of
// their own rather than an attribute, because a `[[noreturn]]` here left the
// statement after it unreachable to MSVC, and /WX takes that for an error.
inline void raise_argument(ErlNifEnv *env, const std::string &message) {
  ERL_NIF_TERM keys[3] = {
      fine::encode(env, fine::Atom("__struct__")),
      fine::encode(env, fine::Atom("__exception__")),
      fine::encode(env, fine::Atom("message")),
  };
  ERL_NIF_TERM values[3] = {
      fine::encode(env, fine::Atom("Elixir.ArgumentError")),
      fine::encode(env, fine::Atom("true")),
      fine::encode(env, message),
  };

  ERL_NIF_TERM exception;

  if (!enif_make_map_from_arrays(env, keys, values, 3, &exception)) {
    // A map of three keys does not fail except for want of memory; a binary is
    // the best message there is left.
    exception = fine::encode(env, message);
  }

  fine::raise(env, fine::Term(exception));
}

// Runs a NIF body, answering its `std::invalid_argument` with that exception.
//
// Only the argument errors this package raises itself go through here. A
// `std::runtime_error` is left alone: that is MuJoCo's own message, and
// `ExMujoco.Error.wrap/1` turns it into `ExMujoco.Error` on every platform.
template <typename Body>
auto argument_errors(ErlNifEnv *env, Body &&body) -> decltype(body()) {
  try {
    return body();
  } catch (const std::invalid_argument &error) {
    raise_argument(env, error.what());
    throw;  // raise_argument threw the exception; nothing comes back here
  }
}

}  // namespace exmujoco
