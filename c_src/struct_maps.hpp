// The struct-valued fields of mjModel and mjData, read as maps of their fields.
//
// `mjOption`, `mjStatistic` and `mjVisual` are structs by value, and the
// `contact`, `timer`, `warning` and `solver` arrays of mjData are arrays of
// structs: none of them has a single number to answer with. Each crosses as a
// map keyed by the names MuJoCo's header gives — an integer for an integer
// field, a float for a float one, and a list of them for an array — and an
// array of structs as a list of such maps. The definitions are in
// `struct_maps.cpp`.

#pragma once

#include <cstddef>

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

}  // namespace exmujoco
