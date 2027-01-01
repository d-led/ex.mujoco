// The handles a NIF holds: MuJoCo's model and data, owned by resources.
//
// Declared here rather than in the NIF's own file because a renderer keeps the
// model alive through one of these, and the model's arrays are what a render
// reads. `FINE_RESOURCE` is invoked once, in `ex_mujoco_nif.cpp`; including this
// header elsewhere only makes the types visible.

#pragma once

#include <optional>
#include <stdexcept>
#include <utility>

#include <fine.hpp>
#include <mujoco/mujoco.h>

namespace exmujoco {

// An mjModel, owned. MuJoCo's model is immutable once compiled, so a resource
// shared between processes is safe to read.
//
// `model` is written in one place only: `ExMujoco.Spec.recompile/3` detaches it,
// lets MuJoCo replace the model behind the `mj_recompile` call, and attaches the
// new one. A failed recompile leaves it null — MuJoCo freed the model — and the
// resource's destructor has nothing to free.
struct Model {
  mjModel *model;

  explicit Model(mjModel *m) : model(m) {}

  Model(const Model &) = delete;
  Model &operator=(const Model &) = delete;

  ~Model() {
    if (model != nullptr) {
      mj_deleteModel(model);
    }
  }
};

// An mjSpec, owned — or borrowed from the spec that owns it.
//
// A spec is the editable description a model is compiled from. It outlives the
// models compiled from it, and is the thing an edit is made to; `spec.cpp`
// addresses its elements by name, because a pointer into the tree would dangle
// at the next delete or re-parent.
//
// A spec that MuJoCo attached into another is owned by that one and freed with
// it: `mjs_getSpec`, `mjs_getOriginSpec` and `mjs_findSpec` answer such a spec,
// and a handle that freed it would leave the parent with a child it no longer
// has. So a borrowed handle keeps the owner alive through `owner` and frees
// nothing, which is the same rule `Element` holds its spec by.
struct Spec {
  mjSpec *spec;
  bool owned;
  fine::ResourcePtr<Spec> owner;

  explicit Spec(mjSpec *s) : spec(s), owned(true), owner() {}

  Spec(fine::ResourcePtr<Spec> parent, mjSpec *child)
      : spec(child), owned(false), owner(std::move(parent)) {}

  Spec(const Spec &) = delete;
  Spec &operator=(const Spec &) = delete;

  ~Spec() {
    if (owned && spec != nullptr) {
      mj_deleteSpec(spec);
    }
  }
};

// An element of the tree a spec owns — `mjsBody`, `mjsGeom`, a `mjsDefault` —
// borrowed: the handle keeps the spec alive through the resource it holds and
// frees nothing. `element` is the base pointer every element struct starts
// with, which is what a `mjsElement*` parameter takes; `typed` is the same
// address as the struct it was obtained as, and `type` names that struct, so a
// parameter of a concrete type can be answered or refused by name.
//
// Two handles on one element are two references to the same struct, so a change
// made through one is visible through the other — `ExMujoco.Spec` edits the same
// tree. `mjs_delete` frees the element the handle still points at: MuJoCo's own
// Python bindings carry that same rule, and this one says it out loud.
struct Element {
  fine::ResourcePtr<Spec> spec;
  mjsElement *element;
  void *typed;
  const char *type;

  Element(fine::ResourcePtr<Spec> s, mjsElement *e, void *t, const char *k)
      : spec(std::move(s)), element(e), typed(t), type(k) {}

  Element(const Element &) = delete;
  Element &operator=(const Element &) = delete;
};

// An mjData, owned, and the model it was made from — mjData does not point at
// its model, and every step needs both, so holding the model here is what makes
// `step(data)` possible and what stops the model being freed first.
struct Data {
  fine::ResourcePtr<Model> model;
  mjData *data;

  explicit Data(fine::ResourcePtr<Model> m) : model(m), data(mj_makeData(m->model)) {
    if (data == nullptr) {
      throw std::runtime_error("mj_makeData returned nothing");
    }
  }

  Data(const Data &) = delete;
  Data &operator=(const Data &) = delete;

  ~Data() {
    if (data != nullptr) {
      mj_deleteData(data);
    }
  }
};

// An mjVFS, owned: MuJoCo's virtual file system — the files an MJCF can name
// without them being on disk. `mj_defaultVFS` initialises the struct and
// `mj_deleteVFS` frees what was added to it, so those two are this resource's
// constructor and destructor, and neither is offered as a call of its own: a
// second `mj_defaultVFS` over a live one would drop the files it carries.
struct Vfs {
  mjVFS *vfs;

  Vfs() : vfs(new mjVFS()) { mj_defaultVFS(vfs); }

  Vfs(const Vfs &) = delete;
  Vfs &operator=(const Vfs &) = delete;

  ~Vfs() {
    if (vfs != nullptr) {
      mj_deleteVFS(vfs);
      delete vfs;
    }
  }
};

// The `mjVFS` a call is given, or the null pointer MuJoCo's signatures call
// `Nullable: vfs` — a null one reads from disk, a VFS is looked in first. `nil`
// decodes to an empty optional, so the call sites read the same either way.
inline const mjVFS *vfs_or_null(const std::optional<fine::ResourcePtr<Vfs>> &vfs) {
  return vfs.has_value() ? (*vfs)->vfs : nullptr;
}

// MuJoCo's asset cache, borrowed: `mj_getCache` answers a pointer to a static
// MuJoCo owns for the life of the process, the same pointer at every call, so
// this handle frees nothing. The four calls that read and size it are bound as
// functions of this handle; they take an `mjCache*` because MuJoCo declares
// them that way, not because the caller has a choice of cache.
struct Cache {
  mjCache *cache;

  explicit Cache(mjCache *c) : cache(c) {}

  Cache(const Cache &) = delete;
  Cache &operator=(const Cache &) = delete;
};

}  // namespace exmujoco
