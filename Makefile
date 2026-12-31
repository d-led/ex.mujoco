# The NIF, on Linux and macOS.
#
# `mix` runs this with `MIX_APP_PATH`, `ERTS_INCLUDE_DIR` and `FINE_INCLUDE_DIR`
# already set, and with `MUJOCO_DIR` pointing at a MuJoCo prepared by
# `scripts/prepare_mujoco.exs` (see mix.exs). Run it by hand and the fallbacks
# below apply.
#
# Nothing here is a secret: the flags are the ones Fine's own example uses, plus
# what linking a shared MuJoCo needs.

PRIV_DIR := $(MIX_APP_PATH)/priv
NIF_PATH := $(PRIV_DIR)/ex_mujoco_nif.so
# Loads MuJoCo itself, before the NIF that imports it. A separate library
# because the importing one cannot be loaded first; on these platforms it is a
# no-op and no more of an explanation is needed than that.
PRELOAD_PATH := $(PRIV_DIR)/ex_mujoco_preload.so

C_SRC := $(EX_MUJOCO_PROJECT_DIR)/c_src
SCRIPT := $(EX_MUJOCO_PROJECT_DIR)/scripts/prepare_mujoco.exs

# `mix` passes MUJOCO_DIR; this is for someone running make directly.
MUJOCO_DIR ?= $(shell elixir "$(SCRIPT)" --print-dir)

CPPFLAGS := -shared -fPIC -fvisibility=hidden -std=c++17 -Wall -Wextra -Wno-unused-parameter
CPPFLAGS += -I"$(ERTS_INCLUDE_DIR)" -I"$(FINE_INCLUDE_DIR)" -I"$(MUJOCO_DIR)/include" -I$(C_SRC)

# What the package ships is what it builds: `-O3`, on every platform (Windows is
# `/O2`, in Makefile.win). A debug build is asked for by name —
# `EX_MUJOCO_DEBUG=1 mix compile` — and not by a bare `DEBUG`, which a shell or a
# CI runner can be carrying for reasons of its own, and which would otherwise
# turn a release into `-O0` without saying so.
ifdef EX_MUJOCO_DEBUG
	CPPFLAGS += -g -O0
else
	CPPFLAGS += -O3
endif

LDFLAGS := -L"$(MUJOCO_DIR)/lib" -lmujoco

ifndef TARGET_ABI
	TARGET_ABI := $(shell uname -s | tr '[:upper:]' '[:lower:]')
endif

ifeq ($(TARGET_ABI),darwin)
	# NIF symbols resolve against the BEAM at load time. The rpath is where the
	# MuJoCo that priv carries is found: `@rpath/mujoco.framework/...` from the
	# release, `@rpath/libmujoco.<v>.dylib` from a source build — both under
	# priv, because that is where the NIF itself sits.
	CPPFLAGS += -undefined dynamic_lookup -flat_namespace
	LDFLAGS += -Wl,-rpath,@loader_path
else
	LDFLAGS += -Wl,-rpath,'$$ORIGIN'
endif

PRELOAD_SOURCES := $(C_SRC)/preload.cpp
SOURCES := $(filter-out $(PRELOAD_SOURCES),$(wildcard $(C_SRC)/*.cpp))
GENERATED := $(wildcard $(C_SRC)/generated/*.inc)
FINE_HEADERS := $(wildcard $(FINE_INCLUDE_DIR)/*.hpp)
# Our own headers are sources too: `out_buffer.hpp` and `handles.hpp` decide
# what the NIF does, and a binary built before an edit to one of them answers
# as the old one while saying nothing about it.
PROJECT_HEADERS := $(wildcard $(C_SRC)/*.hpp)

all: mujoco $(NIF_PATH) $(PRELOAD_PATH)
	@ echo > /dev/null # nothing to be done, and nothing to say about it

# Idempotent and quick once the cache is warm: it fetches, or builds, only when
# MUJOCO_DIR does not already hold a MuJoCo, and always keeps priv's copy of the
# shared library current.
mujoco:
	@ elixir "$(SCRIPT)" --ensure --priv "$(PRIV_DIR)"

$(NIF_PATH): $(SOURCES) $(GENERATED) $(FINE_HEADERS) $(PROJECT_HEADERS)
	@ mkdir -p "$(PRIV_DIR)"
	$(CXX) $(CPPFLAGS) $(SOURCES) $(LDFLAGS) -o $(NIF_PATH)

# No `-lmujoco`: this one is built to load MuJoCo, not to call it.
$(PRELOAD_PATH): $(PRELOAD_SOURCES) $(FINE_HEADERS)
	@ mkdir -p "$(PRIV_DIR)"
	$(CXX) $(CPPFLAGS) $(PRELOAD_SOURCES) -o $(PRELOAD_PATH)

clean:
	$(RM) $(NIF_PATH) $(PRELOAD_PATH)

# `mujoco` has no file of its own — it is a verb. nmake has no .PHONY; for make,
# this makes it explicit that the target above is not a directory.
.PHONY: all mujoco clean
