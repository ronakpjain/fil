# Hand-maintained developer shortcuts; CMake remains the canonical build system.
ROOT_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))

# Relative build paths are rooted at this Makefile so targets also work from elsewhere.
root_path = $(if $(filter /%,$(1)),$(abspath $(1)),$(abspath $(ROOT_DIR)/$(1)))

CMAKE ?= cmake
CTEST ?= ctest
CLANG_FORMAT ?= clang-format
BUILD_DIR ?= build
BUILD_PATH = $(call root_path,$(BUILD_DIR))
BUILD_TYPE ?= Release
GENERATOR ?=
# Prefer Ninja for fresh build trees: it schedules parallel builds better and
# regenerates faster than Makefiles. A tree that is already configured keeps
# its generator so switching this default does not invalidate it.
ifeq ($(strip $(GENERATOR)),)
ifneq ($(wildcard $(BUILD_PATH)/CMakeCache.txt),)
GENERATOR := $(shell sed -n 's/^CMAKE_GENERATOR:INTERNAL=//p' "$(BUILD_PATH)/CMakeCache.txt" | head -n 1)
else ifneq ($(shell command -v ninja 2>/dev/null),)
GENERATOR := Ninja
endif
endif
JOBS ?= $(shell nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)
# CTest concurrency; defaults to JOBS and can be tuned independently for heavy suites.
CTEST_JOBS ?= $(JOBS)

TESTS ?= ON
DOCS ?= ON
# Desktop client is opt-in: plain `make` never builds it. Use `make gui`
# (or GUI=ON) to build the raylib client; requires raylib 5.5.
GUI ?= OFF
# Development default: skip IPO so incremental links stay fast. Use
# `make release` (or IPO=ON) for the fully optimized binary.
IPO ?= OFF
# Local builds target this CPU; use NATIVE=OFF for portable binaries.
NATIVE ?= ON
ASAN ?= OFF
UBSAN ?= OFF
PGO_GENERATE ?= OFF
FIL_PGO_PROFILE ?=
CMAKE_ARGS ?=
BUILD_ARGS ?=
CTEST_ARGS ?=

# ccache only caches precompiled-header translation units when these sloppiness
# settings are active. `?=` preserves a caller-provided value.
CCACHE_SLOPPINESS ?= pch_defines,time_macros
export CCACHE_SLOPPINESS

ifeq ($(strip $(GENERATOR)),)
GENERATOR_ARGS :=
else
GENERATOR_ARGS := -G "$(GENERATOR)"
endif

DEBUG_BUILD_DIR ?= build-debug
RELEASE_BUILD_DIR ?= build-release
SANITIZE_BUILD_DIR ?= build-sanitize
PGO_GENERATE_BUILD_DIR ?= build-pgo-generate
PGO_BUILD_DIR ?= build-pgo
PGO_GENERATE_PATH = $(call root_path,$(PGO_GENERATE_BUILD_DIR))
PGO_PATH = $(call root_path,$(PGO_BUILD_DIR))
PGO_PROFILE ?= $(PGO_GENERATE_BUILD_DIR)/fil.profdata
PGO_PROFILE_PATH = $(call root_path,$(PGO_PROFILE))
PGO_PROFILE_PATTERN ?= $(PGO_GENERATE_BUILD_DIR)/fil-%p.profraw
# Representative default; override for a local firmware checkout or workload.
PGO_TRAIN_ARGS ?= run configs/networks/sensor_network.json --duration 1s --instruction-budget 50000000
PGO_CXX ?= clang++

ifeq ($(strip $(LLVM_PROFDATA)),)
ifneq ($(shell command -v llvm-profdata 2>/dev/null),)
LLVM_PROFDATA := llvm-profdata
else ifeq ($(shell uname -s 2>/dev/null),Darwin)
LLVM_PROFDATA := xcrun llvm-profdata
else
LLVM_PROFDATA := llvm-profdata
endif
endif

FIL_PATH = $(BUILD_PATH)/fil
BENCH_REPS ?= 3
BENCH_ARGS ?=

# CLI convenience defaults. Override these for a local firmware checkout/workload.
CLI_ARGS ?= --help
CONFIG ?= configs/mcus/stm32g474retx.json
ELF ?= tests/fixtures/elf/split_image.elf
RUN_CONFIG ?= tests/fixtures/config/hardware_compare_board.json
RUN_ARGS ?= --allow-breakpoint
NETWORK_CONFIG ?= configs/networks/sensor_network.json
NETWORK_ARGS ?= --duration 1s --quantum 1024
WATCH_ARGS ?= --refresh-ms 10 --live-filter can_tx --live-filter can_rx --control-stdin
DISASM_ADDR ?= 0x08000000
DISASM_COUNT ?= 8
COMPARE_CONFIG ?= tests/fixtures/config/hardware_compare_board.json
CONFIRM_STLINK ?= NO

.DEFAULT_GOAL := all
.PHONY: all configure build clean clean-all help fil cli gui app-help version \
        run run network watch inspect-config inspect-elf disasm-window \
        compare-stlink test check test-list test-debug test-sanitize \
        release debug sanitize benchmark docs firmware-tests fixtures \
        pgo-generate pgo-train pgo-merge pgo-use pgo-test pgo clean-pgo \
        format format-check

all: build

# clang-format uses the checked-in .clang-format at the repository root.
FIL_FORMAT_SOURCES = $(shell git ls-files '*.cpp' '*.hpp' '*.h' '*.c')

format:
	@command -v "$(CLANG_FORMAT)" >/dev/null 2>&1 || { \
		echo "clang-format is required; install it or set CLANG_FORMAT=..." >&2; exit 2; }
	"$(CLANG_FORMAT)" -i --style=file $(FIL_FORMAT_SOURCES)

format-check:
	@command -v "$(CLANG_FORMAT)" >/dev/null 2>&1 || { \
		echo "clang-format is required; install it or set CLANG_FORMAT=..." >&2; exit 2; }
	"$(CLANG_FORMAT)" --dry-run --Werror --style=file $(FIL_FORMAT_SOURCES)

# Re-running CMake costs about half a second even when nothing changed, which
# dominates a one-file rebuild. Fingerprint the requested configuration and
# configure only when the build tree is new or its options changed; CMake's own
# regenerated rules still pick up CMakeLists.txt edits during the build.
FIL_CONFIG_SIGNATURE := $(BUILD_TYPE)|$(TESTS)|$(DOCS)|$(GUI)|$(IPO)|$(NATIVE)|$(ASAN)|$(UBSAN)|$(PGO_GENERATE)|$(FIL_PGO_PROFILE)|$(GENERATOR)|$(CMAKE_ARGS)
FIL_CONFIG_STAMP = $(BUILD_PATH)/.fil-config-signature

configure:
	@mkdir -p "$(BUILD_PATH)"
	@printf '%s\n' '$(FIL_CONFIG_SIGNATURE)' > "$(FIL_CONFIG_STAMP).tmp"
	@if [ -f "$(BUILD_PATH)/CMakeCache.txt" ] && cmp -s "$(FIL_CONFIG_STAMP).tmp" "$(FIL_CONFIG_STAMP)"; then \
		rm -f "$(FIL_CONFIG_STAMP).tmp"; \
	else \
		$(CMAKE) -S "$(ROOT_DIR)" -B "$(BUILD_PATH)" $(GENERATOR_ARGS) \
			-DCMAKE_BUILD_TYPE="$(BUILD_TYPE)" \
			-DFIL_BUILD_TESTS="$(TESTS)" \
			-DFIL_BUILD_DOCS="$(DOCS)" \
			-DFIL_BUILD_GUI="$(GUI)" \
			-DFIL_ENABLE_IPO="$(IPO)" \
			-DFIL_ENABLE_NATIVE="$(NATIVE)" \
			-DFIL_ENABLE_ASAN="$(ASAN)" \
			-DFIL_ENABLE_UBSAN="$(UBSAN)" \
			-DFIL_PGO_GENERATE="$(PGO_GENERATE)" \
			-DFIL_PGO_PROFILE:FILEPATH="$(FIL_PGO_PROFILE)" \
			$(CMAKE_ARGS) && \
		mv "$(FIL_CONFIG_STAMP).tmp" "$(FIL_CONFIG_STAMP)"; \
	fi

build: configure
	$(CMAKE) --build "$(BUILD_PATH)" --parallel "$(JOBS)" --config "$(BUILD_TYPE)" $(BUILD_ARGS)

# Remove only a root-level build* directory configured by this project; refuse source/user data.
clean:
	@set -eu; \
	build_dir="$(BUILD_PATH)"; repo_dir="$(ROOT_DIR)"; \
	if [ -L "$$build_dir" ]; then \
		echo "Refusing to remove symlinked build directory: $$build_dir" >&2; exit 2; \
	fi; \
	if [ ! -e "$$build_dir" ]; then exit 0; fi; \
	parent="$$(dirname "$$build_dir")"; \
	parent_real="$$(CDPATH= cd "$$parent" && pwd -P)"; \
	build_name="$$(basename "$$build_dir")"; \
	build_real="$$parent_real/$$build_name"; \
	repo_real="$$(CDPATH= cd "$$repo_dir" && pwd -P)"; \
	if [ "$$parent_real" != "$$repo_real" ]; then \
		echo "Refusing to clean outside a root-level build directory: $$build_real" >&2; exit 2; \
	fi; \
	case "$$build_name" in build|build-*) ;; \
		*) echo "Refusing to clean a non-build directory: $$build_real" >&2; exit 2 ;; \
	esac; \
	if [ ! -f "$$build_real/CMakeCache.txt" ] || \
		! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$$repo_real" "$$build_real/CMakeCache.txt"; then \
		echo "Refusing to clean a directory not configured by this CMake project: $$build_real" >&2; exit 2; \
	fi; \
	$(CMAKE) -E rm -rf "$$build_real"

clean-all:
	$(MAKE) clean BUILD_DIR="$(BUILD_DIR)"
	$(MAKE) clean BUILD_DIR="$(RELEASE_BUILD_DIR)"
	$(MAKE) clean BUILD_DIR="$(DEBUG_BUILD_DIR)"
	$(MAKE) clean BUILD_DIR="$(SANITIZE_BUILD_DIR)"
	$(MAKE) clean BUILD_DIR="$(PGO_GENERATE_BUILD_DIR)"
	$(MAKE) clean BUILD_DIR="$(PGO_BUILD_DIR)"

# `make fil` builds the executable; `make cli CLI_ARGS='...'` runs arbitrary fil arguments.
fil: build

# Desktop client; excluded from the default build (see GUI above).
gui:
	$(MAKE) build GUI=ON

cli: build
	"$(FIL_PATH)" $(CLI_ARGS)

app-help: build
	"$(FIL_PATH)" --help

version: build
	"$(FIL_PATH)" --version

run: build
	"$(FIL_PATH)" run "$(RUN_CONFIG)" $(RUN_ARGS)

network: build
	"$(FIL_PATH)" run "$(NETWORK_CONFIG)" $(NETWORK_ARGS)

watch: build
	"$(FIL_PATH)" watch "$(NETWORK_CONFIG)" $(WATCH_ARGS)

inspect-config: build
	"$(FIL_PATH)" inspect-config "$(CONFIG)"

inspect-elf: build
	"$(FIL_PATH)" inspect-elf "$(ELF)"

disasm-window: build
	"$(FIL_PATH)" disasm-window "$(ELF)" --addr "$(DISASM_ADDR)" --count "$(DISASM_COUNT)"

# This target controls/resets a connected STM32; flashing is never enabled implicitly.
compare-stlink:
	@test "$(CONFIRM_STLINK)" = YES || { \
		echo "This controls/resets a physical STM32. Rerun with CONFIRM_STLINK=YES after checking the target." >&2; exit 2; }
	$(MAKE) build
	"$(FIL_PATH)" compare-stlink "$(COMPARE_CONFIG)" $(COMPARE_ARGS)

test: build
	$(CTEST) --test-dir "$(BUILD_PATH)" --parallel "$(CTEST_JOBS)" --output-on-failure -C "$(BUILD_TYPE)" $(CTEST_ARGS)

check: test

test-list: configure
	$(CTEST) --test-dir "$(BUILD_PATH)" -C "$(BUILD_TYPE)" -N

release:
	$(MAKE) BUILD_DIR="$(RELEASE_BUILD_DIR)" BUILD_TYPE=Release IPO=ON build

debug:
	$(MAKE) BUILD_DIR="$(DEBUG_BUILD_DIR)" BUILD_TYPE=Debug IPO=OFF ASAN=OFF UBSAN=OFF build

test-debug:
	$(MAKE) BUILD_DIR="$(DEBUG_BUILD_DIR)" BUILD_TYPE=Debug IPO=OFF ASAN=OFF UBSAN=OFF test

sanitize:
	$(MAKE) BUILD_DIR="$(SANITIZE_BUILD_DIR)" BUILD_TYPE=Debug IPO=OFF ASAN=ON UBSAN=ON build

test-sanitize:
	$(MAKE) BUILD_DIR="$(SANITIZE_BUILD_DIR)" BUILD_TYPE=Debug IPO=OFF ASAN=ON UBSAN=ON test

benchmark: build
	"$(ROOT_DIR)/tools/bench_real_timing.sh" "$(FIL_PATH)" --reps "$(BENCH_REPS)" $(BENCH_ARGS)

docs: configure
	$(CMAKE) --build "$(BUILD_PATH)" --target docs --config "$(BUILD_TYPE)"

firmware-tests: configure
	@command -v arm-none-eabi-gcc >/dev/null 2>&1 || { \
		echo "arm-none-eabi-gcc is required to regenerate committed firmware fixtures." >&2; exit 2; }
	$(CMAKE) --build "$(BUILD_PATH)" --target firmware_tests --parallel "$(JOBS)" --config "$(BUILD_TYPE)"

fixtures: firmware-tests

# PGO is Clang-only. Start fresh with `make clean-pgo`, then train a representative workload.
# The instrumented test suite is built too so training covers cold fil_core paths
# a single CLI workload never reaches; without those counters the profiled build
# reports -Wprofile-instr-unprofiled for every uncovered translation unit.
pgo-generate:
	@CXX="$(PGO_CXX)" $(MAKE) BUILD_DIR="$(PGO_GENERATE_BUILD_DIR)" BUILD_TYPE=Release \
		IPO=OFF TESTS=ON DOCS=OFF ASAN=OFF UBSAN=OFF PGO_GENERATE=ON FIL_PGO_PROFILE= build

pgo-train:
	@test -n "$(strip $(PGO_TRAIN_ARGS))" || { \
		echo "Set PGO_TRAIN_ARGS to representative fil arguments (for example: run ...)." >&2; exit 2; }
	$(MAKE) pgo-generate
	@mkdir -p "$(PGO_GENERATE_PATH)"
	LLVM_PROFILE_FILE="$(call root_path,$(PGO_PROFILE_PATTERN))" \
		"$(PGO_GENERATE_PATH)/fil" $(PGO_TRAIN_ARGS)
	@test -x "$(PGO_GENERATE_PATH)/tests/fil_tests" || { \
		echo "Missing instrumented test binary; rerun make pgo-generate with TESTS=ON." >&2; exit 2; }
	LLVM_PROFILE_FILE="$(call root_path,$(PGO_PROFILE_PATTERN))" \
		"$(PGO_GENERATE_PATH)/tests/fil_tests" --gtest_brief=1

pgo-merge:
	@set -eu; \
	compiler_major="$$( $(PGO_CXX) --version 2>/dev/null | grep -Eo '[0-9]+[.][0-9]+' | head -1 | cut -d . -f 1 )"; \
	profdata_major="$$( $(LLVM_PROFDATA) --version 2>/dev/null | grep -Eo '[0-9]+[.][0-9]+' | head -1 | cut -d . -f 1 )"; \
	if [ -n "$$compiler_major" ] && [ -n "$$profdata_major" ] && [ "$$compiler_major" != "$$profdata_major" ]; then \
		echo "PGO compiler LLVM $$compiler_major does not match llvm-profdata $$profdata_major; set PGO_CXX and LLVM_PROFDATA from the same LLVM release." >&2; exit 2; \
	fi; \
	set -- "$(PGO_GENERATE_PATH)"/fil-*.profraw; \
	if [ ! -f "$$1" ]; then \
		echo "No PGO .profraw files found in $(PGO_GENERATE_PATH); run make pgo-train first." >&2; exit 2; \
	fi; \
	mkdir -p "$(dir $(PGO_PROFILE_PATH))"; \
	$(LLVM_PROFDATA) merge -sparse "$$@" -o "$(PGO_PROFILE_PATH)"

pgo-use: pgo-merge
	$(MAKE) clean BUILD_DIR="$(PGO_BUILD_DIR)"
	@CXX="$(PGO_CXX)" $(MAKE) BUILD_DIR="$(PGO_BUILD_DIR)" BUILD_TYPE=Release \
		IPO=ON TESTS=ON PGO_GENERATE=OFF FIL_PGO_PROFILE="$(PGO_PROFILE_PATH)" build

pgo-test: pgo-use
	$(CTEST) --test-dir "$(PGO_PATH)" --parallel "$(CTEST_JOBS)" --output-on-failure -C Release $(CTEST_ARGS)

# Run a complete PGO cycle; validate the workload before removing prior PGO outputs.
pgo:
	@test -n "$(strip $(PGO_TRAIN_ARGS))" || { \
		echo "Set PGO_TRAIN_ARGS to representative fil arguments (for example: run ...)." >&2; exit 2; }
	$(MAKE) clean-pgo
	$(MAKE) pgo-train
	$(MAKE) pgo-test

clean-pgo:
	$(MAKE) clean BUILD_DIR="$(PGO_GENERATE_BUILD_DIR)"
	$(MAKE) clean BUILD_DIR="$(PGO_BUILD_DIR)"

help:
	@printf '%s\n' \
	  'Build:          make [all] | configure | build | release | debug | sanitize' \
	  '                make = fast Release dev build (no IPO); release = Release + IPO' \
	  '                make gui = desktop client (opt-in, needs raylib 5.5)' \
	  'Tests:          make test | test-list' \
	  '                make test-debug | test-sanitize' \
	  'App:            make cli CLI_ARGS="--help" | app-help | version' \
	  'Commands:       make run [RUN_CONFIG=...] [RUN_ARGS="..."]' \
	  '                make network [NETWORK_CONFIG=...] [NETWORK_ARGS="..."]' \
	  '                make watch [NETWORK_CONFIG=...] [WATCH_ARGS="..."]' \
	  '                make inspect-config [CONFIG=...] | inspect-elf [ELF=...]' \
	  '                make disasm-window [ELF=...] [DISASM_ADDR=...] [DISASM_COUNT=...]' \
	  '                make compare-stlink CONFIRM_STLINK=YES [COMPARE_CONFIG=...] [COMPARE_ARGS="..."]' \
	  '                make docs | firmware-tests (rewrites fixture ELFs) | benchmark [BENCH_REPS=3]' \
	  'PGO:            make pgo (full cycle; default: bundled sensor network)' \
	  '                Override workload with PGO_TRAIN_ARGS="run ..."' \
	  '                Stages: pgo-generate | pgo-train | pgo-merge | pgo-use | pgo-test' \
	  '                Set PGO_CXX/LLVM_PROFDATA to matching LLVM versions' \
	  'Cleanup:        make clean [BUILD_DIR=...] | clean-pgo | clean-all' \
	  'Formatting:     make format | format-check (uses .clang-format)' \
	  'CPU tuning:     NATIVE=ON (default); NATIVE=OFF for portable binaries' \
	  'Options:        BUILD_DIR=build GENERATOR=Ninja JOBS=8 CTEST_JOBS=8 BUILD_TYPE=Release'
