# Phon S40 (JL7083F6 / br50 & JL701N / br28) Firmware Top-Level Makefile
#
# Targets:
#   make test       - Mode A: Native host CMake + Ninja + CTest (ASan + UBSan + Python)
#   make stream     - Regenerate & verify clean 24-bit boards/$(PHON_BOARD)/assets/stream.bin
#   make toolchain  - Bootstrap JieLi pi32v2 toolchain into ../.agent-tmp/toolchain/
#   make fw         - Mode B: Target JL7083F6 (br50 / pi32v2 r3 +fprev1 LTO) ELF + .ufw + .phonota
#   make fw-br28    - Target JL701N (br28 / pi32v2 r3 +fprev1) skeleton ELF
#   make clean      - Remove build-host/, build-br50/, and build-br28/

SHELL := /bin/bash
FW_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
WS_DIR := $(abspath $(FW_DIR)/..)
JIELI_BR50_SDK_DIR ?= $(abspath $(WS_DIR)/../../git-repos/jieli-gitlab/ai_test/jl708n/SDK)
JIELI_BR28_SDK_DIR ?= $(abspath $(WS_DIR)/../../git-repos/jieli-gitlab/JL-Studio/jl701n_le_audio_2.0.0/SDK)
PHON_TOOLCHAIN_DIR ?= $(firstword $(wildcard /opt/jieli/pi32v2 $(WS_DIR)/_archive/toolchain/jieli/pi32v2 $(WS_DIR)/.agent-tmp/toolchain/jieli/pi32v2))
PHON_BASE_UFW ?= $(firstword $(wildcard $(WS_DIR)/_archive/firmware/S40/v1.0.3.0/update_s40_1030.ufw))
PHON_OTA_KEY_FILE ?= $(firstword $(wildcard $(WS_DIR)/_archive/ota-keys/ota-test.key))
DOCKER_IMAGE ?= phon-pi32v2-builder:latest

HOST_BUILD_DIR ?= build-host
HOST_DOOM_BUILD_DIR ?= build-host-doom
BR50_BUILD_DIR ?= build-br50
BR50_DOOM_BUILD_DIR ?= build-br50-doom
BR28_BUILD_DIR ?= build-br28
Q32S_WORK_DIR ?= $(WS_DIR)/.agent-tmp/p11_q32s_build
PHON_BOARD ?= phon_s40
PHON_APP ?= headset
ifeq ($(origin PHON_BOARD),file)
BR28_BOARD ?= generic_br28
else
BR28_BOARD ?= $(PHON_BOARD)
endif
LDAC_BENCH ?= ON
AUDIO_TRACE ?= OFF

.PHONY: all test test-doom check stream toolchain q32s-wom fw fw-doom fw-br28 pack clean

all: test

test check:
	cmake -S "$(FW_DIR)" -B "$(FW_DIR)/$(HOST_BUILD_DIR)" -GNinja -DPHON_BOARD="$(PHON_BOARD)"
	cmake --build "$(FW_DIR)/$(HOST_BUILD_DIR)"
	ctest --test-dir "$(FW_DIR)/$(HOST_BUILD_DIR)" --output-on-failure --parallel 4

test-doom:
	cmake -S "$(FW_DIR)" -B "$(FW_DIR)/$(HOST_DOOM_BUILD_DIR)" -GNinja -DPHON_BOARD="$(PHON_BOARD)" -DPHON_APP=doom
	cmake --build "$(FW_DIR)/$(HOST_DOOM_BUILD_DIR)"
	ctest --test-dir "$(FW_DIR)/$(HOST_DOOM_BUILD_DIR)" --output-on-failure -V

stream:
	python3 "$(FW_DIR)/tools/compile_stream_bin.py" --board "$(PHON_BOARD)" --verify

toolchain:
	bash "$(FW_DIR)/tools/setup_toolchain.sh"

q32s-wom:
	@TC_DIR="$(PHON_TOOLCHAIN_DIR)"; \
	if [ -z "$$TC_DIR" ] && [ -x "$(WS_DIR)/.agent-tmp/toolchain/jieli/pi32v2/bin/clang" ]; then \
		TC_DIR="$(WS_DIR)/.agent-tmp/toolchain/jieli/pi32v2"; \
	fi; \
	if [ -d "$$TC_DIR/../common" ]; then \
		TC_MOUNT="$$(cd "$$TC_DIR/.." && pwd):/opt/jieli:ro"; \
	else \
		TC_MOUNT="$$TC_DIR:/opt/jieli/pi32v2:ro"; \
	fi; \
	docker run --rm --platform linux/amd64 \
		-v "$$TC_MOUNT" \
		-v "$(Q32S_WORK_DIR):/work" \
		"$(DOCKER_IMAGE)" \
		bash /work/build_q32s.sh

fw:
	@bash "$(FW_DIR)/tools/setup_toolchain.sh" --check >/dev/null || bash "$(FW_DIR)/tools/setup_toolchain.sh"
	@TC_DIR="$(PHON_TOOLCHAIN_DIR)"; \
	if [ -z "$$TC_DIR" ] && [ -x "$(WS_DIR)/.agent-tmp/toolchain/jieli/pi32v2/bin/clang" ]; then \
		TC_DIR="$(WS_DIR)/.agent-tmp/toolchain/jieli/pi32v2"; \
	fi; \
	if [ "$$(uname -s)" = "Linux" ] && [ "$$(uname -m)" = "x86_64" ]; then \
		ulimit -n 65536 2>/dev/null || true; \
		PHON_TOOLCHAIN_DIR="$$TC_DIR" \
		PHON_BASE_UFW="$(PHON_BASE_UFW)" \
		PHON_OTA_KEY_FILE="$(PHON_OTA_KEY_FILE)" \
		JIELI_BR50_SDK_DIR="$(JIELI_BR50_SDK_DIR)" \
		cmake -S "$(FW_DIR)" -B "$(FW_DIR)/$(BR50_BUILD_DIR)" -GNinja \
			-DPHON_BOARD="$(PHON_BOARD)" \
			-DPHON_APP="$(PHON_APP)" \
			-DPHON_TARGET_BR50=ON \
			-DPHON_LDAC_BENCH="$(LDAC_BENCH)" \
			-DPHON_AUDIO_TRACE="$(AUDIO_TRACE)" \
			-DCMAKE_TOOLCHAIN_FILE="$(FW_DIR)/cmake/pi32v2-toolchain.cmake" \
			-DJIELI_BR50_SDK_DIR="$(JIELI_BR50_SDK_DIR)" && \
		cmake --build "$(FW_DIR)/$(BR50_BUILD_DIR)"; \
	else \
		DOCKER_EXTRA_ARGS=(); \
		if [ -d "$$TC_DIR/../common" ]; then \
			DOCKER_EXTRA_ARGS+=(-v "$$(cd "$$TC_DIR/.." && pwd):/opt/jieli:ro"); \
		else \
			DOCKER_EXTRA_ARGS+=(-v "$$TC_DIR:/opt/jieli/pi32v2:ro"); \
		fi; \
		if [ -n "$(PHON_BASE_UFW)" ] && [ -f "$(PHON_BASE_UFW)" ]; then \
			DOCKER_EXTRA_ARGS+=(-v "$(PHON_BASE_UFW):/ws/base.ufw:ro" -e PHON_BASE_UFW=/ws/base.ufw); \
		fi; \
		if [ -n "$(PHON_OTA_KEY_FILE)" ] && [ -f "$(PHON_OTA_KEY_FILE)" ]; then \
			DOCKER_EXTRA_ARGS+=(-v "$(PHON_OTA_KEY_FILE):/ws/ota.key:ro" -e PHON_OTA_KEY_FILE=/ws/ota.key); \
		fi; \
		HOST_GIT_EXACT="$$(git -C "$(FW_DIR)" describe --tags --exact-match 2>/dev/null || true)"; \
		HOST_GIT_NEAREST="$$(git -C "$(FW_DIR)" describe --tags --abbrev=0 2>/dev/null || true)"; \
		HOST_GIT_SHA="$$(git -C "$(FW_DIR)" rev-parse --short=7 HEAD 2>/dev/null || true)"; \
		HOST_GIT_DIRTY="$$(test -n "$$(git -C "$(FW_DIR)" status --porcelain 2>/dev/null)" && echo 1 || echo 0)"; \
		DOCKER_EXTRA_ARGS+=(-e "PHON_GIT_EXACT_TAG=$$HOST_GIT_EXACT" -e "PHON_GIT_NEAREST_TAG=$$HOST_GIT_NEAREST" -e "PHON_GIT_SHA=$$HOST_GIT_SHA" -e "PHON_GIT_DIRTY=$$HOST_GIT_DIRTY"); \
		if [ -n "$$PHON_FW_VERSION" ]; then \
			DOCKER_EXTRA_ARGS+=(-e "PHON_FW_VERSION=$$PHON_FW_VERSION"); \
		fi; \
		docker run --rm --platform linux/amd64 \
			--ulimit nofile=65536:65536 \
			-v "$(JIELI_BR50_SDK_DIR):/sdk:ro" \
			"$${DOCKER_EXTRA_ARGS[@]}" \
			-v "$(FW_DIR):/ws/phon-fw" \
			-w /ws/phon-fw \
			"$(DOCKER_IMAGE)" \
			bash -c "cmake -S . -B $(BR50_BUILD_DIR) -GNinja \
				-DPHON_BOARD=$(PHON_BOARD) \
				-DPHON_APP=$(PHON_APP) \
				-DPHON_TARGET_BR50=ON \
				-DPHON_LDAC_BENCH=$(LDAC_BENCH) \
				-DPHON_AUDIO_TRACE=$(AUDIO_TRACE) \
				-DCMAKE_TOOLCHAIN_FILE=cmake/pi32v2-toolchain.cmake \
				-DJIELI_BR50_SDK_DIR=/sdk && \
				cmake --build $(BR50_BUILD_DIR)"; \
	fi
	@python3 "$(FW_DIR)/tools/verify_phon_ufw.py" --board "$(PHON_BOARD)" "$(FW_DIR)/$(BR50_BUILD_DIR)/$(PHON_BOARD).ufw"

fw-doom:
	@$(MAKE) -C "$(FW_DIR)" fw PHON_APP=doom BR50_BUILD_DIR="$(BR50_DOOM_BUILD_DIR)" LDAC_BENCH=OFF AUDIO_TRACE=OFF

fw-br28:
	@bash "$(FW_DIR)/tools/setup_toolchain.sh" --check >/dev/null || bash "$(FW_DIR)/tools/setup_toolchain.sh"
	@TC_DIR="$(PHON_TOOLCHAIN_DIR)"; \
	if [ -z "$$TC_DIR" ] && [ -x "$(WS_DIR)/.agent-tmp/toolchain/jieli/pi32v2/bin/clang" ]; then \
		TC_DIR="$(WS_DIR)/.agent-tmp/toolchain/jieli/pi32v2"; \
	fi; \
	if [ "$$(uname -s)" = "Linux" ] && [ "$$(uname -m)" = "x86_64" ]; then \
		ulimit -n 65536 2>/dev/null || true; \
		PHON_TOOLCHAIN_DIR="$$TC_DIR" \
		JIELI_BR28_SDK_DIR="$(JIELI_BR28_SDK_DIR)" \
		cmake -S "$(FW_DIR)" -B "$(FW_DIR)/$(BR28_BUILD_DIR)" -GNinja \
			-DPHON_BOARD="$(BR28_BOARD)" \
			-DPHON_TARGET_BR28=ON \
			-DCMAKE_TOOLCHAIN_FILE="$(FW_DIR)/cmake/pi32v2-toolchain.cmake" \
			-DJIELI_BR28_SDK_DIR="$(JIELI_BR28_SDK_DIR)" && \
		cmake --build "$(FW_DIR)/$(BR28_BUILD_DIR)"; \
	else \
		DOCKER_BR28_ARGS=(); \
		if [ -d "$$TC_DIR/../common" ]; then \
			DOCKER_BR28_ARGS+=(-v "$$(cd "$$TC_DIR/.." && pwd):/opt/jieli:ro"); \
		else \
			DOCKER_BR28_ARGS+=(-v "$$TC_DIR:/opt/jieli/pi32v2:ro"); \
		fi; \
		if [ -d "$(JIELI_BR28_SDK_DIR)" ]; then \
			DOCKER_BR28_ARGS+=(-v "$(JIELI_BR28_SDK_DIR):/sdk-br28:ro"); \
		fi; \
		docker run --rm --platform linux/amd64 \
			--ulimit nofile=65536:65536 \
			"$${DOCKER_BR28_ARGS[@]}" \
			-v "$(FW_DIR):/ws/phon-fw" \
			-w /ws/phon-fw \
			"$(DOCKER_IMAGE)" \
			bash -c "cmake -S . -B $(BR28_BUILD_DIR) -GNinja \
				-DPHON_BOARD=$(BR28_BOARD) \
				-DPHON_TARGET_BR28=ON \
				-DCMAKE_TOOLCHAIN_FILE=cmake/pi32v2-toolchain.cmake \
				-DJIELI_BR28_SDK_DIR=/sdk-br28 && \
				cmake --build $(BR28_BUILD_DIR)"; \
	fi

pack:
	python3 "$(FW_DIR)/tools/pack_phon_fw.py" --board "$(PHON_BOARD)" --output-dir "$(FW_DIR)/$(BR50_BUILD_DIR)"

clean:
	rm -rf "$(FW_DIR)/$(HOST_BUILD_DIR)" "$(FW_DIR)/$(BR50_BUILD_DIR)" "$(FW_DIR)/$(BR28_BUILD_DIR)" "$(FW_DIR)/build-fw"
