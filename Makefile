# Clean-Slate Haylou S40 (JL7083F6 / br50) Firmware Top-Level Makefile
#
# Targets:
#   make test       - Mode A: Native host CMake + Ninja + CTest (ASan + UBSan + Python)
#   make stream     - Regenerate & verify clean 24-bit assets/stream.bin
#   make toolchain  - Bootstrap JieLi pi32v2 toolchain into ../.agent-tmp/toolchain/
#   make fw         - Mode B: Target JL7083F6 (br50 / pi32v2 r3 +fprev1 LTO) ELF + .ufw + .s40ota
#   make clean      - Remove build-host/ and build-br50/

SHELL := /bin/bash
FW_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
WS_DIR := $(abspath $(FW_DIR)/..)
SDK_DIR ?= $(abspath $(WS_DIR)/../../git-repos/jieli-gitlab/ai_test/jl708n/SDK)
BR28_SDK_DIR ?= $(abspath $(WS_DIR)/../../git-repos/jieli-gitlab/JL-Studio/jl701n_le_audio_2.0.0/SDK)
TOOLCHAIN_CACHE ?= $(WS_DIR)/.agent-tmp/toolchain/jieli
DOCKER_IMAGE ?= s40-pi32v2-builder:latest

HOST_BUILD_DIR ?= build-host
BR50_BUILD_DIR ?= build-br50
BR28_BUILD_DIR ?= build-br28
Q32S_WORK_DIR ?= $(WS_DIR)/.agent-tmp/p11_q32s_build
LDAC_BENCH ?= ON
AUDIO_TRACE ?= OFF

.PHONY: all test check stream toolchain q32s-wom fw fw-br28 pack clean

all: test

test check:
	cmake -S "$(FW_DIR)" -B "$(FW_DIR)/$(HOST_BUILD_DIR)" -GNinja
	cmake --build "$(FW_DIR)/$(HOST_BUILD_DIR)"
	ctest --test-dir "$(FW_DIR)/$(HOST_BUILD_DIR)" --output-on-failure --parallel 4

stream:
	python3 "$(FW_DIR)/tools/compile_stream_bin.py" --verify

toolchain:
	bash "$(FW_DIR)/tools/setup_toolchain.sh"

q32s-wom:
	docker run --rm --platform linux/amd64 \
		-v "$(TOOLCHAIN_CACHE):/opt/jieli:ro" \
		-v "$(Q32S_WORK_DIR):/work" \
		"$(DOCKER_IMAGE)" \
		bash /work/build_q32s.sh

fw:
	@bash "$(FW_DIR)/tools/setup_toolchain.sh" --check >/dev/null || bash "$(FW_DIR)/tools/setup_toolchain.sh"
	@if [ "$$(uname -s)" = "Linux" ] && [ "$$(uname -m)" = "x86_64" ]; then \
		ulimit -n 65536 2>/dev/null || true; \
		cmake -S "$(FW_DIR)" -B "$(FW_DIR)/$(BR50_BUILD_DIR)" -GNinja \
			-DS40_TARGET_BR50=ON \
			-DS40_LDAC_BENCH="$(LDAC_BENCH)" \
			-DS40_AUDIO_TRACE="$(AUDIO_TRACE)" \
			-DCMAKE_TOOLCHAIN_FILE="$(FW_DIR)/cmake/pi32v2-toolchain.cmake" \
			-DJIELI_SDK_ROOT="$(SDK_DIR)" && \
		cmake --build "$(FW_DIR)/$(BR50_BUILD_DIR)"; \
	else \
		docker run --rm --platform linux/amd64 \
			--ulimit nofile=65536:65536 \
			-v "$(TOOLCHAIN_CACHE):/opt/jieli:ro" \
			-v "$(SDK_DIR):/sdk:ro" \
			-v "$(WS_DIR)/firmware:/ws/firmware:ro" \
			-v "$(WS_DIR)/tools:/ws/tools:ro" \
			-v "$(FW_DIR):/ws/s40-firmware" \
			-w /ws/s40-firmware \
			"$(DOCKER_IMAGE)" \
			bash -c "cmake -S . -B $(BR50_BUILD_DIR) -GNinja \
				-DS40_TARGET_BR50=ON \
				-DS40_LDAC_BENCH=$(LDAC_BENCH) \
				-DS40_AUDIO_TRACE=$(AUDIO_TRACE) \
				-DCMAKE_TOOLCHAIN_FILE=cmake/pi32v2-toolchain.cmake \
				-DJIELI_SDK_ROOT=/sdk && \
				cmake --build $(BR50_BUILD_DIR)"; \
	fi

fw-br28:
	@bash "$(FW_DIR)/tools/setup_toolchain.sh" --check >/dev/null || bash "$(FW_DIR)/tools/setup_toolchain.sh"
	@docker run --rm --platform linux/amd64 \
		--ulimit nofile=65536:65536 \
		-v "$(TOOLCHAIN_CACHE):/opt/jieli:ro" \
		-v "$(BR28_SDK_DIR):/sdk-br28:ro" \
		-v "$(FW_DIR):/ws/s40-firmware" \
		-w /ws/s40-firmware \
		"$(DOCKER_IMAGE)" \
		bash -c "cmake -S . -B $(BR28_BUILD_DIR) -GNinja \
			-DS40_TARGET_BR28=ON \
			-DCMAKE_TOOLCHAIN_FILE=cmake/pi32v2-toolchain.cmake \
			-DJIELI_BR28_SDK_ROOT=/sdk-br28 && \
			cmake --build $(BR28_BUILD_DIR)"

pack:
	python3 "$(FW_DIR)/tools/pack_s40_fw.py" --output-dir "$(FW_DIR)/$(BR50_BUILD_DIR)"

clean:
	rm -rf "$(FW_DIR)/$(HOST_BUILD_DIR)" "$(FW_DIR)/$(BR50_BUILD_DIR)" "$(FW_DIR)/build-fw"
