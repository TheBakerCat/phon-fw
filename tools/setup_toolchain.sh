#!/usr/bin/env bash
# Bootstrap & verify JieLi pi32v2 (JL7083F6 / br50) cross-toolchain in ../.agent-tmp/toolchain/
# and optional OrbStack/Docker linux/amd64 builder image on macOS.
#
# Zero-PII & Strictly Read-Only External Repos (D-009):
# All downloads and extracted binaries live exclusively under ../.agent-tmp/toolchain/.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd "${FW_ROOT}/.." && pwd)"
TOOLCHAIN_ROOT="${PI32V2_CACHE_DIR:-${WS_ROOT}/.agent-tmp/toolchain}"
JIELI_DIR="${TOOLCHAIN_ROOT}/jieli"
PI32V2_DIR="${PHON_TOOLCHAIN_DIR:-${JIELI_DIR}/pi32v2}"
ARCHIVE_PATH="${TOOLCHAIN_ROOT}/jieli-linux-toolchains.tar.xz"
TOOLCHAIN_URL="https://pkgman.jieliapp.com/s/linux-toolchain"
DOCKER_IMAGE="${PHON_BUILDER_IMAGE:-${S40_BUILDER_IMAGE:-phon-pi32v2-builder:latest}}"

check_only=0
skip_docker=0
for arg in "$@"; do
    case "${arg}" in
        --check) check_only=1 ;;
        --no-docker) skip_docker=1 ;;
        -h|--help)
            echo "Usage: $0 [--check] [--no-docker]"
            exit 0
            ;;
    esac
done

verify_extracted_files() {
    [[ -x "${PI32V2_DIR}/bin/clang" ]] &&
    [[ -x "${PI32V2_DIR}/bin/lto-wrapper" ]] &&
    [[ -x "${PI32V2_DIR}/bin/objcopy" ]] &&
    [[ -x "${PI32V2_DIR}/bin/objdump" ]] &&
    [[ -f "${PI32V2_DIR}/lib/r3-large/libc.a" ]] &&
    [[ -f "${PI32V2_DIR}/lib/r3-large/libcompiler-rt.a" ]]
}

if [[ "${check_only}" -eq 1 ]]; then
    if [[ -n "${PHON_TOOLCHAIN_DIR:-}" && -x "${PHON_TOOLCHAIN_DIR}/bin/clang" ]]; then
        echo "OK: pi32v2 toolchain found at PHON_TOOLCHAIN_DIR"
        exit 0
    elif [[ -x "/opt/jieli/pi32v2/bin/clang" ]]; then
        echo "OK: Native Linux pi32v2 toolchain found at /opt/jieli/pi32v2"
        exit 0
    elif [[ -x "${WS_ROOT}/_archive/toolchain/jieli/pi32v2/bin/clang" ]]; then
        echo "OK: Cached pi32v2 toolchain verified in _archive/toolchain/jieli/pi32v2"
        exit 0
    elif verify_extracted_files; then
        echo "OK: Cached pi32v2 toolchain verified in .agent-tmp/toolchain/jieli/pi32v2"
        exit 0
    else
        echo "MISSING: pi32v2 toolchain not yet extracted in .agent-tmp/toolchain/jieli/pi32v2" >&2
        exit 1
    fi
fi

if [[ -z "${PHON_TOOLCHAIN_DIR:-}" && -x "${WS_ROOT}/_archive/toolchain/jieli/pi32v2/bin/clang" ]]; then
    PI32V2_DIR="${WS_ROOT}/_archive/toolchain/jieli/pi32v2"
fi

mkdir -p "${JIELI_DIR}"

if ! verify_extracted_files; then
    if [[ ! -s "${ARCHIVE_PATH}" ]]; then
        echo "[setup_toolchain] Downloading JieLi Linux toolchain v2.5.3..."
        curl -fL "${TOOLCHAIN_URL}" -o "${ARCHIVE_PATH}"
    fi
    echo "[setup_toolchain] Extracting toolchain into .agent-tmp/toolchain/jieli..."
    tar -xJf "${ARCHIVE_PATH}" -C "${JIELI_DIR}" --strip-components=1
fi

if ! verify_extracted_files; then
    echo "ERROR: Extracted archive missing expected pi32v2 binaries." >&2
    exit 1
fi

echo "[setup_toolchain] Verified pi32v2 binaries (clang, lto-wrapper, objcopy, objdump, r3-large)."

# On macOS, prepare a minimal linux/amd64 container image if Docker/OrbStack is available
if [[ "$(uname -s)" == "Darwin" && "${skip_docker}" -eq 0 ]]; then
    if command -v docker >/dev/null 2>&1; then
        if ! docker image inspect "${DOCKER_IMAGE}" >/dev/null 2>&1; then
            echo "[setup_toolchain] Building lightweight linux/amd64 builder image (${DOCKER_IMAGE})..."
            docker build --platform linux/amd64 -t "${DOCKER_IMAGE}" - <<'EOF'
FROM --platform=linux/amd64 ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates cmake ninja-build make python3 libstdc++6 && \
    rm -rf /var/lib/apt/lists/*
WORKDIR /work
EOF
        fi
        echo "[setup_toolchain] Container image ${DOCKER_IMAGE} ready."
    else
        echo "[setup_toolchain] Note: docker not found on PATH; Linux x86_64 container execution unavailable."
    fi
fi

echo "[setup_toolchain] Ready."
