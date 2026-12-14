FROM debian:bookworm-slim AS builder

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    clang \
    libclang-rt-14-dev \
    cmake \
    ninja-build \
    python3 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
COPY . .

ENV CC=clang
ENV CXX=clang++
ENV ASAN_OPTIONS=detect_leaks=0

RUN cmake -S . -B /build -GNinja \
    && cmake --build /build --parallel \
    && ctest --test-dir /build --output-on-failure --parallel 4 \
    && python3 -m py_compile tools/*.py tests/*.py

FROM debian:bookworm-slim

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/phon-fw
COPY --from=builder /src/tools ./tools
COPY --from=builder /src/assets ./assets
COPY --from=builder /build/tests ./tests
