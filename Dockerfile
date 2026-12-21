ARG BASE=debian:bookworm-slim@sha256:8fc23199a66929a35c183c2592c022cd5a99f07fd512fc0e1b9cee4b7329fe2c
FROM ${BASE} AS build
RUN apt-get update && apt-get install -y --no-install-recommends g++ \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /build
COPY include/igo_local_planner/core.h include/igo_local_planner/
COPY src/core.cpp test/scenarios.cpp ./
RUN g++ -std=c++14 -O2 -s -Iinclude core.cpp scenarios.cpp -o igo-scenarios

FROM ${BASE}
LABEL org.opencontainers.image.title="IGO Scenarios" \
      org.opencontainers.image.source="https://github.com/Doribelove/IGO_planner" \
      org.opencontainers.image.licenses="BSD-3-Clause" \
      org.opencontainers.image.description="CPU simulations for the IGO Ackermann planner with JSON Lines results and CSV trajectories."
COPY --from=build /build/igo-scenarios /usr/local/bin/igo-scenarios
COPY LICENSE /usr/share/doc/igo-scenarios/copyright
USER 65532:65532
ENTRYPOINT ["/usr/local/bin/igo-scenarios"]
