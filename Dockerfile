# Multi-stage Dockerfile for a turnkey VioARM (CLI + C ABI shared library) image.
FROM rust:1.85-bookworm AS builder

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential gcc-arm-none-eabi python3 pkg-config \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src/VioARM
COPY . .

RUN cargo build --release --locked -p vioarm-cli -p vioarm-cosim

FROM debian:bookworm-slim AS runtime

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates gcc-arm-none-eabi python3 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=builder /src/VioARM/target/release/vioarm-cli /usr/local/bin/vioarm-cli
COPY --from=builder /src/VioARM/target/release/libvioarm_cosim.so /usr/local/lib/libvioarm_cosim.so
COPY --from=builder /src/VioARM/vioarm-cosim/include/vioarm_cosim.h /usr/local/include/vioarm_cosim.h
RUN ln -sf /usr/local/lib/libvioarm_cosim.so /usr/local/lib/libvioarm_cosim.so.1 && ldconfig

ENTRYPOINT ["vioarm-cli"]
CMD ["docs"]
