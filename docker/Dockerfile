# bladeRF2_sweep_ext development / runtime image (host tools, Python bindings, GHDL).
# Self-contained: only public Ubuntu packages, so users can rebuild it from the release.
#   docker build -t bladerf2_sweep_ext:dev -f docker/Dockerfile docker/
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates build-essential cmake git pkg-config \
        libusb-1.0-0-dev libedit-dev libcurl4-openssl-dev \
        python3 python3-numpy python3-cffi usbutils \
        ghdl \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
