# Pinned toolchain for every gate. The named volume keeps container builds out of the host build/:
#   docker build -t omni-fw . && docker run --rm -v "$PWD":/src -v omni-build:/src/build omni-fw
FROM ubuntu:24.04
ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      cmake ninja-build g++ git ca-certificates python3 file \
      clang-18 llvm-18 clang-tidy-18 libclang-rt-18-dev cppcheck \
      gcc-arm-none-eabi libstdc++-arm-none-eabi-newlib g++-aarch64-linux-gnu \
 && rm -rf /var/lib/apt/lists/*
ENV OMNI_LLVM_BIN=/usr/lib/llvm-18/bin
WORKDIR /src
CMD ["tools/run_all_gates.sh"]
