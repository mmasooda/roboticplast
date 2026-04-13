# LLM service — Gemma-4 E2B-it served by llama.cpp on Jetson aarch64 with CUDA.
# For development we run llama.cpp directly on the host; this Dockerfile packages
# it for reproducible deployment.

FROM nvcr.io/nvidia/l4t-jetpack:r36.4.0 AS builder

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git libcurl4-openssl-dev ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /build
RUN git clone --depth 1 https://github.com/ggml-org/llama.cpp.git
WORKDIR /build/llama.cpp
RUN cmake -B build \
      -DGGML_CUDA=ON \
      -DCMAKE_BUILD_TYPE=Release \
      -DLLAMA_CURL=ON \
      -DCMAKE_CUDA_ARCHITECTURES=87 \
      -DGGML_NATIVE=OFF \
 && cmake --build build -j4 --target llama-server llama-cli

FROM nvcr.io/nvidia/l4t-jetpack:r36.4.0
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      libcurl4 ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*

COPY --from=builder /build/llama.cpp/build/bin/llama-server /usr/local/bin/
COPY --from=builder /build/llama.cpp/build/bin/llama-cli    /usr/local/bin/

WORKDIR /app
COPY services/llm/entrypoint.sh /app/entrypoint.sh
RUN chmod +x /app/entrypoint.sh

ENV MODEL_PATH=/models/gemma-4-E2B-it-GGUF/model.gguf \
    MMPROJ_PATH= \
    PORT=8081 \
    CONTEXT_SIZE=8192 \
    GPU_LAYERS=999

EXPOSE 8081
ENTRYPOINT ["/app/entrypoint.sh"]
