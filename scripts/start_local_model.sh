#!/usr/bin/env bash
# Serve the local model for AGENT_RUNTIME=local on http://127.0.0.1:8080 (llama.cpp's llama-server).
# Layers that do not fit beside Isaac Sim on the GPU stay on the CPU: --fit decides, keeping 2 GiB of GPU memory free.
# With 512 MiB the sim ran out of GPU memory and crashed while taking a picture. Start the sim before this.
MODEL=${LOCAL_MODEL:-$HOME/.local/share/llama-models/Qwen3.5-9B-Q4_K_M.gguf}
exec llama-server -m "$MODEL" --host 127.0.0.1 --port 8080 -c "${LOCAL_MODEL_CTX:-32768}" -np 1 \
  --jinja --reasoning off --fit on --fit-target 2048 "$@"
