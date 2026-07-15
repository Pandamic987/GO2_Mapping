#!/bin/bash
# ========================================
# 一键启动大模型 (vLLM + Open WebUI)
# ========================================

echo "=== 清理僵尸显存 ==="
fuser -k /dev/nvidia-uvm 2>/dev/null
sleep 1

echo "=== 启动 vLLM ==="
nohup vllm serve \
  /home/hjkc/Qwen3.6-35B-A3B-NVFP4 \
  --host 0.0.0.0 \
  --port 8000 \
  --gpu-memory-utilization 0.70 \
  --max-model-len 131072 \
  --max-num-seqs 8 \
  --kv-cache-dtype fp8 \
  --trust-remote-code \
  --mm-processor-cache-gb 2 \
  --enable-auto-tool-choice \
  --tool-call-parser hermes \
  > /tmp/vllm-server.log 2>&1 &

echo "vLLM PID: $!"
echo "  日志: tail -f /tmp/vllm-server.log"

echo "=== 启动 Open WebUI ==="
source /home/hjkc/miniconda3/etc/profile.d/conda.sh
conda activate open-webui
nohup open-webui serve > /tmp/openwebui.log 2>&1 &

echo "Open WebUI PID: $!"
echo "  日志: tail -f /tmp/openwebui.log"

echo ""
echo "=== 等待 vLLM 就绪 ==="
echo "  监听: tail -f /tmp/vllm-server.log | grep 'startup complete'"
echo ""
echo "访问地址:"
echo "  API:    http://127.0.0.1:8000/v1"
echo "  WebUI:  http://127.0.0.1:8080"
