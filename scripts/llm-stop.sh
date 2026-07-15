#!/bin/bash
# ========================================
# 一键停止大模型 (vLLM + Open WebUI)
# ========================================

echo "=== 停止 vLLM ==="
pkill -f "vllm serve" 2>/dev/null && echo "vLLM 已停止" || echo "vLLM 未在运行"

echo "=== 停止 Open WebUI ==="
pkill -f "open-webui serve" 2>/dev/null && echo "Open WebUI 已停止" || echo "Open WebUI 未在运行"

sleep 2

echo "=== 清理僵尸 GPU 进程 ==="
nvidia-smi 2>/dev/null | grep " C " | awk '{print $5}' | while read pid; do
    kill -9 "$pid" 2>/dev/null && echo "已清理 PID: $pid"
done

fuser -k /dev/nvidia-uvm 2>/dev/null

echo ""
echo "=== 状态检查 ==="
ps aux | grep -E "vllm|open-webui" | grep -v grep | awk '{print "  残留: " $11, $12, $13, $14}'

nvidia-smi 2>/dev/null | grep " C " && echo "  ⚠️  仍有 GPU 进程" || echo "  ✅  GPU 显存已清空"
