#!/bin/bash
# ========================================
# 清理僵尸 GPU 显存 (不停止服务)
# ========================================

echo "=== 当前 GPU 进程 ==="
nvidia-smi 2>/dev/null | grep -E "C " | awk '{printf "  PID: %-8s  Name: %s\n", $5, $8}'

echo ""
echo "=== 清理僵尸 Core 进程 (保留主服务) ==="
# 只杀 EngineCore 子进程(僵尸)，保留 vllm/APIServer 主进程
ps aux | grep "VLLM::EngineCore\|EngineCore" | grep -v grep | awk '{print $2}' | while read pid; do
    kill -9 "$pid" 2>/dev/null && echo "已清理 EngineCore PID: $pid"
done

# 清理无主 GPU 进程
fuser /dev/nvidia-uvm 2>/dev/null | tr ' ' '\n' | while read pid; do
    [ -z "$pid" ] && continue
    if ! ps -p "$pid" > /dev/null 2>&1; then
        echo "跳过无效 PID: $pid"
    elif ps -p "$pid" | grep -q "VLLM\|EngineCore"; then
        if ! ps -p "$pid" | grep -q "APIServer"; then
            kill -9 "$pid" 2>/dev/null && echo "已清理孤立进程 PID: $pid"
        fi
    fi
done

echo ""
echo "=== 清理后 GPU 状态 ==="
nvidia-smi 2>/dev/null | grep -E "C " && echo "  仍有 GPU 进程(可能为正常服务)" || echo "  ✅ 无 GPU 进程"

free -h 2>/dev/null | grep Mem | awk '{printf "  系统内存: %s / %s\n", $3, $2}'
