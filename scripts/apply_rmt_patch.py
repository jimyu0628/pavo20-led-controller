"""构建前自动给 ESP-IDF 5.3.1 的 RMT RX 驱动打上官方 5.3.4 补丁。

背景：platformio.ini 锁 espressif32@6.9.0（ESP-IDF 5.3.1），其 RMT RX ISR 有
官方已确认的断言 Bug，现场表现为开 WiFi / 打开网页后偶发整机复位：
    assert failed: rmt_isr_handle_rx_done rmt_rx.c:584 (offset >= rx_chan->mem_off)
    GitHub: espressif/esp-idf#17240 (IDFGH-16191)

补丁来源（均来自 ESP-IDF 官方）：
  - 0a063c4 "fix(rmt): fix the received symbols issue"（5.3.4 包含）：
    去掉 offset >= mem_off 断言，改为环绕距离计算。
  - 46f8189 "fix(rmt): fix race condition and add receive config error message"（5.3.4 包含）：
    atomic_store(&channel->fsm, RMT_FSM_RUN) 移入 spinlock 临界区，
    并补全 signal_range_min_ns / signal_range_max_ns 的错误提示。

diff 原件：patches/esp-idf-5.3.4-rmt_rx.patch
幂等：若框架已含修复（例如将来升级到 IDF >= 5.3.4），直接跳过。
用法：由 platformio.ini 的 extra_scripts = pre:scripts/apply_rmt_patch.py 自动调用；
      也可独立执行 `python scripts/apply_rmt_patch.py` 手动打补丁。
"""
import os
import sys

try:
    Import("env")  # noqa: F821  —— PlatformIO / SCons 注入
    CORE_DIR = env["PLATFORMIO_CORE_DIR"]
except (NameError, KeyError):
    CORE_DIR = os.environ.get("PLATFORMIO_CORE_DIR") or os.path.expanduser("~/.platformio")

TARGET = os.path.join("components", "esp_driver_rmt", "src", "rmt_rx.c")
FIXED_MARK = "size_t mem_want = (offset >= rx_chan->mem_off ? offset - rx_chan->mem_off : rx_chan->mem_off - offset);"

PATCHES = [
    (
        "0a063c4: offset 环绕距离，去掉断言",
        """    uint32_t offset = rmt_ll_rx_get_memory_writer_offset(hal->regs, channel_id);
    // sanity check
    assert(offset >= rx_chan->mem_off);
    size_t mem_want = (offset - rx_chan->mem_off) * sizeof(rmt_symbol_word_t);""",
        """    uint32_t offset = rmt_ll_rx_get_memory_writer_offset(hal->regs, channel_id);

    // Start from C6, the actual pulse count is the number of input pulses N - 1.
    // Resulting in the last threshold interrupts may not be triggered correctly when the number of received symbols is a multiple of the memory block size.
    // As shown in the figure below, So we special handle the offset
    // mem_off (should be updated here in the last threshold interrupt, but interrupt lost)
    // |
    // V
    // |________|________|
    // |                |
    // offset      mem_off(actually here now)

    size_t mem_want = (offset >= rx_chan->mem_off ? offset - rx_chan->mem_off : rx_chan->mem_off - offset);
    mem_want *= sizeof(rmt_symbol_word_t);""",
    ),
    (
        "46f8189: signal_range_min_ns / signal_range_max_ns 错误信息",
        """    ESP_RETURN_ON_FALSE_ISR(filter_reg_value <= RMT_LL_MAX_FILTER_VALUE, ESP_ERR_INVALID_ARG, TAG, "signal_range_min_ns too big");
    ESP_RETURN_ON_FALSE_ISR(idle_reg_value <= RMT_LL_MAX_IDLE_VALUE, ESP_ERR_INVALID_ARG, TAG, "signal_range_max_ns too big");""",
        """    ESP_RETURN_ON_FALSE_ISR(filter_reg_value <= RMT_LL_MAX_FILTER_VALUE, ESP_ERR_INVALID_ARG, TAG, "signal_range_min_ns too big, should be less than %"PRIu32" ns", (uint32_t)((uint64_t)RMT_LL_MAX_FILTER_VALUE * 1000000000UL / rx_chan->filter_clock_resolution_hz));
    ESP_RETURN_ON_FALSE_ISR(idle_reg_value <= RMT_LL_MAX_IDLE_VALUE, ESP_ERR_INVALID_ARG, TAG, "signal_range_max_ns too big, should be less than %"PRIu32" ns", (uint32_t)((uint64_t)RMT_LL_MAX_IDLE_VALUE * 1000000000UL / channel->resolution_hz));""",
    ),
    (
        "46f8189: fsm 状态切换移入 spinlock 临界区",
        """    rmt_ll_rx_enable(hal->regs, channel_id, true);
    portEXIT_CRITICAL_SAFE(&channel->spinlock);

    // saying we're in running state, this state will last until the receiving is done
    // i.e., we will switch back to the enable state in the receive done interrupt handler
    atomic_store(&channel->fsm, RMT_FSM_RUN);""",
        """    rmt_ll_rx_enable(hal->regs, channel_id, true);
    // saying we're in running state, this state will last until the receiving is done
    // i.e., we will switch back to the enable state in the receive done interrupt handler
    atomic_store(&channel->fsm, RMT_FSM_RUN);
    portEXIT_CRITICAL_SAFE(&channel->spinlock);""",
    ),
]


def main():
    path = os.path.join(CORE_DIR, "packages", "framework-espidf", TARGET)
    if not os.path.isfile(path):
        print("[RMT patch] 未找到框架文件（跳过）: " + path)
        return
    with open(path, "r", encoding="utf-8") as f:
        src = f.read()
    if FIXED_MARK in src:
        print("[RMT patch] 已含 ESP-IDF 5.3.4 修复，跳过: " + path)
        return
    out = src
    for name, old, new in PATCHES:
        n = out.count(old)
        if n != 1:
            raise RuntimeError(
                "[RMT patch] 匹配失败（%d 处）: %s。请确认框架版本为 ESP-IDF 5.3.1。" % (n, name)
            )
        out = out.replace(old, new, 1)
        print("[RMT patch] 应用: " + name)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(out)
    print("[RMT patch] 完成: " + path)


main()
