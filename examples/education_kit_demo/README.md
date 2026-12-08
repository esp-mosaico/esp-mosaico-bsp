# ESP-Mosaico Education Kit 综合例程

本例程直接迁移自 `esp-mosaico/example/education_kit_test`：保留原版 480×480 Hub、
模块卡片、模块测试页布局和交互，只把各测试页的底层硬件访问替换为
`mosaico_module_*` 驱动。启动后由 `mosaico_module_mgr` 周期扫描左右扩展槽：

- 左槽 EEPROM：`0x50`
- 右槽 EEPROM：`0x51`
- 仅接受 CRC 校验通过的 EEPROM V1 描述符
- 根据 `board_type` 自动选择模块驱动
- Lighting Control 根据 `board_id=1/2` 选择对应驱动
- 支持模块拔出后回到 Hub，并在重新插入时重新识别

综合例程只读取 EEPROM，不包含 EEPROM 写入、覆盖或格式化功能。生产烧录仍使用独立的
`module_eeprom_programmer` 工具例程。

## 支持的模块

- Module Key Array
- Module Rotary Knob
- Module Lighting Control 1 / 2
- Module Side Power
- Module Touch Expansion
- Module Motion Control
- Module IR & Environmental Sensing
- Module Drive & Generate
- Module Dual-Mode NFC

所有模块页只通过 `mosaico_module_*` 公共 API 操作硬件。电机类页面采用安全默认值：
Motion Control 不自动启动直流电机，Drive & Generate 默认保持 HARVEST，IR 发射也只在用户
点击 `SEND NEC` 时发送短帧。

Side Power 页面默认显示 10 分钟历史曲线，可切换 30 / 60 分钟窗口；曲线使用 5 秒采样，
同时显示自动识别的电池类型、充放电状态和 mV/min 斜率。

## 构建

```bash
idf.py -DIDF_TARGET=esp32s31 build
```
