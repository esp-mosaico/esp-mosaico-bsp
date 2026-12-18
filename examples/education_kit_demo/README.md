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

Hub 顶部提供 **EEPROM PROGRAM** 入口。烧录页可选择左/右槽及下列已注册
Education 模块类型（Lighting Control 1/2 分别写入 `board_id=1/2`），写入后逐字节
回读校验，再重启模块管理器并重扫目标槽。该页面和独立的
`module_eeprom_programmer` 示例共用 `mosaico_module_eeprom` 组件生成镜像、分页写入并回读校验。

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

Touch Expansion 页面保留 8 铜柱音乐和 4 点人体导电测试。Touchpad 视图只包含浅色区域
和一个文件夹卡片：支持相对移动、单击选择、双击打开/关闭。完整 Windows 风格桌面、
浏览器联网、网页链接和单轴滚轮已迁移到独立的 `touchpad_desktop_demo`。

## 资源与验证

Hub 同时扫描左右槽，每次只运行一个模块页面。驱动使用显式指定的外设资源。
本示例开启按键板背光和四路舵机，可能占用左槽 USB Serial/JTAG 或右槽 UART0 的引脚。
需要保留调试口时，将按键背光关闭，并将舵机掩码改为 `0x03`。
Lighting Control 2 驱动默认关闭外接灯带，本示例显式设置 512 颗灯。

实板回归时建议检查以下场景。

- 在左右槽分别点亮 Lighting Control 1 矩阵的四角，确认方向与屏幕一致。
- 先进入 Touch Expansion 播放声音，再切换到 Lighting Control 2 的蜡烛模式，测试吹灭和重新点亮。重启后反向测试。
- 左槽插入 Touch Expansion，依次测试音乐、触控板和人体检测，检查视图切换后是否残留按键或点击。
- 使用可擦写测试卡验证读写，切换到卡模拟后再返回读卡模式，确认没有延迟执行的写入。反复移开和靠近手机，检查 NDEF 读取和掉场恢复。
- 在松开负载并确保电机停止后拔出模块，检查能否返回 Hub。观察灯带数据脚、红外发射和电机控制脚的释放电平。

## 构建

```bash
idf.py -DIDF_TARGET=esp32s31 build
```
