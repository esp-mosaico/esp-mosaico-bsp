# FSV9512 NFC Tap-to-Play Music (Type 4A Card Emulation, Direct I2C)

Passive **NFC Forum Type 4A Tag** Card Emulation example for the **FSV9512** (PN512-compatible) NFC subboard on ESP-Mosaico (direct I2C, no EEPROM).

> **Hardware note:** Card Emulation requires **FSV9512** (hardware `Config` + `AutoColl` target state machine and passive load modulation). WS1850S is reader-only and does not support Card Emulation.

## Dropdown Card Presets (3 Modes — Android & iOS)

1. **Bilibili Web Play** *(Default, `UID 08:E5:73:01`)* — Bilibili embedded HTML5 web player `https://player.bilibili.com/player.html?bvid=BV1hW411t754&autoplay=1` (*Jingle Bells HD Lyrics*, 2:30). Plays directly in mobile browsers with **no app required**.
2. **QQ Music: Jingle Bells** (`UID 08:E5:73:02`) — `qqmusic://qq.com/media/playSonglist?...` (`songmid=004IKQMb2mUbqF`) + Android AAR `com.tencent.qqmusic`. Opens QQ Music and auto-plays.
3. **NetEase: Jingle Bells** (`UID 08:E5:73:03`) — `orpheus://song/1360470154/?autoplay=1` + Android AAR `com.netease.cloudmusic`. Opens NetEase Cloud Music and auto-plays.

## Configuration (`idf.py menuconfig`)

Navigate to **NFC Card Emulation (FSV9512) Demo**:
- **Bilibili video BV ID** (`CONFIG_NFC_CE_BILIBILI_BVID`): default `BV1hW411t754`.
- **QQ Music songmid** (`CONFIG_NFC_CE_QQMUSIC_SONGMID`): default `004IKQMb2mUbqF`.
- **NetEase Cloud Music song ID** (`CONFIG_NFC_CE_NETEASE_SONGID`): default `1360470154`.

## Build and Run

```bash
idf.py --preview set-target esp32s31
idf.py build
idf.py -p PORT flash monitor
```
