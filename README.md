# MiLux kernel: mainline Linux on the Xiaomi Mi Pad 1

Mainline Linux 7.3 for the **Xiaomi Mi Pad 1** (A0101, codename `mocha`, NVIDIA Tegra K1), the kernel
of the MiLux distribution. **Work in progress**, tested daily on real hardware; not yet submitted upstream.

- SoC: NVIDIA Tegra K1 (Tegra124), 4× Cortex-A15 up to 2.2 GHz, GK20A (Kepler, 192 cores) GPU
- RAM / storage: 2 GB LPDDR3, 16/64 GB eMMC, microSD
- Display: Sharp LQ079L1SX01 7.9" 2048×1536 IGZO, dual-DSI
- Boot chain: stock bootloader (untouched) → upstream U-Boot in the LNX partition → Linux
- Kernel: Linux 7.3.1, libre-tegra [grate](https://codeberg.org/libre-tegra/linux) tree at `eab1ff1e1`
  (first commit of this branch), plus the MiLux patches on branch `milux`
- Userspace: MiLux is built on postmarketOS (Alpine) with Sxmo/sway and its own touch apps; those live
  elsewhere, this repository is the kernel only

## Status

Works = tested on the developer's tablet (Atmel touchscreen variant), kernel r203.

| Area | Status | Notes |
|---|---|---|
| **System** | | |
| Boot, 4 CPU cores | Works | secondary cores started through the TLK secure monitor |
| CPU frequency scaling (DFLL) | Works | up to 2.1 GHz, Palmas voltage-step fix; thermal step-down |
| Thermal | Works | soctherm trips + hardware throttle at 90 °C (fixed upstream bug) |
| eMMC, microSD | Works | |
| Reboot, power-off | Works | also reboot to the stock bootloader's fastboot |
| Suspend (LP1) | Works | suspend to RAM through the TLK, wakes on power key and RTC, no spurious wake-ups (1 h test); the CPU rail is switched off in sleep, drain ~54 mA (about 2 days of standby) |
| Deep sleep (LP0) | Works | opt-in (`tegra_pm.lp0=1`): enters LP0, wakes, warm-boots and resumes all devices (GPU, cameras, USB, Wi-Fi) following the TRM deep-sleep sequence |
| Core voltage scaling (core DVFS) | Works | vdd_core follows the memory, eMMC/SD and video-decoder votes, 0.95 V idle up to 1.15 V under load (NVIDIA L4T voltage tables); display and host1x are covered by the 0.90 V floor |
| **Display and input** | | |
| Display | Works | dual-DSI panel, backlight, power off/on (DPMS); MIPI pad calibration for both DSI links |
| Night light / colour (gamma LUT, CTM) | Works | display colour-management unit exposed as DRM GAMMA_LUT and CTM: wlsunset/gammastep work under sway |
| GPU (GK20A) | Works | nouveau + Mesa (GLES 3.x); Mesa fixes kept separately |
| Touchscreen | Works | Atmel maXTouch incl. the capacitive Back/Home/Menu keys; Synaptics units untested |
| Haptics | Works | TI DRV2604 (force feedback) |
| Notification LED | Works | LP5521 RGB; the key backlight is a pwm-led (dead on the test unit) |
| **Multimedia** | | |
| Speakers | Works | 2× NXP TFA9890 with their CoolFlux DSP: the stock tuning and factory calibration are loaded from the device (`tfa9890-dsp`); DSP bypass fallback without the files |
| Headphones, microphones | Works | Realtek RT5671 (rt5670 driver, extended), MAX97220, headset jack detection, internal and headset mics |
| FM radio | Works | BCM4354 FM over HCI (userspace tool); audio into the codec's AIF4 through the RT5671 "FM Switch"; recording while playing |
| **Hardware video decode** | Works | Tegra VDE, V4L2 stateless H.264 (see below) |
| Hardware video encode | Works | MSENC H.264 (I and P frames, motion search, reference pictures) through `/dev/tegra-msenc` with dma-buf export for GPU tiling; 480 MHz with core DVFS (720p ~5.2 ms/frame); rate control in userspace (`milux-venc`). Not a V4L2 encoder yet |
| Cameras | Works | Tegra124 VI/CSI/ISP driver at 420 MHz: rear Sony IMX179 (8 MP, AD5823 autofocus) and front OV5693 (5 MP, sensor scaler for FHD), per-port ISP support (both on ISP-B on Mi Pad), per-sensor colour matrix, lens shading, tone curve, AE/AWB. Image quality still being tuned |
| **Connectivity** | | |
| Wi-Fi | Works | BCM4354 SDIO |
| Bluetooth | Works | BCM4354 UART at 3 Mbaud, LPO clock and address from the BKB partition; Bluetooth audio (A2DP) works |
| USB device mode | Works | network (NCM) |
| USB host / OTG | Works | ChipIdea dual role, Palmas ID + VBUS, bq24192 boost (500 mA), automatic switching |
| **Sensors** | | |
| Accelerometer, gyroscope, magnetometer | Works | STM32 sensor hub (app loaded into the hub's RAM at boot), IIO devices, auto-rotate; magnetometer scale to verify |
| Light sensor | Works | ISL29035 |
| **Power** | | |
| Battery gauge | Works | bq27520 |
| Charging | Works | bq24192, 4.352 V charge voltage, input limit kept across charger restarts; brownout-safe power budget in userspace |
| Off-mode charging | Works | plugging in the charger with the tablet off boots into a charger mode (userspace, `mocha-charger`); text console only, no charging screen yet |
| Quick Charge 9 V | Not done | parked |

## Hardware video decoding (Tegra VDE)

The mainline `tegra-vde` driver only decoded CAVLC Baseline H.264 into 1080p on older Tegras. This
branch makes it a full H.264 decoder on Tegra124, by reverse engineering the hardware's behaviour (no
NVIDIA firmware or code is used): CABAC and the High profile, 8×8 transforms, B-frames and B-pyramids,
explicit, implicit and temporal-direct prediction, frames up to 4096×2048 / 3840×2160, and a 408 MHz
decoder clock. Output is **bit-exact** against FFmpeg on all test streams.

| Stream (H.264) | Decode speed | Stock Android (L4T spec) |
|---|---|---|
| 720p | 230–313 fps | |
| 1080p High | ~104–117 fps | 1080p96 |
| 1440p High | ~64 fps | 1440p48 |
| 2048×1536 High | ~83 fps | |
| 3840×2160 / 4096×2048 High | ~29–30 fps | not supported |

Frames come out in NVIDIA's block-linear layout (V4L2 format `NB12`); GStreamer's `v4l2slh264dec`
with a small GL converter plays them (1440p60 with ~1.5 % dropped frames, ~60 % of one core).
MPEG-2 and VP8 (also in the hardware) are not done yet.

## Build

```sh
make ARCH=arm milux_mocha_defconfig
make ARCH=arm -j"$(nproc)" zImage dtbs modules
```

Device tree: `arch/arm/boot/dts/nvidia/tegra124-xiaomi-mocha.dts`. MiLux packages this tree as
postmarketOS `linux-postmarketos-grate` with the commits as numbered patches.

Proprietary firmware (speaker tuning, the sensor-hub application, NVIDIA blobs) is **not** in this
repository; drivers load it from `/lib/firmware` on the device.

## License

GPL-2.0, like the Linux kernel (see `COPYING`).

## Credits

- **Artem (arttttt)**: the downstream Mi Pad 1 kernel and Android work, the reference for audio, FM
  radio, Bluetooth and the sensor hub
- **Svyatoslav Ryhel (Clamor)**: the mainline device tree for the Mi Pad 1
- **Pisces-Moze**: secondary-CPU start through the TLK and the CPU DVFS (DFLL) voltage fix
- **CEllenvia**: the first postmarketOS port of the Mi Pad 1
- **libre-tegra / grate** and **postmarketOS**: the kernel tree and the tooling this builds on

## Contact

Matrix: `@psigod:tchncs.de`
