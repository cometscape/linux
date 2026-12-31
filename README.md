# Linux 6.18 for GL.iNet Comet KVMs

Linux 6.18 LTS with the drivers and device trees needed to run it on GL.iNet's Comet
remote KVMs, instead of the 4.19 and 6.1 vendor kernels they ship with. The branch is
`comet-6.18`, based on the stable release v6.18.71.

This is an independent project, not a GL.iNet or Rockchip product. The kernel's own
documentation starts at [README](README).

## Supported models

| Model | Product | SoC | Device tree |
|---|---|---|---|
| RM1 | Comet | RV1126 (32-bit) | `rv1126-gl-rm1` |
| RM1PE | Comet PoE | RV1126B (64-bit) | `rv1126b-gl-rm1pe` |
| RM10 | Comet Pro | RV1126B | `rv1126b-gl-rm10` |
| RM10RC | Comet 5G | RV1126B | `rv1126b-gl-rm10rc` |
| RM4PE | Comet X | RV1126B | `rv1126b-gl-rm4pe` |

Newer RM1s (RM1V2) have an RV1126B inside. We expect them to work with the RM1PE's device
tree, `rv1126b-gl-rm1pe`: apart from a smaller eMMC they should look the same to software. We
have not tested one. `uname -m` says `armv7l` on the original RM1 and `aarch64` on the others.

The Comet Q (RMQ1) uses a different SoC and is not supported. Other RV1126 and RV1126B
boards may find the SoC support useful, but nothing here has been tested on them.

## Video uses V4L2, not Rockchip's MPP

GL.iNet's stock firmware captures and encodes video through Rockchip's own stack (rockit
and MPP), which needs vendor kernel modules and libraries. This kernel has none of that:
there is no `/dev/mpp_service`, and the stock video programs won't work on it unchanged.

Everything goes through standard V4L2 devices instead:

| Function | Interface |
|---|---|
| HDMI capture | V4L2 capture device `stream_cif_mipi_id0`, with DV timings and source-change events |
| H.264 encoding | stateful V4L2 memory-to-memory encoder `rkvenc` |

Device numbers differ between models, so find them by the names in
`/sys/class/video4linux/video*/name`. Programs written for V4L2 encoders can use it. Our
firmware runs [uStreamer](https://github.com/pikvm/ustreamer) with `--h264-m2m-device`.

The encoder also offers HEVC on the RM1, which we haven't tested, and JPEG on the RV1126B
models. Neither is used by our firmware.

## What is tested

Every model above boots this kernel from eMMC with our OpenWrt-based firmware, and
captures HDMI.

**HDMI**, tested in December 2026 on this branch, with Raspberry Pi 500 and 500+ computers as
the source. Capture was checked for the full frame rate, the HDMI output by eye. "–" means
not tested, not that it fails.

| | RM1 | RM1PE | RM10 | RM10RC | RM4PE |
|---|---|---|---|---|---|
| Capture up to 1080p60 | yes | yes | yes | yes | yes |
| Capture 2560x1440 at 60 Hz | yes | yes | yes | yes | yes |
| Capture 3840x2160 at 30 Hz | yes | yes | yes | yes | yes |
| Capture at 70 and 75 Hz, including BIOS text mode | yes | yes | yes | yes | yes |
| HDMI output at 1440p60 and 4K30 | n/a | n/a | yes | yes | yes |
| Changing the EDID while running | yes | yes | yes | yes | yes |

The HDMI output was tested with a Dell U2722DE for 1440p and a Samsung TV for 4K. The
hardware does not do 4K at 60 Hz. The RM10RC and RM4PE use the same HDMI driver.

**Everything else** is from a longer run in November 2026, on an earlier version of these
patches (v6.18.46), with GL.iNet's userland and a uStreamer changed to use V4L2. It has not
been repeated in full since. The RM4PE was not part of it.

| | RM1 | RM1PE | RM10 | RM10RC | RM4PE |
|---|---|---|---|---|---|
| Hardware H.264 encoding | yes | yes | yes | yes | – |
| HDMI audio capture | yes | yes | – | yes | – |
| USB keyboard and mouse to the target | yes | yes | – | yes | – |
| USB virtual flash drive, CD-ROM and microphone | yes | yes | – | yes | – |
| USB host port | yes | yes | – | yes | – |
| Ethernet at 10, 100 and 1000 Mbit/s | yes | yes | link only | link only | link only |
| CPU frequency scaling | yes | yes | yes | – | – |
| Panel and touchscreen | n/a | n/a | yes | yes | yes |
| HDMI input switch | n/a | n/a | n/a | n/a | yes |

### Setting the EDID

The HDMI bridges take an EDID through `VIDIOC_SUBDEV_S_EDID` on their subdevice; the default
offers up to 1080p60 on the RM10, RM10RC and RM4PE. On the RM1 and RM1PE the bridge keeps
the EDID in its own flash, so it survives a power cycle and should not be rewritten often.
Find the subdevice by its name in `/sys/class/video4linux/v4l-subdev*/name`, as the numbers
can change from one boot to the next.

### Known problems

- RM1 and RM1PE: the HDMI bridge sometimes loses the signal when the source changes mode. The
  driver then resets it, which takes about 8 seconds and looks like a replug to the source.
- RM10: the HDMI output is garbled at 1080p50.
- RM10: capture at 3840x2160 failed once in ten restarts, reporting no signal while the
  source was sending a picture. Restarting the unit fixed it. The cause is not known.
- RM1, RM1PE and RM10: 1366x768 is reported as no signal. The HDMI bridge sends 1364 pixels
  per line for it, which the H.264 encoder rejects. 1360x768 works.
- RM10 and RM10RC: a duplicate reset-button node logs an `-EBUSY` error at boot. It is
  harmless.
- RV1126B: hardware JPEG encoding takes NV12 input only, and the capture hardware's UYVY
  does not work with it.
- Wi-Fi and the RM10RC's cellular modem are not used by our firmware. The modem's power-up
  and USB devices worked in the November tests; no data connection was tried.

## Building

One tree builds both architectures:

    # RM1
    make ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- rv1126_gl_rm1_defconfig
    make ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- zImage modules dtbs

    # RM1PE, RM10, RM10RC and RM4PE
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- rv1126b_gl_rm1pe_defconfig
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- Image modules dtbs

The four RV1126B models use the same kernel and differ only in the device tree.

The default configuration is for our firmware, which boots from its own A/B partition
layout using [our U-Boot](https://github.com/cometscape/u-boot). It does not fully boot
GL.iNet's stock userland, which needs options that are modules here. Installing only this
kernel on a stock unit is not supported. Back up the whole eMMC before you try anything: it
holds the unit's own MAC address, serial number and keys.

## Where the code comes from

Parts are backports or pending patches from the mainline and OpenWrt developers, who are
the commit authors. Drivers for the HDMI bridges, touchscreens, capture and DMA are ported
from Rockchip's and GL.iNet's published kernels. The commit messages name the source, and
most name the original author under `Credits:`.

To see everything on top of the stable release:

    git log v6.18.71..comet-6.18

or [compare them on GitHub](https://github.com/gregkh/linux/compare/v6.18.71...cometscape:linux:comet-6.18).

## License

GPL-2.0, like the rest of the kernel. See [COPYING](COPYING).
