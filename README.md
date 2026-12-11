# cndcam_jetson_bsp
CoAsia Nexell S5K3LUSX GMSL2 camera driver for the Jetson Orin Nano,
for Jetson Linux R36.4.4 (JetPack 6.2.1) and R39.2.2 (JetPack 7.2.2).

It builds the camera driver and the device tree overlay and packages them into
a `.deb` that installs on the board. The package contains:

- `tegra-camera.ko` — NVIDIA VI/tegracam core, with `vi/graph.c` and
  `vi/vi5_fops.c` modified
- `nv_s5k3lu.ko` — S5K3LUSX sensor driver
- `tegra234-p3767-camera-p3768-s5k3lusx-gmsl.dtbo` — camera overlay

The kernel, the base DTB and the other NVIDIA modules are JetPack's own.

| Path | Contents |
|---|---|
| `Linux_for_Tegra/source/nvidia-oot/drivers/media/i2c/` | S5K3LUSX driver, GMSL serdes, mode tables |
| `Linux_for_Tegra/source/nvidia-oot/drivers/media/platform/tegra/camera/` | tegra-camera.ko source (R36.4.4, only `vi/` modified) |
| `Linux_for_Tegra/source/nvidia-oot/{drivers/media/platform/tegra/mipical,drivers/video/tegra/host/nvcsi,scripts/conftest}/` | NVIDIA headers and conftest scripts the tegra-camera.ko build needs |
| `Linux_for_Tegra/source/r39.2.2/nvidia-oot/` | NVIDIA camera sources for JetPack 7 (R39.2.2), with the same `vi/` changes; origin in `SOURCE.md` |
| `Linux_for_Tegra/source/hardware/nvidia/t23x/nv-public/overlay/` | Camera overlay DTS |
| `Linux_for_Tegra/source/hardware/nvidia/t23x/nv-public/include/` | NVIDIA dt-bindings headers the overlay includes |
| `build_camera.sh` | Builds into `out/`, natively on the Jetson or with `--cross` on a PC |
| `package.sh` | Packages `out/` into a `.deb`; `--deploy` also installs it on a board over ssh |
| `Dockerfile` | PC cross build environment |

# 1 Build
There are two ways to build, and both put the same output in `out/`. Both build
against the target JetPack's kernel headers and the camera sources in this
repository.

## 1.1 Native build on the Jetson
```bash
git clone git@github.com:CoasiaNexell/cndcam_jetson_bsp.git
cd cndcam_jetson_bsp
# on a JetPack 6 board
./build_camera.sh --jetpack 6
# on a JetPack 7 board
./build_camera.sh --jetpack 7
```

Without `--jetpack` it detects the JetPack from the installed L4T kernel
packages. JetPack 6 builds the R36 camera sources in this repository; JetPack 7
builds the modified NVIDIA camera sources that match the installed R39 release.
A native module build targets the running kernel, and the JetPack given with
`--jetpack` must match the installed kernel packages.
It needs `nvidia-l4t-kernel-headers`, `nvidia-l4t-kernel-oot-headers` and
`device-tree-compiler`, all of which JetPack installs by default.

JetPack 7 is supported in R39.2.2 (JetPack 7.2.2), built from
`Linux_for_Tegra/source/r39.2.2/nvidia-oot/`. It holds the camera core, its
headers and the conftest scripts from NVIDIA's official OOT sources, with the
VI device numbering, line stride alignment and capture error diagnostic
changes applied to that release. The build copies it to `out/nvidia-oot/` and
adds the common S5K3LU sensor sources. The original archive and its SHA-256
are recorded in its `SOURCE.md`. Nothing is downloaded during the build; the
target kernel headers must be installed. A board on another R39 release is
refused.

## 1.2 Cross build on an x86 PC
The steps below build for JetPack 6 (R36.4.4). A JetPack 7 cross build needs a
kernel and NVIDIA OOT tree built from that R39 release's public sources; with
those, `./build_camera.sh --cross --jetpack 7 --l4t-env <kernel_out>/l4t.env`
builds against them (the file is described at the top of `build_camera.sh`).

```bash
git clone git@github.com:CoasiaNexell/cndcam_jetson_bsp.git
cd cndcam_jetson_bsp
docker build -t cndcam-build .                    # once
docker run --rm -v $(pwd):/bsp cndcam-build ./build_camera.sh --cross
```

`docker build` only makes an image with the build tools; it downloads nothing
from NVIDIA. The first `build_camera.sh --cross` downloads NVIDIA's
`nvidia-l4t-kernel-headers` and `nvidia-l4t-kernel-oot-headers` for R36.4.4
(about 18M) into `out/l4t/`, checks them against the SHA256 values in the
script, and builds against them. `out/` is on the host, so later builds do not
download them again. The image's cross gcc is Ubuntu 22.04's 11.4.0, the same
version as the Jetson's. Kbuild warns "compiler differs from the one used to
build the kernel"; that is expected. The modules come out with the same
vermagic and symbol CRCs as a native build.

To build directly on Ubuntu without docker:

```bash
sudo apt-get install gcc-aarch64-linux-gnu device-tree-compiler rsync kmod wget
./build_camera.sh --cross         # CROSS_COMPILE defaults to aarch64-linux-gnu-
```

## 1.3 Options
| Option | Description |
|---|---|
| `--jetpack 6` / `--jetpack 7` | Target JetPack. Without it a native module build detects it; the cross build uses JetPack 6. |
| `--l4t-env FILE` | `--cross --jetpack 7` only: the `l4t.env` of a source-built R39 kernel and NVIDIA OOT tree (1.2) |
| `--ko-only` / `--dtbo-only` | Build only the modules or only the overlay |
| `--cross` | Cross build on a PC (1.2) |
| `--board ES\|CS` | Camera board revision (default `ES`). Builds the driver and the overlay for that camera board; a build runs only the camera board it was built for. The package version is the same for both; `dpkg -s cndcam-camera` names the board in its description. |
| `--install` | Native builds only. Copies the `.ko` files into `/lib/modules/$(uname -r)/updates` (and runs depmod) and the `.dtbo` into `/boot`, with sudo. Reboot afterwards. |

Use `--install` only for quick checks during development. It overwrites
NVIDIA's tegra-camera.ko (and the cndcam-camera package's, if installed)
without a backup, so even `apt remove` cannot restore the original afterwards.
Use the package (2) otherwise.

# 2 Packaging and installation
`package.sh` packages `out/` into `out/cndcam-camera_l4t36.4_ES_arm64.deb`.
Run it where `build_camera.sh` ran. The file name carries no version; check it
with `dpkg-deb -f out/cndcam-camera_l4t36.4_ES_arm64.deb Version`. The name
carries the L4T release and the camera board (`--board`):

| Build | Package |
|---|---|
| JetPack 6 (R36.4.4, R36.4.7) | `cndcam-camera_l4t36.4_<ES\|CS>_arm64.deb` |
| JetPack 7 (R39.2.2), cross or native | `cndcam-camera_l4t39.2.2_<ES\|CS>_arm64.deb` |

```bash
MAINTAINER="Gildong Hong <gildong.hong@example.com>" ./package.sh                               # .deb only
MAINTAINER="Gildong Hong <gildong.hong@example.com>" ./package.sh --deploy user@board --reboot  # build + install
```

- **Maintainer** has no default; `package.sh` stops if it is not set. Pass
  `MAINTAINER="Name <email>"` or set `DEFAULT_MAINTAINER` at the top of
  `package.sh`.
- **`--deploy [USER@]HOST`** copies the package to `/tmp` on the board with
  scp, installs it with `dpkg -i` and deletes the copy. It always replaces what
  is installed, even the same or a newer version. sudo on the board asks for its
  password once. With **`--reboot`**, the board reboots 3 seconds after a
  successful install; it does not reboot if the install fails.
  `DEPLOY_DIR=<absolute dir on the board>` copies the package there instead
  of `/tmp` and keeps it after the install.
- With docker, run `package.sh` on the host, not in the container: `--deploy`
  uses the host's ssh keys. The host needs only `dpkg-deb` and `modinfo`, both
  of which Ubuntu has by default.

From a PC to an installed board in one go:

```bash
docker run --rm -v $(pwd):/bsp cndcam-build ./build_camera.sh --cross
MAINTAINER="Gildong Hong <gildong.hong@example.com>" ./package.sh --deploy user@board --reboot
```

To install on the board directly:

```bash
sudo apt install ./cndcam-camera_l4t36.4_ES_arm64.deb
sudo reboot
sudo apt remove cndcam-camera     # back to NVIDIA's tegra-camera.ko
```

After the reboot, check:

```bash
dpkg -l cndcam-camera                  # installed package version
cat /sys/module/nv_s5k3lu/version      # loaded driver version
ls /dev/video*                         # one node per camera
```

## 2.1 Package details
- The package version follows `MODULE_VERSION` of nv_s5k3lu.ko. A release
  package must be built from a `v<version>` tag with a clean tree. Anything else
  gets the version `<version>~git<hash>`, which sorts below the release.
- The package depends on exact versions of `nvidia-l4t-kernel` and
  `nvidia-l4t-kernel-oot-modules`, so apt will not install it on another
  JetPack. R36.4.4 and R36.4.7 have the same kernel module ABI and the same
  NVIDIA camera modules, so a package built against either installs on both
  (`l4t36.4` in the file name).
- Each R39 release has its own kernel (R39.2.2 runs `6.8.12-1029-tegra`), so
  the JetPack 7 package is for R39.2.2 only. While it is installed, apt will
  not move the board to another R39 release: `apt upgrade` keeps the kernel
  packages back, and `apt full-upgrade` removes this package.
- While the package is installed, NVIDIA's tegra-camera.ko is moved aside with
  `dpkg-divert`; removing the package puts it back.

# 3 Overlay selection
The scripts and the package do not edit `/boot/extlinux/extlinux.conf`. Set the
overlay to apply once per board, in that file:

```
OVERLAYS /boot/tegra234-p3767-camera-p3768-s5k3lusx-gmsl.dtbo
```

The package's postinst reports whether the default boot entry applies this
overlay.

# 4 Other JetPack versions
The modules load only on the kernel they were built against. To cross build for
another JetPack 6 release, change `L4T_PKG_VER` and the two SHA256 values at the top of
`build_camera.sh` (get the values on a Jetson with
`apt-cache show <package>=<version>`), and check that the tegra-camera source
in `Linux_for_Tegra/source/` matches that release.

# 5 Camera board temperature (CS camera board)
A driver built with `--board CS` reads the camera board's temperature sensor
and exposes it as a read-only V4L2 control:

| | |
|---|---|
| Name | `camera_board_temperature` |
| ID | `0x009a2200` (`TEGRA_CAMERA_CID_BASE + 0x200`) |
| Value | `int32`, milli-degC (`31625` = 31.625 °C), range -55000..125000 |
| Device | `/dev/video101`, and its subdev (`/sys/class/video4linux/v4l-subdev*/name` = `s5k3lu 9-0011`) |

There is one sensor per stereo pair, on the camera board with the calibration
EEPROM, so the control exists on that camera's nodes only. The part is read
at most once a second; a read within that second returns the last value.

```
$ v4l2-ctl -d /dev/video101 --get-ctrl=camera_board_temperature
camera_board_temperature: 31625
```

From C, check once whether the control exists, then read it:

```c
#include <sys/ioctl.h>
#include <linux/videodev2.h>

#define CID_CAMERA_BOARD_TEMP 0x009a2200

struct v4l2_query_ext_ctrl q = { .id = CID_CAMERA_BOARD_TEMP };
int has_temp = (ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &q) == 0);

struct v4l2_ext_control  c  = { .id = CID_CAMERA_BOARD_TEMP };
struct v4l2_ext_controls cs = { .which = V4L2_CTRL_WHICH_CUR_VAL,
                                .count = 1, .controls = &c };
if (has_temp && ioctl(fd, VIDIOC_G_EXT_CTRLS, &cs) == 0)
        printf("%.3f C\n", c.value / 1000.0);
```

When the read fails, `ioctl` returns -1 with:

| errno | Meaning |
|---|---|
| `EINVAL` | No such control: an ES camera board or an ES build (no sensor; nothing is read), or `/dev/video100` |
| `ENODEV` | The GMSL link is down, or the driver is being unloaded |
| `EIO` | The sensor did not answer in 3 tries |
| `ERANGE` | The sensor returned a value outside -55..125 °C |

`v4l2-ctl` reports a missing control as `unknown control 'camera_board_temperature'`.
