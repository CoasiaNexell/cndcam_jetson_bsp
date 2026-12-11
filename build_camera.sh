#!/bin/bash
# Build the camera kernel modules and device tree overlays, natively on the
# Jetson against the kernel it is running, or cross on an x86 PC against the
# same JetPack's header packages.
#
#   ./build_camera.sh                 build into out/ (JetPack detected on the board)
#   ./build_camera.sh --jetpack 6     build for JetPack 6 (L4T R36)
#   ./build_camera.sh --jetpack 7     build for JetPack 7 (L4T R39)
#   ./build_camera.sh --install       build, install the .ko and .dtbo, depmod
#   ./build_camera.sh --cross         build on an x86 PC (see "Cross build")
#   ./build_camera.sh --cross --jetpack 7 --l4t-env kernel_out/l4t.env
#                                     JetPack 7 on a PC (see "Cross build")
#   ./build_camera.sh --board CS      build for the CS camera board (default ES)
#   ./package.sh                      package out/ into a .deb (see there)
#
# Builds:
#   tegra-camera.ko    VI/tegracam core (vi/graph.c and vi/vi5_fops.c edited)
#   nv_s5k3lu.ko
#   tegra234-p3767-camera-p3768-s5k3lusx-gmsl.dtbo
#
# The modules and the overlays are built together on purpose: nv_s5k3lu.ko
# and the s5k3lusx dtbo describe the same camera board revision (--board ES|CS:
# deserializer address, which link is node A, /dev/videoN), so both have to
# come from the same commit and the same --board.
#
# What it needs from the board is what JetPack installs by default:
#   nvidia-l4t-kernel-headers      /lib/modules/$(uname -r)/build
#   nvidia-l4t-kernel-oot-headers  /usr/src/nvidia/{nvidia-oot,nvidia-public}
#                                (include/, Module.symvers); override with OOT_HDR
#   device-tree-compiler           dtc
# R39.2.2 camera sources are included under Linux_for_Tegra/source/r39.2.2.
# The sensor and overlay sources come from this repository. The
# kernel Image, the base DTB and the other NVIDIA modules are JetPack's own and
# not built here.
#
# Cross build
#   --cross downloads those two header packages for L4T_PKG_VER from NVIDIA's
#   apt repository into out/l4t/, checks them against the SHA256 below and
#   extracts them, then builds the same way with CROSS_COMPILE (default
#   aarch64-linux-gnu-, which the Dockerfile's image provides).
#   The packages ship the kernel's host tools as arm64 binaries; the ones an
#   external module build runs (fixdep, modpost, genksyms) are rebuilt for the
#   PC from the sources next to them. "make modules_prepare" would do that
#   too, but it also rewrites .config for the cross compiler.
#   Kbuild warns that the compiler differs from the one in .config (the
#   Jetson's own gcc); the modules come out with the same vermagic and symbol
#   CRCs as a native build.
#   For another JetPack, update L4T_PKG_VER and the two SHA256 values from
#   "apt-cache show <package>=<version>" on a Jetson.
#
#
#   JetPack 7 (--cross --jetpack 7) builds against a kernel and NVIDIA OOT tree
#   compiled from R39.2.2's public sources instead, named by --l4t-env FILE
#   (KEY=VALUE, paths relative to FILE): KDIR, OOT_DIR, KERNEL_RELEASE (uname -r),
#   KERNEL_PKG_VER, OOT_PKG_VER (the matching package versions), CROSS_COMPILE.

set -euo pipefail

step() { echo; echo "=============== $* ==============="; }
die()  { echo "Error: $*" >&2; exit 1; }

BSP="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="${BSP}/Linux_for_Tegra/source"
OUT="${BSP}/out"
KVER="$(uname -r)"
KDIR="/lib/modules/${KVER}/build"
OOT_HDR="${OOT_HDR:-}"
# --cross: the JetPack to build for (R36.4.4) and its header packages.
L4T_PKG_VER=5.15.148-tegra-36.4.4-20250616085344
L4T_REPO=https://repo.download.nvidia.com/jetson/t234/pool/main/n
L4T_DEBS=("nvidia-l4t-kernel-headers 9dde2c9fde69a80279ac1d5edea170c5a67f590423e14b6c86898652118d0521"
          "nvidia-l4t-kernel-oot-headers 0b096c8c4c143b4c464b15a69c5754bf0e22d339c8ab0caab7073b4336cc4cf3")

DO_KO=1
DO_DTBO=1
DO_INSTALL=0
DO_CROSS=0
BOARD="${BOARD:-ES}"	# --board: S5K3LUSX camera board revision (ES | CS)
JETPACK=
JETPACK_FROM=		# how JETPACK was chosen, for the log
L4T_ENV=		# --l4t-env: JetPack 7 cross build (see "Cross build")

DTBOS=(tegra234-p3767-camera-p3768-s5k3lusx-gmsl)

usage() {
	cat <<EOF
Usage: $(basename "$0") [OPTIONS]

  (default)         Build the camera modules and overlays into out/
  --jetpack 6|7     Select JetPack 6 (R36) or 7 (R39); default: detect on board
  --l4t-env FILE    --cross --jetpack 7: l4t.env of a source-built R39 kernel
  --ko-only         Build the kernel modules only
  --dtbo-only       Build the device tree overlays only
  --install         Also install: .ko into /lib/modules/${KVER}/updates
                    (+ depmod), .dtbo into /boot (sudo). Reboot after.
  --cross           Build on an x86 PC for L4T ${L4T_PKG_VER#*-tegra-}
                    (CROSS_COMPILE, default aarch64-linux-gnu-)
  --board ES|CS     Camera board revision (default ES). Picks the serdes
                    bring-up in nv_s5k3lu.ko and the matching dtbo; each
                    build runs only its own camera board.
  -h, --help        Show this help
EOF
}

while [ $# -gt 0 ]; do
	case "$1" in
		--ko-only)   DO_DTBO=0 ;;
		--dtbo-only) DO_KO=0 ;;
		--install)   DO_INSTALL=1 ;;
		--cross)     DO_CROSS=1 ;;
		--board)     shift; BOARD="${1:?--board requires ES or CS}" ;;
		--jetpack)
			case "${2:-}" in
				6|7) JETPACK="$2"; JETPACK_FROM=--jetpack; shift ;;
				*) die "--jetpack requires 6 or 7." ;;
			esac
			;;
		--l4t-env)   shift; L4T_ENV="${1:?--l4t-env requires a file}" ;;
		-h|--help)   usage; exit 0 ;;
		*) echo "Unknown option: $1" >&2; usage; exit 1 ;;
	esac
	shift
done

[ "${DO_KO}" -eq 1 ] || [ "${DO_DTBO}" -eq 1 ] || die "--ko-only and --dtbo-only together build nothing."
case "${BOARD}" in
	ES|CS) ;;
	*) die "--board must be ES or CS, got '${BOARD}'" ;;
esac
[ "${DO_CROSS}" -eq 0 ] || [ "${DO_INSTALL}" -eq 0 ] || die "--install installs on the machine it runs on; not with --cross.
  Copy out/ to the Jetson, or package it: ./package.sh"
[ -z "${L4T_ENV}" ] || { [ "${DO_CROSS}" -eq 1 ] && [ "${JETPACK}" != 6 ]; } || die "--l4t-env is for --cross --jetpack 7."
[ -z "${L4T_ENV}" ] || JETPACK=7
[ "${DO_CROSS}" -eq 0 ] || [ "${JETPACK}" != 7 ] || [ -n "${L4T_ENV}" ] || [ "${DO_KO}" -eq 0 ] \
	|| die "--cross --jetpack 7 needs --l4t-env (see \"Cross build\" at the top of this script)."

# ---------------------------------------------------------------- preflight
step "Preflight checks"

CROSS=()
KCC=cc
if [ "${DO_CROSS}" -eq 0 ]; then
	[ "$(uname -m)" = "aarch64" ] || die "This script runs on the Jetson itself.
  To build on an x86 PC, add --cross."

	# The JetPack the modules are built against, for package.sh.
	KERNEL_PKG_VER=$(dpkg-query -W -f='${Version}' nvidia-l4t-kernel 2>/dev/null || true)
	OOT_PKG_VER=$(dpkg-query -W -f='${Version}' nvidia-l4t-kernel-oot-modules 2>/dev/null || true)
	if [ "${DO_KO}" -eq 1 ]; then
		# Without --jetpack, the installed NVIDIA OOT modules (the kernel side
		# the modules load into) name the JetPack.
		case "${JETPACK}:${OOT_PKG_VER}" in
			:) die "nvidia-l4t-kernel-oot-modules is not installed. Install JetPack's kernel packages:
    sudo apt-get install nvidia-l4t-kernel-oot-modules" ;;
			:*-tegra-36.*) JETPACK=6; JETPACK_FROM="detected from nvidia-l4t-kernel-oot-modules ${OOT_PKG_VER}" ;;
			:*-tegra-39.*) JETPACK=7; JETPACK_FROM="detected from nvidia-l4t-kernel-oot-modules ${OOT_PKG_VER}" ;;
			:*) die "Unsupported L4T (nvidia-l4t-kernel-oot-modules ${OOT_PKG_VER}): JetPack 6 (R36) and 7 (R39.2.2) only." ;;
			7:*-tegra-39.*|6:*-tegra-36.*) ;;
			6:*) die "--jetpack 6 requires L4T R36 kernel packages (installed OOT modules: ${OOT_PKG_VER:-missing})." ;;
			7:*) die "--jetpack 7 requires L4T R39 kernel packages (installed OOT modules: ${OOT_PKG_VER:-missing})." ;;
		esac
		[ -d "${KDIR}" ] || die "${KDIR} is missing. Install the kernel headers:
    sudo apt-get install nvidia-l4t-kernel-headers"
		if [ -z "${OOT_HDR}" ]; then
			OOT_HDR=/usr/src/nvidia/nvidia-oot
			if [ "${JETPACK}" = 7 ] && [ -f /usr/src/nvidia/nvidia-public/Module.symvers ] \
				&& [ -d /usr/src/nvidia/nvidia-public/include ]; then
				OOT_HDR=/usr/src/nvidia/nvidia-public
			fi
		fi
		[ -n "${OOT_HDR}" ] && [ -f "${OOT_HDR}/Module.symvers" ] && [ -d "${OOT_HDR}/include" ] \
			|| die "NVIDIA OOT headers not found (need Module.symvers and include/).
    Install nvidia-l4t-kernel-oot-headers matching the running kernel.
    If already installed, check: dpkg -L nvidia-l4t-kernel-oot-headers
    Set OOT_HDR to its nvidia-public or nvidia-oot directory if necessary."
		echo "  NVIDIA OOT headers: ${OOT_HDR}"
	fi
elif [ "${DO_KO}" -eq 1 ] && [ "${JETPACK}" = 7 ]; then
	[ -f "${L4T_ENV}" ] || die "--l4t-env ${L4T_ENV}: no such file."
	L4T_BASE="$(cd "$(dirname "${L4T_ENV}")" && pwd)"
	env_get() { sed -n "s/^$1=//p" "${L4T_ENV}"; }
	KVER=$(env_get KERNEL_RELEASE)
	KDIR="${L4T_BASE}/$(env_get KDIR)"
	OOT_HDR="${OOT_HDR:-${L4T_BASE}/$(env_get OOT_DIR)}"
	KERNEL_PKG_VER=$(env_get KERNEL_PKG_VER)
	OOT_PKG_VER=$(env_get OOT_PKG_VER)
	[ -n "${KVER}" ] && [ "$(cat "${KDIR}/include/config/kernel.release" 2>/dev/null)" = "${KVER}" ] \
		|| die "${L4T_ENV}: KDIR is not a built kernel ${KVER:-(no KERNEL_RELEASE)}."
	[ -f "${OOT_HDR}/Module.symvers" ] || die "${OOT_HDR}/Module.symvers is missing: build the NVIDIA OOT tree first."
	CROSS_COMPILE="${CROSS_COMPILE:-$(env_get CROSS_COMPILE)}"
	CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}"
	command -v "${CROSS_COMPILE}gcc" >/dev/null || die "${CROSS_COMPILE}gcc is missing. Put the R39 toolchain on PATH or set CROSS_COMPILE."
	CROSS=(CROSS_COMPILE="${CROSS_COMPILE}")
	KCC="${CROSS_COMPILE}gcc"
	echo "  Kernel tree    : ${KDIR}"
elif [ "${DO_KO}" -eq 1 ]; then
	JETPACK=6
	CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}"
	command -v "${CROSS_COMPILE}gcc" >/dev/null || die "${CROSS_COMPILE}gcc is missing. Install a cross compiler:
    sudo apt-get install gcc-aarch64-linux-gnu
  or set CROSS_COMPILE, or build in the cndcam-build image (see README.md)."
	for t in wget sha256sum dpkg-deb modinfo; do
		command -v "${t}" >/dev/null || die "${t} is missing."
	done
	CROSS=(CROSS_COMPILE="${CROSS_COMPILE}")
	KCC="${CROSS_COMPILE}gcc"
	KERNEL_PKG_VER="${L4T_PKG_VER}"
	OOT_PKG_VER="${L4T_PKG_VER}"
fi
if [ "${DO_DTBO}" -eq 1 ]; then
	command -v dtc >/dev/null || die "dtc is missing. Install it:
    sudo apt-get install device-tree-compiler"
	command -v cpp >/dev/null || die "cpp is missing. Install it:
    sudo apt-get install cpp"
fi

# The commit the build comes from, for package.sh: short hash, ".dirty" when
# tracked files have uncommitted changes.
SOURCE=nogit
if git -C "${BSP}" rev-parse -q --verify HEAD >/dev/null 2>&1; then
	SOURCE=$(git -C "${BSP}" rev-parse --short HEAD)
	[ -z "$(git -C "${BSP}" status --porcelain --untracked-files=no)" ] || SOURCE="${SOURCE}.dirty"
fi

mkdir -p "${OUT}"

# ---------------------------------------------------------------- L4T headers
if [ "${DO_CROSS}" -eq 1 ] && [ "${DO_KO}" -eq 1 ] && [ "${JETPACK}" = 6 ]; then
	step "L4T ${L4T_PKG_VER#*-tegra-} header packages"
	L4T="${OUT}/l4t"
	ROOT="${L4T}/${L4T_PKG_VER}"
	mkdir -p "${L4T}"
	if [ ! -f "${ROOT}/.done" ]; then
		rm -rf "${ROOT}"
		for d in "${L4T_DEBS[@]}"; do
			read -r pkg sum <<<"${d}"
			deb="${L4T}/${pkg}_${L4T_PKG_VER}_arm64.deb"
			if [ ! -f "${deb}" ]; then
				wget -nv -O "${deb}.part" \
					"${L4T_REPO}/${pkg}/${pkg}_${L4T_PKG_VER}_arm64.deb" \
					|| die "Download of ${pkg} failed."
				mv "${deb}.part" "${deb}"
			fi
			echo "${sum}  ${deb}" | sha256sum -c --quiet - \
				|| { rm -f "${deb}"; die "${deb##*/}: SHA256 mismatch (removed; run again)."; }
			dpkg-deb -x "${deb}" "${ROOT}"
		done

		# lib/modules/<kver>/build is an absolute link into /usr/src.
		kv=$(ls "${ROOT}/lib/modules")
		kd="${ROOT}$(readlink "${ROOT}/lib/modules/${kv}/build")"
		[ -f "${kd}/Makefile" ] || die "No kernel tree under ${ROOT}."

		# The host tools an external module build runs, rebuilt for this PC.
		# Their generated sources (elfconfig.h, devicetable-offsets.h,
		# parse.tab.c, lex.lex.c) come with the package.
		HOSTCC="${HOSTCC:-gcc}"
		"${HOSTCC}" -O2 -o "${kd}/scripts/basic/fixdep" "${kd}/scripts/basic/fixdep.c"
		"${HOSTCC}" -O2 -o "${kd}/scripts/mod/modpost" \
			"${kd}/scripts/mod/"{modpost,file2alias,sumversion}.c
		"${HOSTCC}" -O2 -I"${kd}/scripts/genksyms" -o "${kd}/scripts/genksyms/genksyms" \
			"${kd}/scripts/genksyms/"{genksyms,parse.tab,lex.lex}.c
		touch "${ROOT}/.done"
	fi
	KVER=$(ls "${ROOT}/lib/modules")
	KDIR="${ROOT}$(readlink "${ROOT}/lib/modules/${KVER}/build")"
	OOT_HDR="${ROOT}/usr/src/nvidia/nvidia-oot"
	[ -f "${OOT_HDR}/Module.symvers" ] || die "${OOT_HDR}/Module.symvers is missing."
	echo "  ${KDIR#${BSP}/}"
fi

echo "  Kernel         : ${KVER}"
[ -z "${JETPACK}" ] || echo "  JetPack        : ${JETPACK}${JETPACK_FROM:+ (${JETPACK_FROM})}"
[ "${DO_CROSS}" -eq 0 ] || [ "${DO_KO}" -eq 0 ] || echo "  Compiler       : ${KCC} ($("${KCC}" -dumpfullversion))"
echo "  Source         : ${SOURCE}"
echo "  Board          : ${BOARD} (camera board revision)"
echo "  Output         : ${OUT}"

# ---------------------------------------------------------------- modules
if [ "${DO_KO}" -eq 1 ]; then
	# Kbuild writes objects next to the sources, so build from a copy rather
	# than littering the tracked tree. The layout under out/nvidia-oot mirrors
	# the repository, which the include paths below rely on.
	step "Copy module sources"
	if [ "${JETPACK}" = 7 ]; then
		case "${OOT_PKG_VER}" in
			*-tegra-39.2.2-*) R39_RELEASE=39.2.2 ;;
			*) die "Unsupported NVIDIA OOT release: ${OOT_PKG_VER}. Only R39.2.2 is supported." ;;
		esac
		R39_SRC="${SRC}/r${R39_RELEASE}/nvidia-oot"
		[ -f "${R39_SRC}/drivers/media/platform/tegra/camera/Makefile" ] \
			|| die "Bundled NVIDIA R${R39_RELEASE} camera sources are missing: ${R39_SRC}"
		echo "  NVIDIA OOT sources: ${R39_SRC}"
		rsync -a --delete "${R39_SRC}/" "${OUT}/nvidia-oot/"
		rsync -a "${SRC}/nvidia-oot/drivers/media/i2c/" "${OUT}/nvidia-oot/drivers/media/i2c/"
		# ISP and CoE modules are supplied by the installed NVIDIA BSP.
		sed -i -E '/^obj-m \+= (tests\/|tegra-capture-(isp|coe)\.o)$/d' \
			"${OUT}/nvidia-oot/drivers/media/platform/tegra/camera/Makefile"
	else
		rsync -a --delete "${SRC}/nvidia-oot/" "${OUT}/nvidia-oot/"
	fi

	I2C="${OUT}/nvidia-oot/drivers/media/i2c"
	CAM="${OUT}/nvidia-oot/drivers/media/platform/tegra/camera"

	# nvidia/conftest.h is generated per kernel by NVIDIA's conftest scripts;
	# the OOT headers package does not ship it.
	step "conftest"
	CT="${OUT}/conftest"
	rm -rf "${CT}"
	mkdir -p "${CT}/nvidia"
	cp -a "${OUT}/nvidia-oot/scripts/conftest/"* "${CT}/nvidia/"
	make -s -j"$(nproc)" ARCH=arm64 CC="${KCC}" \
		src="${CT}/nvidia" obj="${CT}/nvidia" \
		NV_KERNEL_SOURCES="${KDIR}" NV_KERNEL_OUTPUT="${KDIR}" \
		-f "${CT}/nvidia/Makefile" > "${OUT}/conftest.log" 2>&1 \
		|| { tail -20 "${OUT}/conftest.log"; die "conftest failed (log: ${OUT}/conftest.log)"; }
	[ -f "${CT}/nvidia/conftest.h" ] || die "conftest.h was not generated."
	echo "  OK  ${CT}/nvidia/conftest.h"

	# Shared by both builds. The include paths mirror what nvidia-oot/Makefile
	# and nvidia-oot/drivers/Makefile add in a full tree build.
	#
	# The parent Makefiles of a full build also add compiler flags through
	# subdir-ccflags-y, which an M=<dir> build never reads. Without
	# -DCONFIG_V4L2_ASYNC in particular, tegra-camera.ko compiles out its
	# async notifier and every sensor fails to register (-524).
	# The R39 nvidia-public headers guard the Jetson camera trace events
	# with NV_IS_L4T. External module builds must pass the platform flag
	# to both the trace point definition and its callers.
	OOT_CFLAGS="-Werror -Wmissing-prototypes"
	if [ "${JETPACK}" = 7 ]; then
		OOT_CFLAGS+=" -DNV_IS_L4T"
	fi
	for c in V4L2_ASYNC V4L2_FWNODE VIDEOBUF2_DMA_CONTIG; do	# drivers/media/Makefile
		! grep -qE "^CONFIG_${c}=[ym]$" "${KDIR}/.config" || OOT_CFLAGS+=" -DCONFIG_${c}"
	done
	! grep -q '^CONFIG_TEGRA_VIRTUALIZATION=y$' "${KDIR}/.config" \
		|| OOT_CFLAGS+=" -DCONFIG_TEGRA_VIRTUALIZATION"
	echo "  KCFLAGS: ${OOT_CFLAGS}"

	KMAKE=(make -j"$(nproc)" ARCH=arm64 "${CROSS[@]}" -C "${KDIR}"
		CONFIG_TEGRA_OOT_MODULE=m
		srctree.nvidia-oot="${OUT}/nvidia-oot"
		NOSTDINC_FLAGS="-I${OOT_HDR}/include -I${CT} -I${OUT}/nvidia-oot/drivers/video/tegra/host/"
		KCFLAGS="${OOT_CFLAGS}"
		BOARD="${BOARD}")

	step "Build tegra-camera.ko"
	CAM_SYMVERS="${OOT_HDR}/Module.symvers"
	if [ "${JETPACK}" = 7 ]; then
		# Keep the stock symbols from the separately built ISP/CoE modules.
		CAM_SYMVERS="${OUT}/Module.symvers.stock"
		awk -F'\t' '$3 !~ /(^|\/)tegra-camera$/' "${OOT_HDR}/Module.symvers" > "${CAM_SYMVERS}"
	fi
	"${KMAKE[@]}" M="${CAM}" KBUILD_EXTRA_SYMBOLS="${CAM_SYMVERS}" modules
	[ -f "${CAM}/tegra-camera.ko" ] || die "tegra-camera.ko was not produced."

	# The sensors link against tegra-camera. Resolve those symbols from the
	# module just built rather than the stock one in the headers package:
	# drop the stock tegra-camera entries and append ours.
	SYMVERS="${OUT}/Module.symvers.merged"
	awk -F'\t' '$3 !~ /(^|\/)tegra-camera$/' "${OOT_HDR}/Module.symvers" > "${SYMVERS}"
	cat "${CAM}/Module.symvers" >> "${SYMVERS}"

	step "Build sensor drivers"
	"${KMAKE[@]}" M="${I2C}" KBUILD_EXTRA_SYMBOLS="${SYMVERS}" modules

	KOS=("${CAM}/tegra-camera.ko"
	     "${I2C}/nv_s5k3lu.ko")
	for ko in "${KOS[@]}"; do
		[ -f "${ko}" ] || die "${ko} was not produced."
		echo "  $(modinfo -F vermagic "${ko}" | cut -d' ' -f1)  ${ko#${BSP}/}"
	done
	echo "${SOURCE}" > "${OUT}/.source.ko"
	echo "${BOARD}" > "${OUT}/.board.ko"
	printf 'KERNEL_RELEASE=%s\nKERNEL_PKG_VER=%s\nOOT_PKG_VER=%s\n' \
		"${KVER}" "${KERNEL_PKG_VER}" "${OOT_PKG_VER}" > "${OUT}/.l4t"
fi

# ---------------------------------------------------------------- overlays
if [ "${DO_DTBO}" -eq 1 ]; then
	# The same preprocess + dtc steps kernel-devicetree's Makefile.lib runs
	# for a full build, with the include paths of generic-dts/Makefile that
	# these overlays actually reach.
	step "Build device tree overlays"
	HW="${SRC}/hardware/nvidia"
	OVL="${HW}/t23x/nv-public/overlay"
	DTC_INCLUDE=("${HW}/t23x/nv-public/include/kernel"
	             "${HW}/t23x/nv-public/include/platforms"
	             "${HW}/t23x/nv-public")
	DTBO_OUT="${OUT}/dtbo"
	mkdir -p "${DTBO_OUT}"

	for name in "${DTBOS[@]}"; do
		pre="${DTBO_OUT}/${name}.dts.tmp"
		cpp -nostdinc "${DTC_INCLUDE[@]/#/-I}" \
			-DLINUX_VERSION=600 -DTEGRA_HOST1X_DT_VERSION=2 \
			-DS5K3LU_BOARD_${BOARD} \
			-undef -D__DTS__ -x assembler-with-cpp \
			-o "${pre}" "${OVL}/${name}.dts"
		dtc -q -@ -b 0 -I dts -O dtb -i "${OVL}" "${DTC_INCLUDE[@]/#/-i}" \
			-o "${DTBO_OUT}/${name}.dtbo" "${pre}"
		rm -f "${pre}"
		echo "  ${DTBO_OUT#${BSP}/}/${name}.dtbo"
	done
	echo "${SOURCE}" > "${OUT}/.source.dtbo"
	echo "${BOARD}" > "${OUT}/.board.dtbo"
fi

# ---------------------------------------------------------------- install
if [ "${DO_INSTALL}" -eq 1 ]; then
	step "Install"

	if [ "${DO_KO}" -eq 1 ]; then
		# updates/ is searched before the in-tree locations, so these
		# override the stock modules from the JetPack packages.
		DEST="/lib/modules/${KVER}/updates/drivers/media"
		sudo install -D -m 0644 "${CAM}/tegra-camera.ko" "${DEST}/platform/tegra/camera/tegra-camera.ko"
		sudo install -D -m 0644 "${I2C}/nv_s5k3lu.ko" "${DEST}/i2c/nv_s5k3lu.ko"
		sudo depmod -a "${KVER}"
		echo "  Installed modules into ${DEST}/"
	fi

	if [ "${DO_DTBO}" -eq 1 ]; then
		for name in "${DTBOS[@]}"; do
			sudo install -m 0644 "${DTBO_OUT}/${name}.dtbo" "/boot/${name}.dtbo"
		done
		echo "  Installed overlays into /boot/"
		# Which overlay is applied is a per-board choice made in extlinux.conf;
		# this script does not edit it. Show what is configured.
		CONF=/boot/extlinux/extlinux.conf
		if grep -q '^[[:space:]]*OVERLAYS' "${CONF}" 2>/dev/null; then
			echo "  ${CONF}: $(grep -m1 '^[[:space:]]*OVERLAYS' "${CONF}" | sed 's/^[[:space:]]*//')"
		else
			echo "  ${CONF} has no OVERLAYS line. Add one to the boot entry, e.g.:"
			echo "    OVERLAYS /boot/${DTBOS[0]}.dtbo"
		fi
	fi
	echo "  Reboot to apply (tegra-camera and the overlays only change at boot)."
fi

step "Done"
