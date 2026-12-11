#!/bin/bash
# Package the camera modules and overlay built by build_camera.sh into a .deb
# for distribution. Run where build_camera.sh ran: on the Jetson, or on the
# PC after a --cross build.
#
#   ./build_camera.sh && ./package.sh
#   ./build_camera.sh --cross && ./package.sh
#   ./package.sh --deploy <user>@<board>   also install it on a board over ssh
#   -> out/cndcam-camera_l4t<release>_<ES|CS>_arm64.deb
#      (no version in the file name; dpkg-deb -f <deb> Version shows it)
#
# On the target:
#   sudo apt install ./cndcam-camera_l4t36.4_ES_arm64.deb
#   sudo apt remove cndcam-camera          (restores NVIDIA's tegra-camera.ko)
#
# Camera board
#   build_camera.sh --board ES|CS records the board in out/.board.ko and
#   out/.board.dtbo; both must agree. The driver source is the same for both,
#   so the version is too; the board is named in the package description
#   (dpkg -s cndcam-camera). Output built before --board existed counts as ES.
#
# Version
#   The driver version is MODULE_VERSION of nv_s5k3lu.ko. When the commit the
#   modules were built from carries the tag v<version> and the tree was clean,
#   the package gets that version as is. Anything else is a development build
#   and gets "~git<hash>", which dpkg sorts below the release of the same
#   number, so the release replaces it on upgrade.
#
# Kernel
#   The modules only load on the exact kernel and OOT module set they were
#   built against, so the package depends on those versions of
#   nvidia-l4t-kernel and nvidia-l4t-kernel-oot-modules with "=" (recorded by
#   build_camera.sh in out/.l4t: the installed ones on the Jetson, the header
#   packages' with --cross). apt then
#   refuses to install it on another JetPack, and refuses a JetPack upgrade
#   that would leave it behind.
#   Exception: L4T_COMPAT below lists releases whose kernel and OOT module
#   ABI (Module.symvers) and NVIDIA camera modules (tegra-camera, nvhost-vi5,
#   nvcsi, capture, rtcpu) are identical. A build against one of them depends
#   on any of them ("= A | = B") and is named l4t<major.minor>.
#
# tegra-camera.ko
#   nvidia-l4t-kernel-oot-modules owns the stock tegra-camera.ko at the same
#   path. preinst diverts it to tegra-camera.ko.distrib, which depmod ignores;
#   removing this package puts it back.
#
# extlinux.conf is not edited. postinst reports whether the default boot
# entry applies the overlay, and how to add it if not.
#
# Deploy
#   --deploy copies the package to the board with scp and installs it there
#   with dpkg -i (sudo on the board asks for its password), --reboot reboots
#   it afterwards. The copy goes to /tmp on the board and is deleted after
#   the install: /tmp exists and is writable on every Jetson, and nothing of
#   it is needed after dpkg has run. DEPLOY_DIR=<dir on the board> puts it
#   there instead (made if missing) and keeps it, e.g. to reinstall later.
#   dpkg -i always replaces what is installed, whatever the
#   versions: development builds of one commit share a version string (e.g.
#   ~git<hash>.dirty), which apt would treat as already installed, and an
#   older build can be put back. The dependencies are still checked.
#   It uses this machine's ssh setup; with the docker build, run package.sh
#   on the host, not in the container.

set -euo pipefail

step() { echo; echo "=============== $* ==============="; }
die()  { echo "Error: $*" >&2; exit 1; }

BSP="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${BSP}/out"
PKG=cndcam-camera

# Maintainer field of the package, "Name <email>" of whoever builds it.
# There is no default: set it here, or per run with MAINTAINER="Name <email>"
# in the environment (which wins).
DEFAULT_MAINTAINER=""

CAM_KO="${OUT}/nvidia-oot/drivers/media/platform/tegra/camera/tegra-camera.ko"
SENSOR_KO="${OUT}/nvidia-oot/drivers/media/i2c/nv_s5k3lu.ko"
DTBO=tegra234-p3767-camera-p3768-s5k3lusx-gmsl.dtbo

usage() {
	cat <<EOF
Usage: $(basename "$0") [OPTIONS]

  (default)         Package out/ into out/${PKG}_l4t<release>_<board>_arm64.deb
  --deploy [USER@]HOST
                    Then copy it to HOST and install it there (ssh, sudo)
  --reboot          With --deploy: reboot HOST after installing
  -h, --help        Show this help

  The Maintainer field is required: MAINTAINER="Name <email>" in the
  environment, or DEFAULT_MAINTAINER at the top of this script.
EOF
}

DEPLOY=
REBOOT=0

while [ $# -gt 0 ]; do
	case "$1" in
		--deploy)  [ $# -ge 2 ] || die "--deploy needs [USER@]HOST."
		           DEPLOY="$2"; shift ;;
		--reboot)  REBOOT=1 ;;
		-h|--help) usage; exit 0 ;;
		*) echo "Unknown option: $1" >&2; usage; exit 1 ;;
	esac
	shift
done

[ "${REBOOT}" -eq 0 ] || [ -n "${DEPLOY}" ] || die "--reboot needs --deploy."

# ---------------------------------------------------------------- preflight
step "Preflight checks"

if [ -n "${DEPLOY}" ]; then
	command -v scp >/dev/null && command -v ssh >/dev/null || die "ssh/scp are missing; needed for --deploy."
fi

command -v dpkg-deb >/dev/null || die "dpkg-deb is missing."
for f in "${CAM_KO}" "${SENSOR_KO}" "${OUT}/dtbo/${DTBO}"; do
	[ -f "${f}" ] || die "${f#${BSP}/} is missing. Run ./build_camera.sh first."
done

SOURCE=$(cat "${OUT}/.source.ko" 2>/dev/null || true)
[ -n "${SOURCE}" ] || die "out/.source.ko is missing; out/ predates this script. Rebuild: ./build_camera.sh"
[ "$(cat "${OUT}/.source.dtbo" 2>/dev/null || true)" = "${SOURCE}" ] || die "out/ holds modules and overlays built from different commits.
  Rebuild both together: ./build_camera.sh"

BOARD_KO=$(cat "${OUT}/.board.ko" 2>/dev/null || echo ES)
BOARD_DTBO=$(cat "${OUT}/.board.dtbo" 2>/dev/null || echo ES)
[ "${BOARD_KO}" = "${BOARD_DTBO}" ] || die "out/ holds modules for camera board ${BOARD_KO} and overlays for ${BOARD_DTBO}.
  Rebuild both together: ./build_camera.sh --board <ES|CS>"
BOARD="${BOARD_KO}"
case "${BOARD}" in
	ES|CS) ;;
	*) die "out/.board.ko names an unknown camera board '${BOARD}'" ;;
esac

KVER=$(modinfo -F vermagic "${CAM_KO}" | cut -d' ' -f1)
[ -n "${KVER}" ] || die "tegra-camera.ko has no vermagic."
[ "$(modinfo -F vermagic "${SENSOR_KO}" | cut -d' ' -f1)" = "${KVER}" ] \
	|| die "tegra-camera.ko and nv_s5k3lu.ko were built for different kernels."

VERSION=$(modinfo -F version "${SENSOR_KO}")
[ -n "${VERSION}" ] || die "nv_s5k3lu.ko has no MODULE_VERSION."

# The JetPack the modules were built against.
KERNEL_PKG_VER=$(sed -n 's/^KERNEL_PKG_VER=//p' "${OUT}/.l4t" 2>/dev/null || true)
OOT_PKG_VER=$(sed -n 's/^OOT_PKG_VER=//p' "${OUT}/.l4t" 2>/dev/null || true)
KERNEL_RELEASE=$(sed -n 's/^KERNEL_RELEASE=//p' "${OUT}/.l4t" 2>/dev/null || true)
[ -n "${KERNEL_PKG_VER}" ] && [ -n "${OOT_PKG_VER}" ] \
	|| die "out/.l4t does not name the JetPack the modules were built against. Rebuild: ./build_camera.sh"
# The package version names the BSP separately from the kernel release.
# R39 packages may omit the Ubuntu ABI number found in modinfo's vermagic.
[[ "${KERNEL_PKG_VER}" =~ ^([0-9]+\.[0-9]+\.[0-9]+(-[0-9]+)?-tegra)-([0-9]+\.[0-9]+\.[0-9]+)-.+$ ]] \
	|| die "Unrecognized nvidia-l4t-kernel version: ${KERNEL_PKG_VER}"
PKG_KERNEL_RELEASE="${BASH_REMATCH[1]}"
L4T="${BASH_REMATCH[3]}"
if [ -n "${KERNEL_RELEASE}" ]; then
	[ "${KVER}" = "${KERNEL_RELEASE}" ] \
		|| die "The modules are for ${KVER}, but the build targeted ${KERNEL_RELEASE}. Rebuild: ./build_camera.sh"
elif [ "${KVER}" != "${PKG_KERNEL_RELEASE}" ]; then
	die "out/.l4t is missing the kernel release for ${KVER}. Rebuild: ./build_camera.sh"
fi
if [ "${KVER}" != "${PKG_KERNEL_RELEASE}" ]; then
	[[ "${KVER}" =~ ^([0-9]+\.[0-9]+\.[0-9]+)-[0-9]+-tegra$ && \
	   "${PKG_KERNEL_RELEASE}" = "${BASH_REMATCH[1]}-tegra" ]] \
		|| die "The modules are for ${KVER}, but nvidia-l4t-kernel is ${KERNEL_PKG_VER}. Rebuild: ./build_camera.sh"
fi

# Interchangeable L4T releases (<release>-<build>, as in the package
# versions), compared against each other's nvidia-l4t-kernel(-headers) and
# -oot-modules/-oot-headers packages. Add a release only after that check.
L4T_COMPAT="36.4.4-20250616085344 36.4.7-20250918154033"
# The kernel (uname -r) of each release; R39 package versions leave out its
# ABI number (6.8.12-tegra-39.2.2-... runs 6.8.12-1029-tegra).
L4T_KERNELS="36.4.4:5.15.148-tegra 36.4.7:5.15.148-tegra 39.2.2:6.8.12-1029-tegra"
for e in ${L4T_KERNELS}; do
	[ "${e%%:*}" != "${L4T}" ] || [ "${e#*:}" = "${KVER}" ] \
		|| die "L4T ${L4T} runs kernel ${e#*:}, but the modules are for ${KVER}. Rebuild: ./build_camera.sh"
done
kdep() {	# PACKAGE BUILT_VERSION -> Depends entry for PACKAGE
	local v alt=""
	if [ "${COMPAT}" -eq 1 ]; then
		for v in ${L4T_COMPAT}; do alt+="${alt:+ | }$1 (= ${KVER}-${v})"; done
		echo "${alt}"
	else
		echo "$1 (= $2)"
	fi
}
COMPAT=0
L4T_ALL="${L4T}"
for v in ${L4T_COMPAT}; do
	[ "${KERNEL_PKG_VER}" = "${KVER}-${v}" ] && [ "${OOT_PKG_VER}" = "${KVER}-${v}" ] && COMPAT=1
done
if [ "${COMPAT}" -eq 1 ]; then
	L4T_ALL=$(for v in ${L4T_COMPAT}; do printf '%s, ' "${v%%-*}"; done)
	L4T_ALL="${L4T_ALL%, }"
	L4T="${L4T%.*}"		# 36.4.4 -> 36.4: the package name
fi

# Release only when the build came from the commit tagged v<version>, clean.
HASH="${SOURCE%.dirty}"
TAG_COMMIT=$(git -C "${BSP}" rev-parse -q --verify "refs/tags/v${VERSION}^{commit}" 2>/dev/null || true)
SRC_COMMIT=$(git -C "${BSP}" rev-parse -q --verify "${HASH}^{commit}" 2>/dev/null || true)
if [ "${SOURCE}" = "${HASH}" ] && [ -n "${TAG_COMMIT}" ] && [ "${TAG_COMMIT}" = "${SRC_COMMIT}" ]; then
	UPSTREAM="${VERSION}"
	KIND=release
else
	UPSTREAM="${VERSION}~git${HASH}"
	[ "${SOURCE}" = "${HASH}" ] || UPSTREAM="${UPSTREAM}.dirty"
	KIND=development
fi
REVISION="l4t${L4T}"
DEBVER="${UPSTREAM}-${REVISION}"

MAINTAINER="${MAINTAINER:-${DEFAULT_MAINTAINER}}"
[ -n "${MAINTAINER}" ] || die "No maintainer set. Run with MAINTAINER=\"Name <email>\" ./$(basename "$0"),
  or set DEFAULT_MAINTAINER at the top of $(basename "$0")."
[[ "${MAINTAINER}" =~ ^[^\<]+\ \<[^@\>]+@[^\>]+\>$ ]] || die "Maintainer '${MAINTAINER}' is not 'Name <email>'.
  Set DEFAULT_MAINTAINER in $(basename "$0"), or MAINTAINER=\"Name <email>\"."

# The file name leaves the version out, so it stays the same from build to
# build; the version is in the package itself.
DEB="${OUT}/${PKG}_${REVISION}_${BOARD}_arm64.deb"

echo "  Package        : ${PKG} ${DEBVER} (${KIND})"
echo "  Driver         : ${VERSION}, source ${SOURCE}"
echo "  Camera board   : ${BOARD}"
echo "  Kernel         : ${KVER} (L4T ${L4T_ALL})"
[ "${KIND}" = release ] || echo "  Note: not a release build. Tag the commit v${VERSION} and rebuild from a clean tree for one."

# ---------------------------------------------------------------- stage
step "Stage"

# /lib is a symlink to /usr/lib on JetPack 6, and dpkg tracks the
# nvidia-l4t-kernel-oot-modules files under /usr/lib. Use the same path, or
# the diversion below would not match.
MODDIR="/usr/lib/modules/${KVER}/updates/drivers/media"
CAM_PATH="${MODDIR}/platform/tegra/camera/tegra-camera.ko"
SENSOR_PATH="${MODDIR}/i2c/nv_s5k3lu.ko"

ROOT="${OUT}/pkg"
rm -rf "${ROOT}"
install -D -m 0644 "${CAM_KO}"           "${ROOT}${CAM_PATH}"
install -D -m 0644 "${SENSOR_KO}"        "${ROOT}${SENSOR_PATH}"
install -D -m 0644 "${OUT}/dtbo/${DTBO}" "${ROOT}/boot/${DTBO}"

DOC="${ROOT}/usr/share/doc/${PKG}"
mkdir -p "${DOC}"
cat > "${DOC}/copyright" <<EOF
${PKG}: S5K3LUSX GMSL2 camera driver for Jetson Orin Nano (L4T ${L4T_ALL})

tegra-camera.ko and nv_s5k3lu.ko are derived from NVIDIA's Jetson Linux
out-of-tree kernel sources.

License: GPL-2.0-only
 The full text of the license is in /usr/share/common-licenses/GPL-2.
EOF

mkdir -p "${ROOT}/DEBIAN"
cat > "${ROOT}/DEBIAN/control" <<EOF
Package: ${PKG}
Version: ${DEBVER}
Architecture: arm64
Maintainer: ${MAINTAINER}
Section: kernel
Priority: optional
Depends: $(kdep nvidia-l4t-kernel "${KERNEL_PKG_VER}"), $(kdep nvidia-l4t-kernel-oot-modules "${OOT_PKG_VER}"), kmod
Installed-Size: $(du -sk --exclude=DEBIAN "${ROOT}" | cut -f1)
Description: S5K3LUSX GMSL2 camera driver for Jetson Orin Nano
 nv_s5k3lu.ko ${VERSION} for the ${BOARD} camera board, the tegra-camera.ko it
 needs and the ${DTBO%.dtbo} device tree overlay,
 built for kernel ${KVER} (L4T ${L4T_ALL}), source ${SOURCE}.
EOF

# Shared by the maintainer scripts.
COMMON="PKG=${PKG}
KVER=${KVER}
CAM_PATH=${CAM_PATH}
DTBO=/boot/${DTBO}
CONF=/boot/extlinux/extlinux.conf

# Exit 0 when the DEFAULT entry of extlinux.conf applies \$DTBO.
default_has_overlay() {
	[ -f \"\$CONF\" ] || return 1
	awk -v dtbo=\"\$DTBO\" '
		\$1 == \"DEFAULT\" { def = \$2 }
		\$1 == \"LABEL\"   { label = \$2 }
		\$1 == \"OVERLAYS\" && label == def {
			n = split(\$2, o, \",\")
			for (i = 1; i <= n; i++) if (o[i] == dtbo) found = 1
		}
		END { exit !found }' \"\$CONF\"
}"

cat > "${ROOT}/DEBIAN/preinst" <<EOF
#!/bin/sh
set -e
${COMMON}

case "\$1" in
	install|upgrade)
		dpkg-divert --package "\$PKG" --add --rename \\
			--divert "\$CAM_PATH.distrib" "\$CAM_PATH"
		;;
esac
EOF

cat > "${ROOT}/DEBIAN/postinst" <<EOF
#!/bin/sh
set -e
${COMMON}

if [ "\$1" = configure ]; then
	depmod -a "\$KVER"
	if default_has_overlay; then
		echo "\$PKG: \$CONF applies \$DTBO."
	else
		echo "\$PKG: the default boot entry in \$CONF does not apply the camera overlay."
		echo "  Add it to the OVERLAYS line of that entry (comma-separated with others):"
		echo "    OVERLAYS \$DTBO"
	fi
	echo "\$PKG: reboot to load the new driver."
fi
EOF

cat > "${ROOT}/DEBIAN/prerm" <<EOF
#!/bin/sh
set -e
${COMMON}

if [ "\$1" = remove ] && default_has_overlay; then
	echo "\$PKG: \$CONF still lists \$DTBO; remove it from OVERLAYS."
fi
EOF

cat > "${ROOT}/DEBIAN/postrm" <<EOF
#!/bin/sh
set -e
${COMMON}

case "\$1" in
	remove|abort-install|disappear)
		dpkg-divert --package "\$PKG" --remove --rename \\
			--divert "\$CAM_PATH.distrib" "\$CAM_PATH"
		[ ! -d "/lib/modules/\$KVER" ] || depmod -a "\$KVER"
		echo "\$PKG: NVIDIA's tegra-camera.ko is back. Reboot to load it."
		;;
esac
EOF

chmod 0755 "${ROOT}"/DEBIAN/{preinst,postinst,prerm,postrm}
(cd "${ROOT}" && find . -path ./DEBIAN -prune -o -type f -printf '%P\0' | xargs -0 md5sum) > "${ROOT}/DEBIAN/md5sums"

# ---------------------------------------------------------------- build
step "Build package"
dpkg-deb --root-owner-group -Zxz --build "${ROOT}" "${DEB}.tmp" >/dev/null
mv -f -- "${DEB}.tmp" "${DEB}"
rm -rf "${ROOT}"

dpkg-deb --info "${DEB}" | sed -n '/Package:/,$p'
dpkg-deb --contents "${DEB}" | awk '$NF !~ /\/$/ {print "  " $NF}'
echo
echo "  ${DEB#${BSP}/} ($(du -h "${DEB}" | cut -f1))"

# ---------------------------------------------------------------- deploy
if [ -n "${DEPLOY}" ]; then
	step "Deploy to ${DEPLOY}"
	DEPLOY_DIR="${DEPLOY_DIR:-/tmp}"
	[[ "${DEPLOY_DIR}" =~ ^/[A-Za-z0-9_./-]*$ ]] || die "DEPLOY_DIR must be an absolute path (letters, digits, _ . / -): ${DEPLOY_DIR}"
	REMOTE="${DEPLOY_DIR%/}/${DEB##*/}"
	[ "${DEPLOY_DIR}" = /tmp ] || ssh "${DEPLOY}" "mkdir -p '${DEPLOY_DIR}'" || die "Cannot make ${DEPLOY_DIR} on ${DEPLOY}."
	scp -q "${DEB}" "${DEPLOY}:${REMOTE}" || die "Copy to ${DEPLOY} failed."
	echo "  Copied to ${DEPLOY}:${REMOTE}"

	# One session, so sudo asks for the password once. The reboot is
	# scheduled a few seconds out, so the session ends with dpkg's status
	# before the board goes down and drops the connection.
	CMD="sudo dpkg -i '${REMOTE}'; rc=\$?"
	[ "${DEPLOY_DIR}" != /tmp ] || CMD+="; rm -f '${REMOTE}'"
	[ "${REBOOT}" -eq 0 ] || CMD+="; [ \$rc -ne 0 ] || { echo '  Rebooting in 3 s'; sudo systemd-run --quiet --on-active=3 systemctl reboot; }"
	CMD+="; exit \$rc"
	# A terminal for sudo's password prompt, when there is one.
	TTY=()
	[ ! -t 0 ] || TTY=(-t)
	ssh "${TTY[@]}" "${DEPLOY}" "${CMD}" || die "Install on ${DEPLOY} failed."

	[ "${REBOOT}" -eq 1 ] || echo "  Reboot ${DEPLOY} to apply, or add --reboot."
fi

step "Done"
