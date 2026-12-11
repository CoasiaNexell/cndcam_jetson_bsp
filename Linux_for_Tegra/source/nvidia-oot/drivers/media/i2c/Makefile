# SPDX-License-Identifier: GPL-2.0-only
#
# Sensor drivers built by build_camera.sh.

obj-m += nv_s5k3lu.o

# S5K3LUSX camera board revision, read by s5k3lu_serdes.h (build_camera.sh
# --board). Must match the BOARD the s5k3lusx-gmsl overlay is built with.
BOARD ?= ES
ifeq ($(filter ES CS,$(BOARD)),)
$(error BOARD must be ES or CS, got "$(BOARD)")
endif
CFLAGS_nv_s5k3lu.o += -DS5K3LU_BOARD_$(BOARD)
