# NVIDIA Jetson Linux R39.2.2 camera sources

Extracted from the official `kernel_oot_modules_src.tbz2` distributed inside
NVIDIA's Jetson Linux R39.2.2 `public_sources.tbz2`.

The kernel OOT archive SHA-256 is `9763e92e861af14df4c7ecbf50e79e1ee4979bf5bb1ebb95fc6d49ad0319e331`.

Included directories contain the camera core, mipical, NVCSI and camera headers,
and conftest scripts used by this repository's external module build.
NVIDIA source files retain their original copyright and SPDX license notices.
The bundled `vi/graph.c` and `vi/vi5_fops.c` include the camera changes for
preferred video device numbers, 256-byte stride alignment, and capture error
diagnostics. `build_camera.sh` copies these modified sources for compilation.
Sensor sources are supplied from the repository's common `source/nvidia-oot` tree.
