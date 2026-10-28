#!/bin/sh
# Host-side check of mic_node.ino (macOS/Linux, needs clang++ or g++ and Python with numpy):
#  1. syntax/type check of the sketch against minimal ESP32 stub headers (both jumper variants)
#  2. builds the sketch's real frame + CRC code on the host and checks the bytes are identical to
#     protocol.encode_frame (proves firmware and Python parser agree on the wire format)
# This does NOT replace compiling for the ESP32 in the Arduino IDE.
set -e
cd "$(dirname "$0")"
CXX=${CXX:-clang++}
for J in 1 0; do
  sed "s/#define NODE_HAS_JUMPER 1/#define NODE_HAS_JUMPER $J/" ../../mic_node/mic_node.ino > /tmp/_mn_$J.cpp
  $CXX -std=gnu++17 -fsyntax-only -Wall -Wextra -Wno-unused-parameter -Istubs -x c++ /tmp/_mn_$J.cpp
  echo "syntax OK (NODE_HAS_JUMPER $J)"
done
$CXX -std=gnu++17 -Istubs -Wno-unused-function -o /tmp/_fw_frame_test fw_frame_test.cpp
/tmp/_fw_frame_test > /tmp/_fw_frames.bin
${PYTHON:-python3} - <<'PY'
import sys; sys.path.insert(0, "../..")
import numpy as np, protocol
b = open("/tmp/_fw_frames.bin", "rb").read()
fr = protocol.FrameParser().feed(b)
assert len(fr) == 3, len(fr)
i = np.arange(768)
for k, f in enumerate(fr):
    exp = ((i * 37 + k * 11) % 20000 - 10000).reshape(256, 3).astype(np.int16)
    ref = protocol.encode_frame(1000 + k, exp, fs=f.fs, flags=4, dropped=5 + k, t_us=123456 + k)
    assert ref == b[k * len(ref):(k + 1) * len(ref)], "frame bytes differ"
print("firmware frames byte-identical to protocol.encode_frame: OK")
PY
