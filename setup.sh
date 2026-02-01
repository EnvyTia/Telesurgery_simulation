#!/usr/bin/env bash
set -e

# === KONFIGURASI ===
NS3_LTE_DIR="$HOME/ns-allinone-3.43/ns-3.43/src/lte"
MODEL_DIR="$NS3_LTE_DIR/model"
CMAKE_FILE="$NS3_LTE_DIR/CMakeLists.txt"

SRC_CC="hnns-ff-mac-scheduler.cc"
SRC_H="hnns-ff-mac-scheduler.h"

# === CEK FILE SUMBER ===
for f in "$SRC_CC" "$SRC_H"; do
  if [ ! -f "$f" ]; then
    echo "File $f tidak ditemukan di directory saat ini"
    exit 1
  fi
done

# === COPY FILE ===
echo "Copy file ke $MODEL_DIR"
cp "$SRC_CC" "$SRC_H" "$MODEL_DIR/"

# === TAMBAH KE CMakeLists.txt (AMAN, TANPA DUPLIKAT) ===
echo "Update CMakeLists.txt"

# Tambah source file
grep -q "model/$SRC_CC" "$CMAKE_FILE" || \
sed -i "/set(source_files/,/)/ s|)|    model/$SRC_CC\n)|" "$CMAKE_FILE"

# Tambah header file
grep -q "model/$SRC_H" "$CMAKE_FILE" || \
sed -i "/set(header_files/,/)/ s|)|    model/$SRC_H\n)|" "$CMAKE_FILE"

echo "Selesai"
echo "Jangan lupa rebuild ns-3:"
echo "    ./ns3 clean"
echo "    ./ns3 configure --enable-examples --enable-tests"
echo "    ./ns3 build"
