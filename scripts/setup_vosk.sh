#!/usr/bin/env bash
# =============================================================================
# Download and extract offline Vosk English small model (~40 MB)
# =============================================================================
set -euo pipefail

MODEL_DIR="${HOME}/vosk_models"
MODEL_NAME="vosk-model-small-en-us-0.15"
MODEL_ZIP="${MODEL_NAME}.zip"
MODEL_URL="https://alphacephei.com/vosk/models/${MODEL_ZIP}"

mkdir -p "${MODEL_DIR}"
cd "${MODEL_DIR}"

if [ -d "${MODEL_DIR}/${MODEL_NAME}" ]; then
  echo "[TARS] Vosk model already present at ${MODEL_DIR}/${MODEL_NAME}"
  exit 0
fi

echo "[TARS] Downloading ${MODEL_URL}..."
wget -q --show-progress "${MODEL_URL}" -O "${MODEL_ZIP}"

echo "[TARS] Extracting ${MODEL_ZIP}..."
unzip -q "${MODEL_ZIP}"
rm -f "${MODEL_ZIP}"

echo "[TARS] Vosk model ready at ${MODEL_DIR}/${MODEL_NAME}"
