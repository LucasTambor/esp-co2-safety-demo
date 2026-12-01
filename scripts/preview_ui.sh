#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT_DIR}"

# Prefer the ESP-IDF Python environment where esp-gsp-tools is installed.
if ! python3 -c "import gsp" >/dev/null 2>&1; then
    for env_py in "${HOME}"/.espressif/python_env/idf6.*_env/bin/python; do
        if [[ -x "${env_py}" ]] && "${env_py}" -c "import gsp" >/dev/null 2>&1; then
            PYTHON_BIN="${env_py}"
            break
        fi
    done
fi
PYTHON_BIN="${PYTHON_BIN:-$(command -v python || command -v python3)}"

GSP_COMP_DIR="${ESP_GSP_COMPONENT_DIR:-${ROOT_DIR}/managed_components/espressif__esp-gsp}"
if [[ ! -f "${GSP_COMP_DIR}/tools/sim_bridge/run.py" ]]; then
    for cached in "${HOME}"/.cache/Espressif/ComponentManager/*/espressif__esp-gsp_*; do
        if [[ -f "${cached}/tools/sim_bridge/run.py" ]]; then
            GSP_COMP_DIR="${cached}"
            break
        fi
    done
fi

RUNNER="${GSP_COMP_DIR}/tools/sim_bridge/run.py"
if [[ ! -f "${RUNNER}" ]]; then
    echo "ERROR: ${RUNNER} not found. Run 'idf.py reconfigure' first." >&2
    exit 1
fi

MODE="${1:---browser}"
shift || true

case "${MODE}" in
    --browser)
        PORT="${GSP_VISUAL_PORT:-3222}"
        EXTRA_ARGS=("--no-browser")
        if [[ "${1:-}" == "--open" ]]; then
            EXTRA_ARGS=()
            shift
        fi
        exec "${PYTHON_BIN}" "${RUNNER}" \
            --project "${ROOT_DIR}/pc" \
            --build-dir "${ROOT_DIR}/.sim_build/browser" \
            --visual-port "${PORT}" \
            --input-mode browser-exclusive \
            "${EXTRA_ARGS[@]}" \
            "$@"
        ;;
    --screenshots)
        OUT_DIR="${ROOT_DIR}/.sim_build/preview/latest"
        rm -rf "${OUT_DIR}"
        mkdir -p "$(dirname "${OUT_DIR}")"
        "${PYTHON_BIN}" "${RUNNER}" \
            --project "${ROOT_DIR}/pc" \
            --build-dir "${ROOT_DIR}/.sim_build/headless" \
            --scenario "${ROOT_DIR}/pc/scenarios/preview_screens.json" \
            --report-dir "${OUT_DIR}" \
            "$@"
        echo "Screenshots written to ${OUT_DIR}:"
        ls -lh "${OUT_DIR}"/*.png
        ;;
    --firmware-bundle)
        BUNDLE="${ROOT_DIR}/build/esp-idf/main/gsp_gen_bundle/bundle.gspb"
        SIDECAR="${ROOT_DIR}/build/esp-idf/main/gsp_gen_bundle/bundle_gsp.api.json"
        if [[ ! -f "${BUNDLE}" ]]; then
            echo "ERROR: ${BUNDLE} not found. Run 'idf.py build' first." >&2
            exit 1
        fi
        mkdir -p "${ROOT_DIR}/.sim_build/preview"
        GSP_VER="$(awk '/^version:/ { gsub(/["'\'']/, "", $2); print $2; exit }' "${GSP_COMP_DIR}/idf_component.yml")"
        "${PYTHON_BIN}" -m gsp.execute --version "${GSP_VER}" sim \
            --bundle "${BUNDLE}" \
            --api-json "${SIDECAR}" \
            --headless \
            --fail-on-error \
            --frames 3 \
            --dump "${ROOT_DIR}/.sim_build/preview/firmware_bundle.png" \
            --dump-format png \
            "$@"
        echo "Firmware bundle preview written to ${ROOT_DIR}/.sim_build/preview/firmware_bundle.png"
        ;;
    *)
        echo "Usage: $0 [--browser [--open] | --screenshots | --firmware-bundle]" >&2
        exit 2
        ;;
esac
