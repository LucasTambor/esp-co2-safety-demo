# SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: Apache-2.0

if(CMAKE_BUILD_EARLY_EXPANSION)
    idf_component_register()
    return()
endif()

if(NOT CONFIG_CO2_BSEC_ACCEPT_LICENSE AND NOT CO2_BSEC_ACCEPT_LICENSE)
    message(FATAL_ERROR
        "Bosch BSEC v3.3.0.0 is proprietary software owned by Bosch Sensortec GmbH.\n"
        "This repository does not redistribute Bosch BSEC files; it downloads them\n"
        "at configure time into .cache/bsec/ (gitignored).\n"
        "Review and accept the Bosch Sensortec Software License Agreement at:\n"
        "  https://www.bosch-sensortec.com/software-tools/software/bme688-and-bme690-software/\n"
        "Then enable CONFIG_CO2_BSEC_ACCEPT_LICENSE=y (or pass -DCO2_BSEC_ACCEPT_LICENSE=ON).")
endif()

set(BSEC3_VERSION "3.3.0.0")
set(BSEC3_URL "https://www.bosch-sensortec.com/media/boschsensortec/software_tools/software/bme_690/bsec_v3-3-0-0.zip")
set(BSEC3_ZIP_SHA256 "751764c6f9738405ac12e95e097fd8d2114dfad2de2cff0a792d44ea3f83b6ec")

set(BSEC3_SHA256_esp32      "f4e3982b1499c3541cec1ce0bf8c15314d1441d6b8174193e7a3f9b52619b3e5")
set(BSEC3_SHA256_esp32_s2   "0a64955209b0756c1032700d0176e243d52077726ccba512ab841c9c7ecb02d0")
set(BSEC3_SHA256_esp32_s3   "11bd5b9494d59d0629218f6f00df795e12f5f9dde77046add83258231a09aec5")
set(BSEC3_SHA256_esp32_c2c3 "c244365ae47bc3dd008264378b81856650b0bcbeacdbf3acc1ee4566d51d380b")

set(BSEC3_CACHE_ROOT "${PROJECT_DIR}/.cache/bsec")
set(BSEC3_CACHE_DIR  "${BSEC3_CACHE_ROOT}/v${BSEC3_VERSION}")

if(CO2_BSEC_ARCHIVE_PATH)
    set(BSEC3_ZIP_PATH "${CO2_BSEC_ARCHIVE_PATH}")
else()
    set(BSEC3_ZIP_PATH "${BSEC3_CACHE_ROOT}/bsec_v3-3-0-0.zip")
endif()

set(BSEC3_NEEDS_EXTRACT FALSE)
if(NOT EXISTS "${BSEC3_CACHE_DIR}/inc/bsec_interface.h" OR
   NOT EXISTS "${BSEC3_CACHE_DIR}/config/bme690/bme690_iaq_33v_3s_4d/bsec_iaq.c")
    set(BSEC3_NEEDS_EXTRACT TRUE)
else()
    foreach(arch IN ITEMS esp32 esp32_s2 esp32_s3 esp32_c2c3)
        set(_lib "${BSEC3_CACHE_DIR}/bin/esp/${arch}/libalgobsec.a")
        if(NOT EXISTS "${_lib}")
            set(BSEC3_NEEDS_EXTRACT TRUE)
            break()
        endif()
    endforeach()
endif()

if(BSEC3_NEEDS_EXTRACT)
    file(MAKE_DIRECTORY "${BSEC3_CACHE_DIR}")
    if(NOT EXISTS "${BSEC3_ZIP_PATH}")
        message(STATUS "Downloading Bosch BSEC v${BSEC3_VERSION} from ${BSEC3_URL}")
        file(DOWNLOAD
            "${BSEC3_URL}"
            "${BSEC3_ZIP_PATH}"
            EXPECTED_HASH "SHA256=${BSEC3_ZIP_SHA256}"
            STATUS _dl_status
            TLS_VERIFY ON)
        list(GET _dl_status 0 _dl_code)
        list(GET _dl_status 1 _dl_msg)
        if(NOT _dl_code EQUAL 0)
            file(REMOVE "${BSEC3_ZIP_PATH}")
            message(FATAL_ERROR "Failed to download Bosch BSEC v${BSEC3_VERSION} (${_dl_code}): ${_dl_msg}")
        endif()
    endif()

    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    execute_process(
        COMMAND "${Python3_EXECUTABLE}" -c "
import sys, zipfile
from pathlib import Path
zp, out = Path(sys.argv[1]), Path(sys.argv[2])
prefix = 'release_bin/IAQ/'
wanted = ('bin/esp/', 'inc/', 'config/bme690/')
with zipfile.ZipFile(zp) as zf:
    for info in zf.infolist():
        if info.is_dir() or not info.filename.startswith(prefix):
            continue
        rel = info.filename[len(prefix):]
        if rel.startswith(wanted):
            dest = out / rel
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(zf.read(info))
" "${BSEC3_ZIP_PATH}" "${BSEC3_CACHE_DIR}"
        RESULT_VARIABLE _ext_rc
    )
    if(NOT _ext_rc EQUAL 0)
        message(FATAL_ERROR "Failed to extract Bosch BSEC v${BSEC3_VERSION} archive: ${BSEC3_ZIP_PATH}")
    endif()
endif()

foreach(arch IN ITEMS esp32 esp32_s2 esp32_s3 esp32_c2c3)
    set(_lib "${BSEC3_CACHE_DIR}/bin/esp/${arch}/libalgobsec.a")
    if(NOT EXISTS "${_lib}")
        message(FATAL_ERROR "Missing Bosch BSEC v${BSEC3_VERSION} library: ${_lib}")
    endif()
    file(SHA256 "${_lib}" _actual_sha)
    if(NOT _actual_sha STREQUAL "${BSEC3_SHA256_${arch}}")
        message(FATAL_ERROR
            "SHA-256 mismatch for ${_lib}:\n"
            "  expected: ${BSEC3_SHA256_${arch}}\n"
            "  actual  : ${_actual_sha}")
    endif()
endforeach()

if(CONFIG_CO2_BSEC_OPERATING_AGE_28D)
    set(bsec_cfg_dir "${BSEC3_CACHE_DIR}/config/bme690/bme690_iaq_33v_3s_28d")
else()
    set(bsec_cfg_dir "${BSEC3_CACHE_DIR}/config/bme690/bme690_iaq_33v_3s_4d")
endif()

if(IDF_TARGET STREQUAL "esp32")
    set(bsec_arch_dir "esp32")
elseif(IDF_TARGET STREQUAL "esp32s2")
    set(bsec_arch_dir "esp32_s2")
elseif(IDF_TARGET STREQUAL "esp32s3")
    set(bsec_arch_dir "esp32_s3")
elseif(IDF_TARGET MATCHES "^esp32(c|h|p)" OR CONFIG_IDF_TARGET_ARCH_RISCV)
    set(bsec_arch_dir "esp32_c2c3")
else()
    message(FATAL_ERROR "Unsupported IDF_TARGET '${IDF_TARGET}' for Bosch BSEC v${BSEC3_VERSION}")
endif()

set(bsec_lib "${BSEC3_CACHE_DIR}/bin/esp/${bsec_arch_dir}/libalgobsec.a")

idf_component_register(
    SRCS "${bsec_cfg_dir}/bsec_iaq.c"
    INCLUDE_DIRS "${BSEC3_CACHE_DIR}/inc" "${bsec_cfg_dir}"
)

target_link_libraries(${COMPONENT_LIB} PUBLIC "${bsec_lib}" m)
