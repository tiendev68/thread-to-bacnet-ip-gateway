# gateway_app/components/bacnet_stack/CMakeLists.txt
#
# ESP-IDF wrapper for bacnet-stack (Steve Karg)
# https://github.com/bacnet-stack/bacnet-stack
#
# SETUP — clone the library once before first build:
#
#   cd gateway_app/components/bacnet_stack
#   git clone --depth 1 --branch v1.3.8 \
#       https://github.com/bacnet-stack/bacnet-stack.git bacnet-stack
#
# Or add it as a git submodule from the repo root:
#
#   git submodule add https://github.com/bacnet-stack/bacnet-stack.git \
#       gateway_app/components/bacnet_stack/bacnet-stack
#   git -C gateway_app/components/bacnet_stack/bacnet-stack checkout v1.3.8
#
# After cloning, run: idf.py build  (no further changes needed)
# ---------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.16)

set(BSRC "${CMAKE_CURRENT_LIST_DIR}/bacnet-stack/src")

if(NOT EXISTS "${BSRC}/bacnet/config.h")
    message(FATAL_ERROR
        "\n"
        "[bacnet_stack] bacnet-stack source not found.\n"
        "Clone it first:\n"
        "  cd \"${CMAKE_CURRENT_LIST_DIR}\"\n"
        "  git clone --depth 1 --branch v1.3.8 \\\n"
        "      https://github.com/bacnet-stack/bacnet-stack.git bacnet-stack\n"
        "\n"
    )
endif()

# ---------------------------------------------------------------------------
# Source file lists
# ---------------------------------------------------------------------------

# Core BACnet encoding/decoding (everything directly in src/bacnet/)
file(GLOB BACNET_CORE_SRCS "datetime_port.c" "${BSRC}/bacnet/*.c")

# BACnet/IP datalink:
#   bvlc.c  — BVLC encoding utilities (BDT/FDT encode/decode) used by h_bbmd.c
#   h_bbmd.c — provides bvlc_handler() and bvlc_send_pdu() called by bacnet_port.c
#
# NOTE: in v1.3.x there is NO src/bacnet/datalink/bip.c — the entire BIP
# implementation (bip_init, bip_receive, bip_send_pdu, etc.) lives in the port
# file (gateway_app/main/bacnet_port.c). datalink.h maps datalink_* macros
# directly to bip_* at compile time when BACDL_BIP is defined, so datalink.c
# is not needed either.
file(GLOB BACNET_DL_SRCS
    "${BSRC}/bacnet/datalink/bvlc.c"
    "${BSRC}/bacnet/basic/bbmd/h_bbmd.c"
)

# All object types — device.c has a static table referencing every object type,
# so the full object directory must be compiled to avoid linker errors.
file(GLOB BACNET_OBJ_SRCS "${BSRC}/bacnet/basic/object/*.c")

# Binding layer: address.c provides address_list_encode / rr_address_list_encode
# referenced by device.c.
file(GLOB BACNET_BINDING_SRCS "${BSRC}/bacnet/basic/binding/*.c")

# Service handlers (h_*.c) and service senders (s_*.c)
file(GLOB BACNET_SVC_SRCS "${BSRC}/bacnet/basic/service/*.c")

# Utility modules used by objects/services
file(GLOB BACNET_SYS_SRCS  "${BSRC}/bacnet/basic/sys/*.c")
file(GLOB BACNET_TSM_SRCS  "${BSRC}/bacnet/basic/tsm/*.c")
file(GLOB BACNET_NPDU_SRCS "${BSRC}/bacnet/basic/npdu/*.c")

idf_component_register(
    SRCS
        "${CMAKE_CURRENT_LIST_DIR}/datetime_port.c"
        ${BACNET_CORE_SRCS}
        ${BACNET_DL_SRCS}
        ${BACNET_OBJ_SRCS}
        ${BACNET_BINDING_SRCS}
        ${BACNET_SVC_SRCS}
        ${BACNET_SYS_SRCS}
        ${BACNET_TSM_SRCS}
        ${BACNET_NPDU_SRCS}
    INCLUDE_DIRS
        "${BSRC}"
    REQUIRES
        lwip
        esp_netif
        freertos
)

# ---------------------------------------------------------------------------
# Compile definitions
#   BACDL_BIP            — use BACnet/IP datalink (required)
#   MAX_APDU=1476        — BACnet/IP Ethernet MTU  (overrides default 128)
#   MAX_*                — object instance counts (tune to flash/RAM budget)
# The library's config.h uses #ifndef guards so -D flags override defaults.
# ---------------------------------------------------------------------------
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    BACDL_BIP=1
    MAX_APDU=1476
    MAX_ANALOG_INPUTS=8
    MAX_ANALOG_OUTPUTS=4
    MAX_BINARY_INPUTS=8
    MAX_BINARY_OUTPUTS=4
    BACNET_PROPERTY_ARRAY_LISTS=1
    # --- Giới hạn BSS tĩnh (default cực lớn, không phù hợp ESP32) ---
    # TSM_List[255] × ~1510B = 387KB → cắt xuống 4 phiên đồng thời
    MAX_TSM_TRANSACTIONS=4
    # Trend Log và Schedule không cần cho gateway — giữ tối thiểu 1 để tránh zero-length array
    MAX_TREND_LOGS=1
    MAX_SCHEDULE_OBJECTS=1
)

# ---------------------------------------------------------------------------
# Suppress common third-party warnings so gateway_app warnings stay visible
# ---------------------------------------------------------------------------
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-unused-but-set-variable
    -Wno-implicit-function-declaration
    -Wno-sign-compare
    -Wno-type-limits
    -Wno-pedantic
    -Wno-stringop-truncation
    -Wno-format-truncation
    -Wno-char-subscripts
    -Wno-format
)
