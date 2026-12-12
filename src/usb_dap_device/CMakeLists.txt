target_sources(picoPROBE++ PRIVATE
        usb_dap_device.cpp
)

target_include_directories(picoPROBE++
        PRIVATE .
)

# generate PIO header file
generate_pio_header(picoPROBE++
        ${CMAKE_CURRENT_LIST_DIR}/pio/dap_control.pio
        OUTPUT_DIR ${CMAKE_CURRENT_LIST_DIR}/pio)
