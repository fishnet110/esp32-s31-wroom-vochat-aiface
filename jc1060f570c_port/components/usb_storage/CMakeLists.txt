# Phase 5: USB MSC 设备端 (把 TF 卡作为 USB 大容量存储暴露给 PC)
# 从 JC1060F570-FactoryDemo components/usb_storage 裁剪而来:
# 只保留 device 角色 (usb_msc_device.c + usb_storage_state.c),
# 去掉 host 角色 (usb_msc_host.c) 与通用 controller (usb_storage_controller.c),
# 因此不再依赖 espressif/usb_host_msc。
idf_component_register(
    SRCS
        "usb_msc_device.c"
        "usb_storage_state.c"
    INCLUDE_DIRS
        "include"
    REQUIRES
        esp_board_manager
        esp_tinyusb
        fatfs
        vfs
)