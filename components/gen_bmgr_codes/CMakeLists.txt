# Board information output
message(STATUS "Selected Board: esp_vocat_s31_board")
message(STATUS "Board Path: C:/Users/fishn/WorkBuddy/2026-12-21-09-46-18/esp32-s31-vocat/managed_components/espressif__esp_board_manager/boards/esp_vocat_s31_board")

idf_component_register(
    SRC_DIRS "." "../../managed_components/espressif__esp_board_manager/boards/esp_vocat_s31_board"
    INCLUDE_DIRS "." "../../managed_components/espressif__esp_board_manager/boards/esp_vocat_s31_board"
    REQUIRES esp_board_manager
)

# This is equivalent to adding WHOLE_ARCHIVE option to the idf_component_register call above:
idf_component_set_property(${COMPONENT_NAME} WHOLE_ARCHIVE TRUE)
