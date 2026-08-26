# Available camera types (more to come).
uint32 UNKNOWN                  = 0
uint32 CAM_TYPE_PRIMESENSE      = 1
uint32 CAM_TYPE_ZIVID           = 2
uint32 CAM_TYPE_REALSENSE_D435  = 3
uint32 CAM_TYPE_REALSENSE_D415  = 4
uint32 CAM_TYPE_REALSENSE_SR305 = 5
uint32 CAM_TYPE_ZIVID2          = 6
uint32 CAM_TYPE_ZIVID2_PLUS_M130  = 7
uint32 CAM_TYPE_VISIONERF_CIRRUS_600 = 8
uint32 CAM_TYPE_PERCIPIO_FM815_IX_E1 = 9
uint32 CAM_TYPE_PERCIPIO_PS800_E1    = 10
uint32 CAM_TYPE_ZIVID2_PLUS_M60  = 11
uint32 CAM_TYPE_VISIONERF_CIRRUS_1200 = 12
uint32 CAM_TYPE_VISIONERF_CIRRUS_1600 = 13
uint32 CAM_TYPE_VISIONERF_CIRRUS_300 = 14
uint32 CAM_TYPE_VISIONERF_CIRRUS_610 = 15
uint32 CAM_TYPE_ZIVID2_PLUS_L110  = 16
uint32 CAM_TYPE_ZIVID2_PLUS_MR130  = 17
uint32 CAM_TYPE_ZIVID2_PLUS_MR60  = 18
uint32 CAM_TYPE_ZIVID2_PLUS_LR110  = 19
uint32 CAM_TYPE_VISIONERF_CIRRUS_100 = 20
uint32 CAM_TYPE_VISIONERF_CIRRUS_150 = 21
uint32 CAM_TYPE_VISIONERF_CIRRUS_800 = 23

# Camera sources
uint8 CAM_SOURCE_USB      = 1
uint8 CAM_SOURCE_NET      = 10
uint8 CAM_SOURCE_VIRTUAL  = 20

# If the active camera has this serial, it means that no camera is connected.
string NO_CAMERA_SERIAL = NO_CAMERA

# Message fields
# The combination of serial & namespace identifies a camera.
string serial                     # Serial number.
string camera_namespace           # ROS Namespace of the camera.
uint32 camera_type                # Type of the camera.
uint8 camera_source               # Source of the camera.
string rgb_optical_frame          # Name of the camera's optical frame.
string root_frame                 # Name of the camera's root link.
float32 heartbeat_timeout_seconds # Timeout of hearbeat in seconds, negative for cameras without heartbeat.
