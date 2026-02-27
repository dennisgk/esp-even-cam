#pragma once

// Camera tuning for ESP32-CAM.
// Change these values without touching main logic.
//
// Frame size options include:
// FRAMESIZE_QQVGA, FRAMESIZE_QVGA, FRAMESIZE_VGA, FRAMESIZE_SVGA,
// FRAMESIZE_XGA, FRAMESIZE_SXGA, FRAMESIZE_UXGA
//
// JPEG quality: lower = better quality/larger file, higher = lower quality/smaller file.

#define CAM_REQUIRE_PSRAM 1

//#define CAM_PRIMARY_FRAME_SIZE FRAMESIZE_UXGA
#define CAM_PRIMARY_FRAME_SIZE FRAMESIZE_SXGA
#define CAM_PRIMARY_JPEG_QUALITY 4
#define CAM_PRIMARY_FB_COUNT 1

#define CAM_FALLBACK_FRAME_SIZE FRAMESIZE_SXGA
#define CAM_FALLBACK_JPEG_QUALITY 12
#define CAM_FALLBACK_FB_COUNT 1

// Adaptive upload-size control.
// If enabled, capture will increase JPEG quality value (more compression)
// until frame size is <= CAM_TARGET_MAX_UPLOAD_BYTES, then use that frame.
#define CAM_ENABLE_TARGET_UPLOAD_SIZE 1
#define CAM_TARGET_MAX_UPLOAD_BYTES (100 * 1024)
#define CAM_TARGET_QUALITY_STEP 2
#define CAM_TARGET_MAX_QUALITY 6
