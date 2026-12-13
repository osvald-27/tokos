# Camera not fitted

The ESP32-CAM is not bought yet. The code for it exists, but the system must behave as if a missing camera is normal.

## Rules

1. A setting `CAM_FITTED` tells the ESP32 whether a camera is part of this printer. It is 0 for now.
2. When `CAM_FITTED` is 0:
   - No camera serial port is opened.
   - The flag CAM_LINK_OK stays 0.
   - No fault is raised. A missing camera is not a failure.
   - The flag MALFORMED is never set.
   - A SHAPE_CHECK command is answered at once with DONE and the shape U and confidence 0.
   - Telemetry reports `cam_state` as `not_fitted`.
3. When `CAM_FITTED` is 1 and the camera goes quiet for longer than the camera timeout:
   - CAM_LINK_OK clears.
   - One WARNING fault event is sent with source `cam_link`. It is never CRITICAL.
   - The print keeps going. Telemetry reports `cam_state` as `lost`.
4. When the camera answers, `cam_state` is `ok`.
5. The web page shows "Camera not connected" instead of a shape result when the state is `not_fitted` or `lost`.
6. No other part of the system waits for the camera. Nothing on the ESP32 blocks on the camera link.
