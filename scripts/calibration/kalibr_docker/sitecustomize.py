# arm64 workaround: cv_bridge_boost fails to initialise unless cv2 is loaded first
import cv2  # noqa: F401
