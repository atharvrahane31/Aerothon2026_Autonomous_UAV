#!/usr/bin/env python3

import cv2
import threading
import time

# ============================================================
# CONFIGURATION
# ============================================================
CAMERA_INDEX = 0      # 0 is usually the built-in webcam or default USB cam
SHOW_VIDEO = True     # Set to False if running headlessly (without a monitor)

# Global variables to share data between the camera thread and the drone script
_qr_detected = False
_qr_data = None
_thread_running = True

# ============================================================
# BACKGROUND CAMERA THREAD
# ============================================================
def _camera_loop():
    global _qr_detected, _qr_data, _thread_running
    
    print(f"[QR] Initializing camera {CAMERA_INDEX}...")
    cap = cv2.VideoCapture(CAMERA_INDEX)
    
    # Lower resolution for much faster processing on companion computers (Pi/Jetson)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    
    if not cap.isOpened():
        print(f"[QR] ❌ ERROR: Could not open camera {CAMERA_INDEX}.")
        return

    # OpenCV's built-in QR Code Detector
    detector = cv2.QRCodeDetector()
    print("[QR] ✅ Camera ready. Scanning for QR codes in the background...")

    while _thread_running:
        ret, frame = cap.read()
        if not ret:
            time.sleep(0.1)
            continue

        # Detect and decode in one step
        data, bbox, _ = detector.detectAndDecode(frame)

        # Update global state safely
        if bbox is not None and len(bbox) > 0:
            _qr_detected = True
            
            # Draw a bounding box around the QR code if video is enabled
            if SHOW_VIDEO:
                n = len(bbox[0])
                for i in range(n):
                    pt1 = tuple(map(int, bbox[0][i]))
                    pt2 = tuple(map(int, bbox[0][(i+1) % n]))
                    cv2.line(frame, pt1, pt2, color=(0, 255, 0), thickness=3)

            # If it actually decoded text from the QR
            if data:
                _qr_data = data
                if SHOW_VIDEO:
                    cv2.putText(frame, data, tuple(map(int, bbox[0][0])), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        else:
            # No QR in frame
            _qr_detected = False
            # We DO NOT clear _qr_data here so the drone has time to read it once found

        if SHOW_VIDEO:
            cv2.imshow("Drone QR Scanner", frame)
            # Short wait key to keep the window updating (1ms)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                _thread_running = False
                break

    cap.release()
    cv2.destroyAllWindows()
    print("[QR] Camera thread stopped.")

# Start the background thread automatically when this module is imported
_cam_thread = threading.Thread(target=_camera_loop, daemon=True)
_cam_thread.start()

# ============================================================
# PUBLIC INTERFACE (Called by the drone script)
# ============================================================

def is_qr_in_view():
    """Returns True if a QR code is currently visible in the camera frame."""
    return _qr_detected

def decode_qr():
    """Returns the decoded string if a QR was successfully read, otherwise None."""
    return _qr_data

# ============================================================
# STANDALONE TEST MODE
# ============================================================
# If you run this file directly (python qr_detector.py), it will test the camera.
if __name__ == "__main__":
    try:
        print("Running in Standalone Test Mode. Press Ctrl+C to exit.")
        while True:
            if is_qr_in_view():
                print(f"QR Seen! Data: {decode_qr()}")
            time.sleep(0.5)
    except KeyboardInterrupt:
        _thread_running = False
        _cam_thread.join()
        print("\nTest stopped.")