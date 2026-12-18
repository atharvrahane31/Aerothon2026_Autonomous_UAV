#!/usr/bin/env python3
import sys
import time
import cv2
from collections import deque

# Import the existing vision module to reuse its logic
from advanced_vision_module import UnifiedVisionDetector

def main():
    print("=" * 60)
    print("🚁 HARDWARE TEST: Vision Module & Gimbal Downward Lock")
    print("=" * 60)
    print("Initializing UnifiedVisionDetector...")
    print("(This will load TensorRT models, connect to the SIYI camera, and lock the gimbal)")
    
    try:
        # Initialize with simulation=False to run on physical hardware
        detector = UnifiedVisionDetector(simulation=False)
    except Exception as e:
        print(f"❌ Failed to initialize vision detector: {e}")
        sys.exit(1)

    print("\n✅ Vision Detector Online. Starting feed...")
    print("--> The camera should automatically pan to look straight down (-90 pitch).")
    print("--> Press 'q' in the video window to quit.")

    cv2.namedWindow("Hardware Test: Downward Lock", cv2.WINDOW_AUTOSIZE)
    
    timestamps = deque(maxlen=30)
    
    try:
        while True:
            start_time = time.time()
            
            # This fetches the latest frame/AI detections AND actively holds the gimbal at Pitch -90
            det = detector.capture_and_process()
            frame = det.get('frame')
            
            # The background thread might take a second to push the very first frame
            if frame is None or not frame.any():
                time.sleep(0.05)
                continue

            # Calculate FPS
            timestamps.append(start_time)
            fps = (len(timestamps) - 1) / (timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0.0
            
            # Resize for safe X11 UI display
            display_frame = cv2.resize(frame, (800, 600))
            
            # Add FPS overlay (Bounding boxes and Gimbal angles are drawn by advanced_vision_module)
            cv2.putText(display_frame, f"Test FPS: {fps:.1f}", (20, 575), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            
            cv2.imshow("Hardware Test: Downward Lock", display_frame)
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                print("\n🛑 Test stopped by user.")
                break
                
    except KeyboardInterrupt:
        print("\n🛑 Test stopped via KeyboardInterrupt.")
    except Exception as e:
        print(f"\n❌ Runtime error: {e}")
    finally:
        print("Cleaning up resources and relaxing gimbal motors...")
        detector.cleanup()
        cv2.destroyAllWindows()
        print("✅ Clean exit.")

if __name__ == "__main__":
    main()