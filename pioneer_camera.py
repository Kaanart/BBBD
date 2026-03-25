import rclpy
import time

from library.detector import Detector

if __name__ == "__main__":
    rclpy.init()

    detector = Detector(is_mirte_master=False)  # uses /video1/image_raw

    print("Waiting for camera feed...")
    time.sleep(1.0)  # give the subscriber time to receive the first frame

    try:
        while True:
            tags = detector.detect_objective_tags()

            if tags:
                for tag in tags:
                    print(f"Tag ID: {tag.tag_id} | Center: ({tag.center[0]:.1f}, {tag.center[1]:.1f}) | Confidence: {tag.decision_margin:.2f}")
            else:
                print("No tags detected.")

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("Stopping.")
    finally:
        rclpy.shutdown()
