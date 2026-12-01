import cv2
import cv2.aruco as aruco
import numpy as np
import pyrealsense2 as rs

# --- ArUco setup (NEW OpenCV API) ---
aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_5X5_250)
parameters = aruco.DetectorParameters()

detector = aruco.ArucoDetector(aruco_dict, parameters)

# --- RealSense pipeline ---
pipeline = rs.pipeline()
config = rs.config()

# ✅ ADD depth stream
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

pipeline.start(config)

print("✅ RealSense camera opened")
print("✅ Press 'q' to quit")

# Align depth to the colour image so (cx, cy) in the colour frame indexes the
# same pixel in the depth frame (without this the depth/3D values are offset).
align = rs.align(rs.stream.color)

# Intrinsics for deprojection (colour stream, since depth is aligned to it)
profile = pipeline.get_active_profile()
color_intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()

try:
    while True:
        frames = align.process(pipeline.wait_for_frames())

        # ✅ Get depth frame
        depth_frame = frames.get_depth_frame()
        
        color_frame = frames.get_color_frame()
        if not color_frame or not depth_frame:
            continue

        frame = np.asanyarray(color_frame.get_data())

        # Detect markers
        corners, ids, rejected = detector.detectMarkers(frame)

        if ids is not None and len(ids) > 0:
            aruco.drawDetectedMarkers(frame, corners, ids)

            for i, marker_id in enumerate(ids):
                pts = corners[i][0]

                # Pixel center
                cx = int(np.mean(pts[:, 0]))
                cy = int(np.mean(pts[:, 1]))

                # Depth at centre pixel (0.0 means no valid depth there)
                depth = depth_frame.get_distance(cx, cy)
                if depth <= 0:
                    print(f"Marker {marker_id[0]}: no valid depth at ({cx}, {cy})")
                    continue

                # ✅ 3D CARTESIAN COORDINATES
                X, Y, Z = rs.rs2_deproject_pixel_to_point(
                    color_intrinsics, [cx, cy], depth
                )

                print(f"\n🟩 Marker ID: {marker_id[0]}")
                print(f"Pixel center: ({cx}, {cy})")
                print(f"Depth: {depth:.3f} m")
                print(f"3D Coordinates (meters): X={X:.3f}, Y={Y:.3f}, Z={Z:.3f}")

        else:
            if rejected is not None:
                aruco.drawDetectedMarkers(frame, rejected, borderColor=(100, 0, 240))

        cv2.imshow("RealSense ArUco Detection", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
    print("👋 Exiting ArUco + RealSense program.")
