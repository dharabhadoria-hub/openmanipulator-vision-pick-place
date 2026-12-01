# tidybot_color_pick_place.py — HSV colour detection + pick-and-place loop (arm driver is a stub)
import cv2
import numpy as np
import time

# --- Placeholder for a robot arm library ---
# Replace this with the actual library for your specific robot arm.
class TidyBot:
    def __init__(self, serial_port):
        print(f"Connecting to robot arm on {serial_port}...")
        self.port = serial_port
        self.gripper_is_open = True

    def go_to_xyz(self, x, y, z):
        """Moves the robot's end effector to Cartesian coordinates (x, y, z)."""
        print(f"Moving to position: x={x}, y={y}, z={z}")
        # Simulate movement delay
        time.sleep(1.5)

    def open_gripper(self):
        """Opens the gripper to release an object."""
        print("Opening gripper.")
        self.gripper_is_open = True
        time.sleep(0.5)

    def close_gripper(self):
        """Closes the gripper to grab an object."""
        print("Closing gripper.")
        self.gripper_is_open = False
        time.sleep(0.5)
        
    def home(self):
        """Returns the arm to its home position."""
        print("Returning to home position.")
        # Simulate movement delay
        time.sleep(1.5)

# --- Robot and Camera Setup ---
# You must calibrate these values for your specific setup.
# Camera coordinates (in pixels) relative to the robot's base.
# These will need to be mapped to the robot arm's (x, y, z) coordinate system.
CAMERA_X_CENTER = 320
CAMERA_Y_CENTER = 240
PIXEL_TO_MM_RATIO = 0.5 # Example mapping ratio

# Predefined drop-off location (in mm, relative to the robot's base).
DROP_OFF_LOCATION = (200, 250, 50)

# Color range for the object to be picked (e.g., blue objects).
# These values will vary based on your lighting and object color.
BLUE_LOWER = np.array([100, 150, 0])
BLUE_UPPER = np.array([140, 255, 255])

def find_object(frame):
    """Detects the object in the image and returns its center coordinates."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, BLUE_LOWER, BLUE_UPPER)
    
    # Find contours
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    if contours:
        # Find the largest contour, assuming it's the object.
        largest_contour = max(contours, key=cv2.contourArea)
        
        # Get the centroid of the object.
        M = cv2.moments(largest_contour)
        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            return (cx, cy)
    return None

def main():
    """Main function to run the pick and place routine."""
    # Initialize robot arm and camera.
    robot = TidyBot(serial_port="/dev/ttyUSB0") # Use the correct port for your robot.
    camera = cv2.VideoCapture(0) # Use 0 for the default camera.
    
    if not camera.isOpened():
        print("Error: Could not open camera.")
        return

    robot.home() # Start from a known position.

    try:
        while True:
            ret, frame = camera.read()
            if not ret:
                print("Error: Could not read frame from camera.")
                break
            
            # --- TidyBot Loop ---
            object_coords_pixel = find_object(frame)

            if object_coords_pixel:
                print(f"Object detected at pixel coordinates: {object_coords_pixel}")
                
                # Convert pixel coordinates to robot arm coordinates.
                obj_x = (object_coords_pixel[0] - CAMERA_X_CENTER) * PIXEL_TO_MM_RATIO
                obj_y = (object_coords_pixel[1] - CAMERA_Y_CENTER) * PIXEL_TO_MM_RATIO
                # Assuming the object is on a known flat surface (Z=0).
                pick_z = 0 
                
                # Pick and place sequence
                robot.go_to_xyz(obj_x, obj_y, pick_z + 50) # Approach from above.
                robot.go_to_xyz(obj_x, obj_y, pick_z)      # Go down to grab the object.
                robot.close_gripper()
                robot.go_to_xyz(obj_x, obj_y, pick_z + 50) # Retreat upwards.
                
                robot.go_to_xyz(DROP_OFF_LOCATION[0], DROP_OFF_LOCATION[1], DROP_OFF_LOCATION[2] + 50) # Move to drop-off point.
                robot.go_to_xyz(DROP_OFF_LOCATION[0], DROP_OFF_LOCATION[1], DROP_OFF_LOCATION[2])      # Drop the object.
                robot.open_gripper()
                
                robot.home() # Return to a safe home position.
                
                # Wait before checking for the next object.
                time.sleep(2)
            else:
                print("No object found.")

            # Display the camera feed.
            cv2.imshow("TidyBot Vision", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    finally:
        # Clean up resources.
        camera.release()
        cv2.destroyAllWindows()
        print("Program finished.")

if __name__ == "__main__":
    main()

