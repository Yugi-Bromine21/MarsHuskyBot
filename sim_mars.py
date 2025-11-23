import pybullet as p
import pybullet_data
import time
import os

# --- CONFIGURATION ---
TERRAIN_FILE = "MarsTerrain.stl"
TEXTURE_FILE = "jezero_texture_128x128.png"
# Start slightly higher to ensure it doesn't clip into the ground on load
START_POS = [0, 0, 1.0] 
START_ORN = p.getQuaternionFromEuler([0, 0, 0])

def main():
    # 1. Connect to Physics Server
    physicsClient = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath()) # For Husky URDF
    p.setGravity(0, 0, -3.71) # Mars Gravity (approx 3.71 m/s^2)

    # 2. Load the Mars Terrain
    if os.path.exists(TERRAIN_FILE):
        print("Loading Mars Terrain...")
        
        # FIX 1: Use GEOM_FORCE_CONCAVE_TRIMESH
        # This forces the physics engine to use the exact mesh geometry (valleys/craters)
        # rather than wrapping it in a "bubble" (Convex Hull).
        terrain_collision = p.createCollisionShape(
            p.GEOM_MESH, 
            fileName=TERRAIN_FILE, 
            meshScale=[1, 1, 1],
            flags=p.GEOM_FORCE_CONCAVE_TRIMESH
        )
        
        terrain_visual = p.createVisualShape(
            p.GEOM_MESH, 
            fileName=TERRAIN_FILE, 
            meshScale=[1, 1, 1]
        )
        
        terrain_body = p.createMultiBody(
            baseMass=0, # 0 mass makes it static/immovable
            baseCollisionShapeIndex=terrain_collision, 
            baseVisualShapeIndex=terrain_visual, 
            basePosition=[0, 0, 0]
        )
        
        # FIX 2: Reduce Collision Margin
        # This reduces the "invisible shell" around the object from 4cm to 1mm.
        p.changeDynamics(terrain_body, -1, contactProcessingThreshold=0.001, collisionMargin=0.001)
        
        # Apply Texture
        if os.path.exists(TEXTURE_FILE):
            tex_id = p.loadTexture(TEXTURE_FILE)
            p.changeVisualShape(terrain_body, -1, textureUniqueId=tex_id)
            print("Texture applied.")
        else:
            print("Warning: Texture file not found.")
            
    else:
        print("Error: STL file not found. Loading default plane.")
        p.loadURDF("plane.urdf")

    # 3. Load the Husky Robot
    husky = p.loadURDF("husky/husky.urdf", START_POS, START_ORN)

    # Setup Wheels
    # Standard Husky URDF wheel indices are usually 2, 3, 4, 5
    # We set them to VELOCITY_CONTROL with 0 force initially to let them roll/drive
    for i in range(p.getNumJoints(husky)):
        p.setJointMotorControl2(husky, i, p.VELOCITY_CONTROL, force=0)

    print("Husky loaded. Use Arrow Keys to drive.")

    # 4. Simulation Loop
    while p.isConnected():
        # Handle Keyboard Input
        keys = p.getKeyboardEvents()
        
        target_velocity = 0
        steering = 0
        
        # Arrow keys: 65297=Up, 65298=Down, 65295=Left, 65296=Right
        if 65297 in keys and keys[65297] & p.KEY_IS_DOWN:
            target_velocity = 10
        if 65298 in keys and keys[65298] & p.KEY_IS_DOWN:
            target_velocity = -10
        if 65295 in keys and keys[65295] & p.KEY_IS_DOWN:
            steering = -0.6
        if 65296 in keys and keys[65296] & p.KEY_IS_DOWN:
            steering = 0.6

        # Apply Skid Steering Control
        # Left Wheels (2, 4) vs Right Wheels (3, 5)
        p.setJointMotorControl2(husky, 2, p.VELOCITY_CONTROL, targetVelocity=target_velocity - steering*10, force=100)
        p.setJointMotorControl2(husky, 4, p.VELOCITY_CONTROL, targetVelocity=target_velocity - steering*10, force=100)
        p.setJointMotorControl2(husky, 3, p.VELOCITY_CONTROL, targetVelocity=target_velocity + steering*10, force=100)
        p.setJointMotorControl2(husky, 5, p.VELOCITY_CONTROL, targetVelocity=target_velocity + steering*10, force=100)

        # Camera Follow Logic
        car_pos, car_orn = p.getBasePositionAndOrientation(husky)
        p.resetDebugVisualizerCamera(cameraDistance=3, cameraYaw=50, cameraPitch=-35, cameraTargetPosition=car_pos)

        p.stepSimulation()
        time.sleep(1./240.)

if __name__ == "__main__":
    main()
