# Mini-Blender-C3-A-Real-3D-Modeling-Animation-Studio-on-ESP32-C3


**Mini Blender C3** is an interactive 3D creation environment inspired by Blender, built from scratch in C++ for the **ESP32-C3** microcontroller, using a monochrome **SSD1306 (128×64) OLED** display and a single **KY-023 analog joystick**.

This is **not a predefined animation player**, but a genuine real-time 3D creation tool: you can create 3D objects, edit their geometry at the vertex/edge/face level, organize scenes, and animate individual objects independently using keyframes and interpolation.

---

##  Key Features

###  Object Modeling & Scene Management
- **Dynamic 3D Primitives:** `Cube`, `UV Sphere`, `Cylinder`, `Plane`, `Cone`, and `Custom Starter`.
- **Full Scene Management:** Create, select, rename, duplicate (including keyframes), hide/show, delete, and reset the scene.
- **Independent Object Properties:** Position (`X/Y/Z`), rotation (`X/Y/Z`), scale (`X/Y/Z`), unique ID, visibility state, and independent animation tracks.

###  Real 3D Viewport
- **Mathematically Accurate 3D Projection:** Switch between **Perspective** and **Orthographic** projection.
- **Free Camera Controls:** Orbit (Yaw/Pitch), pan (`Target X/Y`), zoom, and FOV adjustment.
- **Render Modes:** **Wireframe** and **Solid** (with backface culling and Painter's algorithm depth sorting).
- **Viewport Helpers:** 3D floor grid, `X/Y/Z` world axes, and origin/pivot indicator for the active object.

###  Transform System (`G / R / S`) & Edit Mode
- **Grab (`G`), Rotate (`R`), Scale (`S`)** workflow inspired by Blender.
- **Axis Constraints:** `X`, `Y`, `Z`, or `ALL`.
- **Coordinate Spaces:** `Global` and `Local`.
- **Real Edit Mode:** Select individual **Vertices**, **Edges**, or **Faces**, transform geometry, and **Extrude Faces** along their normals.
- **Undo History:** Fixed-size RAM command stack.

###  Keyframe Animation Editor
- **Interactive Timeline** overlaid directly on the 3D Viewport.
- **Per-Object Keyframes** for Position, Rotation, and Scale tracks.
- **Interpolation:** `Linear` and `Smooth` (Cubic Hermite ease-in-out).
- **Playback Controls:** Play, Pause, Stop, frame-by-frame scrubbing, jump to next keyframe, and configurable `Start/End Frame` and `FPS`.

---

##  Hardware & Wiring

| Component | Pin / Detail | ESP32-C3 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **OLED SSD1306 (128×64)** | `SDA` (I2C `0x3C`) | `GPIO 8` | Fast I2C at 400 kHz (`Wire.begin(8, 9)`) |
| **OLED SSD1306 (128×64)** | `SCL` (I2C `0x3C`) | `GPIO 9` | Strapping pin (Boot) – kept HIGH by I2C pull-ups |
| **KY-023 Joystick** | `VRx` | `GPIO 0` | `ADC1_CH0` (12-bit ADC) |
| **KY-023 Joystick** | `VRy` | `GPIO 1` | `ADC1_CH1` (12-bit ADC) |
| **KY-023 Joystick** | `SW` | `GPIO 3` | `INPUT_PULLUP` (active LOW) |
| **KY-023 Joystick** | `VCC` | **`3.3V`** |  **Do NOT power with 5V!** ESP32-C3 GPIOs are not 5V-tolerant. |

---

 Joystick Controls

- **3D Viewport (Object Mode):**
  - `Left / Right / Up / Down`: Orbit camera
  - `Short Click`: Play / Pause animation
  - `Long Press (>550 ms)`: Open **Blender Context Menu**
- **3D Viewport (Edit Mode):**
  - `Left / Right`: Cycle selected Vertex, Edge, or Face
  - `Short Click`: Cycle selection mode (`Vertex` → `Edge` → `Face`)
  - `Long Press`: Open Context Menu (`Grab`, `Rotate`, `Scale`, `Extrude Face`)
- **Active Transform (`G / R / S`):**
  - `Up / Down`: Cycle axis (`X` → `Y` → `Z` → `ALL`)
  - `Left / Right`: Adjust value smoothly
  - `Short Click`: Confirm | `Long Press`: Cancel
- **Menus & Timeline:**
  - `Up / Down`: Navigate | `Left / Right`: Adjust values / Scrub Timeline
  - `Short Click`: Confirm / Insert Keyframe | `Long Press`: Back

---

 Architecture & Memory Budget

To avoid heap fragmentation on the ESP32-C3, the project uses **fixed-size static memory pools** in RAM (~14 KB total, zero dynamic allocations in the main loop):

- `MAX_OBJECTS = 12`
- `MAX_VERTICES = 256`
- `MAX_EDGES = 512`
- `MAX_FACES = 256`
- `MAX_KEYFRAMES = 128`
- `MAX_UNDO = 16`

---

 Build & Upload (Arduino IDE)

1. Install the **esp32** board package by Espressif Systems via *Boards Manager*.
2. Install **Adafruit GFX Library** and **Adafruit SSD1306** via *Library Manager*.
3. Open `MiniBlenderC3.ino` in Arduino IDE.
4. Select **ESP32C3 Dev Module**, choose your COM port, and click **Upload**.
