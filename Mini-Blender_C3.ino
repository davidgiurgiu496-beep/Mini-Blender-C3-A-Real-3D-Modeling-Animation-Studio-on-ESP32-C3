#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

// ============================================================================
// 1. HARDWARE & MEMORY BUDGET CONFIGURATION
// ============================================================================
namespace Config {
  // Display
  constexpr int SCREEN_W = 128;
  constexpr int SCREEN_H = 64;
  constexpr uint8_t OLED_ADDR = 0x3C;
  constexpr int PIN_SDA = 8;
  constexpr int PIN_SCL = 9;

  // KY-023 Joystick (3.3V ONLY!)
  constexpr int PIN_VRX = 0;  // ADC1_CH0
  constexpr int PIN_VRY = 1;  // ADC1_CH1
  constexpr int PIN_SW  = 3;  // Digital input with internal pull-up

  // Fixed Memory Pool Limits (Total ~14 KB RAM, zero heap fragmentation)
  constexpr int MAX_OBJECTS   = 12;
  constexpr int MAX_VERTICES  = 256;
  constexpr int MAX_EDGES     = 512;
  constexpr int MAX_FACES     = 256;
  constexpr int MAX_KEYFRAMES = 128;
  constexpr int MAX_UNDO      = 16;
  constexpr int NAME_LEN      = 12;

  // Math constants
  constexpr float PI_F = 3.14159265f;
  constexpr float DEG2RAD = PI_F / 180.0f;
  constexpr float RAD2DEG = 180.0f / PI_F;
}

Adafruit_SSD1306 display(Config::SCREEN_W, Config::SCREEN_H, &Wire, -1);

// ============================================================================
// 2. 3D MATH ENGINE
// ============================================================================
struct Vec2 {
  int16_t x, y;
};

struct Vec3 {
  float x, y, z;
  Vec3() : x(0), y(0), z(0) {}
  Vec3(float _x, float _y, float _z) : x(_x), y(_y), z(_z) {}

  Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
  Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
  Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
  Vec3 operator/(float s) const { return (fabsf(s) > 1e-6f) ? Vec3(x / s, y / s, z / s) : Vec3(); }

  float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const {
    return Vec3(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x);
  }
  float lengthSq() const { return x * x + y * y + z * z; }
  float length() const { return sqrtf(lengthSq()); }
  Vec3 normalized() const {
    float l = length();
    return (l > 1e-6f) ? (*this / l) : Vec3(0, 0, 1);
  }
};

struct Mat4 {
  float m[4][4];

  static Mat4 identity() {
    Mat4 r;
    memset(r.m, 0, sizeof(r.m));
    r.m[0][0] = r.m[1][1] = r.m[2][2] = r.m[3][3] = 1.0f;
    return r;
  }

  static Mat4 translate(const Vec3& t) {
    Mat4 r = identity();
    r.m[0][3] = t.x;
    r.m[1][3] = t.y;
    r.m[2][3] = t.z;
    return r;
  }

  static Mat4 scale(const Vec3& s) {
    Mat4 r = identity();
    r.m[0][0] = s.x;
    r.m[1][1] = s.y;
    r.m[2][2] = s.z;
    return r;
  }

  static Mat4 rotateX(float deg) {
    Mat4 r = identity();
    float rad = deg * Config::DEG2RAD;
    float c = cosf(rad), s = sinf(rad);
    r.m[1][1] = c; r.m[1][2] = -s;
    r.m[2][1] = s; r.m[2][2] = c;
    return r;
  }

  static Mat4 rotateY(float deg) {
    Mat4 r = identity();
    float rad = deg * Config::DEG2RAD;
    float c = cosf(rad), s = sinf(rad);
    r.m[0][0] = c;  r.m[0][2] = s;
    r.m[2][0] = -s; r.m[2][2] = c;
    return r;
  }

  static Mat4 rotateZ(float deg) {
    Mat4 r = identity();
    float rad = deg * Config::DEG2RAD;
    float c = cosf(rad), s = sinf(rad);
    r.m[0][0] = c; r.m[0][1] = -s;
    r.m[1][0] = s; r.m[1][1] = c;
    return r;
  }

  static Mat4 fromTRS(const Vec3& t, const Vec3& rotDeg, const Vec3& s) {
    // T * Rz * Ry * Rx * S
    return translate(t) * rotateZ(rotDeg.z) * rotateY(rotDeg.y) * rotateX(rotDeg.x) * scale(s);
  }

  static Mat4 lookAt(const Vec3& eye, const Vec3& target, const Vec3& up) {
    Vec3 f = (target - eye).normalized();
    Vec3 r = f.cross(up).normalized();
    Vec3 u = r.cross(f);
    Mat4 res = identity();
    res.m[0][0] = r.x;  res.m[0][1] = r.y;  res.m[0][2] = r.z;  res.m[0][3] = -r.dot(eye);
    res.m[1][0] = u.x;  res.m[1][1] = u.y;  res.m[1][2] = u.z;  res.m[1][3] = -u.dot(eye);
    res.m[2][0] = -f.x; res.m[2][1] = -f.y; res.m[2][2] = -f.z; res.m[2][3] = f.dot(eye);
    return res;
  }

  Mat4 operator*(const Mat4& o) const {
    Mat4 r;
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        r.m[i][j] = m[i][0] * o.m[0][j] + m[i][1] * o.m[1][j] +
                    m[i][2] * o.m[2][j] + m[i][3] * o.m[3][j];
      }
    }
    return r;
  }

  Vec3 transformPoint(const Vec3& v) const {
    return Vec3(
      m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3],
      m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3],
      m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3]
    );
  }

  Vec3 transformDir(const Vec3& v) const {
    return Vec3(
      m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
      m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
      m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
    );
  }
};

// ============================================================================
// 3. FIXED-POOL MEMORY MANAGER
// ============================================================================
struct Vertex {
  Vec3 pos;
  bool used;
  bool selected;
};

struct Edge {
  uint16_t a, b; // Pool indices into g_vertices
  bool used;
  bool selected;
};

struct Face {
  uint16_t v[4]; // Up to quad (v[3] == 0xFFFF for triangle)
  uint8_t count; // 3 or 4
  bool used;
  bool selected;
};

enum KeyTrackType : uint8_t {
  TRACK_POS = 0,
  TRACK_ROT = 1,
  TRACK_SCALE = 2
};

enum InterpMode : uint8_t {
  INTERP_LINEAR = 0,
  INTERP_SMOOTH = 1 // Smoothstep / Hermite ease-in-out
};

struct Keyframe {
  uint16_t objId;
  int16_t frame;
  Vec3 value;
  uint8_t track; // KeyTrackType
  bool used;
};

class MemoryPool {
public:
  Vertex vertices[Config::MAX_VERTICES];
  Edge edges[Config::MAX_EDGES];
  Face faces[Config::MAX_FACES];
  Keyframe keyframes[Config::MAX_KEYFRAMES];

  void resetAll() {
    for (int i = 0; i < Config::MAX_VERTICES; ++i) vertices[i].used = false;
    for (int i = 0; i < Config::MAX_EDGES; ++i) edges[i].used = false;
    for (int i = 0; i < Config::MAX_FACES; ++i) faces[i].used = false;
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) keyframes[i].used = false;
  }

  int allocVertex(const Vec3& p) {
    for (int i = 0; i < Config::MAX_VERTICES; ++i) {
      if (!vertices[i].used) {
        vertices[i].pos = p;
        vertices[i].used = true;
        vertices[i].selected = false;
        return i;
      }
    }
    return -1;
  }

  void freeVertex(int idx) {
    if (idx >= 0 && idx < Config::MAX_VERTICES) vertices[idx].used = false;
  }

  int allocEdge(uint16_t a, uint16_t b) {
    for (int i = 0; i < Config::MAX_EDGES; ++i) {
      if (!edges[i].used) {
        edges[i].a = a;
        edges[i].b = b;
        edges[i].used = true;
        edges[i].selected = false;
        return i;
      }
    }
    return -1;
  }

  void freeEdge(int idx) {
    if (idx >= 0 && idx < Config::MAX_EDGES) edges[idx].used = false;
  }

  int allocFace(uint16_t v0, uint16_t v1, uint16_t v2, uint16_t v3 = 0xFFFF) {
    for (int i = 0; i < Config::MAX_FACES; ++i) {
      if (!faces[i].used) {
        faces[i].v[0] = v0;
        faces[i].v[1] = v1;
        faces[i].v[2] = v2;
        faces[i].v[3] = v3;
        faces[i].count = (v3 == 0xFFFF) ? 3 : 4;
        faces[i].used = true;
        faces[i].selected = false;
        return i;
      }
    }
    return -1;
  }

  void freeFace(int idx) {
    if (idx >= 0 && idx < Config::MAX_FACES) faces[idx].used = false;
  }

  int allocKeyframe(uint16_t objId, int16_t frame, uint8_t track, const Vec3& val) {
    // Overwrite if exists at same objId, frame, track
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      if (keyframes[i].used && keyframes[i].objId == objId &&
          keyframes[i].frame == frame && keyframes[i].track == track) {
        keyframes[i].value = val;
        return i;
      }
    }
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      if (!keyframes[i].used) {
        keyframes[i].objId = objId;
        keyframes[i].frame = frame;
        keyframes[i].track = track;
        keyframes[i].value = val;
        keyframes[i].used = true;
        return i;
      }
    }
    return -1;
  }

  void freeKeyframesForObject(uint16_t objId) {
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      if (keyframes[i].used && keyframes[i].objId == objId) {
        keyframes[i].used = false;
      }
    }
  }

  int usedVerticesCount() const {
    int c = 0;
    for (int i = 0; i < Config::MAX_VERTICES; ++i) if (vertices[i].used) ++c;
    return c;
  }
  int usedEdgesCount() const {
    int c = 0;
    for (int i = 0; i < Config::MAX_EDGES; ++i) if (edges[i].used) ++c;
    return c;
  }
  int usedFacesCount() const {
    int c = 0;
    for (int i = 0; i < Config::MAX_FACES; ++i) if (faces[i].used) ++c;
    return c;
  }
  int usedKeyframesCount() const {
    int c = 0;
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) if (keyframes[i].used) ++c;
    return c;
  }
};

MemoryPool g_pool;

// ============================================================================
// 4. EDITABLE MESH SYSTEM
// ============================================================================
constexpr int MAX_OBJ_VERTS = 48;
constexpr int MAX_OBJ_EDGES = 96;
constexpr int MAX_OBJ_FACES = 48;

struct Mesh {
  uint16_t vIdx[MAX_OBJ_VERTS];
  uint16_t eIdx[MAX_OBJ_EDGES];
  uint16_t fIdx[MAX_OBJ_FACES];
  uint8_t vCount;
  uint8_t eCount;
  uint8_t fCount;

  void init() {
    vCount = eCount = fCount = 0;
  }

  void release() {
    for (int i = 0; i < vCount; ++i) g_pool.freeVertex(vIdx[i]);
    for (int i = 0; i < eCount; ++i) g_pool.freeEdge(eIdx[i]);
    for (int i = 0; i < fCount; ++i) g_pool.freeFace(fIdx[i]);
    init();
  }

  int addVertex(const Vec3& p) {
    if (vCount >= MAX_OBJ_VERTS) return -1;
    int idx = g_pool.allocVertex(p);
    if (idx < 0) return -1;
    vIdx[vCount++] = (uint16_t)idx;
    return idx;
  }

  int addEdgeLocal(uint8_t localA, uint8_t localB) {
    if (eCount >= MAX_OBJ_EDGES || localA >= vCount || localB >= vCount) return -1;
    uint16_t ga = vIdx[localA], gb = vIdx[localB];
    // Avoid duplicate edge
    for (int i = 0; i < eCount; ++i) {
      Edge& e = g_pool.edges[eIdx[i]];
      if ((e.a == ga && e.b == gb) || (e.a == gb && e.b == ga)) return eIdx[i];
    }
    int idx = g_pool.allocEdge(ga, gb);
    if (idx < 0) return -1;
    eIdx[eCount++] = (uint16_t)idx;
    return idx;
  }

  int addEdgeGlobal(uint16_t ga, uint16_t gb) {
    if (eCount >= MAX_OBJ_EDGES) return -1;
    for (int i = 0; i < eCount; ++i) {
      Edge& e = g_pool.edges[eIdx[i]];
      if ((e.a == ga && e.b == gb) || (e.a == gb && e.b == ga)) return eIdx[i];
    }
    int idx = g_pool.allocEdge(ga, gb);
    if (idx < 0) return -1;
    eIdx[eCount++] = (uint16_t)idx;
    return idx;
  }

  int addFaceLocal(uint8_t a, uint8_t b, uint8_t c, int16_t d = -1) {
    if (fCount >= MAX_OBJ_FACES) return -1;
    uint16_t gd = (d >= 0) ? vIdx[d] : 0xFFFF;
    int idx = g_pool.allocFace(vIdx[a], vIdx[b], vIdx[c], gd);
    if (idx < 0) return -1;
    fIdx[fCount++] = (uint16_t)idx;
    addEdgeLocal(a, b);
    addEdgeLocal(b, c);
    if (d >= 0) {
      addEdgeLocal(c, (uint8_t)d);
      addEdgeLocal((uint8_t)d, a);
    } else {
      addEdgeLocal(c, a);
    }
    return idx;
  }

  bool cloneFrom(const Mesh& src) {
    init();
    for (int i = 0; i < src.vCount; ++i) {
      if (addVertex(g_pool.vertices[src.vIdx[i]].pos) < 0) { release(); return false; }
    }
    auto findLocal = [&](uint16_t gIdx) -> int16_t {
      for (int i = 0; i < src.vCount; ++i) if (src.vIdx[i] == gIdx) return i;
      return -1;
    };
    for (int i = 0; i < src.fCount; ++i) {
      const Face& f = g_pool.faces[src.fIdx[i]];
      int16_t l0 = findLocal(f.v[0]);
      int16_t l1 = findLocal(f.v[1]);
      int16_t l2 = findLocal(f.v[2]);
      int16_t l3 = (f.count == 4) ? findLocal(f.v[3]) : -1;
      if (addFaceLocal(l0, l1, l2, l3) < 0) { release(); return false; }
    }
    return true;
  }

  void clearSelection() {
    for (int i = 0; i < vCount; ++i) g_pool.vertices[vIdx[i]].selected = false;
    for (int i = 0; i < eCount; ++i) g_pool.edges[eIdx[i]].selected = false;
    for (int i = 0; i < fCount; ++i) g_pool.faces[fIdx[i]].selected = false;
  }

  Vec3 faceNormal(int facePoolIdx) const {
    const Face& f = g_pool.faces[facePoolIdx];
    Vec3 p0 = g_pool.vertices[f.v[0]].pos;
    Vec3 p1 = g_pool.vertices[f.v[1]].pos;
    Vec3 p2 = g_pool.vertices[f.v[2]].pos;
    return (p1 - p0).cross(p2 - p0).normalized();
  }

  Vec3 faceCenter(int facePoolIdx) const {
    const Face& f = g_pool.faces[facePoolIdx];
    Vec3 c;
    for (int i = 0; i < f.count; ++i) c = c + g_pool.vertices[f.v[i]].pos;
    return c / (float)f.count;
  }

  // Extrude the currently selected face(s) along their normal
  bool extrudeSelectedFace(float dist = 0.5f) {
    for (int fi = 0; fi < fCount; ++fi) {
      uint16_t fp = fIdx[fi];
      if (!g_pool.faces[fp].selected) continue;
      Face orig = g_pool.faces[fp];
      Vec3 n = faceNormal(fp) * dist;

      // Check capacity
      if (vCount + orig.count > MAX_OBJ_VERTS || fCount + orig.count > MAX_OBJ_FACES) {
        return false;
      }

      uint16_t newV[4];
      for (int k = 0; k < orig.count; ++k) {
        int nv = addVertex(g_pool.vertices[orig.v[k]].pos + n);
        if (nv < 0) return false;
        newV[k] = (uint16_t)nv;
      }

      // Update original face to become the extruded cap
      for (int k = 0; k < orig.count; ++k) {
        g_pool.faces[fp].v[k] = newV[k];
      }
      // Add cap edges
      for (int k = 0; k < orig.count; ++k) {
        int nk = (k + 1) % orig.count;
        addEdgeGlobal(newV[k], newV[nk]);
        addEdgeGlobal(orig.v[k], newV[k]);
      }
      // Add side quad faces
      for (int k = 0; k < orig.count; ++k) {
        int nk = (k + 1) % orig.count;
        int sf = g_pool.allocFace(orig.v[k], orig.v[nk], newV[nk], newV[k]);
        if (sf >= 0 && fCount < MAX_OBJ_FACES) {
          fIdx[fCount++] = (uint16_t)sf;
        }
      }
      return true;
    }
    return false;
  }
};

// Primitive Builders
namespace MeshBuilder {
  bool buildCube(Mesh& m, float size = 1.0f) {
    m.init();
    float h = size * 0.5f;
    m.addVertex(Vec3(-h, -h, -h)); // 0
    m.addVertex(Vec3( h, -h, -h)); // 1
    m.addVertex(Vec3( h,  h, -h)); // 2
    m.addVertex(Vec3(-h,  h, -h)); // 3
    m.addVertex(Vec3(-h, -h,  h)); // 4
    m.addVertex(Vec3( h, -h,  h)); // 5
    m.addVertex(Vec3( h,  h,  h)); // 6
    m.addVertex(Vec3(-h,  h,  h)); // 7

    m.addFaceLocal(0, 3, 2, 1); // Back
    m.addFaceLocal(4, 5, 6, 7); // Front
    m.addFaceLocal(0, 1, 5, 4); // Bottom
    m.addFaceLocal(2, 3, 7, 6); // Top
    m.addFaceLocal(0, 4, 7, 3); // Left
    m.addFaceLocal(1, 2, 6, 5); // Right
    return m.vCount == 8;
  }

  bool buildPlane(Mesh& m, float size = 1.5f) {
    m.init();
    float h = size * 0.5f;
    m.addVertex(Vec3(-h, 0, -h));
    m.addVertex(Vec3( h, 0, -h));
    m.addVertex(Vec3( h, 0,  h));
    m.addVertex(Vec3(-h, 0,  h));
    m.addFaceLocal(0, 1, 2, 3);
    return m.vCount == 4;
  }

  bool buildUVSphere(Mesh& m, float r = 0.65f, int segs = 6, int rings = 4) {
    m.init();
    // Top pole (0)
    m.addVertex(Vec3(0, r, 0));
    // Intermediate rings
    for (int iy = 1; iy < rings; ++iy) {
      float phi = Config::PI_F * (float)iy / (float)rings;
      float y = r * cosf(phi);
      float rr = r * sinf(phi);
      for (int ix = 0; ix < segs; ++ix) {
        float theta = 2.0f * Config::PI_F * (float)ix / (float)segs;
        m.addVertex(Vec3(rr * cosf(theta), y, rr * sinf(theta)));
      }
    }
    // Bottom pole
    int bot = m.vCount;
    m.addVertex(Vec3(0, -r, 0));

    // Top cap
    for (int ix = 0; ix < segs; ++ix) {
      int nx = (ix + 1) % segs;
      m.addFaceLocal(0, 1 + nx, 1 + ix);
    }
    // Middle quads
    for (int iy = 0; iy < rings - 2; ++iy) {
      int row0 = 1 + iy * segs;
      int row1 = 1 + (iy + 1) * segs;
      for (int ix = 0; ix < segs; ++ix) {
        int nx = (ix + 1) % segs;
        m.addFaceLocal(row0 + ix, row0 + nx, row1 + nx, row1 + ix);
      }
    }
    // Bottom cap
    int lastRow = 1 + (rings - 2) * segs;
    for (int ix = 0; ix < segs; ++ix) {
      int nx = (ix + 1) % segs;
      m.addFaceLocal(lastRow + ix, lastRow + nx, bot);
    }
    return m.vCount > 0;
  }

  bool buildCylinder(Mesh& m, float r = 0.5f, float h = 1.0f, int segs = 8) {
    m.init();
    float hh = h * 0.5f;
    for (int i = 0; i < segs; ++i) {
      float a = 2.0f * Config::PI_F * (float)i / (float)segs;
      m.addVertex(Vec3(r * cosf(a), -hh, r * sinf(a))); // bottom 0..segs-1
    }
    for (int i = 0; i < segs; ++i) {
      float a = 2.0f * Config::PI_F * (float)i / (float)segs;
      m.addVertex(Vec3(r * cosf(a),  hh, r * sinf(a))); // top segs..2*segs-1
    }
    for (int i = 0; i < segs; ++i) {
      int ni = (i + 1) % segs;
      m.addFaceLocal(i, ni, segs + ni, segs + i);
    }
    // Cap edges/triangles fan
    for (int i = 1; i < segs - 1; ++i) {
      m.addFaceLocal(0, i + 1, i);
      m.addFaceLocal(segs, segs + i, segs + i + 1);
    }
    return m.vCount == segs * 2;
  }

  bool buildCone(Mesh& m, float r = 0.55f, float h = 1.1f, int segs = 8) {
    m.init();
    float hh = h * 0.5f;
    for (int i = 0; i < segs; ++i) {
      float a = 2.0f * Config::PI_F * (float)i / (float)segs;
      m.addVertex(Vec3(r * cosf(a), -hh, r * sinf(a)));
    }
    int apex = m.vCount;
    m.addVertex(Vec3(0, hh, 0));
    for (int i = 0; i < segs; ++i) {
      int ni = (i + 1) % segs;
      m.addFaceLocal(i, ni, apex);
    }
    for (int i = 1; i < segs - 1; ++i) {
      m.addFaceLocal(0, i + 1, i);
    }
    return m.vCount == segs + 1;
  }

  bool buildCustomStarter(Mesh& m) {
    // Editable 3D Pyramid / Wedge starter for custom modeling
    m.init();
    m.addVertex(Vec3(-0.5f, 0, -0.5f));
    m.addVertex(Vec3( 0.5f, 0, -0.5f));
    m.addVertex(Vec3( 0.0f, 0,  0.6f));
    m.addVertex(Vec3( 0.0f, 0.8f, 0.0f));
    m.addFaceLocal(0, 2, 1);
    m.addFaceLocal(0, 1, 3);
    m.addFaceLocal(1, 2, 3);
    m.addFaceLocal(2, 0, 3);
    return m.vCount == 4;
  }
}

// ============================================================================
// 5. OBJECT & SCENE MANAGER + ANIMATION SYSTEM
// ============================================================================
enum ObjectType : uint8_t {
  OBJ_CUBE = 0,
  OBJ_SPHERE,
  OBJ_CYLINDER,
  OBJ_PLANE,
  OBJ_CONE,
  OBJ_CUSTOM
};

struct SceneObject {
  uint16_t id;
  ObjectType type;
  char name[Config::NAME_LEN];
  bool used;
  bool visible;
  Vec3 pos;
  Vec3 rot;   // Degrees X/Y/Z
  Vec3 scale;
  Mesh mesh;

  Mat4 worldMatrix() const {
    return Mat4::fromTRS(pos, rot, scale);
  }
};

class AnimationSystem {
public:
  int16_t currentFrame = 0;
  int16_t startFrame   = 0;
  int16_t endFrame     = 60;
  uint8_t fps          = 15;
  InterpMode interp    = INTERP_SMOOTH;
  bool playing         = false;
  uint32_t lastStepMs  = 0;

  void insertKeyframe(uint16_t objId, uint8_t track, const Vec3& val) {
    g_pool.allocKeyframe(objId, currentFrame, track, val);
  }

  void insertAllTRS(const SceneObject& obj) {
    g_pool.allocKeyframe(obj.id, currentFrame, TRACK_POS, obj.pos);
    g_pool.allocKeyframe(obj.id, currentFrame, TRACK_ROT, obj.rot);
    g_pool.allocKeyframe(obj.id, currentFrame, TRACK_SCALE, obj.scale);
  }

  void deleteKeyframeAtCurrent(uint16_t objId) {
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      if (g_pool.keyframes[i].used && g_pool.keyframes[i].objId == objId &&
          g_pool.keyframes[i].frame == currentFrame) {
        g_pool.keyframes[i].used = false;
      }
    }
  }

  bool hasKeyframeAt(uint16_t objId, int16_t frame) const {
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      if (g_pool.keyframes[i].used && g_pool.keyframes[i].objId == objId &&
          g_pool.keyframes[i].frame == frame) return true;
    }
    return false;
  }

  bool evaluateTrack(uint16_t objId, uint8_t track, int16_t frame, Vec3& outVal) const {
    const Keyframe* prev = nullptr;
    const Keyframe* next = nullptr;

    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      const Keyframe& k = g_pool.keyframes[i];
      if (!k.used || k.objId != objId || k.track != track) continue;
      if (k.frame <= frame) {
        if (!prev || k.frame > prev->frame) prev = &k;
      }
      if (k.frame >= frame) {
        if (!next || k.frame < next->frame) next = &k;
      }
    }

    if (!prev && !next) return false;
    if (!prev) { outVal = next->value; return true; }
    if (!next || prev->frame == next->frame) { outVal = prev->value; return true; }

    float t = (float)(frame - prev->frame) / (float)(next->frame - prev->frame);
    if (interp == INTERP_SMOOTH) {
      // Cubic Hermite smoothstep: 3t^2 - 2t^3
      t = t * t * (3.0f - 2.0f * t);
    }
    outVal = prev->value + (next->value - prev->value) * t;
    return true;
  }

  void applyToObject(SceneObject& obj) const {
    Vec3 v;
    if (evaluateTrack(obj.id, TRACK_POS, currentFrame, v))   obj.pos = v;
    if (evaluateTrack(obj.id, TRACK_ROT, currentFrame, v))   obj.rot = v;
    if (evaluateTrack(obj.id, TRACK_SCALE, currentFrame, v)) obj.scale = v;
  }

  int16_t jumpToKeyframe(uint16_t objId, int dir) {
    int16_t best = currentFrame;
    bool found = false;
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      const Keyframe& k = g_pool.keyframes[i];
      if (!k.used || k.objId != objId) continue;
      if (dir > 0 && k.frame > currentFrame) {
        if (!found || k.frame < best) { best = k.frame; found = true; }
      } else if (dir < 0 && k.frame < currentFrame) {
        if (!found || k.frame > best) { best = k.frame; found = true; }
      }
    }
    if (found) currentFrame = best;
    return currentFrame;
  }
};

class SceneManager {
public:
  SceneObject objects[Config::MAX_OBJECTS];
  int activeIndex = -1;
  uint16_t nextId = 1;
  AnimationSystem anim;

  void init() {
    g_pool.resetAll();
    for (int i = 0; i < Config::MAX_OBJECTS; ++i) objects[i].used = false;
    activeIndex = -1;
    nextId = 1;
    anim.currentFrame = 0;
    anim.startFrame = 0;
    anim.endFrame = 60;
    anim.playing = false;
    // Start with one default Cube so the user has an immediate canvas (can delete/replace anytime)
    createObject(OBJ_CUBE);
  }

  const char* typePrefix(ObjectType t) const {
    switch (t) {
      case OBJ_CUBE:     return "Cube";
      case OBJ_SPHERE:   return "Sphere";
      case OBJ_CYLINDER: return "Cyl";
      case OBJ_PLANE:    return "Plane";
      case OBJ_CONE:     return "Cone";
      case OBJ_CUSTOM:   return "Custom";
    }
    return "Obj";
  }

  int createObject(ObjectType t) {
    int slot = -1;
    for (int i = 0; i < Config::MAX_OBJECTS; ++i) {
      if (!objects[i].used) { slot = i; break; }
    }
    if (slot < 0) return -1;

    SceneObject& o = objects[slot];
    o.id = nextId++;
    o.type = t;
    snprintf(o.name, Config::NAME_LEN, "%s.%02d", typePrefix(t), o.id);
    o.visible = true;
    o.pos = Vec3(0, 0, 0);
    o.rot = Vec3(0, 0, 0);
    o.scale = Vec3(1, 1, 1);

    bool ok = false;
    switch (t) {
      case OBJ_CUBE:     ok = MeshBuilder::buildCube(o.mesh); break;
      case OBJ_SPHERE:   ok = MeshBuilder::buildUVSphere(o.mesh); break;
      case OBJ_CYLINDER: ok = MeshBuilder::buildCylinder(o.mesh); break;
      case OBJ_PLANE:    ok = MeshBuilder::buildPlane(o.mesh); break;
      case OBJ_CONE:     ok = MeshBuilder::buildCone(o.mesh); break;
      case OBJ_CUSTOM:   ok = MeshBuilder::buildCustomStarter(o.mesh); break;
    }
    if (!ok) {
      o.mesh.release();
      return -1;
    }
    o.used = true;
    activeIndex = slot;
    return slot;
  }

  int duplicateActive() {
    SceneObject* src = activeObject();
    if (!src) return -1;
    int slot = -1;
    for (int i = 0; i < Config::MAX_OBJECTS; ++i) {
      if (!objects[i].used) { slot = i; break; }
    }
    if (slot < 0) return -1;

    SceneObject& dst = objects[slot];
    if (!dst.mesh.cloneFrom(src->mesh)) return -1;
    dst.id = nextId++;
    dst.type = src->type;
    snprintf(dst.name, Config::NAME_LEN, "%.7s.%02d", src->name, dst.id);
    dst.visible = src->visible;
    dst.pos = src->pos + Vec3(0.5f, 0, 0);
    dst.rot = src->rot;
    dst.scale = src->scale;
    dst.used = true;

    // Duplicate keyframes
    for (int i = 0; i < Config::MAX_KEYFRAMES; ++i) {
      if (g_pool.keyframes[i].used && g_pool.keyframes[i].objId == src->id) {
        g_pool.allocKeyframe(dst.id, g_pool.keyframes[i].frame,
                             g_pool.keyframes[i].track, g_pool.keyframes[i].value);
      }
    }
    activeIndex = slot;
    return slot;
  }

  bool deleteActive() {
    SceneObject* o = activeObject();
    if (!o) return false;
    g_pool.freeKeyframesForObject(o->id);
    o->mesh.release();
    o->used = false;
    // Select next available
    activeIndex = -1;
    for (int i = 0; i < Config::MAX_OBJECTS; ++i) {
      if (objects[i].used) { activeIndex = i; break; }
    }
    return true;
  }

  SceneObject* activeObject() {
    if (activeIndex >= 0 && activeIndex < Config::MAX_OBJECTS && objects[activeIndex].used) {
      return &objects[activeIndex];
    }
    return nullptr;
  }

  int objectCount() const {
    int c = 0;
    for (int i = 0; i < Config::MAX_OBJECTS; ++i) if (objects[i].used) ++c;
    return c;
  }

  void evaluateAnimation() {
    for (int i = 0; i < Config::MAX_OBJECTS; ++i) {
      if (objects[i].used) anim.applyToObject(objects[i]);
    }
  }

  void tickAnimation(uint32_t nowMs) {
    if (!anim.playing) return;
    uint32_t interval = 1000 / (anim.fps > 0 ? anim.fps : 1);
    if (nowMs - anim.lastStepMs >= interval) {
      anim.lastStepMs = nowMs;
      anim.currentFrame++;
      if (anim.currentFrame > anim.endFrame) anim.currentFrame = anim.startFrame;
      evaluateAnimation();
    }
  }
};

SceneManager g_scene;

// ============================================================================
// 6. TRANSFORM & UNDO/REDO SYSTEM
// ============================================================================
enum TransformOp : uint8_t {
  TF_NONE = 0,
  TF_GRAB,
  TF_ROTATE,
  TF_SCALE
};

enum AxisConstraint : uint8_t {
  AXIS_X = 0,
  AXIS_Y,
  AXIS_Z,
  AXIS_ALL
};

enum TransformSpace : uint8_t {
  SPACE_GLOBAL = 0,
  SPACE_LOCAL
};

struct UndoEntry {
  bool used;
  bool isVertex; // false = object TRS, true = single vertex pos
  uint16_t targetId; // objIndex or vertexPoolIdx
  Vec3 oldPos, oldRot, oldScale;
  Vec3 newPos, newRot, newScale;
};

class UndoStack {
public:
  UndoEntry stack[Config::MAX_UNDO];
  int head = 0;
  int count = 0;
  int redoCount = 0;

  void clear() {
    head = count = redoCount = 0;
    for (int i = 0; i < Config::MAX_UNDO; ++i) stack[i].used = false;
  }

  void pushObjectTransform(int objIdx, const Vec3& op, const Vec3& orot, const Vec3& os,
                           const Vec3& np, const Vec3& nrot, const Vec3& ns) {
    UndoEntry& e = stack[head];
    e.used = true;
    e.isVertex = false;
    e.targetId = (uint16_t)objIdx;
    e.oldPos = op; e.oldRot = orot; e.oldScale = os;
    e.newPos = np; e.newRot = nrot; e.newScale = ns;
    head = (head + 1) % Config::MAX_UNDO;
    if (count < Config::MAX_UNDO) ++count;
    redoCount = 0;
  }

  void pushVertexMove(uint16_t vPoolIdx, const Vec3& oldP, const Vec3& newP) {
    UndoEntry& e = stack[head];
    e.used = true;
    e.isVertex = true;
    e.targetId = vPoolIdx;
    e.oldPos = oldP;
    e.newPos = newP;
    head = (head + 1) % Config::MAX_UNDO;
    if (count < Config::MAX_UNDO) ++count;
    redoCount = 0;
  }

  bool undo() {
    if (count <= 0) return false;
    head = (head - 1 + Config::MAX_UNDO) % Config::MAX_UNDO;
    count--;
    redoCount++;
    const UndoEntry& e = stack[head];
    if (!e.used) return false;
    if (e.isVertex) {
      if (e.targetId < Config::MAX_VERTICES && g_pool.vertices[e.targetId].used) {
        g_pool.vertices[e.targetId].pos = e.oldPos;
      }
    } else if (e.targetId < Config::MAX_OBJECTS && g_scene.objects[e.targetId].used) {
      SceneObject& o = g_scene.objects[e.targetId];
      o.pos = e.oldPos; o.rot = e.oldRot; o.scale = e.oldScale;
    }
    return true;
  }

  bool redo() {
    if (redoCount <= 0) return false;
    const UndoEntry& e = stack[head];
    head = (head + 1) % Config::MAX_UNDO;
    count++;
    redoCount--;
    if (!e.used) return false;
    if (e.isVertex) {
      if (e.targetId < Config::MAX_VERTICES && g_pool.vertices[e.targetId].used) {
        g_pool.vertices[e.targetId].pos = e.newPos;
      }
    } else if (e.targetId < Config::MAX_OBJECTS && g_scene.objects[e.targetId].used) {
      SceneObject& o = g_scene.objects[e.targetId];
      o.pos = e.newPos; o.rot = e.newRot; o.scale = e.newScale;
    }
    return true;
  }
};

UndoStack g_undo;

// ============================================================================
// 7. CAMERA & 3D SOFTWARE RENDERER
// ============================================================================
enum RenderMode : uint8_t {
  RENDER_WIREFRAME = 0,
  RENDER_SOLID
};

class Camera3D {
public:
  Vec3 target = Vec3(0, 0, 0);
  float yawDeg = 35.0f;
  float pitchDeg = 25.0f;
  float distance = 4.2f;
  float fovDeg = 55.0f;
  bool ortho = false;

  void reset() {
    target = Vec3(0, 0, 0);
    yawDeg = 35.0f;
    pitchDeg = 25.0f;
    distance = 4.2f;
    fovDeg = 55.0f;
    ortho = false;
  }

  Vec3 position() const {
    float yr = yawDeg * Config::DEG2RAD;
    float pr = pitchDeg * Config::DEG2RAD;
    float cp = cosf(pr);
    return target + Vec3(distance * cp * sinf(yr),
                         distance * sinf(pr),
                         distance * cp * cosf(yr));
  }

  Mat4 viewMatrix() const {
    return Mat4::lookAt(position(), target, Vec3(0, 1, 0));
  }

  bool project(const Vec3& viewPt, Vec2& outScreen, float& outDepth) const {
    outDepth = -viewPt.z; // +Z is in front of camera
    if (!ortho && outDepth < 0.15f) return false;

    const float cx = Config::SCREEN_W * 0.5f;
    const float cy = Config::SCREEN_H * 0.5f + 3.0f; // slight offset for top bar
    float scale;
    if (ortho) {
      scale = 34.0f / (distance * 0.35f + 0.2f);
    } else {
      float f = 1.0f / tanf((fovDeg * 0.5f) * Config::DEG2RAD);
      scale = (Config::SCREEN_H * 0.5f) * f / outDepth;
    }
    int sx = (int)roundf(cx + viewPt.x * scale);
    int sy = (int)roundf(cy - viewPt.y * scale);
    outScreen.x = (int16_t)sx;
    outScreen.y = (int16_t)sy;
    return true;
  }
};

struct RenderFaceItem {
  Vec2 p[4];
  uint8_t count;
  float depth;
  bool isSelectedObj;
  bool isSelectedFace;
};

class Renderer3D {
public:
  RenderMode mode = RENDER_WIREFRAME;
  bool showGrid = true;
  bool showAxes = true;

  void drawLineClipped(int x0, int y0, int x1, int y1, uint16_t color = SSD1306_WHITE) {
    // Fast bounds rejection to avoid Adafruit_GFX huge-coord slowdowns
    if ((x0 < -64 && x1 < -64) || (x0 > 192 && x1 > 192) ||
        (y0 < -64 && y1 < -64) || (y0 > 128 && y1 > 128)) return;
    display.drawLine(x0, y0, x1, y1, color);
  }

  void drawDashedLine(int x0, int y0, int x1, int y1) {
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, step = 0;
    while (true) {
      if ((step++ & 3) == 0 && x0 >= 0 && x0 < 128 && y0 >= 9 && y0 < 56) {
        display.drawPixel(x0, y0, SSD1306_WHITE);
      }
      if (x0 == x1 && y0 == y1) break;
      int e2 = 2 * err;
      if (e2 >= dy) { err += dy; x0 += sx; }
      if (e2 <= dx) { err += dx; y0 += sy; }
    }
  }

  void renderScene(const Camera3D& cam, bool editMode) {
    Mat4 view = cam.viewMatrix();

    // 1. 3D Floor Grid
    if (showGrid) {
      for (int i = -2; i <= 2; ++i) {
        Vec2 a, b;
        float da, db;
        if (cam.project(view.transformPoint(Vec3((float)i, 0, -2)), a, da) &&
            cam.project(view.transformPoint(Vec3((float)i, 0,  2)), b, db)) {
          drawDashedLine(a.x, a.y, b.x, b.y);
        }
        if (cam.project(view.transformPoint(Vec3(-2, 0, (float)i)), a, da) &&
            cam.project(view.transformPoint(Vec3( 2, 0, (float)i)), b, db)) {
          drawDashedLine(a.x, a.y, b.x, b.y);
        }
      }
    }

    // 2. World X/Y/Z Axes
    if (showAxes) {
      Vec2 o, ax;
      float d0, d1;
      if (cam.project(view.transformPoint(Vec3(0, 0, 0)), o, d0)) {
        if (cam.project(view.transformPoint(Vec3(1.2f, 0, 0)), ax, d1)) {
          drawLineClipped(o.x, o.y, ax.x, ax.y);
          display.setCursor(ax.x + 1, ax.y - 3); display.print("X");
        }
        if (cam.project(view.transformPoint(Vec3(0, 1.2f, 0)), ax, d1)) {
          drawLineClipped(o.x, o.y, ax.x, ax.y);
          display.setCursor(ax.x + 1, ax.y - 3); display.print("Y");
        }
        if (cam.project(view.transformPoint(Vec3(0, 0, 1.2f)), ax, d1)) {
          drawLineClipped(o.x, o.y, ax.x, ax.y);
          display.setCursor(ax.x + 1, ax.y - 3); display.print("Z");
        }
      }
    }

    // 3. Render Objects
    if (mode == RENDER_SOLID) {
      renderSolid(cam, view, editMode);
    } else {
      renderWireframe(cam, view, editMode);
    }
  }

  void renderWireframe(const Camera3D& cam, const Mat4& view, bool editMode) {
    for (int oi = 0; oi < Config::MAX_OBJECTS; ++oi) {
      const SceneObject& obj = g_scene.objects[oi];
      if (!obj.used || !obj.visible) continue;

      bool isActive = (oi == g_scene.activeIndex);
      Mat4 mv = view * obj.worldMatrix();

      // Draw edges
      for (int ei = 0; ei < obj.mesh.eCount; ++ei) {
        const Edge& e = g_pool.edges[obj.mesh.eIdx[ei]];
        Vec3 va = mv.transformPoint(g_pool.vertices[e.a].pos);
        Vec3 vb = mv.transformPoint(g_pool.vertices[e.b].pos);
        Vec2 sa, sb;
        float da, db;
        if (cam.project(va, sa, da) && cam.project(vb, sb, db)) {
          drawLineClipped(sa.x, sa.y, sb.x, sb.y);
          if (editMode && isActive && e.selected) {
            // Thicken selected edge
            drawLineClipped(sa.x + 1, sa.y, sb.x + 1, sb.y);
          }
        }
      }

      // Origin / Pivot indicator
      Vec2 orig;
      float dOrig;
      if (cam.project(mv.transformPoint(Vec3(0, 0, 0)), orig, dOrig)) {
        if (isActive) {
          display.drawCircle(orig.x, orig.y, 2, SSD1306_WHITE);
        } else {
          display.drawPixel(orig.x, orig.y, SSD1306_WHITE);
        }
      }

      // Edit mode vertex/face highlights
      if (editMode && isActive) {
        for (int vi = 0; vi < obj.mesh.vCount; ++vi) {
          uint16_t vp = obj.mesh.vIdx[vi];
          Vec2 sv; float dv;
          if (cam.project(mv.transformPoint(g_pool.vertices[vp].pos), sv, dv)) {
            if (g_pool.vertices[vp].selected) {
              display.fillRect(sv.x - 1, sv.y - 1, 3, 3, SSD1306_WHITE);
            } else {
              display.drawPixel(sv.x, sv.y, SSD1306_WHITE);
            }
          }
        }
        for (int fi = 0; fi < obj.mesh.fCount; ++fi) {
          uint16_t fp = obj.mesh.fIdx[fi];
          if (g_pool.faces[fp].selected) {
            Vec2 sf; float df;
            if (cam.project(mv.transformPoint(obj.mesh.faceCenter(fp)), sf, df)) {
              display.drawRect(sf.x - 2, sf.y - 2, 5, 5, SSD1306_WHITE);
            }
          }
        }
      }
    }
  }

  void renderSolid(const Camera3D& cam, const Mat4& view, bool editMode) {
    static RenderFaceItem faceQueue[160];
    int qCount = 0;

    for (int oi = 0; oi < Config::MAX_OBJECTS; ++oi) {
      const SceneObject& obj = g_scene.objects[oi];
      if (!obj.used || !obj.visible) continue;
      bool isActive = (oi == g_scene.activeIndex);
      Mat4 mv = view * obj.worldMatrix();

      for (int fi = 0; fi < obj.mesh.fCount && qCount < 160; ++fi) {
        const Face& f = g_pool.faces[obj.mesh.fIdx[fi]];
        Vec3 v0 = mv.transformPoint(g_pool.vertices[f.v[0]].pos);
        Vec3 v1 = mv.transformPoint(g_pool.vertices[f.v[1]].pos);
        Vec3 v2 = mv.transformPoint(g_pool.vertices[f.v[2]].pos);

        // Backface culling in view space
        Vec3 normal = (v1 - v0).cross(v2 - v0);
        if (!cam.ortho) {
          if (normal.dot(v0) >= 0.0f) continue;
        } else {
          if (normal.z <= 0.0f) continue;
        }

        RenderFaceItem& item = faceQueue[qCount];
        item.count = f.count;
        item.isSelectedObj = isActive;
        item.isSelectedFace = (editMode && isActive && f.selected);

        float sumD = 0;
        bool ok = true;
        for (int k = 0; k < f.count; ++k) {
          Vec3 vp = mv.transformPoint(g_pool.vertices[f.v[k]].pos);
          float d;
          if (!cam.project(vp, item.p[k], d)) { ok = false; break; }
          sumD += d;
        }
        if (ok) {
          item.depth = sumD / (float)f.count;
          qCount++;
        }
      }
    }

    // Painter's algorithm sort (far to near)
    for (int i = 0; i < qCount - 1; ++i) {
      for (int j = i + 1; j < qCount; ++j) {
        if (faceQueue[j].depth > faceQueue[i].depth) {
          RenderFaceItem tmp = faceQueue[i];
          faceQueue[i] = faceQueue[j];
          faceQueue[j] = tmp;
        }
      }
    }

    // Draw filled faces (black interior to occlude back lines, white outline)
    for (int i = 0; i < qCount; ++i) {
      const RenderFaceItem& it = faceQueue[i];
      uint16_t fillCol = it.isSelectedFace ? SSD1306_WHITE : SSD1306_BLACK;
      display.fillTriangle(it.p[0].x, it.p[0].y, it.p[1].x, it.p[1].y, it.p[2].x, it.p[2].y, fillCol);
      if (it.count == 4) {
        display.fillTriangle(it.p[0].x, it.p[0].y, it.p[2].x, it.p[2].y, it.p[3].x, it.p[3].y, fillCol);
      }
      for (int k = 0; k < it.count; ++k) {
        int nk = (k + 1) % it.count;
        drawLineClipped(it.p[k].x, it.p[k].y, it.p[nk].x, it.p[nk].y, SSD1306_WHITE);
      }
    }
  }
};

Camera3D g_cam;
Renderer3D g_renderer;

// ============================================================================
// 8. JOYSTICK INPUT MANAGER
// ============================================================================
struct InputState {
  int8_t dirX = 0; // -1, 0, +1 (with auto-repeat for menus)
  int8_t dirY = 0;
  float analogX = 0.0f; // -1.0 .. +1.0
  float analogY = 0.0f;
  bool click = false;
  bool longPress = false;
};

class InputManager {
public:
  int deadzone = 450; // Out of 2048 half-range (12-bit ADC: 0..4095)
  bool invertY = false;

  void init() {
    analogReadResolution(12);
    pinMode(Config::PIN_SW, INPUT_PULLUP);
    // Calibrate center at boot
    long sx = 0, sy = 0;
    for (int i = 0; i < 16; ++i) {
      sx += analogRead(Config::PIN_VRX);
      sy += analogRead(Config::PIN_VRY);
      delay(4);
    }
    centerX = sx / 16;
    centerY = sy / 16;
  }

  InputState poll(uint32_t nowMs) {
    InputState st;
    int rawX = analogRead(Config::PIN_VRX) - centerX;
    int rawY = analogRead(Config::PIN_VRY) - centerY;
    if (invertY) rawY = -rawY;

    if (abs(rawX) > deadzone) {
      st.analogX = constrain((float)rawX / 1600.0f, -1.0f, 1.0f);
    }
    if (abs(rawY) > deadzone) {
      st.analogY = constrain((float)rawY / 1600.0f, -1.0f, 1.0f);
    }

    int8_t nx = (rawX > deadzone) ? 1 : ((rawX < -deadzone) ? -1 : 0);
    int8_t ny = (rawY > deadzone) ? 1 : ((rawY < -deadzone) ? -1 : 0);

    // Digital repeat for menu navigation
    if (nx != lastDirX) {
      st.dirX = nx;
      lastRepeatX = nowMs + 280;
    } else if (nx != 0 && nowMs >= lastRepeatX) {
      st.dirX = nx;
      lastRepeatX = nowMs + 110;
    }
    lastDirX = nx;

    if (ny != lastDirY) {
      st.dirY = ny;
      lastRepeatY = nowMs + 280;
    } else if (ny != 0 && nowMs >= lastRepeatY) {
      st.dirY = ny;
      lastRepeatY = nowMs + 110;
    }
    lastDirY = ny;

    // Button handling (short click on release, long press at 550ms)
    bool pressed = (digitalRead(Config::PIN_SW) == LOW);
    if (pressed && !btnDown) {
      btnDown = true;
      btnDownMs = nowMs;
      longFired = false;
    } else if (pressed && btnDown && !longFired && (nowMs - btnDownMs >= 550)) {
      st.longPress = true;
      longFired = true;
    } else if (!pressed && btnDown) {
      if (!longFired && (nowMs - btnDownMs >= 25)) {
        st.click = true;
      }
      btnDown = false;
    }
    return st;
  }

private:
  int centerX = 2048;
  int centerY = 2048;
  int8_t lastDirX = 0, lastDirY = 0;
  uint32_t lastRepeatX = 0, lastRepeatY = 0;
  bool btnDown = false;
  bool longFired = false;
  uint32_t btnDownMs = 0;
};

InputManager g_input;

// ============================================================================
// 9. UI MANAGER (128x64 OLED)
// ============================================================================
enum EditorMode : uint8_t {
  UI_VIEWPORT = 0,
  UI_CONTEXT_MENU,
  UI_ADD_MENU,
  UI_OBJ_PROPS,
  UI_RENAME,
  UI_SCENE_MANAGER,
  UI_TIMELINE,
  UI_ANIM_PROPS,
  UI_CAMERA_CTRL,
  UI_PREFS
};

enum EditSelectMode : uint8_t {
  SEL_VERTEX = 0,
  SEL_EDGE,
  SEL_FACE
};

class UIManager {
public:
  EditorMode mode = UI_VIEWPORT;
  bool editMode = false;
  EditSelectMode editSelMode = SEL_VERTEX;
  int editCursor = 0;

  // Interactive Transform state
  TransformOp activeTf = TF_NONE;
  AxisConstraint tfAxis = AXIS_X;
  TransformSpace tfSpace = SPACE_GLOBAL;
  Vec3 tfStartPos, tfStartRot, tfStartScale;
  Vec3 tfStartVertPos;
  int tfVertPoolIdx = -1;

  // Menu cursors
  int menuIdx = 0;
  int scrollOffset = 0;
  int renameCharPos = 0;
  char toastMsg[24] = "";
  uint32_t toastUntil = 0;

  void showToast(const char* msg, uint32_t nowMs) {
    snprintf(toastMsg, sizeof(toastMsg), "%s", msg);
    toastUntil = nowMs + 1400;
  }

  void beginTransform(TransformOp op) {
    SceneObject* o = g_scene.activeObject();
    if (!o) return;
    activeTf = op;
    tfAxis = AXIS_X;
    if (editMode) {
      // Find first selected vertex (or vertex under cursor)
      tfVertPoolIdx = -1;
      for (int i = 0; i < o->mesh.vCount; ++i) {
        if (g_pool.vertices[o->mesh.vIdx[i]].selected) {
          tfVertPoolIdx = o->mesh.vIdx[i];
          break;
        }
      }
      if (tfVertPoolIdx >= 0) tfStartVertPos = g_pool.vertices[tfVertPoolIdx].pos;
    } else {
      tfStartPos = o->pos;
      tfStartRot = o->rot;
      tfStartScale = o->scale;
    }
    mode = UI_VIEWPORT;
  }

  void commitTransform(uint32_t nowMs) {
    SceneObject* o = g_scene.activeObject();
    if (o && activeTf != TF_NONE) {
      if (editMode && tfVertPoolIdx >= 0) {
        g_undo.pushVertexMove((uint16_t)tfVertPoolIdx, tfStartVertPos, g_pool.vertices[tfVertPoolIdx].pos);
      } else if (!editMode) {
        g_undo.pushObjectTransform(g_scene.activeIndex, tfStartPos, tfStartRot, tfStartScale,
                                   o->pos, o->rot, o->scale);
      }
      showToast("Applied", nowMs);
    }
    activeTf = TF_NONE;
  }

  void cancelTransform(uint32_t nowMs) {
    SceneObject* o = g_scene.activeObject();
    if (o && activeTf != TF_NONE) {
      if (editMode && tfVertPoolIdx >= 0) {
        g_pool.vertices[tfVertPoolIdx].pos = tfStartVertPos;
      } else if (!editMode) {
        o->pos = tfStartPos; o->rot = tfStartRot; o->scale = tfStartScale;
      }
      showToast("Cancelled", nowMs);
    }
    activeTf = TF_NONE;
  }

  void update(const InputState& in, uint32_t nowMs) {
    switch (mode) {
      case UI_VIEWPORT:      handleViewport(in, nowMs); break;
      case UI_CONTEXT_MENU:  handleContextMenu(in, nowMs); break;
      case UI_ADD_MENU:      handleAddMenu(in, nowMs); break;
      case UI_OBJ_PROPS:     handleObjProps(in, nowMs); break;
      case UI_RENAME:        handleRename(in, nowMs); break;
      case UI_SCENE_MANAGER: handleSceneManager(in, nowMs); break;
      case UI_TIMELINE:      handleTimeline(in, nowMs); break;
      case UI_ANIM_PROPS:    handleAnimProps(in, nowMs); break;
      case UI_CAMERA_CTRL:   handleCameraCtrl(in, nowMs); break;
      case UI_PREFS:         handlePrefs(in, nowMs); break;
    }
  }

  void draw(uint32_t nowMs) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);

    if (mode == UI_VIEWPORT || mode == UI_TIMELINE) {
      g_renderer.renderScene(g_cam, editMode);
      drawViewportHUD(nowMs);
      if (mode == UI_TIMELINE) drawTimelineBar();
    } else {
      switch (mode) {
        case UI_CONTEXT_MENU:  drawContextMenu(); break;
        case UI_ADD_MENU:      drawAddMenu(); break;
        case UI_OBJ_PROPS:     drawObjProps(); break;
        case UI_RENAME:        drawRename(); break;
        case UI_SCENE_MANAGER: drawSceneManager(); break;
        case UI_ANIM_PROPS:    drawAnimProps(); break;
        case UI_CAMERA_CTRL:   drawCameraCtrl(); break;
        case UI_PREFS:         drawPrefs(); break;
        default: break;
      }
    }
    display.display();
  }

private:
  void applyDeltaToVec(Vec3& v, float delta) {
    if (tfAxis == AXIS_X || tfAxis == AXIS_ALL) v.x += delta;
    if (tfAxis == AXIS_Y || tfAxis == AXIS_ALL) v.y += delta;
    if (tfAxis == AXIS_Z || tfAxis == AXIS_ALL) v.z += delta;
  }

  void handleViewport(const InputState& in, uint32_t nowMs) {
    if (activeTf != TF_NONE) {
      // Up/Down cycles axis X -> Y -> Z -> ALL
      if (in.dirY != 0) {
        int a = ((int)tfAxis + (in.dirY > 0 ? 1 : 3)) % 4;
        tfAxis = (AxisConstraint)a;
      }
      // Left/Right adjusts value smoothly
      if (fabsf(in.analogX) > 0.05f) {
        SceneObject* o = g_scene.activeObject();
        if (o) {
          float step = in.analogX * (activeTf == TF_ROTATE ? 4.0f : 0.08f);
          if (editMode) {
            // Transform selected vertices (or vertices of selected edges/faces)
            for (int i = 0; i < o->mesh.vCount; ++i) {
              Vertex& v = g_pool.vertices[o->mesh.vIdx[i]];
              if (!v.selected) continue;
              if (activeTf == TF_GRAB) applyDeltaToVec(v.pos, step);
              else if (activeTf == TF_SCALE) applyDeltaToVec(v.pos, step * 0.5f);
              else if (activeTf == TF_ROTATE) {
                Mat4 rm = (tfAxis == AXIS_X) ? Mat4::rotateX(step) :
                          (tfAxis == AXIS_Y) ? Mat4::rotateY(step) : Mat4::rotateZ(step);
                v.pos = rm.transformPoint(v.pos);
              }
            }
          } else {
            if (activeTf == TF_GRAB) {
              if (tfSpace == SPACE_LOCAL) {
                Vec3 localDelta;
                applyDeltaToVec(localDelta, step);
                Mat4 rm = Mat4::rotateZ(o->rot.z) * Mat4::rotateY(o->rot.y) * Mat4::rotateX(o->rot.x);
                o->pos = o->pos + rm.transformDir(localDelta);
              } else {
                applyDeltaToVec(o->pos, step);
              }
            } else if (activeTf == TF_ROTATE) {
              applyDeltaToVec(o->rot, step);
            } else if (activeTf == TF_SCALE) {
              applyDeltaToVec(o->scale, step);
            }
          }
        }
      }
      if (in.click) commitTransform(nowMs);
      if (in.longPress) cancelTransform(nowMs);
      return;
    }

    // Normal Viewport Navigation
    if (editMode) {
      SceneObject* o = g_scene.activeObject();
      if (o && in.dirX != 0) {
        int maxItems = (editSelMode == SEL_VERTEX) ? o->mesh.vCount :
                       (editSelMode == SEL_EDGE)   ? o->mesh.eCount : o->mesh.fCount;
        if (maxItems > 0) {
          editCursor = (editCursor + in.dirX + maxItems) % maxItems;
          o->mesh.clearSelection();
          if (editSelMode == SEL_VERTEX) g_pool.vertices[o->mesh.vIdx[editCursor]].selected = true;
          else if (editSelMode == SEL_EDGE) {
            Edge& e = g_pool.edges[o->mesh.eIdx[editCursor]];
            e.selected = true;
            g_pool.vertices[e.a].selected = true;
            g_pool.vertices[e.b].selected = true;
          } else {
            Face& f = g_pool.faces[o->mesh.fIdx[editCursor]];
            f.selected = true;
            for (int k = 0; k < f.count; ++k) g_pool.vertices[f.v[k]].selected = true;
          }
        }
      }
      if (fabsf(in.analogY) > 0.05f) {
        g_cam.pitchDeg = constrain(g_cam.pitchDeg + in.analogY * 2.5f, -85.0f, 85.0f);
      }
      if (in.click) {
        // Cycle Vertex -> Edge -> Face selection mode
        editSelMode = (EditSelectMode)(((int)editSelMode + 1) % 3);
        editCursor = 0;
        showToast(editSelMode == SEL_VERTEX ? "Sel: Vertex" :
                  editSelMode == SEL_EDGE ? "Sel: Edge" : "Sel: Face", nowMs);
      }
    } else {
      // Object Mode: Free Orbit Camera
      g_cam.yawDeg += in.analogX * 3.5f;
      g_cam.pitchDeg = constrain(g_cam.pitchDeg + in.analogY * 2.5f, -85.0f, 85.0f);
      if (in.click) {
        // Quick toggle Play/Pause or cycle active object if multiple
        g_scene.anim.playing = !g_scene.anim.playing;
        g_scene.anim.lastStepMs = nowMs;
        showToast(g_scene.anim.playing ? "Playing" : "Paused", nowMs);
      }
    }

    if (in.longPress) {
      menuIdx = 0;
      scrollOffset = 0;
      mode = UI_CONTEXT_MENU;
    }
  }

  void drawViewportHUD(uint32_t nowMs) {
    // Top bar (y=0..8)
    display.fillRect(0, 0, 128, 9, SSD1306_BLACK);
    display.drawFastHLine(0, 8, 128, SSD1306_WHITE);
    display.setCursor(0, 0);
    if (editMode) {
      display.print(editSelMode == SEL_VERTEX ? "ED:V" : (editSelMode == SEL_EDGE ? "ED:E" : "ED:F"));
    } else {
      display.print("OBJ");
    }
    SceneObject* o = g_scene.activeObject();
    display.print(" ");
    display.print(o ? o->name : "(none)");

    // Frame & Render mode on right
    char buf[16];
    snprintf(buf, sizeof(buf), "F%d %c", g_scene.anim.currentFrame,
             g_renderer.mode == RENDER_SOLID ? 'S' : 'W');
    display.setCursor(128 - strlen(buf) * 6, 0);
    display.print(buf);

    // Active Transform Bar or Toast at bottom
    if (activeTf != TF_NONE) {
      display.fillRect(0, 55, 128, 9, SSD1306_BLACK);
      display.drawFastHLine(0, 54, 128, SSD1306_WHITE);
      const char* opStr = (activeTf == TF_GRAB) ? "G" : (activeTf == TF_ROTATE ? "R" : "S");
      const char* axStr = (tfAxis == AXIS_X) ? "X" : (tfAxis == AXIS_Y ? "Y" : (tfAxis == AXIS_Z ? "Z" : "ALL"));
      const char* spStr = (tfSpace == SPACE_GLOBAL) ? "GLB" : "LOC";
      display.setCursor(0, 56);
      display.printf("%s[%s] %s OK:Clk", opStr, axStr, spStr);
    } else if (nowMs < toastUntil && toastMsg[0] != '\0') {
      display.fillRect(0, 55, 128, 9, SSD1306_BLACK);
      display.drawFastHLine(0, 54, 128, SSD1306_WHITE);
      display.setCursor(2, 56);
      display.print(toastMsg);
    }
  }

  // Context Menu
  static constexpr int CTX_COUNT = 16;
  const char* ctxLabel(int i) const {
    switch (i) {
      case 0:  return "Grab / Move (G)";
      case 1:  return "Rotate (R)";
      case 2:  return "Scale (S)";
      case 3:  return editMode ? "Exit Edit Mode" : "Enter Edit Mode";
      case 4:  return "Extrude Face";
      case 5:  return "Add Object ->";
      case 6:  return "Insert Keyframe";
      case 7:  return "Timeline ->";
      case 8:  return "Object Props ->";
      case 9:  return "Scene Manager ->";
      case 10: return "Camera Controls ->";
      case 11: return "Anim Props ->";
      case 12: return g_renderer.mode == RENDER_SOLID ? "Render: Wireframe" : "Render: Solid";
      case 13: return tfSpace == SPACE_GLOBAL ? "Space: Global" : "Space: Local";
      case 14: return "Undo / Redo";
      case 15: return "Preferences ->";
    }
    return "";
  }

  void handleContextMenu(const InputState& in, uint32_t nowMs) {
    if (in.dirY != 0) {
      menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + CTX_COUNT) % CTX_COUNT;
      if (menuIdx < scrollOffset) scrollOffset = menuIdx;
      if (menuIdx >= scrollOffset + 5) scrollOffset = menuIdx - 4;
    }
    if (in.longPress) { mode = UI_VIEWPORT; return; }
    if (!in.click) return;

    SceneObject* o = g_scene.activeObject();
    switch (menuIdx) {
      case 0: beginTransform(TF_GRAB); break;
      case 1: beginTransform(TF_ROTATE); break;
      case 2: beginTransform(TF_SCALE); break;
      case 3:
        editMode = !editMode;
        editCursor = 0;
        if (o) o->mesh.clearSelection();
        if (editMode && o && o->mesh.vCount > 0) g_pool.vertices[o->mesh.vIdx[0]].selected = true;
        mode = UI_VIEWPORT;
        break;
      case 4:
        if (editMode && o && o->mesh.extrudeSelectedFace(0.5f)) {
          showToast("Extruded!", nowMs);
        } else {
          showToast("Select Face in Edit", nowMs);
        }
        mode = UI_VIEWPORT;
        break;
      case 5: menuIdx = 0; mode = UI_ADD_MENU; break;
      case 6:
        if (o) {
          g_scene.anim.insertAllTRS(*o);
          showToast("Keyframe Added", nowMs);
        }
        mode = UI_VIEWPORT;
        break;
      case 7: menuIdx = 0; mode = UI_TIMELINE; break;
      case 8: menuIdx = 0; scrollOffset = 0; mode = UI_OBJ_PROPS; break;
      case 9: menuIdx = 0; scrollOffset = 0; mode = UI_SCENE_MANAGER; break;
      case 10: menuIdx = 0; mode = UI_CAMERA_CTRL; break;
      case 11: menuIdx = 0; mode = UI_ANIM_PROPS; break;
      case 12:
        g_renderer.mode = (g_renderer.mode == RENDER_SOLID) ? RENDER_WIREFRAME : RENDER_SOLID;
        mode = UI_VIEWPORT;
        break;
      case 13:
        tfSpace = (tfSpace == SPACE_GLOBAL) ? SPACE_LOCAL : SPACE_GLOBAL;
        showToast(tfSpace == SPACE_GLOBAL ? "Space: Global" : "Space: Local", nowMs);
        mode = UI_VIEWPORT;
        break;
      case 14:
        if (g_undo.undo()) showToast("Undone", nowMs);
        else showToast("Nothing to Undo", nowMs);
        mode = UI_VIEWPORT;
        break;
      case 15: menuIdx = 0; mode = UI_PREFS; break;
    }
  }

  void drawListHeader(const char* title) {
    display.fillRect(0, 0, 128, 10, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(2, 1);
    display.print(title);
    display.setTextColor(SSD1306_WHITE);
  }

  void drawContextMenu() {
    drawListHeader("BLENDER MENU (Hold:Back)");
    for (int i = 0; i < 5; ++i) {
      int idx = scrollOffset + i;
      if (idx >= CTX_COUNT) break;
      int y = 12 + i * 10;
      if (idx == menuIdx) {
        display.fillRect(0, y, 128, 9, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
      } else {
        display.setTextColor(SSD1306_WHITE);
      }
      display.setCursor(2, y + 1);
      display.print(ctxLabel(idx));
    }
    display.setTextColor(SSD1306_WHITE);
  }

  // Add Object Menu
  void handleAddMenu(const InputState& in, uint32_t nowMs) {
    if (in.dirY != 0) menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + 6) % 6;
    if (in.longPress) { menuIdx = 5; mode = UI_CONTEXT_MENU; return; }
    if (in.click) {
      editMode = false;
      int res = g_scene.createObject((ObjectType)menuIdx);
      showToast(res >= 0 ? "Object Created" : "Pool Full!", nowMs);
      mode = UI_VIEWPORT;
    }
  }

  void drawAddMenu() {
    drawListHeader("ADD MESH OBJECT");
    const char* items[6] = {"Cube", "UV Sphere", "Cylinder", "Plane", "Cone", "Custom Starter"};
    for (int i = 0; i < 6; ++i) {
      int y = 12 + i * 8;
      if (i == menuIdx) {
        display.fillRect(0, y, 128, 8, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
      } else {
        display.setTextColor(SSD1306_WHITE);
      }
      display.setCursor(4, y);
      display.print(items[i]);
    }
    display.setTextColor(SSD1306_WHITE);
  }

  // Object Properties
  static constexpr int PROP_COUNT = 13;
  void handleObjProps(const InputState& in, uint32_t nowMs) {
    SceneObject* o = g_scene.activeObject();
    if (!o || in.longPress) { mode = UI_VIEWPORT; return; }
    if (in.dirY != 0) {
      menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + PROP_COUNT) % PROP_COUNT;
      if (menuIdx < scrollOffset) scrollOffset = menuIdx;
      if (menuIdx >= scrollOffset + 5) scrollOffset = menuIdx - 4;
    }
    if (in.dirX != 0) {
      float d = (float)in.dirX * 0.25f;
      float dr = (float)in.dirX * 5.0f;
      switch (menuIdx) {
        case 0: o->pos.x += d; break;
        case 1: o->pos.y += d; break;
        case 2: o->pos.z += d; break;
        case 3: o->rot.x += dr; break;
        case 4: o->rot.y += dr; break;
        case 5: o->rot.z += dr; break;
        case 6: o->scale.x += d; break;
        case 7: o->scale.y += d; break;
        case 8: o->scale.z += d; break;
      }
    }
    if (in.click) {
      if (menuIdx == 9) o->visible = !o->visible;
      else if (menuIdx == 10) { renameCharPos = 0; mode = UI_RENAME; }
      else if (menuIdx == 11) {
        showToast(g_scene.duplicateActive() >= 0 ? "Duplicated" : "Pool Full", nowMs);
        mode = UI_VIEWPORT;
      } else if (menuIdx == 12) {
        g_scene.deleteActive();
        showToast("Deleted", nowMs);
        mode = UI_VIEWPORT;
      }
    }
  }

  void drawObjProps() {
    SceneObject* o = g_scene.activeObject();
    drawListHeader(o ? o->name : "NO OBJECT");
    if (!o) return;
    char line[24];
    for (int i = 0; i < 5; ++i) {
      int idx = scrollOffset + i;
      if (idx >= PROP_COUNT) break;
      int y = 12 + i * 10;
      if (idx == menuIdx) {
        display.fillRect(0, y, 128, 9, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
      } else {
        display.setTextColor(SSD1306_WHITE);
      }
      switch (idx) {
        case 0: snprintf(line, 24, "Pos X: %.2f", o->pos.x); break;
        case 1: snprintf(line, 24, "Pos Y: %.2f", o->pos.y); break;
        case 2: snprintf(line, 24, "Pos Z: %.2f", o->pos.z); break;
        case 3: snprintf(line, 24, "Rot X: %.0f", o->rot.x); break;
        case 4: snprintf(line, 24, "Rot Y: %.0f", o->rot.y); break;
        case 5: snprintf(line, 24, "Rot Z: %.0f", o->rot.z); break;
        case 6: snprintf(line, 24, "Scale X: %.2f", o->scale.x); break;
        case 7: snprintf(line, 24, "Scale Y: %.2f", o->scale.y); break;
        case 8: snprintf(line, 24, "Scale Z: %.2f", o->scale.z); break;
        case 9: snprintf(line, 24, "Visible: %s", o->visible ? "YES" : "NO"); break;
        case 10: snprintf(line, 24, "Rename ->"); break;
        case 11: snprintf(line, 24, "Duplicate Object"); break;
        case 12: snprintf(line, 24, "Delete Object"); break;
      }
      display.setCursor(2, y + 1);
      display.print(line);
    }
    display.setTextColor(SSD1306_WHITE);
  }

  // Rename Editor
  void handleRename(const InputState& in, uint32_t nowMs) {
    SceneObject* o = g_scene.activeObject();
    if (!o) { mode = UI_VIEWPORT; return; }
    if (in.dirX != 0) renameCharPos = (renameCharPos + in.dirX + (Config::NAME_LEN - 1)) % (Config::NAME_LEN - 1);
    if (in.dirY != 0) {
      char c = o->name[renameCharPos];
      if (c < 32 || c > 122) c = 'A';
      c += (in.dirY > 0 ? 1 : -1);
      if (c < ' ') c = 'z';
      if (c > 'z') c = ' ';
      o->name[renameCharPos] = c;
      o->name[Config::NAME_LEN - 1] = '\0';
    }
    if (in.click || in.longPress) {
      showToast("Renamed", nowMs);
      mode = UI_OBJ_PROPS;
    }
  }

  void drawRename() {
    SceneObject* o = g_scene.activeObject();
    drawListHeader("RENAME (U/D:Ch L/R:Pos)");
    if (!o) return;
    display.setCursor(10, 26);
    display.print(o->name);
    display.drawFastHLine(10 + renameCharPos * 6, 36, 6, SSD1306_WHITE);
    display.setCursor(4, 50);
    display.print("Click: Done");
  }

  // Scene Manager
  void handleSceneManager(const InputState& in, uint32_t nowMs) {
    int total = Config::MAX_OBJECTS + 2; // Objects + New + Reset Scene
    if (in.dirY != 0) {
      menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + total) % total;
      if (menuIdx < scrollOffset) scrollOffset = menuIdx;
      if (menuIdx >= scrollOffset + 5) scrollOffset = menuIdx - 4;
    }
    if (in.longPress) { mode = UI_VIEWPORT; return; }
    if (in.dirX != 0 && menuIdx < Config::MAX_OBJECTS && g_scene.objects[menuIdx].used) {
      g_scene.objects[menuIdx].visible = !g_scene.objects[menuIdx].visible;
    }
    if (in.click) {
      if (menuIdx < Config::MAX_OBJECTS) {
        if (g_scene.objects[menuIdx].used) {
          g_scene.activeIndex = menuIdx;
          editMode = false;
          mode = UI_VIEWPORT;
        }
      } else if (menuIdx == Config::MAX_OBJECTS) {
        menuIdx = 0; mode = UI_ADD_MENU;
      } else {
        g_scene.init();
        g_undo.clear();
        showToast("Scene Reset", nowMs);
        mode = UI_VIEWPORT;
      }
    }
  }

  void drawSceneManager() {
    char hdr[24];
    snprintf(hdr, 24, "SCENE (%d/%d) V:%d", g_scene.objectCount(), Config::MAX_OBJECTS,
             g_pool.usedVerticesCount());
    drawListHeader(hdr);
    for (int i = 0; i < 5; ++i) {
      int idx = scrollOffset + i;
      int y = 12 + i * 10;
      if (idx == menuIdx) {
        display.fillRect(0, y, 128, 9, SSD1306_WHITE);
        display.setTextColor(SSD1306_BLACK);
      } else {
        display.setTextColor(SSD1306_WHITE);
      }
      display.setCursor(2, y + 1);
      if (idx < Config::MAX_OBJECTS) {
        const SceneObject& o = g_scene.objects[idx];
        if (o.used) {
          display.printf("%c%s [%c]", (idx == g_scene.activeIndex) ? '*' : ' ',
                         o.name, o.visible ? 'V' : '-');
        } else {
          display.print(" -- empty --");
        }
      } else if (idx == Config::MAX_OBJECTS) {
        display.print("+ Add New Object");
      } else {
        display.print("! Reset Scene");
      }
    }
    display.setTextColor(SSD1306_WHITE);
  }

  // Timeline Editor (overlaid on 3D Viewport!)
  void handleTimeline(const InputState& in, uint32_t nowMs) {
    if (in.longPress) { mode = UI_VIEWPORT; return; }
    if (in.dirX != 0) {
      g_scene.anim.playing = false;
      g_scene.anim.currentFrame = constrain(g_scene.anim.currentFrame + in.dirX,
                                            g_scene.anim.startFrame, g_scene.anim.endFrame);
      g_scene.evaluateAnimation();
    }
    if (in.dirY != 0) {
      menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + 5) % 5;
    }
    if (in.click) {
      SceneObject* o = g_scene.activeObject();
      switch (menuIdx) {
        case 0: // Play/Pause
          g_scene.anim.playing = !g_scene.anim.playing;
          g_scene.anim.lastStepMs = nowMs;
          break;
        case 1: // Stop (back to start)
          g_scene.anim.playing = false;
          g_scene.anim.currentFrame = g_scene.anim.startFrame;
          g_scene.evaluateAnimation();
          break;
        case 2: // Insert Keyframe
          if (o) { g_scene.anim.insertAllTRS(*o); showToast("Key Inserted", nowMs); }
          break;
        case 3: // Delete Keyframe
          if (o) { g_scene.anim.deleteKeyframeAtCurrent(o->id); showToast("Key Deleted", nowMs); }
          break;
        case 4: // Jump Next Keyframe
          if (o) {
            g_scene.anim.jumpToKeyframe(o->id, 1);
            g_scene.evaluateAnimation();
          }
          break;
      }
    }
  }

  void drawTimelineBar() {
    display.fillRect(0, 46, 128, 18, SSD1306_BLACK);
    display.drawFastHLine(0, 46, 128, SSD1306_WHITE);

    // Timeline bar + keyframe diamonds
    int barX = 4, barW = 120, barY = 50;
    display.drawFastHLine(barX, barY, barW, SSD1306_WHITE);
    int span = max(1, (int)(g_scene.anim.endFrame - g_scene.anim.startFrame));
    SceneObject* o = g_scene.activeObject();
    if (o) {
      for (int f = g_scene.anim.startFrame; f <= g_scene.anim.endFrame; ++f) {
        if (g_scene.anim.hasKeyframeAt(o->id, f)) {
          int kx = barX + ((f - g_scene.anim.startFrame) * (barW - 1)) / span;
          display.fillRect(kx - 1, barY - 1, 3, 3, SSD1306_WHITE);
        }
      }
    }
    int cx = barX + ((g_scene.anim.currentFrame - g_scene.anim.startFrame) * (barW - 1)) / span;
    display.drawFastVLine(cx, 47, 7, SSD1306_WHITE);

    // Action row
    const char* acts[5] = {g_scene.anim.playing ? "Pause" : "Play", "Stop", "+Key", "-Key", "NextK"};
    display.setCursor(2, 56);
    display.printf("[%s] L/R:Scrub", acts[menuIdx]);
  }

  // Animation Properties
  void handleAnimProps(const InputState& in, uint32_t nowMs) {
    if (in.longPress) { mode = UI_VIEWPORT; return; }
    if (in.dirY != 0) menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + 4) % 4;
    if (in.dirX != 0) {
      switch (menuIdx) {
        case 0: g_scene.anim.startFrame = max(0, g_scene.anim.startFrame + in.dirX * 5); break;
        case 1: g_scene.anim.endFrame = max(g_scene.anim.startFrame + 5, g_scene.anim.endFrame + in.dirX * 5); break;
        case 2: g_scene.anim.fps = constrain((int)g_scene.anim.fps + in.dirX, 1, 30); break;
        case 3: g_scene.anim.interp = (g_scene.anim.interp == INTERP_LINEAR) ? INTERP_SMOOTH : INTERP_LINEAR; break;
      }
    }
    if (in.click && menuIdx == 3) {
      g_scene.anim.interp = (g_scene.anim.interp == INTERP_LINEAR) ? INTERP_SMOOTH : INTERP_LINEAR;
    }
  }

  void drawAnimProps() {
    drawListHeader("ANIMATION PROPERTIES");
    char lines[4][24];
    snprintf(lines[0], 24, "Start Frame: %d", g_scene.anim.startFrame);
    snprintf(lines[1], 24, "End Frame:   %d", g_scene.anim.endFrame);
    snprintf(lines[2], 24, "FPS:         %d", g_scene.anim.fps);
    snprintf(lines[3], 24, "Interp: %s", g_scene.anim.interp == INTERP_SMOOTH ? "Smooth" : "Linear");
    for (int i = 0; i < 4; ++i) {
      int y = 14 + i * 11;
      if (i == menuIdx) { display.fillRect(0, y, 128, 10, SSD1306_WHITE); display.setTextColor(SSD1306_BLACK); }
      else display.setTextColor(SSD1306_WHITE);
      display.setCursor(2, y + 1);
      display.print(lines[i]);
    }
    display.setTextColor(SSD1306_WHITE);
  }

  // Camera Controls
  void handleCameraCtrl(const InputState& in, uint32_t nowMs) {
    if (in.longPress) { mode = UI_VIEWPORT; return; }
    if (in.dirY != 0) menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + 6) % 6;
    if (in.dirX != 0) {
      switch (menuIdx) {
        case 0: g_cam.distance = constrain(g_cam.distance + in.dirX * 0.3f, 1.0f, 15.0f); break;
        case 1: g_cam.target.x += in.dirX * 0.25f; break;
        case 2: g_cam.target.y += in.dirX * 0.25f; break;
        case 3: g_cam.fovDeg = constrain(g_cam.fovDeg + in.dirX * 5.0f, 25.0f, 95.0f); break;
        case 4: g_cam.ortho = !g_cam.ortho; break;
      }
    }
    if (in.click) {
      if (menuIdx == 4) g_cam.ortho = !g_cam.ortho;
      else if (menuIdx == 5) { g_cam.reset(); showToast("Cam Reset", nowMs); mode = UI_VIEWPORT; }
    }
  }

  void drawCameraCtrl() {
    drawListHeader("CAMERA CONTROLS");
    char lines[6][24];
    snprintf(lines[0], 24, "Zoom Dist: %.1f", g_cam.distance);
    snprintf(lines[1], 24, "Target X:  %.2f", g_cam.target.x);
    snprintf(lines[2], 24, "Target Y:  %.2f", g_cam.target.y);
    snprintf(lines[3], 24, "FOV:       %.0f", g_cam.fovDeg);
    snprintf(lines[4], 24, "Proj: %s", g_cam.ortho ? "Ortho" : "Persp");
    snprintf(lines[5], 24, "Reset Camera");
    for (int i = 0; i < 6; ++i) {
      int y = 12 + i * 8;
      if (i == menuIdx) { display.fillRect(0, y, 128, 8, SSD1306_WHITE); display.setTextColor(SSD1306_BLACK); }
      else display.setTextColor(SSD1306_WHITE);
      display.setCursor(2, y);
      display.print(lines[i]);
    }
    display.setTextColor(SSD1306_WHITE);
  }

  // Preferences
  void handlePrefs(const InputState& in, uint32_t nowMs) {
    if (in.longPress) { mode = UI_VIEWPORT; return; }
    if (in.dirY != 0) menuIdx = (menuIdx + (in.dirY > 0 ? -1 : 1) + 4) % 4;
    if (in.click || in.dirX != 0) {
      switch (menuIdx) {
        case 0: g_renderer.showGrid = !g_renderer.showGrid; break;
        case 1: g_renderer.showAxes = !g_renderer.showAxes; break;
        case 2: g_input.invertY = !g_input.invertY; break;
        case 3: g_input.deadzone = constrain(g_input.deadzone + in.dirX * 50, 150, 900); break;
      }
    }
  }

  void drawPrefs() {
    drawListHeader("PREFERENCES");
    char lines[4][24];
    snprintf(lines[0], 24, "Show Grid: %s", g_renderer.showGrid ? "ON" : "OFF");
    snprintf(lines[1], 24, "Show Axes: %s", g_renderer.showAxes ? "ON" : "OFF");
    snprintf(lines[2], 24, "Invert Y:  %s", g_input.invertY ? "ON" : "OFF");
    snprintf(lines[3], 24, "Deadzone:  %d", g_input.deadzone);
    for (int i = 0; i < 4; ++i) {
      int y = 14 + i * 11;
      if (i == menuIdx) { display.fillRect(0, y, 128, 10, SSD1306_WHITE); display.setTextColor(SSD1306_BLACK); }
      else display.setTextColor(SSD1306_WHITE);
      display.setCursor(2, y + 1);
      display.print(lines[i]);
    }
    display.setTextColor(SSD1306_WHITE);
  }
};

UIManager g_ui;

// ============================================================================
// 10. MAIN APPLICATION (setup & loop)
// ============================================================================
void setup() {
  Serial.begin(115200);
  Wire.begin(Config::PIN_SDA, Config::PIN_SCL);
  Wire.setClock(400000); // 400 kHz Fast I2C

  if (!display.begin(SSD1306_SWITCHCAPVCC, Config::OLED_ADDR)) {
    for (;;) delay(100);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(14, 24);
  display.print("MINI BLENDER C3");
  display.setCursor(24, 36);
  display.print("3D Studio Ready");
  display.display();
  delay(700);

  g_input.init();
  g_scene.init();
  g_cam.reset();
  g_undo.clear();
}

void loop() {
  uint32_t now = millis();
  InputState in = g_input.poll(now);

  g_scene.tickAnimation(now);
  g_ui.update(in, now);
  g_ui.draw(now);

  delay(16); // ~60 Hz UI/render target
}
