// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: CC0-1.0
//
// This sample is based on the official "HelloWorld" but replaces the
// text-only output with a minimal GLFW + OpenGL visualization.

#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <glad/glad.h>

#include <GLFW/glfw3.h>

// The Jolt headers don't include Jolt.h. Always include Jolt.h before including
// any other Jolt header.
#include <Jolt/Jolt.h>

// Jolt includes
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

JPH_SUPPRESS_WARNINGS

using namespace JPH;
using namespace JPH::literals;

// -----------------------------------------------------------------------------
// Jolt logging
// -----------------------------------------------------------------------------

static void TraceImpl(const char *inFMT, ...) {
  va_list list;
  va_start(list, inFMT);
  char buffer[1024];
  vsnprintf(buffer, sizeof(buffer), inFMT, list);
  va_end(list);
  std::cout << buffer << std::endl;
}

#ifdef JPH_ENABLE_ASSERTS
static bool AssertFailedImpl(const char *inExpression, const char *inMessage,
                             const char *inFile, uint inLine) {
  std::cout << inFile << ":" << inLine << ": (" << inExpression << ") "
            << (inMessage != nullptr ? inMessage : "") << std::endl;
  return true;
}
#endif

// -----------------------------------------------------------------------------
// Collision layers (same as official sample)
// -----------------------------------------------------------------------------

namespace Layers {
static constexpr ObjectLayer NON_MOVING = 0;
static constexpr ObjectLayer MOVING = 1;
static constexpr ObjectLayer NUM_LAYERS = 2;
} // namespace Layers

class ObjectLayerPairFilterImpl final : public ObjectLayerPairFilter {
public:
  bool ShouldCollide(ObjectLayer inObject1,
                     ObjectLayer inObject2) const override {
    switch (inObject1) {
      case Layers::NON_MOVING:
        return inObject2 == Layers::MOVING;
      case Layers::MOVING:
        return true;
      default:
        JPH_ASSERT(false);
        return false;
    }
  }
};

namespace BroadPhaseLayers {
static constexpr BroadPhaseLayer NON_MOVING(0);
static constexpr BroadPhaseLayer MOVING(1);
static constexpr uint NUM_LAYERS(2);
} // namespace BroadPhaseLayers

class BPLayerInterfaceImpl final : public BroadPhaseLayerInterface {
public:
  BPLayerInterfaceImpl() {
    mObjectToBroadPhase[Layers::NON_MOVING] = BroadPhaseLayers::NON_MOVING;
    mObjectToBroadPhase[Layers::MOVING] = BroadPhaseLayers::MOVING;
  }

  uint GetNumBroadPhaseLayers() const override {
    return BroadPhaseLayers::NUM_LAYERS;
  }

  BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override {
    JPH_ASSERT(inLayer < Layers::NUM_LAYERS);
    return mObjectToBroadPhase[inLayer];
  }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char *GetBroadPhaseLayerName(BroadPhaseLayer inLayer) const override {
    switch ((BroadPhaseLayer::Type)inLayer) {
      case (BroadPhaseLayer::Type)BroadPhaseLayers::NON_MOVING:
        return "NON_MOVING";
      case (BroadPhaseLayer::Type)BroadPhaseLayers::MOVING:
        return "MOVING";
      default:
        JPH_ASSERT(false);
        return "INVALID";
    }
  }
#endif

private:
  BroadPhaseLayer mObjectToBroadPhase[Layers::NUM_LAYERS];
};

class ObjectVsBroadPhaseLayerFilterImpl final
    : public ObjectVsBroadPhaseLayerFilter {
public:
  bool ShouldCollide(ObjectLayer inLayer1,
                     BroadPhaseLayer inLayer2) const override {
    switch (inLayer1) {
      case Layers::NON_MOVING:
        return inLayer2 == BroadPhaseLayers::MOVING;
      case Layers::MOVING:
        return true;
      default:
        JPH_ASSERT(false);
        return false;
    }
  }
};

class MyBodyActivationListener final : public BodyActivationListener {
public:
  void OnBodyActivated(const BodyID &, uint64) override {}
  void OnBodyDeactivated(const BodyID &, uint64) override {}
};

// -----------------------------------------------------------------------------
// Minimal math (column-major matrices for OpenGL)
// -----------------------------------------------------------------------------

struct Vec3f {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
};

static Vec3f Sub(Vec3f a, Vec3f b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

static Vec3f Cross(Vec3f a, Vec3f b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static float Dot(Vec3f a, Vec3f b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

static Vec3f Normalize(Vec3f v) {
  float lenSq = Dot(v, v);
  if (lenSq <= 0.0F) {
    return v;
  }
  float invLen = 1.0F / std::sqrt(lenSq);
  return {v.x * invLen, v.y * invLen, v.z * invLen};
}

struct Mat4 {
  // Column-major 4x4.
  float m[16] = {0};

  static Mat4 Identity() {
    Mat4 r;
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0F;
    return r;
  }
};

static Mat4 Mul(const Mat4 &a, const Mat4 &b) {
  Mat4 r;
  for (int c = 0; c < 4; ++c) {
    for (int rRow = 0; rRow < 4; ++rRow) {
      r.m[c * 4 + rRow] = a.m[0 * 4 + rRow] * b.m[c * 4 + 0] +
                          a.m[1 * 4 + rRow] * b.m[c * 4 + 1] +
                          a.m[2 * 4 + rRow] * b.m[c * 4 + 2] +
                          a.m[3 * 4 + rRow] * b.m[c * 4 + 3];
    }
  }
  return r;
}

static Mat4 Translate(Vec3f t) {
  Mat4 r = Mat4::Identity();
  r.m[12] = t.x;
  r.m[13] = t.y;
  r.m[14] = t.z;
  return r;
}

static Mat4 Perspective(float fovyRad, float aspect, float zNear, float zFar) {
  const float f = 1.0F / std::tan(fovyRad * 0.5F);
  Mat4 r;
  r.m[0] = f / aspect;
  r.m[5] = f;
  r.m[10] = (zFar + zNear) / (zNear - zFar);
  r.m[11] = -1.0F;
  r.m[14] = (2.0F * zFar * zNear) / (zNear - zFar);
  return r;
}

static Mat4 LookAt(Vec3f eye, Vec3f center, Vec3f up) {
  Vec3f f = Normalize(Sub(center, eye));
  Vec3f s = Normalize(Cross(f, up));
  Vec3f u = Cross(s, f);

  Mat4 r = Mat4::Identity();
  r.m[0] = s.x;
  r.m[4] = s.y;
  r.m[8] = s.z;
  r.m[1] = u.x;
  r.m[5] = u.y;
  r.m[9] = u.z;
  r.m[2] = -f.x;
  r.m[6] = -f.y;
  r.m[10] = -f.z;
  r.m[12] = -Dot(s, eye);
  r.m[13] = -Dot(u, eye);
  r.m[14] = Dot(f, eye);
  return r;
}

// -----------------------------------------------------------------------------
// Minimal GL utilities
// -----------------------------------------------------------------------------

static GLuint CompileShader(GLenum type, const char *src) {
  GLuint s = glCreateShader(type);
  glShaderSource(s, 1, &src, nullptr);
  glCompileShader(s);
  GLint ok = 0;
  glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
  if (ok == GL_FALSE) {
    GLint len = 0;
    glGetShaderiv(s, GL_INFO_LOG_LENGTH, &len);
    std::string log;
    log.resize(static_cast<size_t>(len), '\0');
    glGetShaderInfoLog(s, len, nullptr, log.data());
    std::cerr << "Shader compile failed: " << log << std::endl;
    std::exit(1);
  }
  return s;
}

static GLuint LinkProgram(GLuint vs, GLuint fs) {
  GLuint p = glCreateProgram();
  glAttachShader(p, vs);
  glAttachShader(p, fs);
  glLinkProgram(p);
  GLint ok = 0;
  glGetProgramiv(p, GL_LINK_STATUS, &ok);
  if (ok == GL_FALSE) {
    GLint len = 0;
    glGetProgramiv(p, GL_INFO_LOG_LENGTH, &len);
    std::string log;
    log.resize(static_cast<size_t>(len), '\0');
    glGetProgramInfoLog(p, len, nullptr, log.data());
    std::cerr << "Program link failed: " << log << std::endl;
    std::exit(1);
  }
  return p;
}

struct Mesh {
  GLuint vao = 0;
  GLuint vbo = 0;
  GLsizei vertexCount = 0;
  GLenum primitive = GL_LINES;
};

static Mesh CreateMesh(const std::vector<Vec3f> &vertices, GLenum primitive) {
  Mesh m;
  m.primitive = primitive;
  m.vertexCount = static_cast<GLsizei>(vertices.size());

  glGenVertexArrays(1, &m.vao);
  glGenBuffers(1, &m.vbo);
  glBindVertexArray(m.vao);
  glBindBuffer(GL_ARRAY_BUFFER, m.vbo);
  glBufferData(GL_ARRAY_BUFFER,
               static_cast<GLsizeiptr>(vertices.size() * sizeof(Vec3f)),
               vertices.data(), GL_STATIC_DRAW);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vec3f), (void *)0);
  glBindVertexArray(0);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  return m;
}

static std::vector<Vec3f> BuildGrid(float halfExtent, int divisions) {
  std::vector<Vec3f> v;
  v.reserve(static_cast<size_t>((divisions + 1) * 4));
  for (int i = 0; i <= divisions; ++i) {
    float t = static_cast<float>(i) / static_cast<float>(divisions);
    float x = -halfExtent + 2.0F * halfExtent * t;
    // Lines along Z.
    v.push_back({x, 0.0F, -halfExtent});
    v.push_back({x, 0.0F, halfExtent});
    // Lines along X.
    float z = -halfExtent + 2.0F * halfExtent * t;
    v.push_back({-halfExtent, 0.0F, z});
    v.push_back({halfExtent, 0.0F, z});
  }
  return v;
}

static std::vector<Vec3f> BuildWireSphere(float radius, int segments) {
  std::vector<Vec3f> v;
  auto addCircle = [&](Vec3f axis0, Vec3f axis1) {
    for (int i = 0; i < segments; ++i) {
      float a0 = (static_cast<float>(i) / static_cast<float>(segments)) * 2.0F *
                 3.1415926F;
      float a1 = (static_cast<float>(i + 1) / static_cast<float>(segments)) *
                 2.0F * 3.1415926F;
      Vec3f p0{radius * (axis0.x * std::cos(a0) + axis1.x * std::sin(a0)),
               radius * (axis0.y * std::cos(a0) + axis1.y * std::sin(a0)),
               radius * (axis0.z * std::cos(a0) + axis1.z * std::sin(a0))};
      Vec3f p1{radius * (axis0.x * std::cos(a1) + axis1.x * std::sin(a1)),
               radius * (axis0.y * std::cos(a1) + axis1.y * std::sin(a1)),
               radius * (axis0.z * std::cos(a1) + axis1.z * std::sin(a1))};
      v.push_back(p0);
      v.push_back(p1);
    }
  };
  // 3 great circles.
  addCircle({1.0F, 0.0F, 0.0F}, {0.0F, 1.0F, 0.0F}); // XY
  addCircle({1.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F}); // XZ
  addCircle({0.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 1.0F}); // YZ
  return v;
}

// -----------------------------------------------------------------------------
// Main
// -----------------------------------------------------------------------------

static GLFWwindow *InitWindow(int width, int height) {
  if (glfwInit() != GLFW_TRUE) {
    std::cerr << "glfwInit failed" << std::endl;
    return nullptr;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

  GLFWwindow *window =
      glfwCreateWindow(width, height, "Hello Jolt", nullptr, nullptr);
  if (window == nullptr) {
    std::cerr << "glfwCreateWindow failed" << std::endl;
    glfwTerminate();
    return nullptr;
  }

  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  if (gladLoadGLLoader((GLADloadproc)glfwGetProcAddress) == 0) {
    std::cerr << "gladLoadGLLoader failed" << std::endl;
    glfwDestroyWindow(window);
    glfwTerminate();
    return nullptr;
  }

  return window;
}

int main(int, char **) {
  RegisterDefaultAllocator();
  Trace = TraceImpl;
  JPH_IF_ENABLE_ASSERTS(AssertFailed = AssertFailedImpl;)

  Factory::sInstance = new Factory();
  RegisterTypes();

  TempAllocatorImpl temp_allocator(10 * 1024 * 1024);
  JobSystemThreadPool job_system(
      cMaxPhysicsJobs, cMaxPhysicsBarriers,
      std::max(1U, std::thread::hardware_concurrency() - 1));

  const uint cMaxBodies = 1024;
  const uint cNumBodyMutexes = 0;
  const uint cMaxBodyPairs = 1024;
  const uint cMaxContactConstraints = 1024;

  BPLayerInterfaceImpl broad_phase_layer_interface;
  ObjectVsBroadPhaseLayerFilterImpl object_vs_broadphase_layer_filter;
  ObjectLayerPairFilterImpl object_vs_object_layer_filter;

  PhysicsSystem physics_system;
  physics_system.Init(cMaxBodies, cNumBodyMutexes, cMaxBodyPairs,
                      cMaxContactConstraints, broad_phase_layer_interface,
                      object_vs_broadphase_layer_filter,
                      object_vs_object_layer_filter);

  MyBodyActivationListener body_activation_listener;
  physics_system.SetBodyActivationListener(&body_activation_listener);

  BodyInterface &body_interface = physics_system.GetBodyInterface();

  // Floor.
  BoxShapeSettings floor_shape_settings(Vec3(100.0F, 1.0F, 100.0F));
  floor_shape_settings.SetEmbedded();
  ShapeSettings::ShapeResult floor_shape_result = floor_shape_settings.Create();
  ShapeRefC floor_shape = floor_shape_result.Get();
  BodyCreationSettings floor_settings(floor_shape, RVec3(0.0_r, -1.0_r, 0.0_r),
                                      Quat::sIdentity(), EMotionType::Static,
                                      Layers::NON_MOVING);
  Body *floor = body_interface.CreateBody(floor_settings);
  body_interface.AddBody(floor->GetID(), EActivation::DontActivate);

  // Spheres.
  constexpr float kSphereRadius = 0.5F;

  // Create the shape once and reuse it.
  ShapeRefC sphereShape = new SphereShape(kSphereRadius);

  std::vector<BodyID> sphereIds;
  sphereIds.reserve(256);

  // Drop a grid of spheres with slight offsets.
  const int gridX = 12;
  const int gridZ = 12;
  const float spacing = kSphereRadius * 2.2F; // slightly separated
  const float startX = -0.5F * (gridX - 1) * spacing;
  const float startZ = -0.5F * (gridZ - 1) * spacing;
  const float baseY = 6.0F;

  for (int z = 0; z < gridZ; ++z) {
    for (int x = 0; x < gridX; ++x) {
      const float jitterX = 0.05F * static_cast<float>((x ^ z) & 1 ? 1 : -1);
      const float jitterZ = 0.05F * static_cast<float>((x + z) & 1 ? 1 : -1);

      const float px = startX + spacing * static_cast<float>(x) + jitterX;
      const float pz = startZ + spacing * static_cast<float>(z) + jitterZ;

      // Staggered heights so they don't all collide at the same time.
      const float py = baseY + 0.35F * static_cast<float>((x + z) % 10);

      BodyCreationSettings sphereSettings(sphereShape, RVec3(px, py, pz),
                                          Quat::sIdentity(),
                                          EMotionType::Dynamic, Layers::MOVING);

      BodyID id = body_interface.CreateAndAddBody(sphereSettings,
                                                  EActivation::Activate);

      // Give each sphere a slightly different initial velocity.
      const float vx =
          0.6F * (static_cast<float>(x) / static_cast<float>(gridX - 1) - 0.5F);
      const float vz =
          0.6F * (static_cast<float>(z) / static_cast<float>(gridZ - 1) - 0.5F);
      body_interface.SetLinearVelocity(id, Vec3(vx, -5.0F, vz));

      sphereIds.push_back(id);
    }
  }

  physics_system.OptimizeBroadPhase();

  GLFWwindow *window = InitWindow(1280, 720);
  if (window == nullptr) {
    return 1;
  }

  const char *kVsSrc = R"(
#version 330 core
layout(location = 0) in vec3 aPos;
uniform mat4 uMvp;
void main() { gl_Position = uMvp * vec4(aPos, 1.0); }
)";

  const char *kFsSrc = R"(
#version 330 core
out vec4 FragColor;
uniform vec3 uColor;
void main() { FragColor = vec4(uColor, 1.0); }
)";

  GLuint vs = CompileShader(GL_VERTEX_SHADER, kVsSrc);
  GLuint fs = CompileShader(GL_FRAGMENT_SHADER, kFsSrc);
  GLuint program = LinkProgram(vs, fs);
  glDeleteShader(vs);
  glDeleteShader(fs);

  GLint locMvp = glGetUniformLocation(program, "uMvp");
  GLint locColor = glGetUniformLocation(program, "uColor");

  Mesh grid = CreateMesh(BuildGrid(10.0F, 20), GL_LINES);
  Mesh sphere = CreateMesh(BuildWireSphere(kSphereRadius, 64), GL_LINES);

  glEnable(GL_DEPTH_TEST);
  glLineWidth(2.0F);

  double simAccumulator = 0.0;
  double lastTime = glfwGetTime();
  constexpr double kSimDt = 1.0 / 60.0;

  while (glfwWindowShouldClose(window) == GLFW_FALSE) {
    glfwPollEvents();
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) {
      glfwSetWindowShouldClose(window, GLFW_TRUE);
    }

    const double now = glfwGetTime();
    const double frameDt = now - lastTime;
    lastTime = now;
    simAccumulator += frameDt;

    while (simAccumulator >= kSimDt) {
      constexpr int kCollisionSteps = 1;
      physics_system.Update(static_cast<float>(kSimDt), kCollisionSteps,
                            &temp_allocator, &job_system);
      simAccumulator -= kSimDt;
    }

    int fbW = 0;
    int fbH = 0;
    glfwGetFramebufferSize(window, &fbW, &fbH);
    glViewport(0, 0, fbW, fbH);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const float aspect =
        (fbH > 0) ? (static_cast<float>(fbW) / static_cast<float>(fbH)) : 1.0F;
    Mat4 proj = Perspective(60.0F * 3.1415926F / 180.0F, aspect, 0.1F, 200.0F);
    Mat4 view =
        LookAt({6.0F, 4.0F, 6.0F}, {0.0F, 0.5F, 0.0F}, {0.0F, 1.0F, 0.0F});
    Mat4 vp = Mul(proj, view);

    glUseProgram(program);

    // Ground grid is at y = 0, which matches the top face of the floor box
    // (floor center is y=-1 with half-height 1).
    {
      Mat4 mvp = vp; // model is identity.
      glUniformMatrix4fv(locMvp, 1, GL_FALSE, mvp.m);
      glUniform3f(locColor, 0.25F, 0.25F, 0.25F);
      glBindVertexArray(grid.vao);
      glDrawArrays(grid.primitive, 0, grid.vertexCount);
    }

    // Spheres (from Jolt).
    {
      glBindVertexArray(sphere.vao);

      for (size_t i = 0; i < sphereIds.size(); ++i) {
        RVec3 p = body_interface.GetCenterOfMassPosition(sphereIds[i]);
        Mat4 model = Translate({static_cast<float>(p.GetX()),
                                static_cast<float>(p.GetY()),
                                static_cast<float>(p.GetZ())});
        Mat4 mvp = Mul(vp, model);
        glUniformMatrix4fv(locMvp, 1, GL_FALSE, mvp.m);

        // Simple per-sphere color variation (still constant per frame).
        const float t = static_cast<float>(i % 64) / 63.0F;
        glUniform3f(locColor, 0.2F + 0.7F * t, 0.25F, 0.9F - 0.7F * t);

        glDrawArrays(sphere.primitive, 0, sphere.vertexCount);
      }
    }

    glBindVertexArray(0);
    glUseProgram(0);

    glfwSwapBuffers(window);
  }

  glDeleteProgram(program);
  glDeleteBuffers(1, &grid.vbo);
  glDeleteVertexArrays(1, &grid.vao);
  glDeleteBuffers(1, &sphere.vbo);
  glDeleteVertexArrays(1, &sphere.vao);

  glfwDestroyWindow(window);
  glfwTerminate();

  for (BodyID id : sphereIds) {
    body_interface.RemoveBody(id);
    body_interface.DestroyBody(id);
  }
  body_interface.RemoveBody(floor->GetID());
  body_interface.DestroyBody(floor->GetID());

  UnregisterTypes();
  delete Factory::sInstance;
  Factory::sInstance = nullptr;
  return 0;
}
