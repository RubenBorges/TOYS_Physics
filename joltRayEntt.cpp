/*
 * cd ~/Projects/physics   # adjust to your project folder
 * rm -rf build
 * cmake -B build
 * cmake --build build -j"$(nproc)"
 * ./build/joltRayEntt
 */

// Raylib  -> drawing + input only
// EnTT    -> architecture (components, systems, registry context)
// Jolt    -> ALL physics (PhysicsSystem, bodies, collision, restitution,
// gravity)
//
// The simulation is 2D: bodies live in the Z = 0 plane and are restricted to
// translation in X/Y. Jolt works in metres, so we convert with pixelsPerMeter.

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/AllowedDOFs.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <entt/entt.hpp>
#include <raylib.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <random>
#include <string>
#include <thread>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
constexpr int screenWidth{800};
constexpr int screenHeight{600};
constexpr int defaultBallCount{500};

constexpr float pixelsPerMeter{20.0f};
constexpr float ballRadiusPx{6.0f};
constexpr float gravityPx{500.0f}; // px / s^2, +Y is down on screen
constexpr float ballRestitution{0.9f};
constexpr float wallRestitution{0.85f};
constexpr float repulsorRadiusPx{100.0f};
constexpr float repulsorAccelPx{3500.0f}; // px / s^2

constexpr float physicsStep{1.0f / 120.0f};
constexpr int maxStepsPerFrame{8};

constexpr float ToMeters(float px) { return px / pixelsPerMeter; }
constexpr float ToPixels(float m) { return m * pixelsPerMeter; }

// ---------------------------------------------------------------------------
// Jolt boilerplate
// ---------------------------------------------------------------------------
static void JoltTrace(const char *fmt, ...) {
  va_list args;
  va_start(args, fmt);
  char buffer[1024];
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  std::cerr << buffer << '\n';
}

#ifdef JPH_ENABLE_ASSERTS
static bool JoltAssertFailed(const char *expr, const char *msg,
                             const char *file, JPH::uint line) {
  std::cerr << file << ":" << line << ": (" << expr << ") " << (msg ? msg : "")
            << '\n';
  return true; // break into debugger
}
#endif

namespace Layers {
constexpr JPH::ObjectLayer nonMoving = 0;
constexpr JPH::ObjectLayer moving = 1;
constexpr JPH::ObjectLayer count = 2;
} // namespace Layers

namespace BroadPhaseLayers {
constexpr JPH::BroadPhaseLayer nonMoving{0};
constexpr JPH::BroadPhaseLayer moving{1};
constexpr JPH::uint count = 2;
} // namespace BroadPhaseLayers

class ObjectLayerPairFilterImpl final : public JPH::ObjectLayerPairFilter {
public:
  bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
    // Static geometry only collides with moving bodies.
    if (a == Layers::nonMoving) {
      return b == Layers::moving;
    }
    return true;
  }
};

class BroadPhaseLayerInterfaceImpl final
    : public JPH::BroadPhaseLayerInterface {
public:
  JPH::uint GetNumBroadPhaseLayers() const override {
    return BroadPhaseLayers::count;
  }
  JPH::BroadPhaseLayer
  GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
    return layer == Layers::nonMoving ? BroadPhaseLayers::nonMoving
                                      : BroadPhaseLayers::moving;
  }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char *
  GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
    return layer == BroadPhaseLayers::nonMoving ? "NON_MOVING" : "MOVING";
  }
#endif
};

class ObjectVsBroadPhaseLayerFilterImpl final
    : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
  bool ShouldCollide(JPH::ObjectLayer layer,
                     JPH::BroadPhaseLayer bpLayer) const override {
    if (layer == Layers::nonMoving) {
      return bpLayer == BroadPhaseLayers::moving;
    }
    return true;
  }
};

// Counts new contacts. Jolt calls this from worker threads -> atomic counter.
class ContactCounter final : public JPH::ContactListener {
public:
  void OnContactAdded(const JPH::Body &, const JPH::Body &,
                      const JPH::ContactManifold &,
                      JPH::ContactSettings &) override {
    ++count;
  }
  std::atomic<std::uint32_t> count{0};
};

// Owns everything Jolt needs. Lives in the EnTT registry context.
class PhysicsWorld {
public:
  explicit PhysicsWorld(std::uint32_t maxBodies)
      : tempAllocator_(TempBytes(maxBodies)),
        jobSystem_(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
                   static_cast<int>(
                       std::max(1u, std::thread::hardware_concurrency()) - 1)) {
    const std::uint32_t maxPairs = MaxPairs(maxBodies);
    system_.Init(maxBodies + 8, 0, maxPairs, maxPairs, broadPhaseLayers_,
                 objectVsBroadPhase_, objectPairFilter_);
    system_.SetGravity(JPH::Vec3(0.0f, ToMeters(gravityPx), 0.0f));
    system_.SetContactListener(&contacts_);
    CreateWalls();
  }

  void Step(float dt) { system_.Update(dt, 1, &tempAllocator_, &jobSystem_); }

  JPH::BodyInterface &Bodies() { return system_.GetBodyInterface(); }
  std::uint32_t Contacts() const { return contacts_.count.load(); }

private:
  // Jolt allocates ~504 bytes of scratch memory per body-pair slot per step,
  // so the temp allocator must scale with the pair limit.
  static std::uint32_t MaxPairs(std::uint32_t maxBodies) {
    return std::max<std::uint32_t>(16384, maxBodies * 32);
  }
  static std::size_t TempBytes(std::uint32_t maxBodies) {
    return std::size_t{16} * 1024 * 1024 +
           static_cast<std::size_t>(MaxPairs(maxBodies)) * 1024;
  }

  void CreateWalls() {
    const float w = ToMeters(static_cast<float>(screenWidth));
    const float h = ToMeters(static_cast<float>(screenHeight));
    constexpr float t = 2.0f; // half-thickness in metres
    constexpr float depth = 1.0f;

    struct Wall {
      JPH::Vec3 halfExtent;
      JPH::RVec3 center;
    };
    const Wall walls[4] = {
        {{w * 0.5f + t, t, depth}, {w * 0.5f, -t, 0.0f}},    // top
        {{w * 0.5f + t, t, depth}, {w * 0.5f, h + t, 0.0f}}, // bottom
        {{t, h * 0.5f + t, depth}, {-t, h * 0.5f, 0.0f}},    // left
        {{t, h * 0.5f + t, depth}, {w + t, h * 0.5f, 0.0f}}, // right
    };

    for (const Wall &wall : walls) {
      JPH::BodyCreationSettings settings(
          new JPH::BoxShape(wall.halfExtent), wall.center,
          JPH::Quat::sIdentity(), JPH::EMotionType::Static, Layers::nonMoving);
      settings.mRestitution = wallRestitution;
      settings.mFriction = 0.0f;
      Bodies().CreateAndAddBody(settings, JPH::EActivation::DontActivate);
    }
  }

  JPH::TempAllocatorImpl tempAllocator_;
  JPH::JobSystemThreadPool jobSystem_;
  BroadPhaseLayerInterfaceImpl broadPhaseLayers_;
  ObjectVsBroadPhaseLayerFilterImpl objectVsBroadPhase_;
  ObjectLayerPairFilterImpl objectPairFilter_;
  ContactCounter contacts_;
  JPH::PhysicsSystem system_;
};

// ---------------------------------------------------------------------------
// Components (pure data)
// ---------------------------------------------------------------------------
struct Position {
  float x{};
  float y{};
}; // pixels, mirrored from Jolt
struct Circle {
  float radius{};
}; // pixels
struct BallColor {
  Color value{};
};
struct PhysicsBody {
  JPH::BodyID id;
}; // link ECS entity -> Jolt body
struct BallTag {};

// Context (singleton) data
struct MouseRepulsor {
  float x{};
  float y{};
  float radius{repulsorRadiusPx};
  bool active{false};
};

// ---------------------------------------------------------------------------
// Systems
// ---------------------------------------------------------------------------
namespace InputSystem {
void Update(entt::registry &registry) {
  auto &repulsor = registry.ctx().get<MouseRepulsor>();
  repulsor.active = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
  if (repulsor.active) {
    const Vector2 mouse = GetMousePosition();
    repulsor.x = mouse.x;
    repulsor.y = mouse.y;
  }
}
} // namespace InputSystem

namespace PhysicsSystem {
// Push balls away from the mouse by changing their velocity inside Jolt.
void ApplyRepulsion(entt::registry &registry, float dt) {
  const auto &repulsor = registry.ctx().get<MouseRepulsor>();
  if (!repulsor.active) {
    return;
  }

  auto &bodies = registry.ctx().get<PhysicsWorld>().Bodies();
  auto view = registry.view<const Position, const Circle, const PhysicsBody>();

  for (auto [entity, pos, circle, body] : view.each()) {
    const float dx = pos.x - repulsor.x;
    const float dy = pos.y - repulsor.y;
    const float distSq = dx * dx + dy * dy;
    const float reach = repulsor.radius + circle.radius;
    if (distSq >= reach * reach) {
      continue;
    }

    float nx = 1.0f, ny = 0.0f, dist = 0.0f;
    if (distSq > 1.0e-12f) {
      dist = std::sqrt(distSq);
      nx = dx / dist;
      ny = dy / dist;
    }
    const float falloff = 1.0f - dist / reach;
    const float accel = ToMeters(repulsorAccelPx) * (0.5f + falloff);

    const JPH::Vec3 velocity = bodies.GetLinearVelocity(body.id);
    bodies.SetLinearVelocity(
        body.id, velocity + JPH::Vec3(nx * accel * dt, ny * accel * dt, 0.0f));
  }
}

// Fixed-timestep stepping with an accumulator.
void Step(entt::registry &registry, float frameDt, float &accumulator) {
  auto &world = registry.ctx().get<PhysicsWorld>();
  accumulator = std::min(accumulator + frameDt, physicsStep * maxStepsPerFrame);

  while (accumulator >= physicsStep) {
    ApplyRepulsion(registry, physicsStep);
    world.Step(physicsStep);
    accumulator -= physicsStep;
  }
}

// Copy Jolt's results back into ECS components for rendering.
void SyncTransforms(entt::registry &registry) {
  auto &bodies = registry.ctx().get<PhysicsWorld>().Bodies();
  auto view = registry.view<Position, const PhysicsBody>();
  for (auto [entity, pos, body] : view.each()) {
    const JPH::RVec3 p = bodies.GetCenterOfMassPosition(body.id);
    pos.x = ToPixels(p.GetX());
    pos.y = ToPixels(p.GetY());
  }
}
} // namespace PhysicsSystem

namespace RenderSystem {
void Draw(entt::registry &registry) {
  auto view = registry.view<const Position, const Circle, const BallColor>();
  for (auto [entity, pos, circle, color] : view.each()) {
    DrawCircleV(Vector2{pos.x, pos.y}, circle.radius, color.value);
  }

  const auto &repulsor = registry.ctx().get<MouseRepulsor>();
  if (repulsor.active) {
    DrawCircleLinesV(Vector2{repulsor.x, repulsor.y}, repulsor.radius,
                     Fade(RED, 0.5f));
  }

  DrawFPS(10, 10);
  const std::string info =
      "Balls: " + std::to_string(registry.view<BallTag>().size()) +
      " | Contacts: " +
      std::to_string(registry.ctx().get<PhysicsWorld>().Contacts());
  DrawText(info.c_str(), 10, 35, 20, DARKGRAY);
}
} // namespace RenderSystem

// ---------------------------------------------------------------------------
// Entity factory
// ---------------------------------------------------------------------------
static void SpawnBalls(entt::registry &registry, int count) {
  auto &bodies = registry.ctx().get<PhysicsWorld>().Bodies();

  std::random_device rd;
  std::mt19937 rng{rd()};
  std::uniform_real_distribution<float> distX(
      ballRadiusPx, static_cast<float>(screenWidth) - ballRadiusPx);
  std::uniform_real_distribution<float> distY(
      ballRadiusPx, static_cast<float>(screenHeight) - ballRadiusPx);
  std::uniform_real_distribution<float> distVel(-200.0f, 200.0f);
  std::uniform_int_distribution<int> distColor(30, 235);

  JPH::ShapeRefC sphere = new JPH::SphereShape(ToMeters(ballRadiusPx));

  for (int i = 0; i < count; ++i) {
    const entt::entity entity = registry.create();
    const float px = distX(rng);
    const float py = distY(rng);

    JPH::BodyCreationSettings settings(
        sphere, JPH::RVec3(ToMeters(px), ToMeters(py), 0.0f),
        JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, Layers::moving);
    // 2D: translate in X/Y only, never leave the Z = 0 plane or spin.
    settings.mAllowedDOFs =
        JPH::EAllowedDOFs::TranslationX | JPH::EAllowedDOFs::TranslationY;
    settings.mRestitution = ballRestitution;
    settings.mFriction = 0.0f;
    settings.mLinearVelocity =
        JPH::Vec3(ToMeters(distVel(rng)), ToMeters(distVel(rng)), 0.0f);
    settings.mAllowSleeping = false;
    settings.mUserData = static_cast<JPH::uint64>(entt::to_integral(entity));

    const JPH::BodyID bodyId =
        bodies.CreateAndAddBody(settings, JPH::EActivation::Activate);

    registry.emplace<Position>(entity, px, py);
    registry.emplace<Circle>(entity, ballRadiusPx);
    registry.emplace<BallColor>(
        entity, Color{static_cast<unsigned char>(distColor(rng)),
                      static_cast<unsigned char>(distColor(rng)),
                      static_cast<unsigned char>(distColor(rng)), 255});
    registry.emplace<PhysicsBody>(entity, bodyId);
    registry.emplace<BallTag>(entity);
  }
}

// Remove the Jolt body when the entity/component goes away.
static void OnPhysicsBodyDestroyed(entt::registry &registry,
                                   entt::entity entity) {
  if (auto *world = registry.ctx().find<PhysicsWorld>()) {
    const JPH::BodyID id = registry.get<PhysicsBody>(entity).id;
    world->Bodies().RemoveBody(id);
    world->Bodies().DestroyBody(id);
  }
}

// ---------------------------------------------------------------------------
int main(int argc, char *argv[]) {
  int numBalls = defaultBallCount;
  bool limitFps = false;
  bool ballCountSpecified = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "-L") {
      limitFps = true;
      continue;
    }

    if (ballCountSpecified) {
      std::cerr << "Usage: " << argv[0] << " [ball count] [-L]\n";
      return 1;
    }

    try {
      numBalls = std::max(1, std::stoi(argv[i]));
      ballCountSpecified = true;
    } catch (const std::exception &) {
      std::cerr << "Usage: " << argv[0] << " [ball count] [-L]\n";
      return 1;
    }
  }

  if (!limitFps && setenv("RAYLIB_PERF_DIR", ".", 0) != 0) {
    std::perror("setenv RAYLIB_PERF_DIR");
    return 1;
  }

  JPH::RegisterDefaultAllocator();
  JPH::Trace = JoltTrace;
  JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = JoltAssertFailed;)
  JPH::Factory::sInstance = new JPH::Factory();
  JPH::RegisterTypes();

  {
    InitWindow(screenWidth, screenHeight, "Raylib + EnTT + Jolt Physics");
    if (limitFps) {
      SetTargetFPS(60);
    }

    entt::registry registry;
    registry.ctx().emplace<MouseRepulsor>();
    registry.ctx().emplace<PhysicsWorld>(static_cast<std::uint32_t>(numBalls));
    registry.on_destroy<PhysicsBody>().connect<&OnPhysicsBodyDestroyed>();

    SpawnBalls(registry, numBalls);

    float accumulator = 0.0f;
    while (!WindowShouldClose()) {
      InputSystem::Update(registry);
      PhysicsSystem::Step(registry, GetFrameTime(), accumulator);
      PhysicsSystem::SyncTransforms(registry);

      BeginDrawing();
      ClearBackground(RAYWHITE);
      RenderSystem::Draw(registry);
      EndDrawing();
    }

    // Destroy entities (removes bodies) while the PhysicsWorld still exists,
    // then tear down the registry (and with it the PhysicsWorld).
    registry.clear<PhysicsBody>();
    registry.ctx().erase<PhysicsWorld>();
    CloseWindow();
  }

  JPH::UnregisterTypes();
  delete JPH::Factory::sInstance;
  JPH::Factory::sInstance = nullptr;
  return 0;
}
