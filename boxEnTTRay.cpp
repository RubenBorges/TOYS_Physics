// Raylib  -> drawing + input only
// EnTT    -> architecture (components, systems, registry context)
// Box2D   -> ALL physics (world, bodies, collision, restitution, gravity)
//
// Targets the Box2D 3.x C API (3.1 and 3.2 are supported).
// Box2D works in metres, so we convert with pixelsPerMeter.

#include <box2d/box2d.h>
#include <entt/entt.hpp>
#include <raylib.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <random>
#include <string>

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
constexpr int screenWidth{800};
constexpr int screenHeight{600};
constexpr int defaultBallCount{500};

constexpr float pixelsPerMeter{20.0f};
constexpr float ballRadiusPx{6.0f};
constexpr float gravityPx{500.0f};        // px / s^2, +Y is down on screen
constexpr float ballRestitution{0.9f};
constexpr float wallRestitution{0.85f};
constexpr float repulsorRadiusPx{100.0f};
constexpr float repulsorAccelPx{3500.0f}; // px / s^2

constexpr float physicsStep{1.0f / 120.0f};
constexpr int subStepCount{4};
constexpr int maxStepsPerFrame{8};

constexpr float ToMeters(float px) { return px / pixelsPerMeter; }
constexpr float ToPixels(float m) { return m * pixelsPerMeter; }

// ---------------------------------------------------------------------------
// Box2D version shim: 3.2 replaced bodyDef.fixedRotation with
// bodyDef.motionLocks (3.1 and 3.2 both use shapeDef.material).
// ---------------------------------------------------------------------------
static b2ShapeDef MakeShapeDef(float restitution) {
  b2ShapeDef def = b2DefaultShapeDef();
  def.material.restitution = restitution;
  def.material.friction = 0.0f;
  def.density = 1.0f;
  def.enableContactEvents = true;
  return def;
}

// Detect the field by what the struct actually has rather than a version macro
// (some 3.2 packages don't define B2_VERSION_MAJOR).
template <typename BodyDef>
static void LockRotation(BodyDef &def) {
  if constexpr (requires { def.motionLocks.angularZ; }) {
    def.motionLocks.angularZ = true; // Box2D 3.2+
  } else {
    def.fixedRotation = true;        // Box2D 3.1
  }
}

// ---------------------------------------------------------------------------
// Physics world: owns the Box2D world. Lives in the EnTT registry context.
// ---------------------------------------------------------------------------
class PhysicsWorld {
public:
  PhysicsWorld() {
    b2WorldDef def = b2DefaultWorldDef();
    def.gravity = {0.0f, ToMeters(gravityPx)}; // +Y is down (screen space)
    world_ = b2CreateWorld(&def);
    CreateWalls();
  }
  ~PhysicsWorld() {
    if (b2World_IsValid(world_)) {
      b2DestroyWorld(world_);
    }
  }
  PhysicsWorld(const PhysicsWorld &) = delete;
  PhysicsWorld &operator=(const PhysicsWorld &) = delete;

  void Step(float dt) {
    b2World_Step(world_, dt, subStepCount);
    // Contact events are only valid until the next step, so read them now.
    contacts_ += static_cast<std::uint32_t>(
        b2World_GetContactEvents(world_).beginCount);
  }

  b2WorldId Id() const { return world_; }
  std::uint32_t Contacts() const { return contacts_; }

private:
  void CreateWalls() {
    const float w = ToMeters(static_cast<float>(screenWidth));
    const float h = ToMeters(static_cast<float>(screenHeight));
    constexpr float t = 2.0f; // half-thickness in metres

    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_staticBody;
    const b2BodyId wallBody = b2CreateBody(world_, &bodyDef);
    const b2ShapeDef shapeDef = MakeShapeDef(wallRestitution);

    struct Wall { float hx, hy, cx, cy; };
    const Wall walls[4] = {
        {w * 0.5f + t, t, w * 0.5f, -t},    // top
        {w * 0.5f + t, t, w * 0.5f, h + t}, // bottom
        {t, h * 0.5f + t, -t, h * 0.5f},    // left
        {t, h * 0.5f + t, w + t, h * 0.5f}, // right
    };
    for (const Wall &wall : walls) {
      const b2Polygon box = b2MakeOffsetBox(wall.hx, wall.hy,
                                            b2Vec2{wall.cx, wall.cy},
                                            b2Rot_identity);
      b2CreatePolygonShape(wallBody, &shapeDef, &box);
    }
  }

  b2WorldId world_{};
  std::uint32_t contacts_{0};
};

// ---------------------------------------------------------------------------
// Components (pure data)
// ---------------------------------------------------------------------------
struct Position { float x{}; float y{}; }; // pixels, mirrored from Box2D
struct Circle { float radius{}; };         // pixels
struct BallColor { Color value{}; };
struct PhysicsBody { b2BodyId id{}; };     // link ECS entity -> Box2D body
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
// Push balls away from the mouse by changing their velocity inside Box2D.
void ApplyRepulsion(entt::registry &registry, float dt) {
  const auto &repulsor = registry.ctx().get<MouseRepulsor>();
  if (!repulsor.active) {
    return;
  }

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

    b2Vec2 velocity = b2Body_GetLinearVelocity(body.id);
    velocity.x += nx * accel * dt;
    velocity.y += ny * accel * dt;
    b2Body_SetLinearVelocity(body.id, velocity);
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

// Copy Box2D's results back into ECS components for rendering.
void SyncTransforms(entt::registry &registry) {
  auto view = registry.view<Position, const PhysicsBody>();
  for (auto [entity, pos, body] : view.each()) {
    const auto p = b2Body_GetPosition(body.id);
    pos.x = ToPixels(static_cast<float>(p.x));
    pos.y = ToPixels(static_cast<float>(p.y));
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
  const b2WorldId world = registry.ctx().get<PhysicsWorld>().Id();

  std::random_device rd;
  std::mt19937 rng{rd()};
  std::uniform_real_distribution<float> distX(
      ballRadiusPx, static_cast<float>(screenWidth) - ballRadiusPx);
  std::uniform_real_distribution<float> distY(
      ballRadiusPx, static_cast<float>(screenHeight) - ballRadiusPx);
  std::uniform_real_distribution<float> distVel(-200.0f, 200.0f);
  std::uniform_int_distribution<int> distColor(30, 235);

  const b2ShapeDef shapeDef = MakeShapeDef(ballRestitution);
  const b2Circle circleShape{b2Vec2{0.0f, 0.0f}, ToMeters(ballRadiusPx)};

  for (int i = 0; i < count; ++i) {
    const entt::entity entity = registry.create();
    const float px = distX(rng);
    const float py = distY(rng);

    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_dynamicBody;
    bodyDef.position = {ToMeters(px), ToMeters(py)};
    bodyDef.linearVelocity = {ToMeters(distVel(rng)), ToMeters(distVel(rng))};
    bodyDef.enableSleep = false;
    bodyDef.userData = reinterpret_cast<void *>(
        static_cast<std::uintptr_t>(entt::to_integral(entity)));
    LockRotation(bodyDef); // balls don't need to spin in this demo

    const b2BodyId bodyId = b2CreateBody(world, &bodyDef);
    b2CreateCircleShape(bodyId, &shapeDef, &circleShape);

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

// Remove the Box2D body when the component/entity goes away.
static void OnPhysicsBodyDestroyed(entt::registry &registry,
                                   entt::entity entity) {
  if (registry.ctx().find<PhysicsWorld>() != nullptr) {
    const b2BodyId id = registry.get<PhysicsBody>(entity).id;
    if (b2Body_IsValid(id)) {
      b2DestroyBody(id);
    }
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

  InitWindow(screenWidth, screenHeight, "Raylib + EnTT + Box2D Physics");
  if (limitFps) {
    SetTargetFPS(60);
  }

  {
    entt::registry registry;
    registry.ctx().emplace<MouseRepulsor>();
    registry.ctx().emplace<PhysicsWorld>();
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

    // Destroy bodies while the world still exists, then drop the world.
    registry.clear<PhysicsBody>();
    registry.ctx().erase<PhysicsWorld>();
  }

  CloseWindow();
  return 0;
}