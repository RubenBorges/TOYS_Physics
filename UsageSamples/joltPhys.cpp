/* BUILD WITH:
g++ physics/joltPhys.cpp -o test_jolt -I/usr/local/include -L/usr/local/lib -lJolt -lpthread -DNDEBUG -DJPH_PROFILE_ENABLED -DJPH_DEBUG_RENDERER -DJPH_OBJECT_STREAM
./test_jolt
*/
#include <iostream>
#include <cstdarg>
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

using namespace JPH;
using namespace JPH::literals;

static void MyTraceImpl(const char *inFormat, ...) {
    va_list args;
    va_start(args, inFormat);
    char buffer[1024];
    vsnprintf(buffer, sizeof(buffer), inFormat, args);
    va_end(args);
    std::cerr << buffer << std::flush;
}

#ifdef JPH_ENABLE_ASSERTS
bool MyAssertFailedCallback(const char* inExpression, const char* inMessage, const char* inFile, uint inLine) {
    std::cerr << inFile << ":" << inLine << ": (" << inExpression << ") " << (inMessage ? inMessage : "") << std::endl;
    return true; 
}
#endif

namespace Layers {
    constexpr ObjectLayer STATIC = 0;
    constexpr ObjectLayer MOVING = 1;
    constexpr ObjectLayer NUM_LAYERS = 2;
}

namespace BroadPhaseLayers {
    constexpr BroadPhaseLayer STATIC(0);
    constexpr BroadPhaseLayer MOVING(1);
    constexpr uint NUM_LAYERS = 2;
}

class BPLayerInterfaceImpl final : public BroadPhaseLayerInterface {
public:
    BPLayerInterfaceImpl() {
        mObjectToBroadPhase[Layers::STATIC] = BroadPhaseLayers::STATIC;
        mObjectToBroadPhase[Layers::MOVING] = BroadPhaseLayers::MOVING;
    }
    virtual uint GetNumBroadPhaseLayers() const override { return BroadPhaseLayers::NUM_LAYERS; }
    virtual BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer inLayer) const override { return mObjectToBroadPhase[inLayer]; }
    
    // LINK FIXED: Comparing values using .GetValue()
    virtual const char* GetBroadPhaseLayerName(BroadPhaseLayer inLayer) const override {
        if (inLayer.GetValue() == BroadPhaseLayers::STATIC.GetValue()) return "STATIC";
        if (inLayer.GetValue() == BroadPhaseLayers::MOVING.GetValue()) return "MOVING";
        return "INVALID";
    }
private:
    BroadPhaseLayer mObjectToBroadPhase[Layers::NUM_LAYERS];
};

class ObjectVsBroadPhaseLayerFilterImpl final : public ObjectVsBroadPhaseLayerFilter {
public:
    virtual bool ShouldCollide(ObjectLayer inLayer1, BroadPhaseLayer inLayer2) const override {
        if (inLayer1 == Layers::STATIC) {
            return inLayer2.GetValue() == BroadPhaseLayers::MOVING.GetValue();
        }
        return true;
    }
};

class ObjectLayerPairFilterImpl final : public ObjectLayerPairFilter {
public:
    virtual bool ShouldCollide(ObjectLayer inLayer1, ObjectLayer inLayer2) const override {
        if (inLayer1 == Layers::STATIC && inLayer2 == Layers::STATIC) return false;
        return true;
    }
};

int main() {
    Trace = MyTraceImpl;
    JPH_IF_ENABLE_ASSERTS(AssertFailed = MyAssertFailedCallback;)

    RegisterDefaultAllocator();
    Factory::sInstance = new Factory();
    RegisterTypes();

    TempAllocatorImpl temp_allocator(10 * 1024 * 1024);
    JobSystemThreadPool job_system(cMaxPhysicsJobs, cMaxPhysicsBarriers, std::thread::hardware_concurrency() - 1);

    BPLayerInterfaceImpl bp_interface;
    ObjectVsBroadPhaseLayerFilterImpl obj_vs_bp_filter;
    ObjectLayerPairFilterImpl obj_vs_obj_filter;

    PhysicsSystem physics_system;
    physics_system.Init(1024, 0, 1024, 0, bp_interface, obj_vs_bp_filter, obj_vs_obj_filter);
    physics_system.SetGravity(Vec3(0.0f, -9.81f, 0.0f));

    BodyInterface &body_interface = physics_system.GetBodyInterface();

    BoxShapeSettings box_settings(Vec3(0.5f, 0.5f, 0.5f));
    ShapeRefC box_shape = box_settings.Create().Get();
    BodyCreationSettings body_settings(box_shape, Vec3(0.0f, 10.0f, 0.0f), Quat::sIdentity(), EMotionType::Dynamic, Layers::MOVING);
    BodyID box_id = body_interface.CreateAndAddBody(body_settings, EActivation::Activate);

    BoxShapeSettings floor_settings(Vec3(50.0f, 0.5f, 50.0f));
    ShapeRefC floor_shape = floor_settings.Create().Get();
    BodyCreationSettings floor_settings_creation(floor_shape, Vec3(0.0f, -0.5f, 0.0f), Quat::sIdentity(), EMotionType::Static, Layers::STATIC);
    body_interface.CreateAndAddBody(floor_settings_creation, EActivation::DontActivate);

    std::cout << "--- Jolt Physics Collision Test ---" << std::endl;
    std::cout << "Starting Height: 10.0 meters." << std::endl;

    float delta_time = 1.0f / 60.0f;
    for (auto step = 1; step <= 60; ++step) {
        physics_system.Update(delta_time, 1, &temp_allocator, &job_system);
        RVec3 position = body_interface.GetPosition(box_id);
        std::cout << "Frame " << step << " | Box Height: " << position.GetY() << " m" << std::endl;
    }

    delete Factory::sInstance;
    Factory::sInstance = nullptr;
    return 0;
}
