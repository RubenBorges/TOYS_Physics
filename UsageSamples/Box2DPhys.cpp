//g++ physics/Box2DPhys.cpp -o test_box2d -I/usr/local/include/ -L/usr/local/lib/ -lbox2d

#include <iostream>
#include <box2d/box2d.h>

int main() {
    std::cout << "--- Box2D Physics Link Test ---" << std::endl;

    // 1. Define world configuration and set a downward 2D gravity vector
    b2WorldDef world_def = b2DefaultWorldDef();
    world_def.gravity = (b2Vec2){0.0f, -9.81f};
    b2WorldId world_id = b2CreateWorld(&world_def);

    // 2. Define a dynamic body configuration
    b2BodyDef body_def = b2DefaultBodyDef();
    body_def.type = b2_dynamicBody;
    body_def.position = (b2Vec2){0.0f, 10.0f}; // Start 10 meters up on the Y-axis
    b2BodyId body_id = b2CreateBody(world_id, &body_def);

    // 3. Create a box shape definition (half-width, half-height: 1m x 1m box)
    b2Polygon box_shape = b2MakeBox(0.5f, 0.5f);
    b2ShapeDef shape_def = b2DefaultShapeDef();
    b2CreatePolygonShape(body_id, &shape_def, &box_shape);

    std::cout << "Starting Height: 10.0 meters" << std::endl;

    // 4. Run a quick 10-frame simulation loop
    float delta_time = 1.0f / 60.0f; // 60 FPS timestep
    int sub_step_count = 4;          // Standard recommendation for physics solver stability
    
    for (int step = 1; step <= 10; ++step) {
        b2World_Step(world_id, delta_time, sub_step_count);
        
        // Fetch and display current position
        b2Vec2 position = b2Body_GetPosition(body_id);
        std::cout << "Frame " << step << " | Box Height: " << position.y << " m" << std::endl;
    }

    // 5. Explicitly destroy the world instance to release memory
    b2DestroyWorld(world_id);
    return 0;
}
