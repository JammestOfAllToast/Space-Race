#pragma once

#include "Globals.h"
#include "Module.h"

#include "p2Point.h"

#include "raylib.h"
#include "Timer.h"
#include <vector>
#include <utility>

class PhysBody;
class PhysicEntity;
class Ship;


class ModuleGame : public Module
{
public:
	ModuleGame(Application* app, bool start_enabled = true);
	~ModuleGame();

	bool Start();
	update_status Update();
	bool CleanUp();

	void OnCollision(PhysBody* bodyA, PhysBody* bodyB) override;

	void DestroyEntity(PhysicEntity* entity);

	void AddToDestroy(PhysBody* body);
	
	void DestroyAllEntities();

public:

	Ship* ship;

	std::vector<PhysicEntity*> entities;

	Texture2D circle;
	Texture2D box;
	Texture2D rick;

	Texture2D ship_texture;
	Texture2D thruster_texture;
	Texture2D background;
	Texture2D track;

	uint32 thrust_fx, drift_fx, collide_fx, crash_fx, lap_fx, loss_fx, win_fx;

	vec2<int> ray;
	bool ray_on;

	// Sensor at the bottom of the screen
	std::vector<PhysBody*> flags;
	std::vector<PhysBody*> walls;
	std::vector<PhysBody*> bodies_to_destroy;

};
