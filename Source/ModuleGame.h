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

enum class shipType
{
	PLAYER, AI
};

enum class GameState
{
	RACING, WIN, LOSE, MAIN, LOADING
};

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

	void ResetRace(bool fromMain = false);

	GameState gameState = GameState::MAIN;
	float raceTime = 0.0f;
	float currentLapTime = 0.0f;
	float bestLap = 0.0f;
	bool noCollision = false;
	Timer noBugTime;

public:

	Ship* ship;

	std::vector<PhysicEntity*> entities;

	Texture2D circle;
	Texture2D laserBeam;
	Texture2D meteor;

	Texture2D ship_texture;
	Texture2D thruster_texture;
	Texture2D ship_texture_ai1;
	Texture2D thruster_texture_ai1;
	Texture2D ship_texture_ai2;
	Texture2D thruster_texture_ai2;
	Texture2D background;
	Texture2D track;

	uint32 thrust_fx, drift_fx, collide_fx, crash_fx, lap_fx, loss_fx, win_fx;

	vec2<int> ray;
	bool ray_on;
	bool debug;

	// Sensor at the bottom of the screen
	std::vector<PhysBody*> flags;
	std::vector<vec2i> aiWaypoints;
	std::vector<PhysBody*> walls;
	std::vector<PhysBody*> bodies_to_destroy;

};
