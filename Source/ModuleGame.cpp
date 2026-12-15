#include "Globals.h"
#include "Application.h"
#include "ModuleRender.h"
#include "ModuleGame.h"
#include "ModuleAudio.h"
#include "ModulePhysics.h"
#include "TrackWalls.h"
#include <cmath>

#include <algorithm>


b2Vec2 OuterProd(b2Vec2 v1, b2Vec2 v2, b2Vec2 v3 = {1, 1}, b2Vec2 v4 = { 1, 1 }) {
	return { v1.x * v2.x * v3.x * v4.x, v1.y * v2.y * v3.y * v4.y };
}

b2Vec2 OuterProd(b2Vec2 v, b2Rot r) {
	return { v.x * r.c, v.y * r.s };
}

enum PhysicCategory
{
	CATEGORY_DEFAULT = 1 << 0,
	CATEGORY_SHIP = 1 << 1,
	CATEGORY_THRUSTER = 1 << 2,
	CATEGORY_PROJECTILE = 1 << 3,
	CATEGORY_ASTEROID = 1 << 4,
	CATEGORY_GHOST = 1 << 5
};

class PhysicEntity
{
protected:

	PhysicEntity(PhysBody* _body)
		: body(_body)
	{

	}

public:
	virtual ~PhysicEntity() = default;

	// Draw the entity at the position of its body
	virtual void Update() = 0;

public:
	PhysBody* body;

	int GetPosX() 
	{
		b2Vec2 pos = body->body->GetPosition();
		return METERS_TO_PIXELS(pos.x);
	};
	int GetPosY() 
	{
		b2Vec2 pos = body->body->GetPosition();
		return METERS_TO_PIXELS(pos.y);
	};
	// Yes I did these because I'm lazy -Dr. D
};

class Circle : public PhysicEntity
{
public:
	Circle(ModulePhysics* physics, int _x, int _y, Texture2D _texture)
		: PhysicEntity(physics->CreateCircle(_x, _y, 25))
		, texture(_texture)
	{

	}

	void Update() override
	{
		int x, y;
		body->GetPosition(x, y);

		// Red when the mouse is inside the body
		Color tint = body->Contains(GetMouseX(), GetMouseY()) ? RED : WHITE;

		// Box2D positions are the center of the body: draw the texture around its center
		Rectangle source = { 0.0f, 0.0f, (float)texture.width, (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

private:
	Texture2D texture;
};

class Box : public PhysicEntity
{
public:
	Box(ModulePhysics* physics, int _x, int _y, Texture2D _texture)
		: PhysicEntity(physics->CreateRectangle(_x, _y, 50, 25))
		, texture(_texture)
	{

	}

	void Update() override
	{
		int x, y;
		body->GetPosition(x, y);

		Color tint = body->Contains(GetMouseX(), GetMouseY()) ? RED : WHITE;

		Rectangle source = { 0.0f, 0.0f, (float)texture.width, (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

private:
	Texture2D texture;
};

class Thruster : public PhysicEntity
{
private:
	Application* App;
	Texture2D texture;
	float thrustForce = 60;
	b2Rot rot;
	b2Rot parentRot;
	b2Vec2 orthagonalFriction = { 5, 1 };
	float turnTarget;
	static uint16 Mask() {
		return CATEGORY_DEFAULT | CATEGORY_GHOST;
	}

	b2RevoluteJoint* jointR;
	b2WeldJoint* jointW;

	bool drifting;
	bool flip_x = false;
	bool flip_y = false;

public:
	Thruster(Application* _app, int _x, int _y, Texture2D _texture, bool _turn, PhysBody* _parent)
		: PhysicEntity(_app->physics->CreateRectangleFilter(_x, _y, 15, 10, CATEGORY_THRUSTER, Mask(), 0))
		, texture(_texture)
	{
		App = _app;

		body->type = PbodyType::SHIP;

		if (_turn) {
			b2RevoluteJointDef jointDef;
			jointDef.Initialize(body->body, _parent->body, body->body->GetWorldCenter());
			jointDef.lowerAngle = -0.25f * b2_pi; // -45 degrees
			jointDef.upperAngle = 0.25f * b2_pi; // 45 degrees
			jointDef.enableLimit = true;
			jointDef.maxMotorTorque = 10.0f;
			jointDef.motorSpeed = 0.0f;
			jointDef.enableMotor = true;
			jointR = dynamic_cast<b2RevoluteJoint*>(App->physics->world->CreateJoint(&jointDef));
		}
		else {
			b2WeldJointDef jointDef;
			jointDef.Initialize(body->body, _parent->body, body->body->GetWorldCenter());
			jointW = dynamic_cast<b2WeldJoint*>(App->physics->world->CreateJoint(&jointDef));
		}
		
	}

	void Thrust() {
		body->body->ApplyForceToCenter({ thrustForce * rot.c, thrustForce * rot.s }, true);
		int x, y;
		body->GetPosition(x, y);
		DrawLine(x, y, x + METERS_TO_PIXELS(thrustForce * rot.c), y + METERS_TO_PIXELS(thrustForce * rot.s), GREEN);
	}

	void Reverse() {
		body->body->ApplyForceToCenter({- thrustForce * rot.c /2,- thrustForce * rot.s /2}, true);
	}

	void Update() {
		int x, y;
		body->GetPosition(x, y);
		rot.Set(body->GetRotation());
		//TraceLog(LOG_INFO, "TurnTarget%f", turnTarget);
		if (jointR != NULL) {
			//if (drifting) turnTarget = -turnTarget;
			//jointR->SetMotorSpeed(0);
			if (rot.GetAngle() >= turnTarget - 0.1f && rot.GetAngle() <= turnTarget + 0.1f) {
				//body->body->SetTransform({ PIXEL_TO_METERS(x), PIXEL_TO_METERS(y) }, turnTarget + parentRot.GetAngle());
				jointR->SetMotorSpeed(0);
			}
			else {
			
				if (rot.GetAngle() < turnTarget + parentRot.GetAngle()) jointR->SetMotorSpeed(-5);
				if (rot.GetAngle() > turnTarget + parentRot.GetAngle()) jointR->SetMotorSpeed(5);
			}
			
			rot.Set(body->GetRotation());


		}
	
		b2Vec2 vel = body->body->GetLinearVelocity();
		
		
		b2Vec2 VelNorm = vel;
		VelNorm.Normalize();
		b2Rot velDir;
		velDir.c = VelNorm.x;
		velDir.s = VelNorm.y;

		b2Vec2 sideFriction = -10 * (vel.x * rot.s - vel.y * rot.c)* b2Vec2(rot.s, -rot.c);
		
		if (vel.Length() != 0) {
			body->body->ApplyForceToCenter(-vel, true);
			if (!drifting) body->body->ApplyForceToCenter(sideFriction, true);

		}

		Color tint = WHITE;
		
		Rectangle source = { 0.0f, 0.0f, flip_x ? -(float)texture.width : (float)texture.width, flip_y ? -(float)texture.height : (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };
		vel = body->body->GetLinearVelocity();
		DrawLine(x, y, x-METERS_TO_PIXELS(vel.x), y-METERS_TO_PIXELS(vel.y), BLUE);
		DrawLine(x, y, x+METERS_TO_PIXELS(sideFriction.x), y+METERS_TO_PIXELS(sideFriction.y), RED);
		
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

	friend Ship;
};

class Projectile : public PhysicEntity
{
public:
	Application* App;
	Projectile(Application* _app, int _x, int _y, b2Vec2 startVel, b2Rot _rot, Texture2D _texture)
		: PhysicEntity(_app->physics->CreateCircleFilter(_x, _y, 10, CATEGORY_PROJECTILE, Mask(), 0))
		, texture(_texture)
	{
		vel = /*startVel +*/ startVel;
		App = _app;
		rot = _rot;
		TraceLog(LOG_INFO, "Pro:%f", rot.GetAngle());
		body->type = PbodyType::PROJECTILE;
	}

	void Update() override
	{
		lifetime -= PHYSICS_DT;
		if (lifetime <= 0) {
			App->scene_intro->AddToDestroy(body);
		}
		int x, y;
		body->GetPosition(x, y);
		

		body->body->SetLinearVelocity(vel + OuterProd({15, 15}, rot));

		Color tint = WHITE;

		Rectangle source = { 0.0f, 0.0f, (float)texture.width, (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

private:
	b2Rot rot;
	Texture2D texture;
	b2Vec2 vel;
	float lifetime = 10;

	static uint16 Mask() {
		return CATEGORY_DEFAULT | CATEGORY_GHOST | CATEGORY_ASTEROID;
	}
};

class Ship : public PhysicEntity
{
public:
	Application* App;
	Ship(Application* _app, int _x, int _y, Texture2D _texture, Texture2D _ThrusterTexture)
		: PhysicEntity(_app->physics->CreateRectangleFilter(_x, _y, 50, 25, CATEGORY_SHIP, Mask(), 0))
		, texture(_texture)
	{
		App = _app;
		body->type = PbodyType::SHIP;
		thrusters[0] = new Thruster(App, _x + 27, _y + 21, _ThrusterTexture, true, body);
		thrusters[1] = new Thruster(App, _x + 27, _y - 21, _ThrusterTexture, true, body);
		thrusters[2] = new Thruster(App, _x - 36, _y + 24, _ThrusterTexture, false, body);
		thrusters[3] = new Thruster(App, _x - 36, _y - 24, _ThrusterTexture, false, body);
		thrusters[0]->flip_x = true;
		thrusters[0]->flip_y = true;
		thrusters[1]->flip_x = true;
		thrusters[2]->flip_y = true;
		body->ship = this;
	}
	int currentFlag = 0;
	int laps = 0;
	void Thrust() {
		if (crashCooldown != -1) return;
		thrusters[REAR_LEFT]->Thrust();
		thrusters[REAR_RIGHT]->Thrust();
		if (!App->audio->isFxPlaying(App->scene_intro->thrust_fx)) App->audio->PlayFx(App->scene_intro->thrust_fx);
	}

	void Reverse() {
		if (crashCooldown != -1) return;
		thrusters[REAR_LEFT]->Reverse();
		thrusters[REAR_RIGHT]->Reverse();
	}

	void Turn(int axis) {
		thrusters[FRONT_LEFT]->turnTarget = PI * 0.25 * axis;
		thrusters[FRONT_LEFT]->parentRot = rot;
		thrusters[FRONT_RIGHT]->turnTarget = PI * 0.25 * axis;
		thrusters[FRONT_RIGHT]->parentRot = rot;

	}

	PhysicEntity* Shoot() {
		int x, y;
		body->GetPosition(x, y);
		App->scene_intro->entities.push_back(new Projectile(App, x, y, body->body->GetLinearVelocity(), rot, App->scene_intro->box));
		App->audio->PlayFx(App->scene_intro->collide_fx);
		return App->scene_intro->entities.back();
	}

	void Drift(bool drifting) {
		thrusters[REAR_LEFT]->drifting = drifting;
		thrusters[REAR_RIGHT]->drifting = drifting;
		thrusters[FRONT_LEFT]->drifting = drifting;
		thrusters[FRONT_RIGHT]->drifting = drifting;
		if (drifting && !App->audio->isFxPlaying(App->scene_intro->drift_fx)) App->audio->PlayFx(App->scene_intro->drift_fx);
		else if(!drifting) App->audio->StopFx(App->scene_intro->drift_fx);
	}

	void Crash(int _x, int _y) {
		int x, y;
		body->GetPosition(x, y);
		b2Vec2 direction = { PIXEL_TO_METERS(x - _x), PIXEL_TO_METERS(y - _y) };
		direction.Normalize();
		body->body->ApplyLinearImpulseToCenter(7*body->body->GetLinearVelocity().Length()*direction, true);
		
		crashCooldown = crashFullTime;
	}

	void HitWall(PhysBody* wall) {
		b2ChainShape* chain = (b2ChainShape*)wall->body->GetFixtureList()->GetShape();
		b2Vec2 pos = body->body->GetPosition();
		b2Vec2 closest = chain->m_vertices[0];
		for (int i = 0; i < chain->m_count - 1; i++) {
			b2Vec2 start = chain->m_vertices[i];
			b2Vec2 edge = chain->m_vertices[i + 1] - start;
			float t = b2Clamp(b2Dot(pos - start, edge) / edge.LengthSquared(), 0.0f, 1.0f);
			b2Vec2 point = start + t * edge;
			if (b2DistanceSquared(pos, point) < b2DistanceSquared(pos, closest)) closest = point;
		}
		b2Vec2 direction = pos - closest;
		direction.Normalize();
		float impact = -b2Dot(body->body->GetLinearVelocity(), direction);
		if (impact > 0) body->body->ApplyLinearImpulseToCenter(wallBounce * impact * direction, true);
	}

	void Update() override
	{
		if (crashCooldown > 0 && crashCooldown != -1) {
			crashCooldown -= PHYSICS_DT;
			if (crashCooldown > crashFullTime/2)
				body->body->ApplyTorque(200 * (crashCooldown/2), false);
		}
		else {
			crashCooldown = -1;
		}
	
		int x, y;
		body->GetPosition(x, y);
		rot.Set(body->GetRotation());
		
		for (int i = 0; i < 4; i++) thrusters[i]->Update();

		Color tint = WHITE;

		Rectangle source = { 0.0f, 0.0f, (float)texture.width, (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

	~Ship() {
		for (int i = 0; i < 4; i++) {
			App->physics->DestroyBody(thrusters[i]->body);
			delete thrusters[i];
		}
	}

private:

	enum THRUSTERS
	{
		FRONT_LEFT, FRONT_RIGHT, REAR_LEFT, REAR_RIGHT
	};
	b2Rot rot;
	Texture2D texture;
	Thruster* thrusters[4];
	float crashCooldown = -1;
	float crashFullTime = 2;
	float wallBounce = 3.5f;

	static uint16 Mask() {
		return CATEGORY_DEFAULT | CATEGORY_SHIP | CATEGORY_GHOST | CATEGORY_ASTEROID;
	}
};


class Asteroid : public PhysicEntity
{
public:
	Application* App;
	Asteroid(Application* _app, int _x, int _y, Texture2D _texture)
		: PhysicEntity(_app->physics->CreateCircleFilter(_x, _y, 50, CATEGORY_ASTEROID, Mask(), 0, 1000))
		, texture(_texture)
	{
		App = _app;	
		body->type = PbodyType::ASTEROID;
		body->body->SetType(b2_staticBody);
	}

	void Update() override
	{
		int x, y;
		body->GetPosition(x, y);

		Color tint = WHITE;

		Rectangle source = { 0.0f, 0.0f, (float)texture.width, (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

private:

	Texture2D texture;

	static uint16 Mask() {
		return CATEGORY_DEFAULT | CATEGORY_SHIP | CATEGORY_GHOST | CATEGORY_PROJECTILE;
	}
};





ModuleGame::ModuleGame(Application* app, bool start_enabled) : Module(app, start_enabled)
{
	ray_on = false;
	ray.x = ray.y = 0;
	for (int i = 0; i < flags.size(); i++)
	{
		flags.at(i) = NULL;
	}
}

ModuleGame::~ModuleGame(){}

// Load assets
bool ModuleGame::Start()
{
	LOG("Loading Intro assets");
	bool ret = true;

	App->renderer->camera.target.x = App->renderer->camera.target.y = 0;

	circle = LoadTexture("Assets/wheel.png");
	box = LoadTexture("Assets/crate.png");
	rick = LoadTexture("Assets/rick_head.png");
	ship_texture = LoadTexture("Assets/ship.png");
	thruster_texture = LoadTexture("Assets/thruster.png");
	background = LoadTexture("Assets/background.png");
	track = LoadTexture("Assets/track.png");

	//bonus_fx = App->audio->LoadFx("Assets/bonus.wav");

	 thrust_fx = App->audio->LoadFx("Assets/Audio/thrust.wav");
	 drift_fx = App->audio->LoadFx("Assets/Audio/drift.wav");
	 collide_fx = App->audio->LoadFx("Assets/Audio/collision.wav");
	 crash_fx = App->audio->LoadFx("Assets/Audio/crash.wav");
	 lap_fx = App->audio->LoadFx("Assets/Audio/lap.wav");
	 loss_fx = App->audio->LoadFx("Assets/Audio/loss.wav");
	 win_fx = App->audio->LoadFx("Assets/Audio/win.wav");


	//App->audio->PlayMusic("Assets/Audio/music.mp3", 0.0f); 
	// Just not working idk why ask for help to grok or sum shit I ain't dealing with this, had to stumble around for almost an HOUR
	// Cuz of a goddamn misplaced "++".

	ship = new Ship(App, 3650, 4952, ship_texture, thruster_texture);
	ship->body->listener = this;
	entities.push_back(ship);

	entities.push_back(new Asteroid(App, 800, 150, rick));

	// Sensor at the bottom of the screen
	flags.push_back(App->physics->CreateRectangleSensor(7060, 2960, 170, 25));
	flags.push_back(App->physics->CreateRectangleSensor(5440, 612, 25, 170));
	flags.push_back(App->physics->CreateRectangleSensor(4688, 1480, 170, 25));
	flags.push_back(App->physics->CreateRectangleSensor(3890, 1600, 170, 25));
	flags.push_back(App->physics->CreateRectangleSensor(1880, 1320, 25, 170));
	flags.push_back(App->physics->CreateRectangleSensor(600, 1360, 170, 25));
	flags.push_back(App->physics->CreateRectangleSensor(718, 4160, 170, 25));
	flags.push_back(App->physics->CreateRectangleSensor(3480, 4956, 25, 170));
	for (uint i = 0; i < flags.size(); i++)
	{
		flags.at(i)->listener = this;
		flags.at(i)->type = PbodyType::FLAG;
		flags.at(i)->id = i;
	}

	for (const std::vector<int>& points : track_walls)
	{
		PhysBody* wall = App->physics->CreateChain(0, 0, points.data(), (int)points.size());
		wall->listener = this;
		wall->type = PbodyType::WALL;
		walls.push_back(wall);
	}

	return ret;
}

// Unload assets
bool ModuleGame::CleanUp()
{
	LOG("Unloading Intro scene");

	DestroyAllEntities();

	for (uint i = 0; i < flags.size(); i++)
	{
		App->physics->DestroyBody(flags.at(i));
		flags.at(i) = NULL;
	}

	for (PhysBody* wall : walls) App->physics->DestroyBody(wall);
	walls.clear();

	UnloadTexture(circle);
	UnloadTexture(box);
	UnloadTexture(rick);

	UnloadTexture(ship_texture);
	UnloadTexture(thruster_texture);
	UnloadTexture(background);
	UnloadTexture(track);

	return true;
}

// Update: draw background
update_status ModuleGame::Update()
{
	Vector2 MousePos = GetScreenToWorld2D(GetMousePosition(), App->renderer->camera);
	// Destroy the bodies that touched the sensor
	for (PhysBody* body : bodies_to_destroy)
	{
		for (PhysicEntity* entity : entities)
		{
			if (entity->body == body)
			{
				DestroyEntity(entity);
				break;
			}
		}
	}
	bodies_to_destroy.clear();
	if (ship->body != (PhysBody*) 0xDDDDDDDD) {
		if (IsKeyDown(KEY_UP)) ship->Thrust();
		else App->audio->StopFx(thrust_fx);
		if (IsKeyDown(KEY_DOWN)) ship->Reverse();
		ship->Drift(IsKeyDown(KEY_SPACE));
		ship->Turn(IsKeyDown(KEY_RIGHT) - IsKeyDown(KEY_LEFT));
		if (IsKeyPressed(KEY_E)) ship->Shoot()->body->listener = this;
	}
	

	if (IsKeyPressed(KEY_SPACE))
	{
		ray_on = !ray_on;
		ray.x = MousePos.x;
		ray.y = MousePos.y;
	}

	// AUDIO DEBUG:

	App->audio->UpdateMusic();

	if (IsKeyPressed(KEY_E)) ship->Shoot();

	if (IsKeyPressed(KEY_ONE))
	{
		Circle* c = new Circle(App->physics, MousePos.x, MousePos.y, circle);
		c->body->listener = this;
		entities.push_back(c);
	}

	if (IsKeyPressed(KEY_TWO))
	{
		entities.push_back(new Box(App->physics, MousePos.x, MousePos.y, box));
	}

	if (IsKeyPressed(KEY_BACKSPACE))
	{
		DestroyAllEntities();
	}

	// Prepare for raycast ------------------------------------------------------

	vec2i mouse;
	mouse.x = MousePos.x;
	mouse.y = MousePos.y;
	int ray_hit = ray.DistanceTo(mouse);

	vec2f normal(0.0f, 0.0f);

	// All draw functions ------------------------------------------------------

	Camera2D& cam = App->renderer->camera;
	Rectangle bg_view = { cam.target.x - cam.offset.x / cam.zoom, cam.target.y - cam.offset.y / cam.zoom, SCREEN_WIDTH / cam.zoom, SCREEN_HEIGHT / cam.zoom };
	DrawTexturePro(background, bg_view, bg_view, { 0.0f, 0.0f }, 0.0f, WHITE);
	DrawTextureEx(track, { 0.0f, 0.0f }, 0.0f, 2.0f, WHITE);

	for (PhysicEntity* entity : entities)
	{
		entity->Update();

		// Keep the closest hit
		if (ray_on)
		{
			vec2f hit_normal(0.0f, 0.0f);
			int hit = entity->body->RayCast(ray.x, ray.y, mouse.x, mouse.y, hit_normal.x, hit_normal.y);
			if (hit >= 0 && hit < ray_hit)
			{
				ray_hit = hit;
				normal = hit_normal;
			}
		}
	}

	// ray -----------------
	if (ray_on == true)
	{
		vec2f destination((float)(mouse.x - ray.x), (float)(mouse.y - ray.y));
		destination.Normalize();
		destination *= (float)ray_hit;

		DrawLine(ray.x, ray.y, (int)(ray.x + destination.x), (int)(ray.y + destination.y), RED);

		if (normal.x != 0.0f || normal.y != 0.0f)
		{
			DrawLine((int)(ray.x + destination.x), (int)(ray.y + destination.y), (int)(ray.x + destination.x + normal.x * 25.0f), (int)(ray.y + destination.y + normal.y * 25.0f), Color{ 100, 255, 100, 255 });
		}
	}

	if (ship)
	{
		int bodX = 0;
		int bodY = 0;
		ship->body->GetPosition(bodX, bodY);
		App->renderer->camera.target.x = bodX;
		App->renderer->camera.target.y = bodY;
	}

	return UPDATE_CONTINUE;
}

void ModuleGame::OnCollision(PhysBody* bodyA, PhysBody* bodyB)
{
	if (bodyA->type == PbodyType::SHIP && bodyB->type == PbodyType::FLAG)
	{
		if (bodyB->id == bodyA->ship->currentFlag)
		{
			bodyA->ship->currentFlag++;
			LOG("A flag was updated");
		}
		if (flags.size() == bodyA->ship->currentFlag)
		{
			bodyA->ship->currentFlag = 0;
			bodyA->ship->laps++;
			LOG("A lap was updated");
			if (bodyA->ship->laps == 3)
			{
				LOG("Some mfer won");
				AddToDestroy(bodyA);
			}
		}
		return;
	}
	
	/*for (uint i = 0; i < flags.size(); i++)
	{
		if (bodyA == flags.at(i))
		{
			// Never destroy bodies inside a collision callback: the world is locked
			// Keep them in a list and destroy them in Update()
			AddToDestroy(bodyB);
			return;
		}

		if (bodyB == flags.at(i))
			return;
	}*/
	
	if (bodyA->type == PbodyType::WALL)
	{
		if (bodyB->type == PbodyType::PROJECTILE) AddToDestroy(bodyB);
		if (bodyB->type == PbodyType::SHIP) ship->HitWall(bodyA);
		if (!App->audio->isFxPlaying(collide_fx)) App->audio->PlayFx(collide_fx);
		return;
	}
	if (bodyB->type == PbodyType::WALL) return;


	if (bodyB->type == PbodyType::ASTEROID) {
		if (bodyA->type == PbodyType::PROJECTILE) {
			//ADD EXPLOSION SOUND HERE
			AddToDestroy(bodyB);
			AddToDestroy(bodyA);
		}
		if (bodyA->type == PbodyType::SHIP) {
			int x, y;
			bodyB->GetPosition(x, y);
			ship->Crash(x, y);
		}
	}

	App->audio->PlayFx(collide_fx);
}

void ModuleGame::AddToDestroy(PhysBody* body) {
	if (body != NULL && std::find(bodies_to_destroy.begin(), bodies_to_destroy.end(), body) == bodies_to_destroy.end())
		bodies_to_destroy.push_back(body);
}

void ModuleGame::DestroyEntity(PhysicEntity* entity)
{
	entities.erase(std::find(entities.begin(), entities.end(), entity));
	
	App->physics->DestroyBody(entity->body);

	delete entity;
}

void ModuleGame::DestroyAllEntities()
{
	for (PhysicEntity* entity : entities)
	{
		App->physics->DestroyBody(entity->body);
		delete entity;
	}
	ship = NULL;
	entities.clear();

	bodies_to_destroy.clear();
}
