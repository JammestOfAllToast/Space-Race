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

struct SkidMark
{
	Vector2 a;
	Vector2 b;
	float life;
	float strength;
};

static std::vector<SkidMark> skidMarks;
static const float SKID_LIFE = 4.0f;
static const float SKID_MIN_SLIP = 2.2f;
static const size_t SKID_MAX_MARKS = 2400;

static float cameraShake = 0.0f;
static float cameraBaseZoom = 0.65f;

static void UpdateSkidMarks()
{
	for (SkidMark& mark : skidMarks) mark.life -= PHYSICS_DT;
	skidMarks.erase(std::remove_if(skidMarks.begin(), skidMarks.end(), [](const SkidMark& m) { return m.life <= 0.0f; }), skidMarks.end());

	for (const SkidMark& mark : skidMarks)
	{
		float fade = mark.life / SKID_LIFE;
		unsigned char alpha = (unsigned char)(190.0f * mark.strength * fade);
		DrawLineEx(mark.a, mark.b, 9.0f, Color{ 15, 15, 15, alpha });
	}
}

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
	float thrustForce = 36.0f;
	b2Rot rot;
	b2Rot parentRot;
	b2Vec2 orthagonalFriction = { 5, 1 };
	float turnTarget = 0.0f;
	static uint16 Mask() {
		return CATEGORY_DEFAULT | CATEGORY_GHOST;
	}

	b2RevoluteJoint* jointR = NULL;
	b2WeldJoint* jointW = NULL;

	bool canTurn = false;
	bool drifting = false;
	bool flip_x = false;
	bool flip_y = false;

	bool assist = false;
	float gripOverride = 1.0f;
	float driftBlend = 0.0f;
	float dragScale = 1.0f;
	float driftRetention = 0.6f;
	bool hasLastSkid = false;
	Vector2 lastSkid = { 0.0f, 0.0f };

public:
	Thruster(Application* _app, int _x, int _y, Texture2D _texture, bool _turn, PhysBody* _parent)
		: PhysicEntity(_app->physics->CreateRectangleFilter(_x, _y, 15, 10, CATEGORY_THRUSTER, Mask(), 0))
		, texture(_texture)
	{
		App = _app;
		canTurn = _turn;
		rot.Set(body->GetRotation());
		parentRot.Set(_parent->GetRotation());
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
	}

	void Reverse() {
		body->body->ApplyForceToCenter({- thrustForce * rot.c /2,- thrustForce * rot.s /2}, true);
	}

	void EmitSkid(const b2Vec2& vel) {
		float lateral = fabsf(vel.x * rot.s - vel.y * rot.c);
		if (lateral > SKID_MIN_SLIP && vel.Length() > 3.0f && skidMarks.size() < SKID_MAX_MARKS) {
			b2Vec2 pos = body->body->GetPosition();
			Vector2 current = { pos.x * PIXELS_PER_METER, pos.y * PIXELS_PER_METER };
			if (hasLastSkid) skidMarks.push_back({ lastSkid, current, SKID_LIFE, b2Clamp((lateral - SKID_MIN_SLIP) / 4.0f, 0.25f, 1.0f) });
			lastSkid = current;
			hasLastSkid = true;
		}
		else {
			hasLastSkid = false;
		}
	}

	void Update() {
		int x, y;
		body->GetPosition(x, y);
		rot.Set(body->GetRotation());

		// Smooth proportional steering using exact joint angle (eliminates jiggle & stick drift)
		if (jointR != NULL) {
			float targetJointAngle = -turnTarget;
			float jointError = targetJointAngle - jointR->GetJointAngle();
			jointR->SetMotorSpeed(b2Clamp(jointError * 15.0f, -8.0f, 8.0f));
			rot.Set(body->GetRotation());
		}

		b2Vec2 vel = body->body->GetLinearVelocity();

		// Keep front grip high while drifting so you can steer and counter-steer
		float grip = 1.0f;
		if (drifting) {
			grip = canTurn ? 0.85f : 0.22f;
		}
		if (assist) grip = gripOverride;

		b2Vec2 sideFriction = -10.0f * grip * (vel.x * rot.s - vel.y * rot.c) * b2Vec2(rot.s, -rot.c);

		if (vel.Length() != 0) {
			body->body->ApplyForceToCenter(-1.2f * dragScale * vel, true);
			body->body->ApplyForceToCenter(sideFriction, true);
			if (assist && driftBlend > 0.0f) {
				b2Vec2 direction = vel;
				direction.Normalize();
				float loss = -b2Dot(sideFriction, direction);
				if (loss > 0.0f) body->body->ApplyForceToCenter(driftRetention * driftBlend * loss * direction, true);
			}
		}

		if (!canTurn) EmitSkid(vel);

		Color tint = WHITE;

		Rectangle source = { 0.0f, 0.0f, flip_x ? -(float)texture.width : (float)texture.width, flip_y ? -(float)texture.height : (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };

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
	Ship(Application* _app, int _x, int _y, Texture2D _texture, Texture2D _ThrusterTexture, shipType _type = shipType::PLAYER)
		: PhysicEntity(_app->physics->CreateRectangleFilter(_x, _y, 50, 25, CATEGORY_SHIP, Mask(), 0))
		, texture(_texture)
	{
		App = _app;
		type = _type;;
		body->type = PbodyType::SHIP;
		body->body->SetAngularDamping(2.5f);
		rot.Set(body->GetRotation());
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
	shipType type = shipType::PLAYER;
	int currentFlag = 0;
	int laps = 0;
	int currentWaypoint = 0;
	float stuckTimer = 0.0f;
	float reverseTimer = 0.0f;
	void Thrust() {
		if (crashCooldown != -1) return;
		thrusters[REAR_LEFT]->Thrust();
		thrusters[REAR_RIGHT]->Thrust();
		if (type == shipType::PLAYER && !App->audio->isFxPlaying(App->scene_intro->thrust_fx)) App->audio->PlayFx(App->scene_intro->thrust_fx);
	}

	void Reverse() {
		if (crashCooldown != -1) return;
		thrusters[REAR_LEFT]->Reverse();
		thrusters[REAR_RIGHT]->Reverse();
	}

	void Turn(float axis) {
		if (type == shipType::PLAYER) {
			steerInput = axis;
			return;
		}
		thrusters[FRONT_LEFT]->turnTarget = PI * 0.25f * axis;
		thrusters[FRONT_LEFT]->parentRot = rot;
		thrusters[FRONT_RIGHT]->turnTarget = PI * 0.25f * axis;
		thrusters[FRONT_RIGHT]->parentRot = rot;
	}

	PhysicEntity* Shoot() {
		int x, y;
		body->GetPosition(x, y);
		App->scene_intro->entities.push_back(new Projectile(App, x, y, body->body->GetLinearVelocity(), rot, App->scene_intro->laserBeam));
		App->audio->PlayFx(App->scene_intro->collide_fx);
		return App->scene_intro->entities.back();
	}

	void Drift(bool drifting) {
		driftInput = drifting;
		thrusters[REAR_LEFT]->drifting = drifting;
		thrusters[REAR_RIGHT]->drifting = drifting;
		thrusters[FRONT_LEFT]->drifting = drifting;
		thrusters[FRONT_RIGHT]->drifting = drifting;
		if (type == shipType::PLAYER)
		{
			if (drifting && !App->audio->isFxPlaying(App->scene_intro->drift_fx)) App->audio->PlayFx(App->scene_intro->drift_fx);
			else if (!drifting) App->audio->StopFx(App->scene_intro->drift_fx);
		}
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
			float edgeLenSq = edge.LengthSquared();
			if (edgeLenSq <= 0.0f) continue;
			float t = b2Clamp(b2Dot(pos - start, edge) / edgeLenSq, 0.0f, 1.0f);
			b2Vec2 point = start + t * edge;
			if (b2DistanceSquared(pos, point) < b2DistanceSquared(pos, closest)) closest = point;
		}
		b2Vec2 direction = pos - closest;
		if (direction.LengthSquared() <= 0.0f) return;
		direction.Normalize();
		float impact = -b2Dot(body->body->GetLinearVelocity(), direction);
		if (impact > 0) body->body->ApplyLinearImpulseToCenter(wallBounce * impact * direction, true);
	}

	void Update() override
	{
		if (type == shipType::AI && App->scene_intro->gameState == GameState::RACING)
		{
			UpdateAI();
		}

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
		
		if (type == shipType::PLAYER) UpdateDriftAssist();

		for (int i = 0; i < 4; i++) thrusters[i]->Update();

		Color tint = WHITE;

		Rectangle source = { 0.0f, 0.0f, (float)texture.width, (float)texture.height };
		Rectangle dest = { (float)x, (float)y, (float)texture.width, (float)texture.height };
		Vector2 origin = { (float)texture.width / 2.0f, (float)texture.height / 2.0f };
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

	void UpdateDriftAssist() {
		b2Vec2 vel = body->body->GetLinearVelocity();
		float speed = vel.Length();
		b2Vec2 forward(rot.c, rot.s);
		float forwardSpeed = b2Dot(forward, vel);

		float slip = 0.0f;
		if (speed > 1.5f && forwardSpeed > 0.0f) slip = atan2f(b2Cross(forward, vel), forwardSpeed);
		slipAngle = slip;

		float engage = b2Clamp((speed - driftMinSpeed) / 3.0f, 0.0f, 1.0f);
		float driftTarget = (driftInput && forwardSpeed > 0.0f) ? engage : 0.0f;
		float blendRate = (driftTarget > driftBlend ? driftRiseRate : driftFallRate) * PHYSICS_DT;
		driftBlend += b2Clamp(driftTarget - driftBlend, -blendRate, blendRate);

		float steerRate = (steerInput == 0.0f ? 9.0f - 5.0f * driftBlend : (steerInput * steerSmooth < 0.0f ? 16.0f - 7.0f * driftBlend : 6.5f - 3.5f * driftBlend)) * PHYSICS_DT;
		steerSmooth += b2Clamp(steerInput - steerSmooth, -steerRate, steerRate);

		float speedFraction = b2Clamp(speed / 15.0f, 0.0f, 1.0f);
		float maxSteer = PI * 0.25f * (1.0f - 0.35f * speedFraction);
		maxSteer += (PI * 0.25f - maxSteer) * driftBlend;

		float gripSteer = steerSmooth * maxSteer;
		float targetSlip = -steerSmooth * maxDriftSlip;
		float slipRate = b2Clamp((slip - previousSlip) / PHYSICS_DT, -8.0f, 8.0f);
		previousSlip = slip;
		float driftSteer = slip + driftSteerGain * (slip - targetSlip) + driftSteerDamping * slipRate;
		float steer = b2Clamp(gripSteer + (driftSteer - gripSteer) * driftBlend, -PI * 0.25f, PI * 0.25f);

		float recovery = b2Clamp((fabsf(slip) - maxDriftSlip * 1.2f) / 0.4f, 0.0f, 1.0f);
		float frontGrip = 1.0f + (driftFrontGrip - 1.0f) * driftBlend;
		float rearGrip = 1.0f + (driftRearGrip - 1.0f) * driftBlend;
		rearGrip += (1.0f - rearGrip) * recovery;

		thrusters[FRONT_LEFT]->turnTarget = steer;
		thrusters[FRONT_RIGHT]->turnTarget = steer;
		for (int i = 0; i < 4; i++) {
			thrusters[i]->assist = true;
			thrusters[i]->driftBlend = driftBlend;
			thrusters[i]->dragScale = 1.0f - driftDragCut * driftBlend * b2Clamp(fabsf(slip) / 0.25f, 0.0f, 1.0f);
			thrusters[i]->gripOverride = (i == REAR_LEFT || i == REAR_RIGHT) ? rearGrip : frontGrip;
		}
		body->body->SetAngularDamping(2.5f + driftYawDamping * driftBlend);
	}

	void UpdateAI() {
		auto& waypoints = App->scene_intro->aiWaypoints;
		if (waypoints.empty()) return;

		int shipX, shipY;
		body->GetPosition(shipX, shipY);

		float dx = (float)(waypoints[currentWaypoint].x - shipX);
		float dy = (float)(waypoints[currentWaypoint].y - shipY);
		if (sqrtf(dx * dx + dy * dy) < 260.0f) {
			currentWaypoint = (currentWaypoint + 1) % (int)waypoints.size();
			dx = (float)(waypoints[currentWaypoint].x - shipX);
			dy = (float)(waypoints[currentWaypoint].y - shipY);
		}

		float targetAngle = atan2f(dy, dx);
		float angleDiff = targetAngle - body->GetRotation();
		while (angleDiff > PI) angleDiff -= 2.0f * PI;
		while (angleDiff < -PI) angleDiff += 2.0f * PI;

		float speed = body->body->GetLinearVelocity().Length();
		if (reverseTimer > 0.0f) {
			reverseTimer -= PHYSICS_DT;
			Turn(angleDiff > 0.0f ? -1.0f : 1.0f);
			Reverse();
			return;
		}

		if (speed < 1.5f) {
			stuckTimer += PHYSICS_DT;
			if (stuckTimer > 0.6f) {
				reverseTimer = 0.6f;
				stuckTimer = 0.0f;
				return;
			}
		}
		else {
			stuckTimer = 0.0f;
		}

		float steer = b2Clamp(angleDiff * 2.2f, -1.0f, 1.0f);
		Turn(steer);

		Drift(fabsf(angleDiff) > 0.65f && speed > 6.0f);

		if (fabsf(angleDiff) < 0.55f || speed < 5.5f) {
			Thrust();
		}
	}

	void SetNoCollision(bool enabled) {
		uint16 shipMask = enabled ? CATEGORY_GHOST : Mask();
		b2Fixture* f = body->body->GetFixtureList();
		b2Filter filter = f->GetFilterData();
		filter.maskBits = shipMask;
		f->SetFilterData(filter);

		uint16 thrusterMask = enabled ? CATEGORY_GHOST : Thruster::Mask();
		for (int i = 0; i < 4; i++) {
			b2Fixture* tf = thrusters[i]->body->body->GetFixtureList();
			b2Filter tfilter = tf->GetFilterData();
			tfilter.maskBits = thrusterMask;
			tf->SetFilterData(tfilter);
		}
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

	float steerInput = 0.0f;
	float steerSmooth = 0.0f;
	bool driftInput = false;
	float driftBlend = 0.0f;
	float slipAngle = 0.0f;
	float driftFrontGrip = 0.535f;
	float driftRearGrip = 0.125f;
	float maxDriftSlip = 0.64f;
	float driftSteerGain = 0.9f;
	float driftSteerDamping = 0.1f;
	float previousSlip = 0.0f;
	float driftMinSpeed = 3.0f;
	float driftRiseRate = 5.0f;
	float driftFallRate = 3.5f;
	float driftDragCut = 0.1f;
	float driftYawDamping = 1.5f;

	static uint16 Mask() {
		return CATEGORY_DEFAULT | CATEGORY_SHIP | CATEGORY_GHOST | CATEGORY_ASTEROID;
	}
};


class Asteroid : public PhysicEntity
{
public:
	Application* App;
	Asteroid(Application* _app, int _x, int _y, Texture2D _texture, int radius = 30)
		: PhysicEntity(_app->physics->CreateCircleFilter(_x, _y, radius, CATEGORY_ASTEROID, Mask(), 0, 1000))
		, texture(_texture)
		, drawSize((float)radius * 3.0f * 1.45f)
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
		Rectangle dest = { (float)x, (float)y, drawSize, drawSize };
		Vector2 origin = { drawSize / 2.0f, drawSize / 2.0f };
		DrawTexturePro(texture, source, dest, origin, body->GetRotation() * RAD2DEG, tint);
	}

private:

	Texture2D texture;
	float drawSize;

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
	noBugTime.Start();
	LOG("Loading Intro assets");
	bool ret = true;
	debug = false;
	App->renderer->camera.target.x = App->renderer->camera.target.y = 0;
	cameraBaseZoom = App->renderer->camera.zoom;

	circle = LoadTexture("Assets/wheel.png");
	laserBeam = LoadTexture("Assets/laser_beam.png");
	meteor = LoadTexture("Assets/meteor.png");
	ship_texture = LoadTexture("Assets/ship.png");
	thruster_texture = LoadTexture("Assets/thruster.png");
	ship_texture_ai1 = LoadTexture("Assets/shipai1.png");
	thruster_texture_ai1 = LoadTexture("Assets/thrusterai1.png");
	ship_texture_ai2 = LoadTexture("Assets/shipai2.png");
	thruster_texture_ai2 = LoadTexture("Assets/thrusterai2.png");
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

	Ship* ai1 = new Ship(App, 3600, 4875, ship_texture_ai1, thruster_texture_ai1, shipType::AI);
	ai1->body->listener = this;
	entities.push_back(ai1);

	Ship* ai2 = new Ship(App, 3600, 5025, ship_texture_ai2, thruster_texture_ai2, shipType::AI);
	ai2->body->listener = this;
	entities.push_back(ai2);

	std::vector<vec2i> asteroidPositions = {
			{ 560, 2190 },
			{ 600, 3140 },
			{ 640, 3700 },
			{ 3860, 2560 }
	};
	for (const vec2i& pos : asteroidPositions)
	{
		entities.push_back(new Asteroid(App, pos.x, pos.y, meteor));
	}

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

		b2Filter flagFilter = flags.at(i)->body->GetFixtureList()->GetFilterData();
		flagFilter.categoryBits = CATEGORY_GHOST;
		flags.at(i)->body->GetFixtureList()->SetFilterData(flagFilter);
	}

	aiWaypoints = {
			{3650, 4950}, {4230, 4835}, {4720, 5070}, {5360, 5420}, {5950, 5240},
			{6330, 4820}, {6320, 4340}, {6210, 3920}, {6680, 3560}, {7055, 2960},
			{6730, 2550}, {6080, 2280}, {5710, 1920}, {5960, 1460}, {6190, 1020},
			{5840,  690}, {5440,  612}, {4940,  680}, {4710, 1020}, {4688, 1480},
			{4670, 2020}, {4550, 2560}, {4280, 3120}, {3980, 3620}, {3520, 4050},
			{2940, 4345}, {2525, 4160}, {2680, 3720}, {3180, 3160}, {3620, 2560},
			{3840, 2060}, {3890, 1600}, {3760, 1140}, {3320,  760}, {2800,  820},
			{2320, 1140}, {1880, 1320}, {1260, 1140}, { 600, 1360}, { 720, 1940},
			{1260, 2500}, {1950, 2860}, {2180, 3180}, {1860, 3520}, {1240, 3760},
			{ 718, 4160}, { 940, 4620}, {1550, 4935}, {2500, 4965}, {3480, 4956}
	};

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
	flags.clear();

	for (PhysBody* wall : walls) App->physics->DestroyBody(wall);
	walls.clear();

	UnloadTexture(circle);
	UnloadTexture(laserBeam);
	UnloadTexture(meteor);

	UnloadTexture(ship_texture);
	UnloadTexture(thruster_texture);
	UnloadTexture(ship_texture_ai1);
	UnloadTexture(thruster_texture_ai1);
	UnloadTexture(ship_texture_ai2);
	UnloadTexture(thruster_texture_ai2);
	UnloadTexture(background);
	UnloadTexture(track);

	return true;
}

// Update: draw background
update_status ModuleGame::Update()
{
	Vector2 MousePos = GetScreenToWorld2D(GetMousePosition(), App->renderer->camera);
	if (gameState == GameState::RACING)
	{
		raceTime += PHYSICS_DT;
		currentLapTime += PHYSICS_DT;
	}
	else if (gameState == GameState::MAIN && IsKeyPressed(KEY_ENTER))
	{
		gameState = GameState::LOADING;
		bool fromMain = true;
		ResetRace(fromMain);
		return UPDATE_CONTINUE;
	}
	else if (IsKeyPressed(KEY_R) && (gameState == GameState::LOSE || gameState == GameState::WIN))
	{
		ResetRace();
		return UPDATE_CONTINUE;
	}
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
	if (ship != NULL && gameState == GameState::RACING) {
		if (IsKeyDown(KEY_UP) || IsKeyDown(KEY_W)) ship->Thrust();
		else App->audio->StopFx(thrust_fx);
		if (IsKeyDown(KEY_DOWN) || IsKeyDown(KEY_S)) ship->Reverse();
		ship->Drift(IsKeyDown(KEY_SPACE));
		ship->Turn((IsKeyDown(KEY_RIGHT) || IsKeyDown(KEY_D)) - (IsKeyDown(KEY_LEFT) || IsKeyDown(KEY_A)));
		if (IsKeyPressed(KEY_E)) ship->Shoot()->body->listener = this;
	}
	
	if (IsKeyPressed(KEY_F2) && ship != NULL)
	{
		noCollision = !noCollision;
		ship->SetNoCollision(noCollision);
	}

	// AUDIO DEBUG:

	App->audio->UpdateMusic();
	if (IsKeyPressed(KEY_F1))
	{
		debug = !debug;
	}

	if (debug)
	{
		if (IsKeyPressed(KEY_ONE))
		{
			Circle* c = new Circle(App->physics, MousePos.x, MousePos.y, circle);
			c->body->listener = this;
			entities.push_back(c);
		}

		if (IsKeyPressed(KEY_TWO))
		{
			entities.push_back(new Box(App->physics, MousePos.x, MousePos.y, laserBeam));
		}

		if (IsKeyPressed(KEY_BACKSPACE))
		{
			DestroyAllEntities();
		}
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
	UpdateSkidMarks();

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

		float shipSpeed = ship->body->body->GetLinearVelocity().Length();
		float targetZoom = cameraBaseZoom * (1.0f - 0.16f * b2Clamp(shipSpeed / 15.0f, 0.0f, 1.0f));
		cam.zoom += (targetZoom - cam.zoom) * 0.05f;

		cameraShake = b2Max(0.0f, cameraShake - 2.2f * PHYSICS_DT);
		float shakeAmount = cameraShake * cameraShake * 22.0f;
		float shakeX = (float)GetRandomValue(-100, 100) / 100.0f * shakeAmount;
		float shakeY = (float)GetRandomValue(-100, 100) / 100.0f * shakeAmount;

		App->renderer->camera.target.x = bodX + shakeX;
		App->renderer->camera.target.y = bodY + shakeY;
	}

	EndMode2D();

	int displayLap = (ship != NULL) ? MIN(ship->laps + 1, 3) : 1;
	DrawRectangle(15, 40, 260, 115, Color{ 0, 0, 0, 160 });
	DrawText(TextFormat("LAP: %d / 3", displayLap), 25, 50, 24, WHITE);
	DrawText(TextFormat("TIME: %.2fs", raceTime), 25, 80, 20, LIGHTGRAY);
	DrawText(TextFormat("LAP TIME: %.2fs", currentLapTime), 25, 105, 20, LIGHTGRAY);
	if (bestLap > 0.0f)
		DrawText(TextFormat("BEST LAP: %.2fs", bestLap), 25, 130, 18, GOLD);
	if (noCollision)
		DrawText("[F2] GHOST MODE: ON", 25, 160, 18, YELLOW);

	if (gameState == GameState::MAIN)
	{
		DrawRectangle(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, Color{ 0, 0, 0, 255});
		const char* title = "Space Race";
		Color titleColor = DARKPURPLE;

		int titleW = MeasureText(title, 90);
		DrawText(title, (SCREEN_WIDTH - titleW) / 2, SCREEN_HEIGHT / 3 - 70, 90, titleColor);

		const char* title2 = "A game by Minecraft Physics\nPress ENTER to start";
		Color titleColor2 = PURPLE;

		int titleW2 = MeasureText(title2, 45);
		DrawText(title2, (SCREEN_WIDTH - titleW2) / 2, SCREEN_HEIGHT / 2.75, 45, titleColor2);

		const char* sub = "Members: Adria, Fernando, Javier, Joao, Shaheer\nProgramming: Adria, Fernando, Joao, Shaheer\nArt: Adria, Fernando, Javier\nLevel design: Fernando, Shaheer\nCoordination: Joao, Shaheer";
		int subW = MeasureText(sub, 26);
		DrawText(sub, (SCREEN_WIDTH - subW) / 2, SCREEN_HEIGHT / 2 + 15, 26, WHITE);
	}

	if (gameState == GameState::LOADING)
	{
		DrawRectangle(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, Color{ 0, 0, 0, 255 });
		if (noBugTime.ReadSec() < 3)
		{
			const char* title = TextFormat("Loading. Please wait: %.2fs", (3.0 - noBugTime.ReadSec()));
			Color titleColor = WHITE;
			int titleW = MeasureText(title, 90);
			DrawText(title, (SCREEN_WIDTH - titleW) / 2, SCREEN_HEIGHT / 3 - 70, 90, titleColor);
		}
		else
		{
			gameState = GameState::RACING;
		}
	}

	if (gameState == GameState::WIN || gameState == GameState::LOSE)
	{
		DrawRectangle(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, Color{ 0, 0, 0, 150 });
		const char* title = (gameState == GameState::WIN) ? "YOU WIN!" : "YOU LOSE!";
		Color titleColor = (gameState == GameState::WIN) ? GREEN : RED;

		int titleW = MeasureText(title, 64);
		DrawText(title, (SCREEN_WIDTH - titleW) / 2, SCREEN_HEIGHT / 2 - 70, 64, titleColor);

		const char* sub = TextFormat("Final Time: %.2fs   |   Press [R] to Restart", raceTime);
		int subW = MeasureText(sub, 26);
		DrawText(sub, (SCREEN_WIDTH - subW) / 2, SCREEN_HEIGHT / 2 + 15, 26, WHITE);
	}

	BeginMode2D(App->renderer->camera);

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
			if (bodyA->ship->type == shipType::PLAYER)
			{
				App->audio->PlayFx(lap_fx);
				if (bestLap == 0.0f || currentLapTime < bestLap) bestLap = currentLapTime;
				currentLapTime = 0.0f;
			}
			LOG("A lap was updated");
			if (bodyA->ship->laps >= 3 && gameState == GameState::RACING)
			{
				App->audio->StopFx(thrust_fx);
				App->audio->StopFx(drift_fx);
				if (bodyA->ship->type == shipType::PLAYER)
				{
					gameState = GameState::WIN;
					App->audio->PlayFx(win_fx);
				}
				else
				{
					gameState = GameState::LOSE;
					App->audio->PlayFx(loss_fx);
				}
			}
		}
		return;
	}

	
	if (bodyA->type == PbodyType::WALL)
	{
		if (bodyB->type == PbodyType::PROJECTILE) AddToDestroy(bodyB);
		if (bodyB->type == PbodyType::SHIP)
		{
			bodyB->ship->HitWall(bodyA);
			if (bodyB->ship->type == shipType::PLAYER)
				cameraShake = b2Min(1.0f, cameraShake + 0.2f + 0.5f * b2Clamp(bodyB->body->GetLinearVelocity().Length() / 15.0f, 0.0f, 1.0f));
		}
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
			bodyA->ship->Crash(x, y);
			if (bodyA->ship->type == shipType::PLAYER)
			{
				cameraShake = 1.0f;
				App->audio->PlayFx(crash_fx);
			}
			return;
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
	skidMarks.clear();

	bodies_to_destroy.clear();
}

void ModuleGame::ResetRace(bool fromMain)
{
	if (fromMain)
	{
		if (noBugTime.ReadSec() < 3)
		{
			return;
		}
	}
	DestroyAllEntities();

	gameState = GameState::RACING;
	cameraShake = 0.0f;
	raceTime = 0.0f;
	currentLapTime = 0.0f;

	ship = new Ship(App, 3650, 4952, ship_texture, thruster_texture, shipType::PLAYER);
	ship->body->listener = this;
	entities.push_back(ship);
	if (noCollision) ship->SetNoCollision(true);

	Ship* ai1 = new Ship(App, 3600, 4875, ship_texture_ai1, thruster_texture_ai1, shipType::AI);
	ai1->body->listener = this;
	entities.push_back(ai1);

	Ship* ai2 = new Ship(App, 3600, 5025, ship_texture_ai2, thruster_texture_ai2, shipType::AI);
	ai2->body->listener = this;
	entities.push_back(ai2);

	std::vector<vec2i> asteroidPositions = {
			{ 560, 2190 },
			{ 600, 3140 },
			{ 640, 3700 },
			{ 3860, 2560 }
	};
	for (const vec2i& pos : asteroidPositions)
	{
		entities.push_back(new Asteroid(App, pos.x, pos.y, meteor));
	}
}