#include "ModuleRender.h"
#include "ModuleWindow.h"
#include "Module.h"

class ShipCamera : public Module
{
public:
	Camera2D cam;

	ShipCamera(Application* app, bool start_enabled = true);
	~ShipCamera();

private:
	
};