#pragma once
typedef enum { ControllerTypeAutoSelect = 0, ControllerTypePID, ControllerTypeMellinger } ControllerType;
ControllerType controllerGetType(void);
