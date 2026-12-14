#pragma once

#include <Arduino.h>

bool webServerInit();
void webServerRequestWifiReload();
bool webServerHandleSerialJsonLine(const char *line);
