#pragma once

#include <Arduino.h>

class NMLHandExo;

String remoteMenuHandle(NMLHandExo& exo, const String& action);
void remoteMenuReply(const String& message);
void remoteMenuTick(NMLHandExo& exo);

