#ifndef VOICE_H
#define VOICE_H

#include "targets.h"

int voice_start(const char *model);

void voice_enable(void);

int voice_read(Target *out, const char **audio);

void voice_end(void);

#endif