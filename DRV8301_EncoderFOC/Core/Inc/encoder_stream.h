#ifndef ENCODER_STREAM_H
#define ENCODER_STREAM_H
#include <stdbool.h>
#include <stdint.h>
bool encoder_stream_start(uint32_t now);
void encoder_stream_stop(void);
void encoder_stream_poll(uint32_t now,bool control_active,void (*send)(const char *));
#endif
