#ifndef ENCODER_ABZ_H
#define ENCODER_ABZ_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {uint16_t count;bool a,b,z;} encoder_abz_snapshot_t;
bool encoder_abz_start_motor(unsigned motor);
bool encoder_abz_read_motor(unsigned motor,encoder_abz_snapshot_t *out);
void encoder_abz_stop_motor(unsigned motor);
bool encoder_abz_start(void);
bool encoder_abz_read(encoder_abz_snapshot_t *out);
void encoder_abz_stop(void);
#endif
