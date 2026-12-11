#ifndef __GPIOCMDS_H
#define __GPIOCMDS_H

#include <stdint.h> // uint8_t

void digital_out_check_oid(uint8_t oid);
void digital_out_override(uint8_t oid, uint8_t value);
void digital_out_restore(uint8_t oid);

#endif // gpiocmds.h
