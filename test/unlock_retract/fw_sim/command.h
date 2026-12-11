// Host-build stand-in for src/command.h: no compile-time requests
#ifndef __COMMAND_H
#define __COMMAND_H
#include <stdint.h>
#include "compiler.h"
#define DECL_COMMAND(FUNC, MSG)
#define DECL_COMMAND_FLAGS(FUNC, FLAGS, MSG)
#define DECL_CONSTANT(NAME, VALUE)
void sim_sendf(const char *fmt, ...);
void sim_shutdown(const char *msg) __noreturn;
#define sendf(FMT, args...) sim_sendf(FMT , ##args )
#define shutdown(msg) sim_shutdown(msg)
#define try_shutdown(msg) sim_shutdown(msg)
#endif
