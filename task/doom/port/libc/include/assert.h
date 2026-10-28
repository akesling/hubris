#ifndef HUBRIS_ASSERT_H
#define HUBRIS_ASSERT_H

#include <stdlib.h>

#define assert(e) ((e) ? (void) 0 : abort())

#endif
